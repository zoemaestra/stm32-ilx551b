//! UVC 1.0 video class, Y16 (16-bit luma), over a **bulk** IN endpoint.
//!
//! Hand-rolled because embassy-usb ships no video class. `class/uac1` in that crate is the
//! closest in-tree template for a class with its own descriptors plus control handling.
//!
//! ## Why Y16 and why bulk
//!
//! Y16 carries the full 12-bit ADC value (13 bits after 2:1 binning) with no loss; it is
//! the format thermal/IR UVC modules use for exactly this reason. It costs nothing here
//! because the sensor, not USB, is the limit.
//!
//! Bulk rather than isochronous: the G431 has 1024 bytes of USB packet memory total, and
//! embassy forces iso endpoints to be double-buffered, which caps an iso packet near
//! 400 B => ~400 KB/s. Bulk gets 19 x 64 B per 1 ms frame => ~1.22 MB/s, about 3x more,
//! while using 64 B of packet memory instead of 800. Bulk UVC is spec-legal; Linux
//! uvcvideo and modern Windows both accept it.
//!
//! ## Payload framing
//!
//! One bulk transfer per line: a 2-byte UVC payload header followed by the line (2048 B
//! binned, 4096 B full resolution). Neither total is a multiple of 64, so the final 2-byte
//! packet is short and terminates the transfer naturally. The header's FID bit toggles every frame and EOF is set on the last
//! line of each frame; getting either wrong makes hosts show black or tear permanently.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use defmt::{debug, info};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};
use embassy_usb::driver::{Driver, Endpoint, EndpointIn};
use embassy_usb::{Builder, Handler};

use crate::frame::PixelFormat;

// --- class constants (UVC 1.0 spec) ---
const CC_VIDEO: u8 = 0x0e;
const SC_VIDEOCONTROL: u8 = 0x01;
const SC_VIDEOSTREAMING: u8 = 0x02;
const SC_VIDEO_INTERFACE_COLLECTION: u8 = 0x03;
const CS_INTERFACE: u8 = 0x24;

const VC_HEADER: u8 = 0x01;
const VC_INPUT_TERMINAL: u8 = 0x02;
const VC_OUTPUT_TERMINAL: u8 = 0x03;
const VS_INPUT_HEADER: u8 = 0x01;
const VS_FORMAT_UNCOMPRESSED: u8 = 0x04;
const VS_FRAME_UNCOMPRESSED: u8 = 0x05;

const ITT_CAMERA: u16 = 0x0201;
const TT_STREAMING: u16 = 0x0101;

// class-specific request codes
const SET_CUR: u8 = 0x01;
const GET_CUR: u8 = 0x81;
const GET_MIN: u8 = 0x82;
const GET_MAX: u8 = 0x83;
const GET_RES: u8 = 0x84;
const GET_LEN: u8 = 0x85;
const GET_INFO: u8 = 0x86;
const GET_DEF: u8 = 0x87;

// control selectors (wValue high byte)
const VS_PROBE_CONTROL: u8 = 0x01;
const VS_COMMIT_CONTROL: u8 = 0x02;
const CT_AE_MODE_CONTROL: u8 = 0x02;
const CT_EXPOSURE_TIME_ABSOLUTE_CONTROL: u8 = 0x04;

/// Camera Terminal ID in VC_INPUT_TERMINAL (used in wIndex high byte).
const CT_TERMINAL_ID: u8 = 1;

/// Manual exposure mode bit (D0) for CT_AE_MODE_CONTROL.
const AE_MODE_MANUAL: u8 = 0x01;

/// Exposure range in UVC 100 us units (0.5 ms .. 100.0 ms, default 2.0 ms).
/// Default is <= grey-2048's 2.15 ms line period so 8-bit 2048x1 starts at full rate.
pub const EXP_MIN_100US: u32 = 5;
pub const EXP_MAX_100US: u32 = 1000;
pub const EXP_RES_100US: u32 = 1;
pub const EXP_DEF_100US: u32 = 20;

/// `Y16 ` FourCC followed by the UVC base GUID suffix.
/// YUY2 (packed 4:2:2, 2 bytes/pixel). Offered as format 1 because Windows' Frame Server
/// only surfaces YUY2/NV12/MJPEG through Media Foundation — a Y16-only camera enumerates
/// but previews nothing, the same way an H.264-only UVC camera does: Windows runs PROBE,
/// then abandons negotiation instead of committing (observed 2026-12-08).
/// Greyscale is sent as Y with both chroma bytes at 0x80.
const GUID_YUY2: [u8; 16] = [
    0x59, 0x55, 0x59, 0x32, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b,
    0x71,
];

const GUID_Y16: [u8; 16] = [
    0x59, 0x31, 0x36, 0x20, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71,
];

/// `Y800` (8-bit uncompressed greyscale, V4L2 `GREY`). Halves USB payload bytes per line
/// relative to YUY2/Y16 for ~2x line rate (465 lines/s at 2048x1, 800 lines/s at 1024x512).
const GUID_Y800: [u8; 16] = [
    0x59, 0x38, 0x30, 0x30, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71,
];

// --- stream geometry ---
/// `bFrameIndex` 1: 2:1 binned, 512 lines per frame. The default, for camera apps.
pub const FRAME_BINNED: u8 = 1;
/// `bFrameIndex` 2: every sensor pixel, one line per frame, for software that assembles
/// lines itself. Hosts get one frame per exposure.
pub const FRAME_FULL: u8 = 2;

/// Geometry and timing of one format+frame descriptor.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    pub width: u16,
    pub height: u16,
    pub format: PixelFormat,
    /// Line period in microseconds. One line costs max(readout, USB send) + processing,
    /// and the frame interval declared from it is a contract: Windows refuses a stream that
    /// runs slower.
    pub line_period_us: u32,
}

impl Mode {
    pub const fn bytes_per_pixel(&self) -> usize {
        match self.format {
            PixelFormat::Y800 => 1,
            PixelFormat::Yuy2 | PixelFormat::Y16 => 2,
        }
    }
    pub const fn line_bytes(&self) -> usize {
        self.width as usize * self.bytes_per_pixel()
    }
    /// 2-byte payload header + one line.
    pub const fn payload_bytes(&self) -> usize {
        2 + self.line_bytes()
    }
    pub const fn frame_bytes(&self) -> u32 {
        self.width as u32 * self.height as u32 * self.bytes_per_pixel() as u32
    }
    /// In 100 ns units.
    pub const fn frame_interval(&self) -> u32 {
        self.height as u32 * self.line_period_us * 10
    }
    /// Bits/s. Computed in u64 because frame_bits * 10^7 overflows u32 before the division.
    const fn bit_rate(&self) -> u32 {
        ((self.frame_bytes() as u64 * 8 * 10_000_000) / self.frame_interval() as u64) as u32
    }
}

/// Readout of 2087 cycles at 2 MHz phiCLK is 1044 us (+ 80 us USB quiet settle),
/// `frame::process` ~150 us, and the bulk send of 2050 B is ~1.9 ms (non-overlapping with
/// ADC readout to keep USB packet transients off the analog rail). 3.6 ms gives 278 lines/s.
pub const BINNED: Mode = Mode {
    width: crate::frame::BINNED_PIXELS as u16,
    height: 512,
    format: PixelFormat::Yuy2,
    line_period_us: 3600,
};

/// 1.12 ms quiet ADC + ~0.30 ms process + ~3.7 ms USB -> 5.4 ms (185 lines/s).
pub const FULL: Mode = Mode {
    width: crate::sensor::IMAGE_PIXELS as u16,
    height: 1,
    format: PixelFormat::Yuy2,
    line_period_us: LINE_PERIOD_FULL_US,
};
const LINE_PERIOD_FULL_US: u32 = 5400;

/// Largest payload of any mode; the payload buffers are this size.
pub const PAYLOAD_MAX: usize = FULL.payload_bytes();

pub fn mode(format_index: u8, frame_index: u8) -> Mode {
    let format = match format_index {
        FMT_Y16 => PixelFormat::Y16,
        FMT_Y800 => PixelFormat::Y800,
        _ => PixelFormat::Yuy2,
    };
    match (format, frame_index) {
        (PixelFormat::Y800, FRAME_FULL) => Mode {
            width: crate::sensor::IMAGE_PIXELS as u16,
            height: 1,
            format,
            line_period_us: 3600, // 1.12 ms quiet ADC + ~0.15 ms process + ~1.9 ms USB -> 278 lines/s
        },
        (PixelFormat::Y800, _) => Mode {
            width: crate::frame::BINNED_PIXELS as u16,
            height: 512,
            format,
            line_period_us: 2600, // 1.12 ms quiet ADC + ~0.15 ms process + ~0.97 ms USB -> 385 lines/s
        },
        (_, FRAME_FULL) => Mode { format, ..FULL },
        (_, _) => Mode { format, ..BINNED },
    }
}

/// The format and frame descriptor the host committed.
pub fn current_mode() -> Mode {
    mode(FORMAT.load(Ordering::Relaxed), FRAME.load(Ordering::Relaxed))
}

const BULK_MAX_PACKET: u16 = 64;
const EP_ADDR: u8 = 0x81;
/// Hardware endpoint index of the video endpoint; the descriptors hard-code `EP_ADDR`.
pub const EP_INDEX: usize = (EP_ADDR & 0x0f) as usize;

const NUM_FORMATS: u8 = 3;

/// Lengths including the 2 bytes (bLength, bDescriptorType) that embassy prepends.
const VC_TOTAL: u16 = 13 + 18 + 9;
/// Three formats (YUY2, Y16, Y800), each a 27-byte format descriptor and two 30-byte frame descriptors.
const VS_TOTAL: u16 = VS_IH_LEN as u16 + NUM_FORMATS as u16 * (27 + 2 * 30);

/// `VS_INPUT_HEADER` is variable-length: `13 + bNumFormats * bControlSize`.
const VS_IH_LEN: usize = 13 + NUM_FORMATS as usize * 1;

/// UVC 1.0 probe/commit payload. Each frame has one discrete interval, so the block for the
/// selected format and frame answers GET_CUR/MIN/MAX/DEF/RES.
const PROBE_LEN: usize = 26;
fn probe_block(format: u8, frame: u8) -> [u8; PROBE_LEN] {
    let m = mode(format, frame);
    let mut b = [0u8; PROBE_LEN];
    b[0..2].copy_from_slice(&1u16.to_le_bytes()); // bmHint: keep dwFrameInterval
    b[2] = format; // bFormatIndex, echoed back to the host
    b[3] = frame; // bFrameIndex
    b[4..8].copy_from_slice(&m.frame_interval().to_le_bytes());
    // wKeyFrameRate / wPFrameRate / wCompQuality / wCompWindowSize stay 0 (uncompressed)
    b[16..18].copy_from_slice(&0u16.to_le_bytes()); // wDelay
    b[18..22].copy_from_slice(&m.frame_bytes().to_le_bytes()); // dwMaxVideoFrameSize
    // dwMaxPayloadTransferSize is the size of one *payload transfer*, not the endpoint
    // packet size. Hosts size their bulk reads from it. Declaring BULK_MAX_PACKET (64)
    // while actually sending 2050-byte payloads meant Windows read 64 bytes, took it for
    // a complete payload of header + 62 data bytes, and never assembled a frame — the
    // camera appeared but showed nothing (2026-12-08).
    b[22..26].copy_from_slice(&(m.payload_bytes() as u32).to_le_bytes());
    b
}

/// Set while `ADC1` is converting a line so `Streamer::send_line` pauses USB bulk packets
/// and keeps USB 1 kHz / per-packet current transients off the analog rail and VREF+.
pub static ADC_READING: AtomicBool = AtomicBool::new(false);
pub static ADC_DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Set once the host commits a stream. Until then the capture loop must not write to the
/// endpoint: with no host reading, `write` would block and stall capture.
pub static STREAMING: AtomicBool = AtomicBool::new(false);

/// Set while the USB bus is suspended; cleared on resume, reset, or configuration.
pub static SUSPENDED: AtomicBool = AtomicBool::new(false);

/// Requested absolute exposure time in UVC 100 us units.
pub static EXPOSURE_100US: AtomicU32 = AtomicU32::new(EXP_DEF_100US);

/// Requested exposure time in microseconds.
#[cfg_attr(feature = "diag", allow(dead_code))]
pub fn exposure_us() -> u32 {
    EXPOSURE_100US.load(Ordering::Relaxed) * 100
}

/// `bFormatIndex` of the committed stream: 1 = YUY2, 2 = Y16. Defaults to YUY2.
pub static FORMAT: AtomicU8 = AtomicU8::new(FMT_YUY2);
/// Format and frame under negotiation. PROBE only negotiates; a stream's geometry changes on
/// COMMIT alone. Applying probes directly let a second client (Chromium's capture service,
/// probing while another stream ran) switch a running stream to the other frame size.
static PROBE_FORMAT: AtomicU8 = AtomicU8::new(FMT_YUY2);
static PROBE_FRAME: AtomicU8 = AtomicU8::new(FRAME_BINNED);

/// `bFrameIndex` of the committed stream. Defaults to the binned frame.
pub static FRAME: AtomicU8 = AtomicU8::new(FRAME_BINNED);

pub const FMT_YUY2: u8 = 1;
pub const FMT_Y16: u8 = 2;
pub const FMT_Y800: u8 = 3;

pub struct ControlHandler {
    vc_interface: u8,
    vs_interface: u8,
    on_commit: fn(),
}

impl ControlHandler {
    /// `on_commit` runs inside the COMMIT request, before its status stage: the host cannot
    /// read the video endpoint until it returns.
    pub fn new(vc_interface: u8, vs_interface: u8, on_commit: fn()) -> Self {
        Self {
            vc_interface,
            vs_interface,
            on_commit,
        }
    }

    fn is_vs(&self, req: &Request) -> bool {
        req.request_type == RequestType::Class
            && req.recipient == Recipient::Interface
            && req.index as u8 == self.vs_interface
    }

    fn is_ct(&self, req: &Request) -> bool {
        req.request_type == RequestType::Class
            && req.recipient == Recipient::Interface
            && req.index == (((CT_TERMINAL_ID as u16) << 8) | self.vc_interface as u16)
    }
}

impl Handler for ControlHandler {
    fn control_out(&mut self, req: Request, _data: &[u8]) -> Option<OutResponse> {
        if req.request_type == RequestType::Class {
            debug!(
                "uvc OUT: req=0x{:02x} cs=0x{:02x} idx=0x{:04x} len={}",
                req.request,
                (req.value >> 8) as u8,
                req.index,
                _data.len()
            );
        }
        if self.is_ct(&req) && req.request == SET_CUR {
            let cs = (req.value >> 8) as u8;
            return match cs {
                CT_AE_MODE_CONTROL => {
                    if _data.first() == Some(&AE_MODE_MANUAL) {
                        Some(OutResponse::Accepted)
                    } else {
                        Some(OutResponse::Rejected)
                    }
                }
                CT_EXPOSURE_TIME_ABSOLUTE_CONTROL => {
                    if _data.len() == 4 {
                        let raw = u32::from_le_bytes([_data[0], _data[1], _data[2], _data[3]]);
                        let clamped = raw.clamp(EXP_MIN_100US, EXP_MAX_100US);
                        EXPOSURE_100US.store(clamped, Ordering::Relaxed);
                        info!("uvc: exposure set to {} us", clamped * 100);
                        Some(OutResponse::Accepted)
                    } else {
                        Some(OutResponse::Rejected)
                    }
                }
                _ => None,
            };
        }
        if !self.is_vs(&req) || req.request != SET_CUR {
            return None;
        }
        let mut format = PROBE_FORMAT.load(Ordering::Relaxed);
        let mut frame = PROBE_FRAME.load(Ordering::Relaxed);
        if let Some(&idx) = _data.get(2) {
            if matches!(idx, FMT_YUY2 | FMT_Y16 | FMT_Y800) {
                format = idx;
            }
        }
        if let Some(&idx) = _data.get(3) {
            if idx == FRAME_BINNED || idx == FRAME_FULL {
                frame = idx;
            }
        }
        PROBE_FORMAT.store(format, Ordering::Relaxed);
        PROBE_FRAME.store(frame, Ordering::Relaxed);
        match (req.value >> 8) as u8 {
            VS_PROBE_CONTROL => Some(OutResponse::Accepted),
            VS_COMMIT_CONTROL => {
                // Applied before the flush: the capture loop re-arms after seeing it and only
                // then reads the mode, so the new stream starts in the committed geometry.
                FORMAT.store(format, Ordering::Relaxed);
                FRAME.store(frame, Ordering::Relaxed);
                (self.on_commit)();
                STREAMING.store(true, Ordering::Relaxed);
                crate::status::notify();
                info!("uvc: host committed stream, format {} frame {}", format, frame);
                Some(OutResponse::Accepted)
            }
            _ => None,
        }
    }

    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if req.request_type == RequestType::Class {
            debug!(
                "uvc IN: req=0x{:02x} cs=0x{:02x} iface={} wlen={}",
                req.request,
                (req.value >> 8) as u8,
                req.index as u8,
                req.length
            );
        }
        if self.is_ct(&req) {
            let cs = (req.value >> 8) as u8;
            return match cs {
                CT_AE_MODE_CONTROL => match req.request {
                    GET_CUR | GET_DEF | GET_RES => {
                        buf[0] = AE_MODE_MANUAL;
                        Some(InResponse::Accepted(&buf[..1]))
                    }
                    GET_INFO => {
                        buf[0] = 0x03; // GET + SET
                        Some(InResponse::Accepted(&buf[..1]))
                    }
                    _ => None,
                },
                CT_EXPOSURE_TIME_ABSOLUTE_CONTROL => match req.request {
                    GET_CUR => {
                        buf[..4].copy_from_slice(&EXPOSURE_100US.load(Ordering::Relaxed).to_le_bytes());
                        Some(InResponse::Accepted(&buf[..4]))
                    }
                    GET_MIN => {
                        buf[..4].copy_from_slice(&EXP_MIN_100US.to_le_bytes());
                        Some(InResponse::Accepted(&buf[..4]))
                    }
                    GET_MAX => {
                        buf[..4].copy_from_slice(&EXP_MAX_100US.to_le_bytes());
                        Some(InResponse::Accepted(&buf[..4]))
                    }
                    GET_RES => {
                        buf[..4].copy_from_slice(&EXP_RES_100US.to_le_bytes());
                        Some(InResponse::Accepted(&buf[..4]))
                    }
                    GET_DEF => {
                        buf[..4].copy_from_slice(&EXP_DEF_100US.to_le_bytes());
                        Some(InResponse::Accepted(&buf[..4]))
                    }
                    GET_INFO => {
                        buf[0] = 0x03; // GET + SET
                        Some(InResponse::Accepted(&buf[..1]))
                    }
                    _ => None,
                },
                _ => None,
            };
        }
        if !self.is_vs(&req) {
            return None;
        }
        let cs = (req.value >> 8) as u8;
        if cs != VS_PROBE_CONTROL && cs != VS_COMMIT_CONTROL {
            return None;
        }
        match req.request {
            GET_CUR | GET_MIN | GET_MAX | GET_DEF | GET_RES => {
                let b = if cs == VS_COMMIT_CONTROL {
                    probe_block(FORMAT.load(Ordering::Relaxed), FRAME.load(Ordering::Relaxed))
                } else {
                    probe_block(
                        PROBE_FORMAT.load(Ordering::Relaxed),
                        PROBE_FRAME.load(Ordering::Relaxed),
                    )
                };
                buf[..PROBE_LEN].copy_from_slice(&b);
                Some(InResponse::Accepted(&buf[..PROBE_LEN]))
            }
            GET_LEN => {
                buf[..2].copy_from_slice(&(PROBE_LEN as u16).to_le_bytes());
                Some(InResponse::Accepted(&buf[..2]))
            }
            // bit0 = supports GET, bit1 = supports SET
            GET_INFO => {
                buf[0] = 0x03;
                Some(InResponse::Accepted(&buf[..1]))
            }
            _ => None,
        }
    }

    fn configured(&mut self, configured: bool) {
        if !configured {
            STREAMING.store(false, Ordering::Relaxed);
            crate::status::notify();
        } else {
            SUSPENDED.store(false, Ordering::Relaxed);
        }
        debug!("uvc: configured = {}", configured);
    }

    /// A suspended host is not reading. Without this every line waits out the send timeout
    /// until the next COMMIT. Also signals the capture loop to power down the sensor.
    fn suspended(&mut self, suspended: bool) {
        SUSPENDED.store(suspended, Ordering::Relaxed);
        if suspended {
            STREAMING.store(false, Ordering::Relaxed);
            crate::status::notify();
        }
    }

    fn reset(&mut self) {
        STREAMING.store(false, Ordering::Relaxed);
        SUSPENDED.store(false, Ordering::Relaxed);
        crate::status::notify();
    }
}

/// Builds the VideoControl + VideoStreaming interfaces and returns `(ep, vc_iface, vs_iface)`.
pub fn install<'d, D: Driver<'d>>(builder: &mut Builder<'d, D>) -> (D::EndpointIn, u8, u8) {
    let mut func = builder.function(CC_VIDEO, SC_VIDEO_INTERFACE_COLLECTION, 0x00);

    // Scoped so each interface builder's borrow of `func` ends before the next.
    // --- VideoControl interface ---
    let vc_num: u8;
    let vs_num: u8;
    {
        let mut vc = func.interface();
        vc_num = vc.interface_number().into();
        vs_num = vc_num + 1;
        let mut vc_alt = vc.alt_setting(CC_VIDEO, SC_VIDEOCONTROL, 0x00, None);

        let mut hdr = [0u8; 11];
        hdr[0] = VC_HEADER;
        hdr[1..3].copy_from_slice(&0x0100u16.to_le_bytes()); // bcdUVC 1.00
        hdr[3..5].copy_from_slice(&VC_TOTAL.to_le_bytes());
        hdr[5..9].copy_from_slice(&6_000_000u32.to_le_bytes()); // dwClockFrequency (unused w/ bulk)
        hdr[9] = 1; // bInCollection
        hdr[10] = vs_num; // baInterfaceNr(1)
        vc_alt.descriptor(CS_INTERFACE, &hdr);

        // Body indices, UVC 1.0 3.7.2.3 (bLength/bDescriptorType are prepended by
        // embassy, so index 0 here is bDescriptorSubtype):
        //   0 subtype | 1 bTerminalID | 2..4 wTerminalType | 4 bAssocTerminal
        //   5 iTerminal | 6..8 wObjectiveFocalLengthMin | 8..10 ...Max
        //   10..12 wOcularFocalLength | 12 bControlSize | 13..16 bmControls
        // bControlSize MUST be 12. Writing it at 13 left bControlSize = 0 while bLength
        // said 18; Windows derives the expected length as 15 + bControlSize and reported
        // "a camera's configuration contains some invalid settings" (2026-12-08).
        let mut it = [0u8; 16];
        it[0] = VC_INPUT_TERMINAL;
        it[1] = CT_TERMINAL_ID; // bTerminalID
        it[2..4].copy_from_slice(&ITT_CAMERA.to_le_bytes());
        it[12] = 3; // bControlSize
        // bmControls (24-bit LE): D1 = CT_AE_MODE_CONTROL, D3 = CT_EXPOSURE_TIME_ABSOLUTE_CONTROL
        it[13] = (1 << 1) | (1 << 3);
        vc_alt.descriptor(CS_INTERFACE, &it);

        let ot = [
            VC_OUTPUT_TERMINAL,
            2, // bTerminalID
            (TT_STREAMING & 0xff) as u8,
            (TT_STREAMING >> 8) as u8,
            0, // bAssocTerminal
            1, // bSourceID = input terminal
            0, // iTerminal
        ];
        vc_alt.descriptor(CS_INTERFACE, &ot);
    }

    // --- VideoStreaming interface ---
    let mut vs = func.interface();
    let mut vs_alt = vs.alt_setting(CC_VIDEO, SC_VIDEOSTREAMING, 0x00, None);

    // Body is bLength - 2: the bmaControls entries are the last bytes and stay zero.
    let mut ih = [0u8; VS_IH_LEN - 2];
    ih[0] = VS_INPUT_HEADER;
    ih[1] = NUM_FORMATS; // YUY2, Y16, Y800
    ih[2..4].copy_from_slice(&VS_TOTAL.to_le_bytes());
    ih[4] = EP_ADDR;
    ih[5] = 0; // bmInfo
    ih[6] = 2; // bTerminalLink = output terminal
    ih[7] = 0; // bStillCaptureMethod
    ih[8] = 0; // bTriggerSupport
    ih[9] = 0; // bTriggerUsage
    ih[10] = 1; // bControlSize
    ih[11] = 0; // bmaControls(1) — YUY2
    ih[12] = 0; // bmaControls(2) — Y16
    ih[13] = 0; // bmaControls(3) — Y800
    vs_alt.descriptor(CS_INTERFACE, &ih);

    // Format 1 = YUY2 (Windows preview), Format 2 = Y16 (full 12/13-bit depth),
    // Format 3 = Y800 (8-bit greyscale, 1 B/px, ~2x line rate).
    for (index, guid, bpp) in [
        (FMT_YUY2, &GUID_YUY2, 16u8),
        (FMT_Y16, &GUID_Y16, 16u8),
        (FMT_Y800, &GUID_Y800, 8u8),
    ] {
        let mut fmt = [0u8; 25];
        fmt[0] = VS_FORMAT_UNCOMPRESSED;
        fmt[1] = index; // bFormatIndex
        fmt[2] = 2; // bNumFrameDescriptors
        fmt[3..19].copy_from_slice(guid);
        fmt[19] = bpp;
        fmt[20] = FRAME_BINNED; // bDefaultFrameIndex
        vs_alt.descriptor(CS_INTERFACE, &fmt);

        for frame in [FRAME_BINNED, FRAME_FULL] {
            let m = mode(index, frame);
            let mut fr = [0u8; 28];
            fr[0] = VS_FRAME_UNCOMPRESSED;
            fr[1] = frame; // bFrameIndex
            fr[2] = 0; // bmCapabilities
            fr[3..5].copy_from_slice(&m.width.to_le_bytes());
            fr[5..7].copy_from_slice(&m.height.to_le_bytes());
            fr[7..11].copy_from_slice(&m.bit_rate().to_le_bytes()); // dwMinBitRate
            fr[11..15].copy_from_slice(&m.bit_rate().to_le_bytes()); // dwMaxBitRate
            fr[15..19].copy_from_slice(&m.frame_bytes().to_le_bytes());
            fr[19..23].copy_from_slice(&m.frame_interval().to_le_bytes());
            fr[23] = 1; // bFrameIntervalType: one discrete interval
            fr[24..28].copy_from_slice(&m.frame_interval().to_le_bytes());
            vs_alt.descriptor(CS_INTERFACE, &fr);
        }
    }

    let ep = vs_alt.endpoint_bulk_in(None, BULK_MAX_PACKET);
    (ep, vc_num, vs_num)
}

/// Emits one line as a UVC payload transfer.
pub struct Streamer<'d, D: Driver<'d>> {
    ep: D::EndpointIn,
    fid: bool,
    line_in_frame: u32,
}

impl<'d, D: Driver<'d>> Streamer<'d, D> {
    pub fn new(ep: D::EndpointIn) -> Self {
        Self {
            ep,
            fid: false,
            line_in_frame: 0,
        }
    }

    /// Abandon the current frame. Called after a send timeout (the host has stopped reading,
    /// so the partial frame is worthless) and when a COMMIT starts a new stream.
    pub fn resync(&mut self) {
        self.line_in_frame = 0;
    }

    /// Unused while streaming is gated on the COMMIT flag instead; kept because it is the
    /// right hook if the design ever moves to isochronous with alt-setting switching.
    #[allow(dead_code)]
    pub async fn wait_enabled(&mut self) {
        self.ep.wait_enabled().await;
    }

    /// Sends one payload transfer. `buf[2..]` must already hold the line; this stamps the
    /// 2-byte header over `buf[0..2]` and writes the whole thing. `buf` is exactly one
    /// payload of the mode it was filled for, and `frame_lines` is that mode's height.
    ///
    /// Returns true when that line closed a frame.
    pub async fn send_line(&mut self, buf: &mut [u8], frame_lines: u32) -> bool {
        self.line_in_frame += 1;
        let eof = self.line_in_frame >= frame_lines;

        // bmHeaderInfo: D0 = FID, D1 = EOF, D7 = EOH (end of header). EOH must be set to
        // mark the end of the header group; leaving it clear is tolerated by some hosts
        // but is not correct.
        const EOH: u8 = 1 << 7;
        buf[0] = 2;
        buf[1] = EOH | (self.fid as u8) | ((eof as u8) << 1);

        for chunk in buf.chunks(BULK_MAX_PACKET as usize) {
            while ADC_READING.load(Ordering::Acquire) {
                ADC_DONE.wait().await;
            }
            if self.ep.write(chunk).await.is_err() {
                // Host went away mid-transfer; drop the rest and resync next frame.
                self.line_in_frame = 0;
                return false;
            }
        }

        if eof {
            self.line_in_frame = 0;
            self.fid = !self.fid;
        }
        eof
    }
}
