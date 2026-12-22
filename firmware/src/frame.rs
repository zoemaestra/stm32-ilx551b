//! Per-line pixel processing: black reference, inversion, and optional 2:1 binning.
//!
//! Video at PA0 is inverted (dark ~3.0 V, saturated white ~1.0 V), so the pixel value is
//! `black_ref - sample`. `black_ref` is the mean of that line's settled optical-black
//! samples, which tracks drift line by line rather than relying on a stored calibration.

use crate::sensor::{FIRST_IMAGE, IMAGE_PIXELS, LINE_SAMPLES, OB_SAMPLES, OB_START};

const _: () = assert!(FIRST_IMAGE + IMAGE_PIXELS <= LINE_SAMPLES);
const _: () = assert!(OB_SAMPLES == 18);

/// Pixel layout emitted into UVC payload buffers.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PixelFormat {
    /// Packed 4:2:2 YUY2 (2 B/px, BT.601 studio-range luma 16..235 + 0x80 chroma).
    Yuy2,
    /// Uncompressed 16-bit greyscale (2 B/px LE, 13-bit range 0..8190).
    Y16,
    /// Uncompressed 8-bit greyscale / V4L2 `GREY` (1 B/px, full range 0..255).
    Y800,
}

/// Binned output pixels. 2:1 binning halves the USB payload and averages two samples,
/// which is worth ~3 dB.
pub const BINNED_PIXELS: usize = IMAGE_PIXELS / 2;

/// Scale a 13-bit pixel into BT.601 studio-range luma (16..235).
///
/// YUY2 is conventionally limited-range, and hosts expand 16..235 to 0..255 on display.
fn luma8(v13: u16) -> u8 {
    const MAX13: u32 = 8191;
    (16 + (v13.min(MAX13 as u16) as u32 * 219) / MAX13) as u8
}

/// Scale a 13-bit pixel into full-range 8-bit greyscale (0..255).
#[inline]
fn grey8(v13: u16) -> u8 {
    (v13.min(8191) >> 5) as u8
}

/// Read one pixel back out of the payload, for logging.
#[allow(dead_code)]
pub fn px(out: &[u8], i: usize, fmt: PixelFormat) -> u16 {
    match fmt {
        PixelFormat::Y16 => u16::from_le_bytes([out[i * 2], out[i * 2 + 1]]),
        PixelFormat::Yuy2 => out[i * 2] as u16,
        PixelFormat::Y800 => out[i] as u16,
    }
}

/// Mean of the 14 settled optical-black samples inside the clamped window (skipping the
/// first 2 samples for clamp-on settling and the last 2 samples where the clamp releases).
pub fn black_ref(line: &[u16; LINE_SAMPLES]) -> u16 {
    let slice = &line[OB_START + 2..OB_START + OB_SAMPLES - 2];
    let sum: u32 = slice.iter().map(|&s| s as u32).sum();
    ((sum + (slice.len() as u32 / 2)) / slice.len() as u32) as u16
}

/// Invert against the black reference, optionally bin 2:1, and write the requested UVC
/// pixel format directly into `out`.
///
/// Binned output sums two 12-bit differences (13-bit range 0..8190); unbinned output
/// doubles the 12-bit difference so both modes share one scale. Saturates at 0 for
/// samples above the dark level.
#[allow(dead_code)]
pub fn process(line: &[u16; LINE_SAMPLES], out: &mut [u8], fmt: PixelFormat, binned: bool) {
    process_with_bref(line, black_ref(line), out, fmt, binned);
}

#[cfg_attr(feature = "test-pattern", allow(dead_code))]
pub fn process_with_bref(
    line: &[u16; LINE_SAMPLES],
    bref: u16,
    out: &mut [u8],
    fmt: PixelFormat,
    binned: bool,
) {
    let img = &line[FIRST_IMAGE..FIRST_IMAGE + IMAGE_PIXELS];

    match (fmt, binned) {
        (PixelFormat::Y16, true) => {
            let (pairs, _) = img.as_chunks::<2>();
            let (dst, _) = out.as_chunks_mut::<2>();
            for (o, pair) in dst.iter_mut().zip(pairs) {
                let v = bref.saturating_sub(pair[0]) + bref.saturating_sub(pair[1]);
                *o = v.to_le_bytes();
            }
        }
        (PixelFormat::Y16, false) => {
            let (dst, _) = out.as_chunks_mut::<2>();
            for (o, &s) in dst.iter_mut().zip(img) {
                let v = bref.saturating_sub(s) * 2;
                *o = v.to_le_bytes();
            }
        }
        (PixelFormat::Yuy2, true) => {
            let (pairs, _) = img.as_chunks::<2>();
            let (dst, _) = out.as_chunks_mut::<2>();
            for (o, pair) in dst.iter_mut().zip(pairs) {
                let v = bref.saturating_sub(pair[0]) + bref.saturating_sub(pair[1]);
                o[0] = luma8(v);
                o[1] = 0x80;
            }
        }
        (PixelFormat::Yuy2, false) => {
            let (dst, _) = out.as_chunks_mut::<2>();
            for (o, &s) in dst.iter_mut().zip(img) {
                let v = bref.saturating_sub(s) * 2;
                o[0] = luma8(v);
                o[1] = 0x80;
            }
        }
        (PixelFormat::Y800, true) => {
            let (pairs, _) = img.as_chunks::<2>();
            for (o, pair) in out.iter_mut().zip(pairs) {
                let v = bref.saturating_sub(pair[0]) + bref.saturating_sub(pair[1]);
                *o = grey8(v);
            }
        }
        (PixelFormat::Y800, false) => {
            for (o, &s) in out.iter_mut().zip(img) {
                let v = bref.saturating_sub(s) * 2;
                *o = grey8(v);
            }
        }
    }
}

/// Synthetic frame content for transport debugging: a full-range horizontal ramp plus a
/// bright marker that advances with the line and the frame.
#[cfg(feature = "test-pattern")]
pub fn test_pattern(out: &mut [u8], line_in_frame: u32, frame: u32, fmt: PixelFormat) {
    let bpp = if fmt == PixelFormat::Y800 { 1 } else { 2 };
    let n = (out.len() / bpp) as u32;
    let marker = ((line_in_frame * 2 + frame * 32) % n) as usize;
    match fmt {
        PixelFormat::Y800 => {
            for (x, o) in out.iter_mut().enumerate() {
                let mut v = ((x as u32 * 255) / (n - 1)) as u8;
                if x.abs_diff(marker) < 6 {
                    v = u8::MAX;
                }
                *o = v;
            }
        }
        PixelFormat::Y16 => {
            let (dst, _) = out.as_chunks_mut::<2>();
            for (x, o) in dst.iter_mut().enumerate() {
                let mut v = ((x as u32 * 65535) / (n - 1)) as u16;
                if x.abs_diff(marker) < 6 {
                    v = u16::MAX;
                }
                *o = v.to_le_bytes();
            }
        }
        PixelFormat::Yuy2 => {
            let (dst, _) = out.as_chunks_mut::<2>();
            for (x, o) in dst.iter_mut().enumerate() {
                let mut v = ((x as u32 * 8191) / (n - 1)) as u16;
                if x.abs_diff(marker) < 6 {
                    v = 8191;
                }
                o[0] = luma8(v);
                o[1] = 0x80;
            }
        }
    }
}
