#![no_std]
#![no_main]

mod clock;
mod frame;
mod power;
mod sensor;
mod status;
mod uvc;

use defmt::{info, unwrap, warn};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::adc::{Adc, AdcChannel, AdcConfig, SampleTime};
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, OutputType, Speed};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::timer::low_level::Timer as LlTimer;
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::{bind_interrupts, dma, peripherals, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_usb::driver::Endpoint as _;
use embassy_usb::{Builder, UsbDevice};
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Instant, Timer};
use core::sync::atomic::Ordering;

use static_cell::{ConstStaticCell, StaticCell};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    USB_LP => usb::InterruptHandler<peripherals::USB>;
});

/// High-priority interrupt executor for sensor capture and electronic-shutter timing.
/// Preempts USB_LP and thread-mode USB TX so `pulse_rog` has sub-microsecond jitter.
static CAPTURE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[embassy_stm32::pac::interrupt]
unsafe fn TIM4() {
    CAPTURE_EXECUTOR.on_interrupt()
}

type PayloadBuf = &'static mut [u8; uvc::PAYLOAD_MAX];
static FREE_BANKS: Channel<CriticalSectionRawMutex, PayloadBuf, 2> = Channel::new();
static READY_BANKS: Channel<CriticalSectionRawMutex, (PayloadBuf, uvc::Mode), 2> = Channel::new();

type UsbDriver = usb::Driver<'static, peripherals::USB>;

/// A new stream must not start with packets queued for the previous one, or with the rest of
/// a line whose start the host never saw. Holds the video endpoint until the capture loop
/// re-arms it at a line boundary.
fn flush_video_ep() {
    usb::flush_bulk_in::<peripherals::USB>(uvc::EP_INDEX);
}

/// Drives control transfers and enumeration. Must run concurrently with streaming.
#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

/// Video DMA ring. Two lines deep so a one-line read cannot race the write pointer.
static DMA_BUF: ConstStaticCell<[u16; sensor::DMA_BUF_LEN]> =
    ConstStaticCell::new([0; sensor::DMA_BUF_LEN]);
/// Working buffers. 2087 + 1024 u16 = ~6.2 KB of the 32 KB total.
// Only the payload is double-buffered: line N is sent over USB while line N+1 is
// captured, so the two overlap instead of serialising. The raw line buffer need not be
// doubled — it is filled by `read_line` and consumed by `process` within one iteration,
// before the next capture starts. A second copy cost 4 KB for nothing, and at 86% RAM
// that was enough to leave the stack too thin for the USB stack to run reliably.
static LINE: ConstStaticCell<[u16; sensor::LINE_SAMPLES]> =
    ConstStaticCell::new([0; sensor::LINE_SAMPLES]);

// USB descriptor and control buffers.
/// ~359 B with three formats (YUY2/Y16/Y800) x two frame descriptors.
static CONFIG_DESC: StaticCell<[u8; 448]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 64]> = StaticCell::new();
static MSOS_DESC: StaticCell<[u8; 8]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
static UVC_HANDLER: StaticCell<uvc::ControlHandler> = StaticCell::new();
/// Staging buffers for UVC payloads: 2-byte header + one line of the largest mode, one per
/// bank.
///
/// The large buffers are `ConstStaticCell`s: zero-initialised in .bss at build time.
/// `StaticCell::init(value)` built the value on the stack first; for these two 4 KB
/// payloads that made the main task's poll reserve 8.9 KB of stack against ~7.6 KB free,
/// overwriting the statics below the stack (a bus fault on a corrupted waker, 2026-12-08).
static PAYLOAD: ConstStaticCell<[[u8; uvc::PAYLOAD_MAX]; 2]> =
    ConstStaticCell::new([[0; uvc::PAYLOAD_MAX]; 2]);

/// ADC sample phase: CCR2 in timer ticks after the phiCLK rising edge (72 ticks per pixel at 2 MHz).
/// Tuned via the `diag` sweep: at CCR2=64 (444 ns), the 135 ns ADC sample window spans
/// 444..579 ns, capturing the settled plateau just before the next pixel's t5 edge (~580 ns).
const SAMPLE_PHASE: u16 = 64;

/// A USB write must never be able to stall capture. Windows stops reading the endpoint
/// when it gives up on a stream, and without this the loop deadlocked in `ep.write`.
const USB_SEND_TIMEOUT: Duration = Duration::from_millis(50);

/// Consecutive USB send timeouts before concluding the host stopped reading and clearing
/// `uvc::STREAMING` (3 x 50 ms = 150 ms).
const STREAM_ABANDON_TIMEOUTS: u8 = 3;

/// bcdDevice for this build, injected by build.rs as a `0x` literal.
const fn ezqc_bcd_device() -> u16 {
    let b = env!("EZQC_BCD_DEVICE").as_bytes();
    let mut v: u16 = 0;
    let mut i = 2; // skip "0x"
    while i < b.len() {
        let d = match b[i] {
            c @ b'0'..=b'9' => c - b'0',
            c @ b'a'..=b'f' => c - b'a' + 10,
            _ => 0,
        };
        v = v * 16 + d as u16;
        i += 1;
    }
    v
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clock::config());
    info!("ezqc boot, SYSCLK {} Hz", clock::SYSCLK_HZ);

    // Status LED first, so a fault anywhere after this point is still visible without a
    // probe. PC6 is the module's own LED and is unconnected on the ezqc PCB.
    let led = Output::new(p.PC6, Level::Low, Speed::Low);
    // A #[task] fn returns Result<SpawnToken, SpawnError> in embassy-executor-macros 0.8.
    spawner.spawn(unwrap!(status::run(led)));

    // --- safe states before anything is powered ---
    // phiROG low: U3 (74AHCT125) is on the switched 5 V rail and must not have its inputs
    // driven high while its VCC is off. phiCLK is held low by TIM1 with MOE clear.
    let rog = Output::new(p.PA10, Level::Low, Speed::VeryHigh);
    // VDD2 enable, open-drain, high = off. See power.rs for why push-pull is wrong.
    let vdd2 = OutputOpenDrain::new(p.PB0, Level::High, Speed::Low);

    // --- +9V monitor on ADC2 ---
    let adc2 = Adc::new(p.ADC2, AdcConfig::default());
    let pwr = power::SensorPower::new(vdd2, adc2, p.PA1);

    // --- video chain: ADC1 regular conversions, TIM1 TRGO, circular DMA ---
    let dma_buf = DMA_BUF.take();
    let adc1 = Adc::new(p.ADC1, AdcConfig::default());
    let ring = sensor::video_adc(
        adc1,
        p.DMA1_CH1,
        dma_buf,
        Irqs,
        p.PA0.degrade_adc(),
        // 2087 samples at 2 MHz is 500 ns/sample. At a 48 MHz ADC kernel clock, 6.5 cycles
        // sample + 12.5 cycles conversion = 19 cycles = 396 ns (< 500 ns). OPA365 + R4 100R
        // into C2 1nF is low impedance, so 6.5 cycles (135 ns) settles cleanly.
        SampleTime::CYCLES6_5,
    );

    // --- USB: UVC Y16 over bulk ---
    let usb_driver = usb::Driver::new(p.USB, Irqs, p.PA12, p.PA11);
    let mut usb_cfg = embassy_usb::Config::new(0x1209, 0x0001); // pid.codes test VID/PID
    usb_cfg.manufacturer = Some("ezqc");
    usb_cfg.product = Some("ezqc line scan");
    usb_cfg.serial_number = Some("0001");
    // See build.rs: varies per build so Windows re-reads descriptors instead of serving a
    // cached set keyed on VID/PID/bcdDevice/serial.
    usb_cfg.device_release = ezqc_bcd_device();
    usb_cfg.max_power = 100;
    // UVC uses an Interface Association Descriptor, which the USB-IF ECN requires be
    // advertised with these exact device class/subclass/protocol values.
    usb_cfg.composite_with_iads = true;
    usb_cfg.device_class = 0xef;
    usb_cfg.device_sub_class = 0x02;
    usb_cfg.device_protocol = 0x01;

    let mut builder = Builder::new(
        usb_driver,
        usb_cfg,
        CONFIG_DESC.init([0; 448]),
        BOS_DESC.init([0; 64]),
        MSOS_DESC.init([0; 8]),
        CONTROL_BUF.init([0; 128]),
    );
    let (video_ep, vc_iface, vs_iface) = uvc::install(&mut builder);
    defmt::assert_eq!(video_ep.info().addr.index(), uvc::EP_INDEX);
    builder.handler(UVC_HANDLER.init(uvc::ControlHandler::new(
        vc_iface,
        vs_iface,
        flush_video_ep,
    )));
    let usb = builder.build();
    spawner.spawn(unwrap!(usb_task(usb)));
    let mut stream: uvc::Streamer<UsbDriver> = uvc::Streamer::new(video_ep);
    info!(
        "usb: UVC YUY2+Y16+Y800 {}x{} / {}x{} on VC {} / VS {}",
        uvc::BINNED.width, uvc::BINNED.height, uvc::FULL.width, uvc::FULL.height, vc_iface, vs_iface
    );

    let tim = LlTimer::new(p.TIM1);
    let clamp_tim = LlTimer::new(p.TIM2);
    // Hands PA8 to TIM1_CH1. Without this the timer runs but the pin never drives.
    let phi_clk = PwmPin::new(p.PA8, OutputType::PushPull);
    // Hands PB10 to TIM2_CH3 for hardware one-pulse OB clamping (R14 holds it high until enabled).
    let clamp_pin = PwmPin::new(p.PB10, OutputType::PushPull);
    let mut sens = sensor::Sensor::new(tim, clamp_tim, ring, rog, phi_clk, clamp_pin, 3, 4);
    sens.set_sample_phase(SAMPLE_PHASE);
    sens.clock_off();

    // Prioritize sensor timing and ADC DMA above USB_LP so USB 1 kHz frame bursts cannot
    // jitter `pulse_rog` (integration start/end) or stall line capture.
    interrupt::TIM3.set_priority(Priority::P2);
    interrupt::DMA1_CHANNEL1.set_priority(Priority::P3);
    interrupt::TIM4.set_priority(Priority::P4);
    interrupt::USB_LP.set_priority(Priority::P8);

    let line = LINE.take();
    let payloads = PAYLOAD.take();
    let (pay_a, pay_b) = payloads.split_at_mut(1);
    let _ = FREE_BANKS.try_send(&mut pay_b[0]);

    let cap_spawner = CAPTURE_EXECUTOR.start(interrupt::TIM4);
    cap_spawner.spawn(unwrap!(capture_task(sens, pwr, line, &mut pay_a[0])));

    // Thread-mode USB TX loop: completely decoupled from capture pacing so USB backpressure
    // drops a line rather than stretching the sensor's integration time.
    let mut frames: u32 = 0;
    let mut dropped: u32 = 0;
    let mut consec_timeouts: u8 = 0;
    loop {
        let (buf, mode) = READY_BANKS.receive().await;
        if usb::bulk_in_flushed(uvc::EP_INDEX) {
            stream.resync();
            consec_timeouts = 0;
            usb::resume_bulk_in(uvc::EP_INDEX);
            if mode != uvc::current_mode() {
                let _ = FREE_BANKS.try_send(buf);
                continue;
            }
        }
        if !uvc::STREAMING.load(Ordering::Relaxed) {
            let _ = FREE_BANKS.try_send(buf);
            continue;
        }
        match select(
            stream.send_line(&mut buf[..mode.payload_bytes()], mode.height as u32),
            Timer::after(USB_SEND_TIMEOUT),
        )
        .await
        {
            Either::First(true) => {
                consec_timeouts = 0;
                frames += 1;
                if mode.height > 1 || frames.is_multiple_of(1000) {
                    info!("usb: frame {} sent ({} lines dropped)", frames, dropped);
                }
            }
            Either::First(false) => {
                consec_timeouts = 0;
            }
            Either::Second(_) => {
                dropped += 1;
                consec_timeouts = consec_timeouts.saturating_add(1);
                stream.resync();
                if consec_timeouts >= STREAM_ABANDON_TIMEOUTS {
                    uvc::STREAMING.store(false, Ordering::Relaxed);
                    status::notify();
                    consec_timeouts = 0;
                    info!("usb: host stopped reading ({} drops), clearing STREAMING", dropped);
                }
            }
        }
        let _ = FREE_BANKS.try_send(buf);
    }
}

#[embassy_executor::task]
async fn capture_task(
    mut sens: sensor::Sensor<'static>,
    mut pwr: power::SensorPower<'static>,
    line: &'static mut [u16; sensor::LINE_SAMPLES],
    mut cur_buf: PayloadBuf,
) -> ! {
    // --- sequencing ---
    status::set(status::Status::WaitVdd1);
    if pwr.power_up().await.is_err() {
        warn!("power-up failed; halting with sensor off");
        status::set(status::Status::Fault);
        loop {
            Timer::after(Duration::from_secs(1)).await;
        }
    }

    // VDD2 is up: phiROG and phiCLK may now idle high, as the sensor requires.
    sens.sensor_powered();
    status::set(status::Status::Capture);

    let mut have_prev = false;
    let mut prev_mode = uvc::current_mode();

    let mut lines: u32 = 0;
    #[cfg(feature = "test-pattern")]
    let frames: u32 = 0;
    let mut cycle_pos: u32 = 0;
    let mut vdd1_check_ticks: u16 = 0;
    let mut next = Instant::now();
    loop {
        // Power down the sensor cleanly while the USB bus is suspended; re-sequence and
        // settle on resume (~13 ms total). Skipped under `diag` so RTT sweeps complete
        // without a streaming host.
        #[cfg(not(feature = "diag"))]
        if uvc::SUSPENDED.load(Ordering::Relaxed) {
            info!("usb: suspended, powering down sensor");
            sens.sensor_unpowered();
            pwr.power_down();
            have_prev = false;
            cycle_pos = 0;
            while uvc::SUSPENDED.load(Ordering::Relaxed) {
                Timer::after(Duration::from_millis(5)).await;
            }
            info!("usb: resumed, powering up sensor");
            status::set(status::Status::WaitVdd1);
            while pwr.power_up().await.is_err() {
                status::set(status::Status::Fault);
                Timer::after(Duration::from_millis(200)).await;
            }
            sens.sensor_powered();
            for _ in 0..3 {
                let _ = sens.read_line(line).await;
            }
            status::set(status::Status::Capture);
            next = Instant::now();
            continue;
        }

        // Periodic runtime +9V rail check (~5.5 us on independent ADC2). Debounced with an
        // immediate second read so a single glitch won't trip, while a real rail drop cuts
        // VDD2 before VDD1 can fall below it.
        vdd1_check_ticks += 1;
        if vdd1_check_ticks >= 200 {
            vdd1_check_ticks = 0;
            if pwr.read_vdd1() < power::VDD1_MIN_COUNTS
                && pwr.read_vdd1() < power::VDD1_MIN_COUNTS
            {
                warn!("+9V droop detected; powering down sensor");
                sens.sensor_unpowered();
                pwr.power_down();
                have_prev = false;
                cycle_pos = 0;
                status::set(status::Status::Fault);
                while pwr.power_up().await.is_err() {
                    Timer::after(Duration::from_millis(200)).await;
                }
                sens.sensor_powered();
                for _ in 0..3 {
                    let _ = sens.read_line(line).await;
                }
                status::set(status::Status::Capture);
                next = Instant::now();
                continue;
            }
        }

        let mode = uvc::current_mode();
        let exp_us = uvc::exposure_us();
        if mode != prev_mode {
            have_prev = false;
            cycle_pos = 0;
        }
        #[cfg(not(feature = "diag"))]
        let line_start = next;
        let period_us = mode.line_period_us;
        next += Duration::from_micros(period_us as u64);

        // Decoupled exposure control:
        // - exp_us <= period_us: capture every line; schedule a 4.5 MHz flush at
        //   (next - exp_us) when it fits cleanly after readout+process.
        // - exp_us > period_us: integrate across `cycle_lines` periods (skipping phiROG on
        //   hold ticks and re-sending the last line so dwFrameInterval stays exact), plus
        //   an optional flush inside tick 0 to hit sub-period precision.
        #[cfg(feature = "diag")]
        let (cycle_lines, flush_at): (u32, Option<Instant>) = (1, None);
        #[cfg(not(feature = "diag"))]
        let (cycle_lines, flush_at): (u32, Option<Instant>) = {
            let cl = if exp_us <= period_us {
                1
            } else {
                exp_us.div_ceil(period_us)
            };
            let cycle_us = cl * period_us;
            let offset_us = cycle_us.saturating_sub(exp_us);
            let min_offset = if mode.height > 1 || mode.format == frame::PixelFormat::Y800 {
                1300
            } else {
                1460
            };
            let max_offset = period_us.saturating_sub(sensor::MIN_EXPOSURE_US);
            let fa = if offset_us >= min_offset / 2 && min_offset <= max_offset {
                let clamped = offset_us.clamp(min_offset, max_offset);
                Some(line_start + Duration::from_micros(clamped as u64))
            } else {
                None
            };
            (cl, fa)
        };

        if cycle_pos >= cycle_lines {
            cycle_pos = 0;
        }
        let do_capture = cycle_pos == 0;
        cycle_pos = (cycle_pos + 1) % cycle_lines;

        if do_capture {
            // Pause USB bulk packets and let any in-flight 64-byte packet clear (~80 us)
            // before starting phiROG + ADC readout so USB transients stay off the analog rail.
            uvc::ADC_DONE.reset();
            uvc::ADC_READING.store(true, Ordering::Release);
            Timer::after(Duration::from_micros(80)).await;
            let read_res = sens.read_line(line).await;
            uvc::ADC_READING.store(false, Ordering::Release);
            uvc::ADC_DONE.signal(());
            match read_res {
                Ok(()) => {
                    let bref = frame::black_ref(line);
                    let out = &mut cur_buf[2..mode.payload_bytes()];
                    #[cfg(feature = "test-pattern")]
                    frame::test_pattern(out, lines % mode.height as u32, frames, mode.format);
                    #[cfg(not(feature = "test-pattern"))]
                    frame::process_with_bref(line, bref, out, mode.format, mode.height > 1);

                    lines += 1;
                    prev_mode = mode;

                    if uvc::STREAMING.load(Ordering::Relaxed) {
                        if let Ok(next_buf) = FREE_BANKS.try_receive() {
                            let send_buf = core::mem::replace(&mut cur_buf, next_buf);
                            let _ = READY_BANKS.try_send((send_buf, mode));
                            have_prev = true;
                        }
                    }

                    #[cfg(feature = "diag")]
                    if lines == 2001 {
                        for on in [false, true] {
                            if sens.read_line_diag(line, on, true).await.is_ok() {
                                let ob = &line[sensor::OB_START..sensor::OB_START + sensor::OB_SAMPLES];
                                let mean = ob.iter().map(|&v| v as u32).sum::<u32>() / ob.len() as u32;
                                info!(
                                    "diag: clamp={} -> OB mean {} ({} mV), samples {} {} {} {}",
                                    on, mean, mean * 3300 / 4095, ob[0], ob[1], ob[2], ob[3]
                                );
                            }
                        }
                    }
                    #[cfg(feature = "diag")]
                    if lines.is_multiple_of(400) {
                        let bref_i = frame::black_ref(line) as i32;
                        let img = &line[sensor::FIRST_IMAGE..sensor::FIRST_IMAGE + 2040];
                        let (mut sum, mut hi) = (0i32, i32::MIN);
                        for &s in img {
                            let v = bref_i - s as i32;
                            sum += v;
                            hi = hi.max(v);
                        }
                        let raw_min = img.iter().copied().min().unwrap_or(0);
                        let raw_max = img.iter().copied().max().unwrap_or(0);
                        let mut b8 = [0u16; 8];
                        for (k, o) in b8.iter_mut().enumerate() {
                            let s = &img[k * 255..(k + 1) * 255];
                            *o = (s.iter().map(|&v| v as u32).sum::<u32>() / 255) as u16;
                        }
                        info!("mon: sig {} max {} | raw {}..{} OB {} | bands {}", sum / 2040, hi, raw_min, raw_max, bref_i, b8);
                    }
                    if lines.is_multiple_of(5000) {
                        let (mut lo, mut hi, mut sum) = (u16::MAX, 0u16, 0u32);
                        for &v in line.iter() {
                            lo = lo.min(v);
                            hi = hi.max(v);
                            sum += v as u32;
                        }
                        info!(
                            "raw: ob[0..4]={} {} {} {}  img[1000..1004]={} {} {} {}  min {} max {} mean {} bref {}",
                            line[0], line[1], line[2], line[3],
                            line[1000], line[1001], line[1002], line[1003],
                            lo, hi, sum / sensor::LINE_SAMPLES as u32, bref
                        );
                    }

                    if let Some(t_flush) = flush_at {
                        let now = Instant::now();
                        if now < t_flush {
                            Timer::at(t_flush).await;
                        }
                        if Instant::now() + Duration::from_micros(sensor::FLUSH_US as u64) <= next {
                            sens.flush().await;
                        }
                    }
                }
                Err(e) => {
                    warn!("capture error: {}", e);
                    have_prev = false;
                }
            }
        } else if uvc::STREAMING.load(Ordering::Relaxed) && have_prev {
            // Hold tick (exp_us > period_us): re-send the last captured line without touching phiROG.
            if let Ok(last_buf) = FREE_BANKS.try_receive() {
                let _ = READY_BANKS.try_send((last_buf, prev_mode));
            }
        }

        let now = Instant::now();
        if next < now {
            next = now;
        }
        Timer::at(next).await;
    }
}
