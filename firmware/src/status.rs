//! Status LED heartbeat on PC6 (the WeAct module's own LED).
//!
//! This is the only observability the board has without an SWD probe: defmt goes over RTT,
//! which needs SWD, and no USB class is implemented yet. A distinct blink per state at
//! least distinguishes "running and capturing" from "stuck waiting for +9V" from
//! "hard-faulted", which are otherwise indistinguishable.
//!
//! PC6 is the module LED and is not connected on the ezqc PCB (header pad 17 is a free
//! stub), so driving it cannot conflict with the instrument hardware. Note that if PC6 is
//! ever wanted for an instrument signal it will fight the module's LED — a 5.1k load to a
//! rail, harmless electrically, but the LED would glow.
//!
//! Polarity: **active high** — the LED lights when PC6 is driven high. Established on
//! hardware 2026-12-07: with the earlier active-low assumption the Fault pattern
//! (700 ms lit / 300 ms dark) was observed as a 300 ms blink once a second, i.e. exactly
//! inverted. The schematic could not settle it; the extracted text shows a blue D1 and a
//! red D2 each with a 5.1k resistor but not which sits on PC6 nor which rail it returns to.

use core::sync::atomic::{AtomicU8, Ordering};

use embassy_futures::select::{select, Either};
use embassy_stm32::gpio::Output;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    Boot = 0,
    /// Polling PA1, waiting for the +9V rail.
    WaitVdd1 = 1,
    /// Sensor powered, capturing lines.
    Capture = 2,
    /// Power-up failed; sensor is off and will stay off.
    Fault = 3,
}

static STATUS: AtomicU8 = AtomicU8::new(Status::Boot as u8);
static WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
const STREAMING_PATTERN: u8 = 0xff;

pub fn set(s: Status) {
    STATUS.store(s as u8, Ordering::Relaxed);
    WAKE.signal(());
}

/// Wake the LED task immediately (e.g. on UVC COMMIT/stop) so the LED locks steady-on
/// before the first streamed line rather than waiting out a 760 ms blink sleep.
pub fn notify() {
    WAKE.signal(());
}

/// Alternating on/off durations in ms, cycled. Each state must be unmistakable by eye,
/// because this is the only channel the board has without a probe.
///
/// The original Capture pattern was a single 40 ms wink per second, which in practice was
/// indistinguishable from a dead board — it reads as "stays dark" unless you stare at it.
/// A double-wink is unambiguously "alive and doing work".
fn pattern(s: u8) -> &'static [u64] {
    match s {
        // fast flutter: polling, nothing powered yet
        x if x == Status::WaitVdd1 as u8 => &[80, 80],
        // double-wink once a second: sensor powered, lines being captured, no host streaming
        x if x == Status::Capture as u8 => &[60, 120, 60, 760],
        // steady on: a host is streaming. Constant current on purpose: each LED edge steps
        // the module's 3.3 V rail (also the ADC reference), and the 1 Hz double-wink showed
        // as a pair of horizontal stripes per second in the waterfall (2026-12-09).
        STREAMING_PATTERN => &[1000, 0],
        // mostly on: power-up failed, sensor off and staying off
        x if x == Status::Fault as u8 => &[700, 300],
        // even 300 ms blink: booting
        _ => &[300, 300],
    }
}

#[embassy_executor::task]
pub async fn run(mut led: Output<'static>) {
    loop {
        // Re-read each cycle so a state change is picked up within one pattern period.
        let mut s = STATUS.load(Ordering::Relaxed);
        if s == Status::Capture as u8 && crate::uvc::STREAMING.load(Ordering::Relaxed) {
            s = STREAMING_PATTERN;
        }
        for (i, &ms) in pattern(s).iter().enumerate() {
            if ms == 0 {
                continue; // zero-length phase: no edge at all
            }
            // Even indices are the lit phase. LED is active high (see the module note).
            if i % 2 == 0 {
                led.set_high();
            } else {
                led.set_low();
            }
            if let Either::Second(()) = select(Timer::after(Duration::from_millis(ms)), WAKE.wait()).await {
                break;
            }
        }
    }
}
