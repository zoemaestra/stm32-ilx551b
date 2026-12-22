//! Sensor power sequencing and the +9V rail monitor.
//!
//! Datasheet order (DESIGN-NOTES.md): +9V settles -> poll PA1 until confirmed -> PB0 low
//! (VDD2 on) -> wait >= 10 ms -> clocks may run. Shutdown is the reverse: clocks off
//! first, then PB0 high.
//!
//! The +9V sense lives on ADC2, not ADC1, so a sense conversion can never preempt the
//! video sequence mid-line. ADC1 does have an injected path that would also work, but
//! keeping them on separate converters removes the question entirely.

use defmt::{info, warn};
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::gpio::OutputOpenDrain;
use embassy_stm32::peripherals::{ADC2, PA1};
use embassy_stm32::Peri;
use embassy_time::{Duration, Timer};

/// +9V confirmed-good threshold in ADC counts.
///
/// R9 68k / R10 10k divider: 9.0 V -> 1.154 V -> 1432 counts at 12-bit with VREF = 3.3 V.
/// VREF is VDDA on this board (WeAct ties VREF+ to VDD33A through a 0R), so this threshold
/// is ratiometric to the 3.3 V LDO rather than absolute.
pub const VDD1_OK_COUNTS: u16 = 1432;

/// Accept 85% of nominal. The job of this check is "is the +9V rail present", not "is it
/// exactly 9.0 V", and the margin needs to be generous: measured on hardware 2026-12-08
/// the rail read 1380 counts (~8.68 V), only 1.5% above a 95% threshold. A floating PA1
/// reads ~103 counts, so 85% (~1217, ~7.7 V) still separates "up" from "absent" by an
/// order of magnitude.
pub const VDD1_MIN_COUNTS: u16 = ((VDD1_OK_COUNTS as u32 * 85) / 100) as u16;

/// Settling time after enabling VDD2 before clocks are allowed. Datasheet minimum 10 ms.
pub const VDD2_SETTLE: Duration = Duration::from_millis(10);

/// How long to wait for +9V before giving up.
pub const VDD1_TIMEOUT: Duration = Duration::from_millis(500);

pub struct SensorPower<'d> {
    /// PB0 -> R8 -> Q2 gate. Open-drain only: a push-pull high would be 3.3 V, giving
    /// V_GS = -1.7 V on the AO3401A, past its -1.3 V threshold, so the FET would never
    /// turn off. High = Hi-Z, R7 pulls the gate to 5 V, V_GS = 0, VDD2 OFF.
    enable: OutputOpenDrain<'d>,
    adc: Adc<'d, ADC2>,
    sense: Peri<'d, PA1>,
}

impl<'d> SensorPower<'d> {
    pub fn new(
        enable: OutputOpenDrain<'d>,
        adc: Adc<'d, ADC2>,
        sense: Peri<'d, PA1>,
    ) -> Self {
        Self { enable, adc, sense }
    }

    /// One reading of the +9V divider, in ADC counts.
    pub fn read_vdd1(&mut self) -> u16 {
        self.adc.blocking_read(&mut self.sense, SampleTime::CYCLES247_5)
    }

    /// Approximate rail voltage in millivolts, for logging. Assumes VREF = 3.3 V.
    pub fn vdd1_mv(&mut self) -> u32 {
        let counts = self.read_vdd1() as u32;
        // 3300 mV full scale, 12-bit, then undo the 68k/10k divider (x7.8).
        counts * 3300 / 4095 * 78 / 10
    }

    /// Bring VDD2 up in the datasheet-mandated order. Returns Err if +9V never arrives.
    pub async fn power_up(&mut self) -> Result<(), ()> {
        let deadline = embassy_time::Instant::now() + VDD1_TIMEOUT;
        loop {
            let c = self.read_vdd1();
            if c >= VDD1_MIN_COUNTS {
                info!("+9V ok: {} counts (~{} mV)", c, self.vdd1_mv());
                break;
            }
            if embassy_time::Instant::now() > deadline {
                warn!("+9V never reached threshold, last {} counts", c);
                return Err(());
            }
            Timer::after(Duration::from_millis(5)).await;
        }

        self.enable.set_low(); // VDD2 ON
        Timer::after(VDD2_SETTLE).await;
        info!("VDD2 on");
        Ok(())
    }

    /// Caller must stop the clocks and drive phiCLK/phiROG low before calling this.
    pub fn power_down(&mut self) {
        self.enable.set_high();
    }
}
