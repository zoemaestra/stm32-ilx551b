//! ILX551B readout: phiCLK generation, phiROG, the gated OB clamp, and line capture.
//!
//! Timer plan, all on TIM1 so everything is phase-locked to one counter:
//!   CH1 (PA8)  -> phiCLK output, 1 MHz, ~50% duty
//!   CC2        -> ADC trigger via TRGO (MasterMode::COMPARE_OC2). No pin is enabled for
//!                 CH2; OC2REF is generated regardless, so CCR2 is a free knob for the
//!                 sample phase within the pixel period.
//!   phiROG     -> plain GPIO on PA10, *not* TIM1_CH3. phiCLK is stopped across the pulse
//!                 (datasheet t7/t9/t11), so the sequence is serialised and needs no
//!                 hardware phase lock. See `pulse_rog`.
//!
//! PA8 must be handed to the timer as an alternate-function pin. `LlTimer` configures the
//! peripheral but never touches GPIO, so without a `PwmPin` the pin stays in its reset
//! state and phiCLK never leaves the chip, while TRGO still clocks the ADC internally --
//! the capture looks perfect and the sensor receives nothing. That cost most of the
//! 2026-12-08 bring-up: measured 0 V on PA8 with the ADC sampling correctly at 1 Msps.
//!
//! phiCLK is gated by clearing MOE *and* stopping the counter, in that order. MOE forces
//! the outputs to their idle state (OIS1 = 0, so low) **only with OSSI = IDLE_LEVEL**; at
//! the reset default of OSSI = DISABLED the pin goes Hi-Z instead, floating U3's input
//! between lines. Stopping the counter alone would freeze PA8 at whatever level it held,
//! possibly high.
//!
//! Both are needed. MOE only gates the output pin — OC2REF, and therefore TRGO, keeps
//! firing while the counter runs, so with MOE alone the ADC kept converting at 1 Msps
//! between lines. Those stray samples had to be discarded with `RingBufferedAdc::clear()`,
//! which cost a full ring traversal per line and halved the line rate to 240/s (measured
//! 4174 us against a 2087 us readout, 2026-12-08). Exactly LINE_SAMPLES conversions per
//! line keep consecutive reads on alternate halves of the ring. The counter therefore stops
//! itself, in one-pulse mode with the repetition counter, after LINE_SAMPLES periods: stopping
//! it from software after the read returned let executor latency add samples and shifted
//! lines (see `Sensor::new`). `clock_off` still clears MOE, because the stopped counter
//! leaves OC1REF, and so phiCLK, high.

use defmt::Format;
use embassy_stm32::adc::{Adc, AnyAdcChannel, RingBufferedAdc, SampleTime};
use embassy_stm32::gpio::Output;
use embassy_stm32::pac::timer::vals::{Mms as MasterMode, Mms2, Ossi, Ossr, Sms as SlaveMode, Ts as TriggerSource};
use embassy_stm32::peripherals::{ADC1, TIM1, TIM2};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{OutputCompareMode, Timer as LlTimer};
use embassy_stm32::timer::simple_pwm::PwmPin;
use embassy_stm32::timer::{Ch1, Ch3, Channel};

/// Total phiCLK cycles per line, and therefore ADC samples per line.
///
/// NOTE: DESIGN-NOTES.md states 2087 but its breakdown (18 OB + 33 dummy + 2048
/// effective + 6 dummy) sums to 2105, so the two disagree. 2087 is used in two places in
/// the notes and is taken as authoritative here. The per-region offsets below must be
/// re-derived from datasheet E01Y35 before pixel indexing can be trusted.
pub const LINE_SAMPLES: usize = 2087;

/// Optical-black samples at the start of each line; the black reference comes from these.
pub const OB_SAMPLES: usize = 18;

/// Index of the first optical-black sample.
///
/// Datasheet Fig.1: a line is 33 dummy + 2048 effective + 6 dummy = 2087, and the 18
/// optical-black pixels are the **last 18 of the 33 leading dummies** (D16..D33), not a
/// separate run before them. DESIGN-NOTES counted them separately and got 2105.
pub const OB_START: usize = 15;

/// Index of the first effective image sample. See the caveat on `LINE_SAMPLES`.
#[cfg_attr(feature = "test-pattern", allow(dead_code))]
pub const FIRST_IMAGE: usize = 33;

/// Effective image pixels. Clamped to what actually fits in the line.
pub const IMAGE_PIXELS: usize = 2048;

/// Ring buffer holds two lines so a `read` of one line cannot race the DMA write pointer.
pub const DMA_BUF_LEN: usize = LINE_SAMPLES * 2;

/// phiCLK rate for ADC readout. Datasheet allows <= 5 MHz; 2 MHz gives a 1044 us readout
/// (ARR = 71 at 144 MHz).
pub const PHI_CLK: Hertz = Hertz(2_000_000);

/// Fast phiCLK rate used during electronic-shutter shift-register flushes (no ADC sampling).
/// 4.5 MHz (ARR = 31 at 144 MHz) stays safely below the 5 MHz datasheet max: 2087 cycles = 464 us.
const FLUSH_CLK: Hertz = Hertz(4_500_000);

/// Actual duration of `flush()` at 4.5 MHz (~464 us + pulse_rog), used to guard against
/// starting a flush too close to the next line deadline.
pub const FLUSH_US: u32 = 465;

/// Minimum flush lead time before `next` (flush + ~65 us USB-IRQ wake margin).
#[cfg_attr(feature = "diag", allow(dead_code))]
pub const MIN_EXPOSURE_US: u32 = 530;

#[derive(Debug, Format)]
pub enum CaptureError {
    /// DMA overran the ring buffer: the consumer did not keep up.
    Overrun,
}

pub struct Sensor<'d> {
    tim: LlTimer<'d, TIM1>,
    clamp_tim: LlTimer<'d, TIM2>,
    adc: RingBufferedAdc<'d, ADC1>,
    rog: Output<'d>,
    readout_arr: u16,
    flush_arr: u16,
    sample_phase: u16,
    /// Owned purely to keep PA8 in its TIM1_CH1 alternate function for the whole run.
    _phi_clk: PwmPin<'d, TIM1, Ch1>,
    /// Owned purely to keep PB10 in its TIM2_CH3 alternate function for the whole run.
    _clamp_pin: PwmPin<'d, TIM2, Ch3>,
}

impl<'d> Sensor<'d> {
    /// `sample_phase` is the CCR2 value, in phiCLK timer ticks, at which the ADC is
    /// triggered within each pixel period. Tune on hardware against the video waveform.
    pub fn new(
        tim: LlTimer<'d, TIM1>,
        mut clamp_tim: LlTimer<'d, TIM2>,
        adc: RingBufferedAdc<'d, ADC1>,
        rog: Output<'d>,
        phi_clk: PwmPin<'d, TIM1, Ch1>,
        clamp_pin: PwmPin<'d, TIM2, Ch3>,
        sample_phase_num: u16,
        sample_phase_den: u16,
    ) -> Self {
        // Rounding Slower keeps phiCLK at or below the requested rate, the safe side of the
        // 5 MHz datasheet ceiling. At 144 MHz, 2 MHz is exact (ARR = 71).
        tim.set_frequency(PHI_CLK, embassy_stm32::timer::low_level::RoundTo::Slower);
        let arr = tim.get_max_compare_value();
        let flush_arr = ((crate::clock::SYSCLK_HZ / FLUSH_CLK.0) - 1) as u16;

        // CH1: phiCLK on PA8, ~50% duty (datasheet wants 40-60%).
        tim.set_output_compare_mode(Channel::Ch1, OutputCompareMode::PwmMode1);
        tim.set_compare_value(Channel::Ch1, arr / 2);
        tim.enable_channel(Channel::Ch1, true);

        // CC2: ADC trigger phase via TRGO2 (MMS2 = COMPARE_OC2). No pin enabled; OC2REF
        // drives TIM1_TRGO2 and the ADC triggers on its rising edge. PWM mode 2 makes OC2REF
        // rise at CCR2, so CCR2 is the sample phase.
        // TIM1_TRGO (MMS = ENABLE) outputs CNT_EN to hardware-trigger TIM2 (ITR0) on the
        // exact clock cycle TIM1 starts, without re-triggering on every pixel.
        tim.set_output_compare_mode(Channel::Ch2, OutputCompareMode::PwmMode2);
        let phase = ((arr as u32 * sample_phase_num as u32 / sample_phase_den as u32) as u16).min(arr);
        tim.set_compare_value(Channel::Ch2, phase);
        tim.set_master_mode(MasterMode::ENABLE);
        tim.regs_advanced().cr2().modify(|w| w.set_mms2(Mms2::COMPARE_OC2));

        // One-pulse mode with the repetition counter: the counter stops itself at the update
        // event after exactly LINE_SAMPLES periods, so every line gets exactly LINE_SAMPLES
        // ADC triggers. Stopping it from software after `adc.read` returned let executor
        // latency add samples; the next read then started that far into the inter-line tail
        // and returned that early, shifting the line (measured on 1808 of 2000 lines, by up to
        // 13 samples while streaming and 268 at boot, 2026-12-08). RCR is reloaded by the UG
        // in `clock_on`.
        tim.set_repetition_counter((LINE_SAMPLES - 1) as u16);
        tim.regs_core().cr1().modify(|w| w.set_opm(true));

        tim.enable_outputs();
        // With MOE cleared, drive the pin to its idle level (OIS1 = 0, low) rather than
        // releasing it. The reset default leaves PA8 Hi-Z between lines, which floats the
        // 74AHCT125 input driving the sensor clock.
        tim.set_ossi(Ossi::IDLE_LEVEL);
        tim.set_ossr(Ossr::IDLE_LEVEL);
        tim.set_moe(false); // phiCLK stays low until the sensor is powered

        // One burst with the outputs off leaves OC2REF high, the state every line ends in,
        // so the first line cannot gain an extra rising edge (one extra ADC trigger) from it.
        tim.generate_update_event();
        tim.start();
        while tim.regs_core().cr1().read().cen() {}

        // TIM2 CH3 (PB10): hardware one-pulse OB clamp, active low over samples
        // OB_START..OB_START+OB_SAMPLES-2 (15..=30, 8 us), slaved to TIM1_TRGO (ITR0 = TIM1 CNT_EN)
        // in hardware Trigger Mode. Releasing 2 OB pixels early (at tick 31) leaves a 1.0 us
        // guard band for Q3 (AO3401A) turn-off and charge-injection settling before x=0 (sample 33).
        clamp_tim.set_tick_freq(PHI_CLK);
        clamp_tim.set_max_compare_value((OB_START + OB_SAMPLES - 3) as u32);
        clamp_tim.set_compare_value(Channel::Ch3, OB_START as u32);
        clamp_tim.set_output_compare_mode(Channel::Ch3, OutputCompareMode::PwmMode1);
        clamp_tim.regs_core().cr1().modify(|w| w.set_opm(true));
        clamp_tim.set_trigger_source(TriggerSource::ITR0);
        clamp_tim.set_slave_mode(SlaveMode::DISABLED);
        clamp_tim.generate_update_event();
        clamp_tim.enable_channel(Channel::Ch3, true);

        // Arm the ADC now. `RingBufferedAdc::read` starts it lazily, which on the first line
        // came ~100 triggers late; with the counter stopping itself, that line then never
        // completed.
        let mut adc = adc;
        adc.start();

        Self {
            tim,
            clamp_tim,
            adc,
            rog,
            readout_arr: arr,
            flush_arr,
            sample_phase: phase,
            _phi_clk: phi_clk,
            _clamp_pin: clamp_pin,
        }
    }

    /// Set the ADC sample phase, in timer ticks after the phiCLK rising edge (0..=ARR).
    /// Takes effect from the next line.
    pub fn set_sample_phase(&mut self, ticks: u16) {
        self.sample_phase = ticks.min(self.readout_arr);
        self.tim.set_compare_value(Channel::Ch2, self.sample_phase);
    }

    /// phiCLK held at its idle level (low before `sensor_powered`, high after), with the
    /// counter stopped so no further ADC triggers are
    /// generated. Safe to call before sensor VDD2 is up.
    pub fn clock_off(&mut self) {
        self.tim.set_moe(false);
        self.tim.stop();
    }

    /// Resets the counter before starting so every line begins at the same phase.
    /// When `clamp_on` is true, arms TIM2 in hardware Trigger Mode (ITR0 = TIM1_TRGO = CNT_EN)
    /// so `tim.start()` starts both TIM1 and TIM2 in silicon on the exact same clock cycle.
    fn clock_on(&mut self, clamp_on: bool) {
        self.tim.generate_update_event();
        if clamp_on {
            self.clamp_tim.set_slave_mode(SlaveMode::DISABLED);
            self.clamp_tim.generate_update_event();
            self.clamp_tim.set_slave_mode(SlaveMode::TRIGGER_MODE);
        } else {
            self.clamp_tim.set_slave_mode(SlaveMode::DISABLED);
        }
        self.tim.set_moe(true);
        self.tim.start();
    }

    /// Switch the sensor inputs to their powered idle levels: phiROG high (inactive) and
    /// phiCLK idling high while stopped. Call once, after VDD2 is up; until then both stay
    /// low so U3 (74AHCT125, on the switched 5 V rail) is never driven while unpowered.
    pub fn sensor_powered(&mut self) {
        self.rog.set_high();
        self.tim.set_ois(Channel::Ch1, true);
    }

    /// Return sensor drive lines to their safe unpowered state (both LOW) before cutting VDD2.
    pub fn sensor_unpowered(&mut self) {
        self.clock_off();
        self.tim.set_ois(Channel::Ch1, false);
        self.rog.set_low();
    }

    /// Electronic-shutter flush: transfers accumulated photodiode charge into the shift
    /// register (resetting integration at this instant) and shifts it out at 4.5 MHz (~464 us)
    /// with CH2 forced inactive so no ADC/DMA triggers fire. Yields while TIM1 runs so USB
    /// transfers proceed concurrently.
    pub async fn flush(&mut self) {
        self.pulse_rog();

        // Hold OC2REF low throughout the flush so TIM1_TRGO2 produces zero ADC triggers,
        // and disable TIM2 slave trigger so the OB clamp does not assert during a flush.
        self.clamp_tim.set_slave_mode(SlaveMode::DISABLED);
        self.tim
            .set_output_compare_mode(Channel::Ch2, OutputCompareMode::ForceInactive);
        self.tim.set_max_compare_value(self.flush_arr);
        self.tim.set_compare_value(Channel::Ch1, self.flush_arr / 2);
        self.tim.generate_update_event();
        self.tim.start();
        self.tim.set_moe(true);

        // Sleep for the 4.5 MHz flush duration instead of `yield_now()`, because this task
        // runs on a higher-priority interrupt executor than USB_LP; spinning with yield_now
        // would starve USB_LP for 464 us every line.
        embassy_time::Timer::after(embassy_time::Duration::from_micros(FLUSH_US as u64)).await;
        while self.tim.regs_core().cr1().read().cen() {}
        self.clock_off();

        // Restore 2 MHz readout timing and CNT=0 while OC2REF is still forced low, then
        // re-enable PWM mode 2 (since CNT=0 < sample_phase, OC2REF stays low with no glitch).
        self.tim.set_max_compare_value(self.readout_arr);
        self.tim.set_compare_value(Channel::Ch1, self.readout_arr / 2);
        self.tim.set_compare_value(Channel::Ch2, self.sample_phase);
        self.tim.generate_update_event();
        self.tim
            .set_output_compare_mode(Channel::Ch2, OutputCompareMode::PwmMode2);
    }

    /// phiROG pulse per datasheet E01Y35 Fig. 1 and Fig. 3: phiROG is **active low**, and
    /// phiCLK is held **high** from >= 500 ns before phiROG falls (t7) to >= 500 ns after it
    /// rises (t11), with the pulse itself >= 500 ns (t9). Clearing MOE holds phiCLK at OIS1,
    /// which `sensor_powered` sets high; the PWM then resumes high at the counter reset, so
    /// that high is clock 1 of the line, as in Fig. 1.
    ///
    /// Until 2026-12-09 phiROG idled low and pulsed high with phiCLK low, i.e. the readout
    /// gate stood open for all but 1 us of every line: no integration, no pixel structure,
    /// only a smeared DC level at VOUT that moved with light.
    ///
    /// Waits are busy-loops rather than `Timer::after` because the requirement is
    /// sub-microsecond and executor wake latency would dominate. `delay` takes ~3 cycles per
    /// count on Cortex-M4, so each wait is ~3 us: over the >= 500 ns minimums, which is all
    /// that matters here.
    fn pulse_rog(&mut self) {
        const W: u32 = 144; // ~1 us at 144 MHz
        self.clock_off(); // phiCLK held high (t7)
        cortex_m::asm::delay(W);
        self.rog.set_low();
        cortex_m::asm::delay(W); // t9
        self.rog.set_high();
        cortex_m::asm::delay(W); // t11
    }

    /// Capture one line with the clamp and phiROG independently controlled, for bring-up.
    ///
    /// phiCLK always runs: TIM1 drives both the sensor clock and the ADC trigger, so with
    /// it stopped the DMA never fills and the read never completes.
    ///
    /// Without phiROG no charge is transferred to the shift register, so the output
    /// carries no image. A difference between rog=true and rog=false is therefore real
    /// sensor drive; no difference means the sensor is contributing nothing either way.
    #[cfg(feature = "diag")]
    pub async fn read_line_diag(
        &mut self,
        buf: &mut [u16; LINE_SAMPLES],
        clamp_on: bool,
        rog: bool,
    ) -> Result<(), CaptureError> {
        if rog {
            self.pulse_rog();
        }
        self.clock_on(clamp_on);
        let r = self.adc.read(buf).await;
        self.clock_off();
        if r.is_err() {
            self.adc.clear();
            return Err(CaptureError::Overrun);
        }
        Ok(())
    }

    /// Integrate for `ms`, then transfer and read one line. Bring-up only.
    ///
    /// Integration time is the phiROG-to-phiROG interval, which in normal operation is one
    /// line period (`uvc::Mode::line_period_us`). If signal scales with this, the sensor is working and the
    /// line rate is simply outrunning the available light; if it stays flat, no charge is
    /// being collected.
    #[cfg(feature = "diag")]
    pub async fn integrate_read(
        &mut self,
        buf: &mut [u16; LINE_SAMPLES],
        ms: u64,
    ) -> Result<(), CaptureError> {
        self.pulse_rog(); // dump whatever is held, start integrating
        embassy_time::Timer::after(embassy_time::Duration::from_millis(ms)).await;
        self.pulse_rog(); // transfer the integrated charge
        self.clock_on(true);
        let r = self.adc.read(buf).await;
        self.clock_off();
        if r.is_err() {
            self.adc.clear();
            return Err(CaptureError::Overrun);
        }
        Ok(())
    }

    /// Capture one line into `buf`.
    ///
    /// TIM2 asserts the OB clamp over exactly samples OB_START..OB_START+OB_SAMPLES, started
    /// together with TIM1, which is what makes OB == 3.0 V by construction. It replaced
    /// `cortex_m::asm::delay` busy-waits: on Cortex-M4 that loop takes ~3 cycles per count, so
    /// the "15 + 18 sample" window actually ran 45..99 and clamped lit pixels (2026-12-09).
    pub async fn read_line(&mut self, buf: &mut [u16; LINE_SAMPLES]) -> Result<(), CaptureError> {
        self.pulse_rog();
        self.clock_on(true);

        let r = self.adc.read(buf).await;

        self.clock_off();

        if r.is_err() {
            // Alignment is only guaranteed while every line delivers exactly LINE_SAMPLES
            // conversions. After an overrun that invariant is gone, so resync explicitly;
            // this costs one full ring traversal but only on the error path.
            self.adc.clear();
            return Err(CaptureError::Overrun);
        }
        Ok(())
    }
}

/// Build the ring-buffered ADC for the video channel.
///
/// ADC1 regular conversions, triggered by TIM1 TRGO on the rising edge, circular DMA.
/// The 9V sense deliberately lives on ADC2 so it can never preempt this sequence.
pub fn video_adc<'d, D>(
    adc: Adc<'d, ADC1>,
    dma: embassy_stm32::Peri<'d, D>,
    buf: &'d mut [u16],
    irq: impl embassy_stm32::interrupt::typelevel::Binding<
            D::Interrupt,
            embassy_stm32::dma::InterruptHandler<D>,
        > + 'd,
    channel: AnyAdcChannel<'d, ADC1>,
    sample_time: SampleTime,
) -> RingBufferedAdc<'d, ADC1>
where
    D: embassy_stm32::adc::RxDma<ADC1>,
{
    adc.into_ring_buffered(
        dma,
        buf,
        irq,
        [(channel, sample_time)].into_iter(),
        embassy_stm32::triggers::TIM1_TRGO2,
        embassy_stm32::pac::adc::vals::Exten::RISING_EDGE,
    )
}
