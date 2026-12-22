//! 144 MHz clock tree from the WeAct board's 8 MHz HSE crystal.
//!
//! 144 MHz rather than the part's 170 MHz maximum is deliberate: PLLQ and PLLR are both
//! restricted to {2,4,6,8}, so an exact 48 MHz USB clock needs VCO ∈ {96,192,288,384}
//! while 170 MHz SYSCLK needs VCO = 340. There is no overlap, so 170 MHz would force USB
//! onto HSI48+CRS. VCO 288 / R2 = 144 MHz and / Q6 = 48 MHz serves both from the one
//! 10 ppm crystal. See DESIGN-NOTES.md.

use embassy_stm32::pac::rcc::vals::{Adcsel, Clk48sel};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllRDiv,
    PllSource, Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;

/// SYSCLK, and therefore the TIM1 kernel clock (APB2 prescaler is 1).
pub const SYSCLK_HZ: u32 = 144_000_000;

pub fn config() -> Config {
    let mut c = Config::default();
    c.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    c.rcc.pll = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV1, // 8 MHz into the VCO
        mul: PllMul::MUL36,      // VCO = 288 MHz
        // 48 MHz ADC kernel clock. embassy caps the ADC at 60 MHz (MAX_ADC_CLK_FREQ) and
        // auto-prescales above it, so DIV6 is the highest useful setting: DIV4 would give
        // 72 MHz and then be divided back to 36. At 48 MHz a 12.5-cycle sample plus a
        // 12.5-cycle conversion is 0.52 us, comfortable inside the 1 us pixel period.
        divp: Some(PllPDiv::DIV6),
        divq: Some(PllQDiv::DIV6), // 48 MHz, USB
        divr: Some(PllRDiv::DIV2), // 144 MHz, SYSCLK
    });
    c.rcc.sys = Sysclk::PLL1_R;
    c.rcc.ahb_pre = AHBPrescaler::DIV1;
    c.rcc.apb1_pre = APBPrescaler::DIV1;
    c.rcc.apb2_pre = APBPrescaler::DIV1;
    // boost is only needed above 150 MHz; at 144 MHz range 1 normal is enough.
    c.rcc.boost = false;

    // Config::new() enables HSI48 by default. clk48sel points at PLL1_Q, so HSI48 has no
    // consumer here — turn it off rather than leave an unused oscillator running.
    c.rcc.hsi48 = None;

    // ClockMux::default() is mem::zeroed(), which selects Adcsel::DISABLE and would make
    // Adc::new() panic at runtime with "configured to use the ... clock, which is not
    // running". These two muxes must be set explicitly.
    c.rcc.mux.adc12sel = Adcsel::PLL1_P;
    // Not used until the USB path exists, but zeroed would select HSI48, which is not
    // enabled here. PLL1_Q is the crystal-derived 48 MHz.
    c.rcc.mux.clk48sel = Clk48sel::PLL1_Q;
    c
}
