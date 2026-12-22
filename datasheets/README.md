# Datasheets

Named by LCSC part number where the BOM has one, otherwise by part.

| File | Part | Ref | Notes |
|------|------|-----|-------|
| `ILX551B.pdf` | Sony ILX551B 2048-px CCD | U1 | **E01Y35.** p.1 pin config, p.3 electro-optical characteristics (V_OS = 4.0 V, V_SAT 1.5–1.8 V), **p.4 clock timing — the authoritative line structure**, p.7 application circuit |
| `C328619.pdf` | 2SA1015 PNP | Q1 | E-C-B pinout, not the Western E-B-C |
| `C15127.pdf` | AO3401A P-ch MOSFET | Q2, Q3 | V_GS(th) max −1.3 V — why PB0 must be open-drain |
| `C155176.pdf` | SN74AHCT125 quad buffer | U3 | Min VCC 4.5 V; the switched 5 V rail measured 4.6 V |
| `C96626.pdf` | OPA365 (SOT-23-5) | U2 | Zero-crossover input stage; do not substitute a conventional RRIO part |
| `C7987.pdf` | LP2951 adjustable LDO | U6 | Output-cap ESR window still unconfirmed — see DESIGN-NOTES |
| `STM32G431CB.pdf` | STM32G431xB datasheet | U5 | Pinout, AF tables, electrical characteristics |
| `RM0440.pdf` | STM32G4 reference manual | U5 | 39 MB. Register-level: TIM1 (MOE/OSSI/OSSR), ADC, DMA, USB. Delete if the repo size matters |

## Still needed

Automated fetch failed for these — the vendors block scripted downloads.

| LCSC | Part | Ref | Where |
|------|------|-----|-------|
| C2976348 | MAX662AESA+T, 12 V charge pump | U4 | analog.com (Maxim) — needs a browser |
| C152458 | BAT54 Schottky | D2 | nexperia.com or diodes.com |
| C19077479 | 1SMA4740A 10 V 1 W Zener | D1 | Won-Top / Taiwan Semiconductor |

LCSC's product page has a datasheet link for each: `https://www.lcsc.com/product-detail/<code>.html`
