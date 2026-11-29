# Analog front end review: what has to change to use the AD9288 fully

2026-11-28. Inputs: bench measurements of a Hantek 2D42 (same AD9288, same Lattice
XO2-1200 FPGA class) driven by a Siglent SDG2042X; teardown photos of the Hantek
2D72, OWON HDS272S, ToolTop ET829 and Miniware DS213 (Kerry Wong); pecostm32's
reverse-engineered FNIRSI 1013D schematic; and this repo at `cba4f57`
(front end in `hw/design.py:256-357`). ProbePen numbers are calculated, not
measured: no board has been built.

## 1. Verdict

The ADC side is the right plan; the analog side is not yet.

- **ADC rate: fine.** A production Hantek runs an AD9288BSTZ-**40** at 125 MHz per
  converter, interleaved to 250 MS/s on one channel, and it works (smooth envelope
  on a 10 MHz AM test signal = real-time sampling). The -80 part here at 125 MHz
  is less of a stretch than Hantek's.
- **Bandwidth: about half the Hantek's.** Three stacked poles put the front end at
  about 24–30 MHz −3 dB and flat (±0.3 dB) only to about 6–8 MHz. The Hantek is
  flat to 30 MHz and within 1 dB at 40 MHz on every range. The op-amps are not
  the limit; the capacitors are.
- **Sensitivity: about 60–125× coarser.** Two hardware ranges (1.25 and 6.9 V/div
  at the ADC's 8 divisions) behind a fixed ÷28.8 divider. The Hantek has 9 hardware
  ranges, 20 mV/div to 10 V/div, all flat to 40 MHz.
- **Record length: the pen wins** (393 k samples = 1.57 ms at 250 MS/s against
  the Hantek's ~3 k samples = 12 µs).

## 2. Reference: Hantek 2D42 measured

| | Hantek 2D42 |
|---|---|
| Sample rate | 100 samples/div from 1 ms to 1 µs/div; 200 MS/s at 500 ns; **250 MS/s** (1 ch) / **125 MS/s per ch** (2 ch) from 200 ns/div down |
| ADC clock | FPGA PLL: 125 MHz per converter, two converters 180° apart |
| Bandwidth (1 Vpp, ×1) | +0.1 … −0.3 dB from 0.5 to 30 MHz; about 1 dB at 35–40 MHz (generator limit) |
| Hardware ranges | 20 mV … 10 V/div (9 states); 10 mV/div is a 1.5× digital stretch |
| Noise + distortion | about 1 ADC count rms on every range (0.4 mV at 10 mV/div) |
| Interleave mismatch | 0.7–2.4 counts even/odd offset, spur at fs/2 |
| Record | about 3000 samples per acquisition |

## 3. How the others build their front ends

| Scope | Range / coupling switching | Buffer | Gain stage | ADC | Bandwidth, rate |
|---|---|---|---|---|---|
| Hantek 2D72/2D42 | 1 mechanical relay (PL-4.5) + 1 PhotoMOS ("280", likely AQY280) per channel, trimmer cap; HC595 shift registers drive them | **discrete**: MMBF4393 N-JFET follower + 3× MMBTH10 (650 MHz NPN), BAV99 clamp | CD4051 mux + ADI op-amp (unread); HEF4052 before the ADC | AD9288-40 at 125 MHz, interleaved | 40 MHz (2D42) / 70 MHz (2D72); EEVblog measured the front end to about 100 MHz |
| FNIRSI 1013D | 3 dividers **always in parallel** (≈3 MΩ each → 1 MΩ), 2 relays pick a tap; **PhotoMOS (KAQY214) shorts the AC-coupling cap** for DC | RS8751 (250 MHz CMOS op-amp, same family as RS8752) | 1 relay switches the op-amp between ×1 and ×2 | 2× AD9288-100, each pair interleaved per channel; no anti-alias filter (200 Ω into the ADC); PWM offset into AIN-bar | about 30 MHz measured |
| Miniware DS213 | **2× CPC1017N OptoMOS per channel** (60 V, 16 Ω, ~5 pF), 2 trimmer caps; no mechanical relay | GS8052 (250 MHz rail-to-rail op-amp) | HC4051 + HC4053 switching gain/offset | MXT2088 | 15 MHz, 100 MS/s |
| OWON HDS272S, ET829 | under soldered shields (not visible); HEF4052 before the ADC on the ET829 | — | — | MXT2088 overclocked | 70 / 80 MHz claimed |

The optocouplers elsewhere in these designs (5× EL817 in the Hantek, UMW 1018 in
the OWON, an 817-type in the ET829) isolate the multimeter, not the scope inputs.

Patterns worth copying:

1. **Parallel taps, switch on the low side** (FNIRSI). Every range's divider is
   always connected; the switch only picks which tap feeds the buffer. Input
   impedance stays constant, the switches never see the tip voltage, and each tap
   is compensated on its own.
2. **Gain split over two stages** (FNIRSI ×1/×2 at the buffer; Hantek and DS213 mux
   the gain resistors). Keeps each stage's noise gain low, so bandwidth holds on
   the sensitive ranges.
3. **No real anti-alias filter** at 250 MS/s: a series resistor into the ADC is all
   any of them use; the front end's own roll-off does the rest.
4. **A variable offset** (FNIRSI PWM into AIN-bar, Hantek mux/offset), so a small
   signal riding on DC can be centred and viewed on a sensitive range.

## 4. ProbePen today (cba4f57)

Per channel: J5 tip → R1+R2 940 kΩ (∥ 1.1 pF) → divider node (bottom 33.8 kΩ to a
0.978 V Thevenin bias, C33 22 pF, CT1 trimmer DNP) → **÷28.8** → BAV199 clamp →
U3 RS8752 follower → U4 RS8752 inverting about REF_MID, Rg 510 Ω, Rf 1.5 kΩ ∥ **C40
2.2 pF**, gain −2.94 or −0.538 (74LVC2G66 adds 330 Ω ∥ Rf) → R25 51 Ω / **C42 100 pF**
→ AD9288 AIN, AIN-bar at REF_MID, internal 1.25 V reference (1.024 Vpp span).

RS8752: 250 MHz GBW (G = +2, datasheet), 180 V/µs (distributor listing, not yet
seen in the datasheet), 8 nV/√Hz. A full-scale 40 MHz sine at the ADC needs about
130 V/µs: the op-amp is fast enough.

| Pole | Frequency |
|---|---|
| C40 2.2 pF across Rf 1.5 kΩ | 48 MHz |
| R25 51 Ω × C42 100 pF | 31 MHz |
| U4 closed loop, noise gain 3.94 | ~63 MHz |
| **Combined** | **~24 MHz (±5 V range), ~30 MHz (±26 V); flat ±0.3 dB to ~6–8 MHz** |

Compensation: the bottom leg needs about 30.6 pF (1.1 pF × 27.8); it has 22 pF + about
5 pF stray → about 13 % overshoot on edges until CT1 is fitted and set.

## 5. Changes

### 5.1 Bandwidth (no new parts)

| Part | Now | Proposed | Why |
|---|---|---|---|
| C40/C40B (Rf shunt) | 2.2 pF | 0.5–1 pF or DNP | 48 MHz pole → >100 MHz; check phase margin with the RS8752 model (Rf ∥ Rg = 380 Ω with ~3 pF input C puts a feedback pole near 140 MHz) |
| C42/C42B (ADC input) | 100 pF | 15–22 pF, keep R25 51 Ω | 31 MHz → 140–210 MHz. Keeps kickback isolation; the others use only a resistor |
| Optional BW-limit | — | spare 74LVC2G66 switch adding ~150 pF at the ADC input | a 20 MHz limit for noisy signals, as the Hantek offers |

Expected: about 50–60 MHz −3 dB, flat to about 30 MHz on the ±5 V range: Hantek class.
For 2-channel 125 MS/s, content between 62.5 MHz and the roll-off aliases; the
Hantek and FNIRSI accept that too.

### 5.2 More ranges: FNIRSI-style parallel taps + gain in both stages

Three dividers, always connected, each to its own tap with the same 0.978 V bias
(so 0 V at the tip is mid-scale on every tap), about 3 MΩ each so the input stays
about 1 MΩ. A switch at each tap connects one tap to U3:

| Tap | Ratio | Tip window (U3 input 0.05–2.2 V) | Top / bottom compensation |
|---|---|---|---|
| T1 (existing) | 1/28.8 | −27 … +35 V | as now (fit CT1) |
| T2 (new) | ~1/5.8 | −5.4 … +7.1 V | ~2 pF / ~10 pF |
| T3 (new) | ~1/1.45 | −1.35 … +1.8 V | ≥10 pF / ~4.5 pF + strays: needs a larger top C so strays don't dominate (input C on this tap ~10–15 pF, still well under a ×1 probe's 50+ pF) |

Gain: give U3 a switchable ×1/×3 (non-inverting about REF_MID, one switch in its
feedback) and keep U4's ×2.94/×0.538. The ADC sees 128 mV/div (1.024 V over 8 div):

| Range | Tap × U3 × U4 | V/div at the tip | Tip FS (±4 div) |
|---|---|---|---|
| R1 | T3 × 3 × 2.94 | **21 mV** | ±85 mV |
| R2 | T3 × 1 × 2.94 | 63 mV | ±0.25 V |
| R3 | T2 × 1 × 2.94 | 0.25 V | ±1.0 V |
| R4 | T1 × 3 × 2.94 | 0.42 V | ±1.7 V |
| R5 | T1 × 1 × 2.94 | 1.25 V | ±5 V |
| R6 | T1 × 1 × 0.538 | 6.9 V | ±28 V |

Six hardware ranges (now two), most sensitive 21 mV/div (now 1.25 V/div); 1-2-5
steps in between by digital zoom of up to about 2.5×, as the Hantek does at 10 mV/div.
Bandwidth on R1: noise gains 3 and 3.94 → about 80 and 63 MHz per stage → about 50 MHz
before the ADC RC: no worse than the other ranges.

Ratios and values above are starting points; settle them with a SPICE run and the
bench check in section 6.

### 5.3 Which switch: CMOS, PhotoMOS, or phototransistor optos

| Option | Fit | Notes |
|---|---|---|
| **74LVC2G66** (already on the board) | **good** at tap nodes and in feedback | Taps sit at 0.05–2.2 V, inside the 3.3 V rails and behind the BAV199 clamp, so a CMOS switch is safe there. 6 Ω on. **No new part type** (one more package per channel). Its off/on capacitance (a few pF) must be included in each tap's compensation; calibrate in the on state |
| **PhotoMOS / OptoMOS** (DS213: CPC1017N; FNIRSI: KAQY214; Hantek: AQY280) | good, best where the switch must see the tip voltage or needs isolation | e.g. SUPSiC **GAQY221S** (LCSC C7435105, ~$0.27 @1k, AQY221-type low C×R, ~1 pF off, 40 V), TLP172AM (C2152276, ~$0.40), AQY210SX (C126989, ~$0.58, 25 Ω, 1 µA leak), GAQY210S (C7435113). All **SMT Extended** on JLC; none is Basic. LED 2–5 mA each from a GPIO. Lower capacitance than the CMOS switch, so the better choice for the high-impedance T3 tap; and the only sensible way to add an **AC-coupling bypass** (FNIRSI method: PhotoMOS across a series cap) |
| **Phototransistor optos** (EL357N, PC817/EL817: cheap) | **not in the signal path** | one-directional (only conducts one polarity), 0.1–0.2 V saturation offset, on-resistance that varies with current (distortion), dark current and capacitance that drift with temperature. Fine for driving logic, not for switching a measured signal. None of the five scopes uses them in the input |

Recommendation: 74LVC2G66 for tap selection and the U3 gain switch (zero new part
types), or one PhotoMOS type (GAQY221S) for all switches if T3's capacitance turns
out to matter. That adds one Extended part, and could replace the 74LVC2G66 entirely
so the Extended count doesn't grow. Either way the input impedance stays about 1 MΩ:
a scope input should stay high-impedance; what the switch choice changes is the
input *capacitance* (lower with PhotoMOS).

Control lines: 3 taps + 1 (U3) + 2 (U4) = 6 per channel, 12 total. If GPIOs run out, a
74HC595 shift register (as in the Hantek) drives them from 3 pins; it is a common
JLC part (check its Basic status when choosing).

### 5.4 Variable offset

With 21 mV/div, a small signal on a DC level (ripple on 5 V) can only be seen if the
trace can be offset. Today the pivot is fixed REF_MID. Options: drive U4's
non-inverting pivot (or U3's REF) from an RP2354 PWM at ≥1 MHz through a 2–3 pole RC
(FNIRSI's 25 kHz PWM with a 2-pole filter left visible ripple), or a small SPI DAC.
Range needed: ±0.5 V at the ADC.

### 5.5 Interleaving (firmware, but it affects the board)

- ENCB 180° from ENCA: the two buses are valid at different times, so each needs its
  own PIO sample instant (one SM per bus, offset by half a period), not the current
  lockstep read of both.
- Calibrate per-converter offset and gain (Hantek leaves 0.7–2.4 counts even/odd;
  FNIRSI firmware has an "ADC difference calibration"). Front-panel or USB routine
  with the tip grounded plus a known level.
- Same input to both converters in 1-channel mode: the user joins the two front
  channels. Their paths must be matched (same parts, same layout) or the gain
  mismatch shows as an fs/2 spur.

### 5.6 Compensation

Fit the trimmers (CT1/CT2, one per tap if taps are added) or correct the fixed
caps; set them with a 1 kHz square wave. Residual error per range can also be
corrected digitally (a short FIR per range from a measured step), since the
response is fixed per tap.

## 6. Bench check on the first board

The same tests run on the Hantek (scripts drive the SDG2042X over LAN):

1. Bandwidth per range: 1 Vpp (scaled per range) sine 0.5–40 MHz, sine fit, dB vs 0.5 MHz.
2. Range map: sine sized to 2 divisions per range; counts per volt, missing-code check.
3. Noise: fit residual per range (target about 1 count rms, as the Hantek).
4. Real-time interleave: 10 MHz carrier, 100 kHz AM; envelope must be smooth.
5. Compensation: 1 kHz square per tap; overshoot <2 %.
6. Interleave mismatch: even/odd offset and fs/2 spur before and after calibration.

## Sources

- Kerry Wong teardowns: [Hantek 2D72](http://www.kerrywong.com/2021/06/26/teardown-of-an-hantek-2d72-3-in-1-handheld-oscilloscope-dmm-awg/), [OWON HDS272S](http://www.kerrywong.com/2021/09/18/teardown-of-an-owon-hds272s-3-in-1-handheld-oscilloscope-dmm-awg-compared-with-hantek-2d72/), [ToolTop ET829](http://www.kerrywong.com/2023/01/15/teardown-of-a-tooltop-et829-handheld-oscilloscope-dmm-awg/), [Miniware DS213](http://www.kerrywong.com/2023/10/27/miniware-ds213-mini-oscilloscope-teardown/)
- [EEVblog: Hantek 2000 series thread](https://www.eevblog.com/forum/testgear/hantek-2c422c722d422d72/)
- [pecostm32/FNIRSI-1013D-Hack](https://github.com/pecostm32/FNIRSI-1013D-Hack) (Schematics/1013D, "FPGA explained"); [beis.de FNIRSI 1013D review](https://beis.de/Elektronik/FNIRSI-1013D/FNIRSI-1013D_en.html)
- [RS8752 datasheet (Runic)](https://en.run-ic.com/upload/goods/20240403/202404031600303162.pdf), [JLC RS8752XM](https://jlcpcb.com/partdetail/Jiangsu_RUNICTech-RS8752XM/C255421)
- [CPC1017N](https://littelfuse.com/products/power-semiconductors-control-ics/solid-state-relays/optomos-relays/normally-open-relays/1-form-a/cpc1017n), [Panasonic AQY221N2S (low C×R)](https://na.industrial.panasonic.com/products/relays-contactors/semiconductor-relays/photomos-relays/series/photomos-rf-sop-1-form-cxr10/1951/model/AQY221N2S), [AQY210SX](https://industry.panasonic.com/ap/en/products/control/relay/photomos/number/aqy210sx), LCSC listings C7435105, C7435113, C2152276, C126989
