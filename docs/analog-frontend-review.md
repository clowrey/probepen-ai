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

### 5.2 More ranges at no added cost: one switched divider leg + a gain step in U3

(Revised after a cost/space review. The first draft proposed three FNIRSI-style
parallel taps; that needs 3 switches per channel and 12 control lines, the board has
9 free GPIOs, and the most sensitive tap pushed the tip capacitance to ~20–25 pF.)

**Divider: switch the foot of the existing leg.** Keep R1+R2 (940 kΩ) and give the
divider node two bottom legs, each a single resistor (+ its compensation cap) to
**REF_MID** (0.978 V, the same pivot U4 uses, so 0 V at the tip stays mid-scale):

- Leg C, always connected: ~**495 kΩ** ∥ C_C → ratio **÷2.9** on its own.
- Leg A, through a switch to REF_MID: ~**34 kΩ** ∥ C_A (the existing ÷28.8 leg) →
  with the switch on, A ∥ C gives **÷28.8** (tune A for the exact ratio).

One switch half per channel. It sits at the low-impedance end of leg A (REF_MID when
on), so its on-resistance (6–9 Ω against 34 kΩ) and its on-resistance flatness don't
matter. The input is ≥974 kΩ in both states (≈1.44 MΩ on ÷2.9). This replaces the
R3U/R3 pair (bias from +3V0_REF and AGND) with a single resistor per leg to REF_MID.

**Gain: make U3 a switchable ×1/×3** (non-inverting about REF_MID): Rf from OUT to −IN,
Rg from −IN through the second switch half to REF_MID. Switch off: follower; on:
1 + Rf/Rg. Keep Rf small (~330 Ω, Rg ~165 Ω) so the switch's 3.5–6 pF at −IN doesn't
eat phase margin; check in SPICE. U4 keeps ×2.94 / ×0.538.

The ADC sees 128 mV/div (1.024 V over 8 div):

| Range | Tap × U3 × U4 | V/div at the tip | Tip FS (±4 div) |
|---|---|---|---|
| R1 | ÷2.9 × 3 × 2.94 | **42 mV** | ±0.17 V |
| R2 | ÷2.9 × 1 × 2.94 | 126 mV | ±0.5 V |
| R3 | ÷28.8 × 3 × 2.94 | 0.42 V | ±1.7 V |
| R4 | ÷2.9 × 1 × 0.538 | 0.69 V | ±2.8 V |
| R5 | ÷28.8 × 1 × 2.94 | 1.25 V | ±5 V |
| R6 | ÷28.8 × 1 × 0.538 | 6.9 V | ±28 V |

Six hardware ranges (now two); 1-2-5 steps in between by up to ~3× digital zoom.
The ÷2.9 tap's window (U3 input 0.05–2.2 V) is −2.7 … +3.5 V at the tip: all of 3.3 V
logic on the sensitive tap, a good fit for a pen.

**Why ÷2.9 and not ÷1.45 (21 mV/div).** Compensation sets the tip capacitance: the top
cap must be (R_bottom / R_top) × the stray capacitance on the divider node (U3 input,
BAV199, switch, traces: ~8–10 pF). ÷2.9 needs a top cap of ~0.53 × 10 pF ≈ **5 pF**;
÷1.45 needs ~2.2 × 10 pF ≈ **22 pF**, which loads fast logic nodes like a ×1 probe.
With the larger top cap, leg A's compensation cap becomes ~5 pF × 27.8 ≈ 150 pF
(switched with leg A). If 21 mV/div matters more than tip loading, change leg C to
~2.1 MΩ and accept the ~22 pF.

Noise is not a limit on R1: op-amp 8 nV/√Hz over 50 MHz ≈ 57 µV, ×2.9 ≈ 0.17 mV at the
tip, against 1.3 mV per ADC count on that range; the divider's kT/C noise is tens of µV.

Cost: per channel one 74LVC2G66 (both halves used) and about five 0402 passives,
minus the R3U/R3 pair. GPIOs: 2 per channel, 4 new (9 free). No new part types.

### 5.3 Switch choice: 74LVC2G66 against PhotoMOS

For the 4 new switches (2 per channel), from datasheets (TI SN74LVC2G66, Panasonic
PhotoMOS RF catalog ASCTB469E) and LCSC prices on 2026-11-28:

| | **74LVC2G66** (already used, U6) | **AQY221N2S** (genuine low-C PhotoMOS) | **GAQY221S** (SUPSiC, cheap) |
|---|---|---|---|
| LCSC | C282354 (DP, TSSOP-8); C548672 (GT, XSON8) | C425153 (198 in stock) | C7435105 |
| Price, 1k | $0.13 per package (2 switches) | $2.62 each ($4.04 at 1) | $0.26 each |
| Added cost per board | **≈ $0.26** (2 packages) | **≈ $10.50** (4 relays) + 4 resistors | ≈ $1.05 + 4 resistors |
| New JLC part type | **none** | 1 Extended (+$3 per order) | 1 Extended |
| Board area for 4 switches | **≈ 30 mm²** (2 × TSSOP-8 4.9 × 3.0); ≈ 4 mm² as XSON8 GT (1.95 × 1.0) | ≈ 125 mm² (4 × SOP-4, ~7 × 4.4 with leads) + LED resistors | same as AQY221N2S |
| Control | CMOS input, ~0 mA | LED, **5 mA minimum recommended** each (up to 20 mA lit) | LED, 7 mA each |
| On-resistance | 6–9 Ω (3 V) | 9.5 Ω typ, 12.5 Ω max | ~2 Ω (listing; datasheet not readable) |
| Off capacitance | 3.5 pF (6 pF on) | **1.0 pF** typ, 1.5 pF max | probably ~13 pF: a 2 Ω part matches the low-Ron AQY221**R2S** (13 pF), not the N2S |
| Off leakage | ≤0.1 µA max at 25 °C, ≤1 µA hot (typically pA) | **10 pA typ**, 10 nA max | not stated |
| Signal range | must stay within 0–3.3 V (true here, behind the BAV199 clamp, at REF_MID or the U3 −IN node) | ±40 V, isolated | ±40 V |
| Switching time | ns | 0.03 ms typ, 0.5 ms max | ~50 µs |
| Tip capacitance on ÷2.9 | ~5 pF | ~4 pF | worse than the CMOS switch |

**Verdict: the 74LVC2G66.** About 40× cheaper per board than the genuine low-C
PhotoMOS, about a quarter of the area, no LED current, no new part type. The PhotoMOS's
advantages (1 pF, 10 pA) save only about 1 pF of tip capacitance in this layout, because the
switches sit at REF_MID and in U3's feedback, not on the high-impedance node. The cheap
clone is the low-on-resistance variant, so it doesn't even win on capacitance.

Where PhotoMOS would earn its place: an **AC-coupling bypass** at the tip (FNIRSI's
KAQY214 method; it sees the full input voltage, which a CMOS switch can't), or a
**÷1 range** that bypasses the 940 kΩ. Neither is needed for the ranges above.

**Phototransistor optos** (EL357N, PC817/EL817, cheap) are out for the signal path:
they conduct one polarity only, add a 0.1–0.2 V saturation offset, and have an
on-resistance that varies with current and leakage/capacitance that drift with
temperature. None of the five scopes uses them in the input; the opto parts in the
Hantek, OWON and ET829 isolate the multimeter.

**Leakage to check on the first board:** in the ÷2.9 state the switch at leg A's foot
is off, and its leakage flows through leg A into the divider node (Thevenin ≈ 330 kΩ).
At the datasheet maximum (0.1 µA) that is 33 mV at the node (≈2 divisions at
42 mV/div); typical CMOS leakage of tens of pA gives µV. Calibrate the offset per
range with the tip grounded, and measure drift warm/cold. Fallback if it drifts:
an AQY221N2S at leg A's foot only (2 per board).

**Smaller footprint option:** move U6 and the two new switches to the XSON8 package
(74LVC2G66GT, C548672, 1.95 × 1.0 mm, $0.12): still one part type, about 7× less area,
but needs JLC assembly (not hand-solderable).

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

## 5.7 ADC quality measured on the Hantek (overclocked AD9288-40)

SDG2042X 1.4 Vpp sine, sine fits; "per converter" = even/odd samples.

| Clock per converter | ENOB (1–20 MHz in) | ENOB at 40 MHz | per converter | offset mismatch |
|---|---|---|---|---|
| 50 MHz (100 MS/s) | 5.9–6.1 | — | 6.0–6.2 | 0.2 counts |
| 100 MHz (200 MS/s) | 4.4–4.5 | 4.5 | 5.2–6.1 | **4 counts (Hantek doesn't calibrate this mode)** |
| 125 MHz (250 MS/s) | 5.5–5.6 | 4.9 | 5.4 / 5.9 | 0.4 counts |

What it means for the pen:

- **125 MHz works but costs ~0.2–0.7 bit**, unevenly: one converter degrades more (lower
  ENOB, worse DNL). The -80 grade here should do better than Hantek's -40; measure it.
- **Calibrate the offset between converters for every clock setting.** It is the only
  mismatch that matters: 4 counts costs ~1.1 bit (Hantek's 200 MS/s mode); 0.4 counts
  is harmless. Gain mismatch (0.1–0.6 %) and timing skew (~10 ps) are negligible at 8 bits,
  as long as the two clocks are 180° apart to within ~50 ps.
- **Encode clock jitter target ≲ 50 ps rms** to stay at Hantek level at 30–40 MHz
  (Hantek: ≤ 46–88 ps, upper bound). Measure the RP2354 PIO clock with the same test.
- **Noise floor ~1 count rms** sets ~6 ENOB in the Hantek; aim for the same in section 5.2.
- Keep raw codes: the Hantek rescales samples digitally (≈13/12), leaving every 12th code
  empty. Apply gain calibration in the display/maths, not to the stored samples.

## 6. Bench check on the first board

The same tests run on the Hantek (scripts drive the SDG2042X over LAN):

1. Bandwidth per range: 1 Vpp (scaled per range) sine 0.5–40 MHz, sine fit, dB vs 0.5 MHz.
2. Range map: sine sized to 2 divisions per range; counts per volt, missing-code check.
3. Noise: fit residual per range (target about 1 count rms, as the Hantek).
4. Real-time interleave: 10 MHz carrier, 100 kHz AM; envelope must be smooth.
5. Compensation: 1 kHz square per tap; overshoot <2 %.
6. Interleave mismatch: even/odd offset and fs/2 spur before and after calibration.


## 7. Review 2026-12-18: stability, compensation, crosstalk

A second pass over the front end as built in `hw/design.py` (the switched divider leg, the ×1/×3 input
buffer, the PWM offset and the buffered REF_MID that came out of section 5). Numbers come from
`docs/afe_model.py`: a nodal model of one channel with the RS8752 fitted to its datasheet (Runic RS875X,
table 7.4: 250 / 130 / 33 / 15 MHz at G = +1 / 2 / 5 / 10, so about 160 MHz effective gain-bandwidth,
62° phase margin) and estimated strays, run with a low, a nominal and a high stray set. Nothing here is
measured; the 74LVC2G66 and BAV199 capacitances are the section 5.3 figures (3.5 pF off, 6 pF on), as the
Nexperia datasheets could not be fetched this time.

### Found and fixed

| # | Problem | Evidence | Change |
|---|---|---|---|
| 1 | **U3 rang on every ×1 range**, including the two the firmware uses (±5.5 V, ±29 V): +4 to +15 dB at 40–90 MHz | As a follower U3 had R28 (510 Ω) in its feedback with about 5 pF on −IN (its own input, and R29 hanging on the open switch): a 60–70 MHz pole inside the loop. The datasheet characterises G = +1 with RF = 24 Ω. Modelled peaking: ±5.5 V +4.6 dB, ±29 V +14.4 dB; no stray set brings it under +3 dB | U8/U11 switch 2 now sits **across R28** (closed = ×1, Rf ≈ Ron ∥ 510 Ω ≈ 8 Ω); R29 (220 Ω) stays connected to the reference, so ×3.32 is the switch open. ×1 becomes ×1.036. Peaking now 0–2.4 dB, the 2.4 dB above 75 MHz on ±29 V |
| 2 | **÷31.5 divider over-compensated by 12 %** (the ±5.5 V and ±29 V ranges): a step comes up 12 % short and creeps the rest of the way over ~6 µs | Leg A needs 6 pF × 940 k / 30.8 k = 183 pF; it had 2 × 100 pF + ~7.5 pF node strays = 207 pF. The trimmer and the DNP pad can only add capacitance, so it could not be tuned out. The test allowed ±25 % | C48/C48B 100 pF → **68 pF** (C190580): 176 pF, 4 % under, so the DNP pad C50 trims it up. The test now requires −8 % … +1 % |
| 3 | U4 peaked +1 dB at 30 MHz on the high-gain ranges, just under the 37.5 MHz Nyquist frequency at 75 MS/s | Rf ∥ Rg = 380 Ω with ~2 pF on the summing node | C40A/C40B fitted, **1 pF** (C1550, JLC preferred) instead of DNP 2.2 pF: flat, 42–45 MHz −3 dB |
| 4 | Fix 1 would have pushed both channels' signal current into one buffer output: up to 11 LSB of CH1 → CH2 crosstalk at 10 MHz, 23 LSB at 30 MHz (CH1 at full scale on ±29 V, CH2 on 40 mV/div) | U7A's closed-loop output impedance rises with frequency (about 1.6 Ω at 10 MHz) | The spare half **U7B (follower of REF_MID) now returns CH1's R29**; U7A (REF_MID_DRV) returns CH2's R29B. Modelled crosstalk 0.06 LSB. The old circuit had about 3 LSB at 10 MHz when both channels sat on ×3.25 |

Layout: R29/R29B, U8/U11 pins 5 and 6 and the two returns were re-routed (`hw/routes.py`); DRC is clean with
schematic parity. CH1's feedback node gained about 8 mm and two vias to reach U8 (about 1 pF; the model
includes it). The control nets are renamed `CHx_RNG_X1` (high = ×1, the switch closed) and the firmware
drives them high at start.

Also changed: the "MCU core" board rule (only supply and ground tracks inside the RP2354B pad ring) is gone;
signal tracks may pass under the chip. KiCad 10 had ignored the whole rule file until 2026-12-10 (an unknown
`via_drill` constraint), so this rule and the 0.15 mm silk clearance were never in force; the silk clearance
is back to the board setup's 0.0 mm until the silkscreen is tidied.

### Not changed: check on the first board

- **÷3 tap compensation** depends on strays the model cannot pin down: −11 % (over) to +26 % (under) across
  the stray sets. Tune it before the ÷31.5 leg: fit `CT1`/`CT2` (2–10 pF) if a 1 kHz square wave
  overshoots on ÷3; if it rounds (over-compensated), remove C43 (2.2 pF). Then switch leg A in and fit C50
  (start at 6.8 pF) until the ÷31.5 step is square.
- **Offset**: the RS8752 is ±7.5 mV maximum. On the 40 mV/div range that is up to about ±25 codes at the ADC
  (U3's offset × 3.32 × 2.94 plus U4's × 3.94): calibration hides it but the screen loses up to a fifth of
  its range on one side. Null it with the PWM pivot per range rather than only subtracting it digitally.
- **Leakage into the ÷3 tap**: the open leg-A switch can leak up to 0.1 µA (datasheet maximum at 25 °C,
  typically pA) into a 313 kΩ node: worst case 31 mV at the node, a large offset on 40 mV/div. Measure the
  offset warm and cold with the tip grounded (section 5.3 has the fallback).
- **PWM pivot** is a fraction of +3V3_DIG, so a 2 % LDO shift moves zero by about 19 codes on high gain until
  CAL is re-run; watch for drift with load and temperature.
- The ×3.32 ranges and the ÷3 tap (six of the eight ranges) are wired but not used by the firmware yet.

## Sources

- Kerry Wong teardowns: [Hantek 2D72](http://www.kerrywong.com/2021/06/26/teardown-of-an-hantek-2d72-3-in-1-handheld-oscilloscope-dmm-awg/), [OWON HDS272S](http://www.kerrywong.com/2021/09/18/teardown-of-an-owon-hds272s-3-in-1-handheld-oscilloscope-dmm-awg-compared-with-hantek-2d72/), [ToolTop ET829](http://www.kerrywong.com/2023/01/15/teardown-of-a-tooltop-et829-handheld-oscilloscope-dmm-awg/), [Miniware DS213](http://www.kerrywong.com/2023/10/27/miniware-ds213-mini-oscilloscope-teardown/)
- [EEVblog: Hantek 2000 series thread](https://www.eevblog.com/forum/testgear/hantek-2c422c722d422d72/)
- [pecostm32/FNIRSI-1013D-Hack](https://github.com/pecostm32/FNIRSI-1013D-Hack) (Schematics/1013D, "FPGA explained"); [beis.de FNIRSI 1013D review](https://beis.de/Elektronik/FNIRSI-1013D/FNIRSI-1013D_en.html)
- [RS8752 datasheet (Runic)](https://en.run-ic.com/upload/goods/20240403/202404031600303162.pdf), [JLC RS8752XM](https://jlcpcb.com/partdetail/Jiangsu_RUNICTech-RS8752XM/C255421)
- [CPC1017N](https://littelfuse.com/products/power-semiconductors-control-ics/solid-state-relays/optomos-relays/normally-open-relays/1-form-a/cpc1017n), [Panasonic AQY221N2S (low C×R)](https://na.industrial.panasonic.com/products/relays-contactors/semiconductor-relays/photomos-relays/series/photomos-rf-sop-1-form-cxr10/1951/model/AQY221N2S), [AQY210SX](https://industry.panasonic.com/ap/en/products/control/relay/photomos/number/aqy210sx), LCSC listings C7435105, C7435113, C2152276, C126989
