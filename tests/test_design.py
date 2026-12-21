"""The circuit in hw/design.py: connectivity, datasheet pinouts, and analog math checks."""
from collections import Counter

from hw import design
from hw.parts import PARTS


def test_every_net_has_two_nodes():
    for net, nodes in design.NETS.items():
        assert len(nodes) >= 2, f"Floating 1-pin net: {net} -> {nodes}"


def test_wiring_list_is_current():
    from pathlib import Path

    from hw.tools import gen_wiring_md
    doc = Path(gen_wiring_md.DST).read_text(encoding="utf8")
    assert doc == gen_wiring_md.render(), "run: python -m hw.tools.gen_wiring_md"


def test_no_pin_twice():
    seen = Counter((r, p) for nodes in design.NETS.values() for r, p in nodes)
    for r, p in design.NC_PINS:
        seen[(r, p)] += 1
    dups = [k for k, n in seen.items() if n > 1]
    assert dups == [], f"Duplicate pins: {dups}"


def test_refs_unique_and_parts_exist():
    refs = [c.ref for c in design.COMPONENTS]
    assert len(refs) == len(set(refs)), "Duplicate component reference designators"
    for c in design.COMPONENTS:
        if c.part is not None:
            assert c.part in PARTS, f"{c.ref}: unknown part key {c.part}"


def test_per_board_counts_match_catalogue():
    counts = Counter(c.part for c in design.COMPONENTS if c.part)
    for key, p in PARTS.items():
        assert counts[key] == p.per_board, (key, counts[key], p.per_board)


def test_rp2354b_pin_completeness():
    u1 = design.comp("U1")
    assert set(u1.pins) == {str(i) for i in range(1, 82)}
    for p in ("5", "15", "24", "29", "41", "50", "60", "76", "64", "68", "69"):
        assert u1.pins[p] == "+3V3_DIG", f"U1 pin {p} expected +3V3_DIG, got {u1.pins[p]}"
    for p in ("10", "32", "51", "65"):
        assert u1.pins[p] == "+1V1_CORE", f"U1 pin {p} expected +1V1_CORE, got {u1.pins[p]}"
    assert u1.pins["59"] == "ADC_AVDD"
    assert u1.pins["61"] == "VREG_AVDD"
    assert u1.pins["62"] == "GND"
    assert u1.pins["63"] == "VREG_LX"
    assert u1.pins["66"] == "USB_DM"
    assert u1.pins["67"] == "USB_DP"
    assert u1.pins["75"] == "QSPI_SS_N"
    assert u1.pins["81"] == "GND"
    # Verify crystal, SWD, RUN, and core decoupling are present
    assert design.pin_net("U1", "30") == "XIN"
    assert design.pin_net("R20", "1") == "XOUT_RAW"
    assert ("U1", "35") in design.NC_PINS      # RUN: on-chip pull-up, no reset button in this revision
    assert design.pin_net("TP_BOOT", "1") == "BOOT_KEY"
    # Every power supply domain on U1 has decoupling caps
    iovdd_caps = [
        c for c in design.COMPONENTS
        if c.part == "c_100n_0402" and c.block == "mcu" and set(c.pins.values()) == {"+3V3_DIG", "GND"}
    ]
    assert len(iovdd_caps) == 4  # Consolidated 4-layer plane decoupling across U1 edges


def _val(ref):
    """A resistor's or capacitor's value in ohms / farads from the catalogue text (e.g. '1.5k 1%', '12pF C0G')."""
    v = PARTS[design.comp(ref).part].value.split()[0]
    mult = {"R": 1, "k": 1e3, "M": 1e6, "pF": 1e-12, "nF": 1e-9, "uF": 1e-6}
    for suf, f in mult.items():
        if v.endswith(suf):
            return float(v[: -len(suf)]) * f
    raise AssertionError(v)


def test_reference_string_math():
    """REF_SET = 0.9785 V, buffered by U7A onto REF_MID_DRV (milliamp loads) and through 22R onto REF_MID;
    U7B follows REF_MID onto REFBUF_B. Each channel's U3 gain resistor returns to its own buffer half, so a
    large signal on one channel does not ride into the other through a shared output impedance."""
    v_set = 3.000 * _val("R8") / (_val("R7") + _val("R7B") + _val("R7C") + _val("R8"))
    assert abs(v_set - 0.9785) < 1e-3
    assert design.pin_net("R7", "1") == "+3V0_REF"
    assert design.pin_net("R7C", "2") == "REF_SET" and design.pin_net("R8", "1") == "REF_SET"
    assert set(design.comp("C36").pins.values()) == {"REF_SET", "AGND"}
    # U7A is a follower of REF_SET; U7B is a follower of REF_MID
    assert design.comp("U7").pins == {
        "1": "REF_MID_DRV", "2": "REF_MID_DRV", "3": "REF_SET", "4": "AGND",
        "5": "REF_MID", "6": "REFBUF_B", "7": "REFBUF_B", "8": "+3V3_ANA",
    }
    assert design.comp("R33").pins == {"1": "REF_MID_DRV", "2": "REF_MID"} and _val("R33") == 22
    for cap in ("C37A", "C37B"):
        assert set(design.comp(cap).pins.values()) == {"REF_MID", "AGND"}
    # nothing that draws more than microamps hangs on REF_MID: only the divider legs, the leg-A switches and
    # the ADC's ~AINx pins (high impedance); U3's gain resistors return to REFBUF_B (CH1) and REF_MID_DRV (CH2)
    loads = {(r, p) for r, p in design.NETS["REF_MID"]}
    allowed = {"R26", "R26B", "R33", "C37A", "C37B", "C55", "C55B", "U2", "U7", "U8", "U11", "TP_REFM"}
    assert {r for r, _ in loads} <= allowed, {r for r, _ in loads} - allowed
    assert design.pin_net("R29", "2") == "REFBUF_B" and design.pin_net("R29B", "2") == "REF_MID_DRV"
    assert {r for r, _ in design.NETS["REFBUF_B"]} == {"U7", "R29"}
    assert {r for r, _ in design.NETS["REF_MID_DRV"]} == {"U7", "R33", "R29B"}


def _ranges():
    """All eight hardware ranges as (V/div at the tip, divider ratio, U3 gain, U4 gain), from part values."""
    r_top = _val("R1") + _val("R2")
    leg_c, leg_a = _val("R26"), _val("R27")
    ratio_c = (r_top + leg_c) / leg_c
    leg_ca = leg_c * leg_a / (leg_c + leg_a)
    ratio_ca = (r_top + leg_ca) / leg_ca
    ron = 7.0                                   # 74LVC2G66 at 3.3 V, 6..9 R
    rf3, rg3 = _val("R28"), _val("R29")         # x1: the switch shorts R28; x3.32: R28 over R29
    u3 = (1.0 + (rf3 * ron / (rf3 + ron)) / rg3, 1.0 + rf3 / rg3)
    rf, rg, rlo = _val("R5A"), _val("R4A"), _val("R6A")
    u4 = (rf / rg, (rf * (rlo + ron) / (rf + rlo + ron)) / rg)
    out = []
    for ratio in (ratio_c, ratio_ca):
        for g3 in u3:
            for g4 in u4:
                out.append((0.128 / (g3 * g4 / ratio), ratio, g3, g4))
    return sorted(out)


def test_afe_ranges():
    rs = _ranges()
    vdiv = [r[0] for r in rs]
    # eight ranges from about 40 mV/div to about 7.5 V/div, no step wider than 3.3x (digital zoom covers it)
    assert 0.035 < vdiv[0] < 0.045 and 7.0 < vdiv[-1] < 8.0, vdiv
    assert len(set(round(v, 4) for v in vdiv)) == 8
    assert max(b / a for a, b in zip(vdiv, vdiv[1:])) < 3.3, vdiv
    # divider: /3.00 with leg C alone, about /31.5 with leg A switched in
    assert abs(rs[0][1] - 3.0) < 0.01
    assert 30.0 < max(r[1] for r in rs) < 33.0
    # usable screen on every range: the input buffer takes 0.05..2.2 V and U3's output swings 0.05..3.25 V
    # around REF_MID. One range (/3, x3.32, x0.538 = 0.22 V/div) reaches U3's lower limit 0.1 div before the
    # bottom of the screen; every range keeps at least 3.8 of its 4 divisions each side of zero.
    v0 = 0.9785
    for v, ratio, g3, _ in rs:
        lo_node = max(0.05, v0 + (0.05 - v0) / g3)
        hi_node = min(2.2, v0 + (3.25 - v0) / g3)
        div_neg = (v0 - lo_node) * ratio / v
        div_pos = (hi_node - v0) * ratio / v
        assert min(div_neg, 4.0) >= 3.8 and min(div_pos, 4.0) >= 3.8, (v, div_neg, div_pos)
    # divider legs return to REF_MID, so 0 V at the tip rests exactly at mid-scale
    for ch, legc, lega in (("CH1", "R26", "U8"), ("CH2", "R26B", "U11")):
        assert design.comp(legc).pins == {"1": f"{ch}_VDIV", "2": "REF_MID"}
        assert design.pin_net(lega, "1") == f"{ch}_LEGA" and design.pin_net(lega, "2") == "REF_MID"


def test_afe_compensation_and_parts():
    for sfx in ("", "B"):
        # top capacitor: two 12 pF in series across the two 470k
        assert PARTS[design.comp(f"C32{sfx}").part].value.startswith("12pF")
        assert PARTS[design.comp(f"C35{sfx}").part].value.startswith("12pF")
        c_top = 1 / (1 / _val(f"C32{sfx}") + 1 / _val(f"C35{sfx}"))
        r_top = _val(f"R1{sfx}") + _val(f"R2{sfx}")
        # REF_MID is decoupled where leg A returns to it (else the top capacitor's current couples the channels)
        assert design.comp(f"C55{sfx}").pins == {"1": "REF_MID", "2": "AGND"} and not design.comp(f"C55{sfx}").dnp
        # leg A's capacitors set the /31.5 state's compensation. With ~6.5 pF of node stray (BAV199 ~2.8 pF, U3 input
        # ~1 pF, copper ~2.7 pF) the fitted parts must land just under the ideal, never over: the DNP pad
        # C50 can only add capacitance on the bench (2 x 100 pF was 12 % over, a slow-rising edge on +-5 V and +-29 V)
        leg = 1 / (1 / _val(f"R26{sfx}") + 1 / _val(f"R27{sfx}"))
        c_need = c_top * r_top / leg
        c_a = _val(f"C45{sfx}") + _val(f"C48{sfx}")
        c43 = 0.0 if design.comp(f"C43{sfx}").dnp else _val(f"C43{sfx}")
        c_have = c_a + c43 + 6.5e-12
        # /3 tap: leg A hangs on its open switch (5 pF off + ~1 pF copper); the trimmer can only add from there
        c_need3, c_open = c_top * r_top / _val(f"R26{sfx}"), 1 / (1 / c_a + 1 / 6.05e-12)
        assert -0.15 < (c_open + c43 + 6.5e-12) / c_need3 - 1 < 0.05, (c_open, c_need3)
        assert -0.08 < c_have / c_need - 1 <= 0.01, (c_have, c_need)
        assert design.comp(f"C50{sfx}").dnp, "tuning pad beside leg A stays DNP"
        # offset pivot: PWM x R32 / (R30 + R31 + R32) covers REF_MID with room either side
        k = _val(f"R32{sfx}") / (_val(f"R30{sfx}") + _val(f"R31{sfx}") + _val(f"R32{sfx}"))
        assert 1.9 < 3.3 * k < 2.3
    assert design.comp("CT1").dnp and design.comp("CT2").dnp
    # U4 feedback: 1 pF across the 1.5k (fitted) flattens the high-gain ranges' +1 dB peak at 30 MHz
    for c in ("C40A", "C40B"):
        assert not design.comp(c).dnp and abs(_val(c) - 1e-12) < 1e-15
    assert design.comp("D4").pins == {"1": "AGND", "2": "+3V3_ANA", "3": "CH1_VDIV"}
    assert design.comp("D4B").pins == {"1": "AGND", "2": "+3V3_ANA", "3": "CH2_VDIV"}
    assert design.pin_net("U2", "3") == "REF_MID"
    assert design.pin_net("U2", "10") == "REF_MID"
    # RP2354B ADC_AVDD: the 3.000 V reference through its own 33R filter (>= 2.97 V for full ADC spec)
    assert design.pin_net("U1", "59") == "ADC_AVDD"
    assert design.comp("R23").pins == {"1": "+3V0_REF", "2": "ADC_AVDD"}


def test_pio_and_adc_gpio_windows():
    gpios = list(design.GPIO.values())
    assert len(gpios) == len(set(gpios)), "Duplicate GPIO numbers"
    assert all(0 <= g <= 47 for g in gpios)
    # AD9288 buses sit in one 32-GPIO PIO window (GPIOBASE = 16): channel A bit-reversed on
    # GPIO16..23, channel B on GPIO32..39, clock on GPIO24
    for i in range(8):
        assert design.GPIO[f"ADCA_D{i}"] == 24 - i
        assert design.GPIO[f"ADCB_D{i}"] == 32 + i
    assert 16 <= design.GPIO["ADC_CLK"] <= 47
    # Expansion pins on 5 V tolerant GPIO0..3 (GPIO40..47 are the ADC pins and are not)
    for i in range(4):
        assert design.GPIO[f"POD_CH{i}"] == i
    # RP2354B ADC0..ADC7 are GPIO40..47
    for name in ("CH1_DC_SENSE", "VBUS_SENSE", "CH2_DC_SENSE"):
        assert 40 <= design.GPIO[name] <= 47, (name, design.GPIO[name])
    # LCD on SPI1: SCK = GPIO26, TX = GPIO27
    assert design.GPIO["LCD_SCK"] == 30 and design.GPIO["LCD_MOSI"] == 31   # SPI1 SCK / TX


def test_buttons_and_lcd_pinout():
    for sw, net in (
        ("SW1", "BTN_ASK_AI_N"),
        ("SW2", "BTN_MODE_N"),
        ("SW3", "BTN_UP_N"),
        ("SW4", "BTN_DOWN_N"),
    ):
        assert design.comp(sw).pins == {"1": net, "2": "GND", "MP": "GND"}
    j4 = design.comp("J4")
    assert j4.dnp is True
    assert j4.pins == {
        "1": "NC", "2": "NC", "3": "LCD_MOSI", "4": "LCD_SCK",
        "5": "LCD_DC", "6": "LCD_RST_N", "7": "LCD_CS_N", "8": "GND",
        "9": "NC", "10": "+3V3_DIG", "11": "GND", "12": "LCD_LEDA", "13": "GND",
    }


def test_bootsel_diode_polarity():
    """D6 (1N4148WS) cathode (pin 1) -> BTN_MODE_N, anode (pin 2) -> BOOT_KEY -> R21 -> QSPI_SS_N."""
    assert design.pin_net("D6", "1") == "BTN_MODE_N"
    assert design.pin_net("D6", "2") == "BOOT_KEY"
    assert {design.pin_net("R21", "1"), design.pin_net("R21", "2")} == {"QSPI_SS_N", "BOOT_KEY"}


def test_usb_cc_and_esd():
    # USB CC1/CC2 5.1k pulldowns
    assert {design.pin_net("R10", "1"), design.pin_net("R10", "2")} == {"USB_CC1", "GND"}
    assert {design.pin_net("R11", "1"), design.pin_net("R11", "2")} == {"USB_CC2", "GND"}
    # USB-C ESD (D1) referenced to VBUS_RAW; side pod 4-ch ESD (D2) with VP open, so a live target cannot
    # feed the unpowered pen through the steering diodes (its internal TVS still clamps)
    assert design.pin_net("D1", "5") == "VBUS_RAW"
    assert ("D2", "5") in design.NC_PINS
    assert {design.pin_net("D2", p) for p in ("1", "3", "4", "6")} == {
        "POD_CH0_RAW", "POD_CH1_RAW", "POD_CH2_RAW", "POD_CH3_RAW",
    }


def test_power_rails_have_sources_and_test_pads():
    expected_sources = {
        "+5V_VBUS": "F1",
        "+3V3_DIG": "U9",
        "+3V3_ANA": "U10",
        "+3V0_REF": "U5",
        "+1V1_CORE": "L1",
    }
    for net, src in expected_sources.items():
        refs = {r for r, _ in design.NETS[net]}
        assert src in refs, (net, src, refs)
    for tp in ("TP_5V", "TP_3V3D", "TP_3V3A", "TP_3V0R", "TP_1V1", "TP_AGND", "TP_GND2", "TP_CH1", "TP_CH2", "TP_REFM"):
        assert tp in {c.ref for c in design.COMPONENTS}, tp


def test_rs8752_and_74lvc2g66_pinouts():
    assert design.comp("U3").pins == {
        "1": "CH1_VBUF", "2": "CH1_FB", "3": "CH1_VDIV", "4": "AGND",
        "5": "CH2_VDIV", "6": "CH2_FB", "7": "CH2_VBUF", "8": "+3V3_ANA",
    }
    assert design.comp("U4").pins == {
        "1": "CH1_OUT", "2": "CH1_INV", "3": "CH1_PIVOT", "4": "AGND",
        "5": "CH2_PIVOT", "6": "CH2_INV", "7": "CH2_OUT", "8": "+3V3_ANA",
    }
    for sw, ch in (("U8", "CH1"), ("U11", "CH2")):
        assert design.comp(sw).pins == {
            "1": f"{ch}_LEGA", "2": "REF_MID", "3": f"{ch}_RNG_X1", "4": "AGND",
            "5": f"{ch}_VBUF", "6": f"{ch}_FB", "7": f"{ch}_RNG_DIV", "8": "+3V3_ANA",
        }
    # switch 2 sits across R28x: closed, U3 is a follower with a few ohms of feedback (stable at G = +1)
    for ch, rf in (("CH1", "R28"), ("CH2", "R28B")):
        assert design.comp(rf).pins == {"1": f"{ch}_VBUF", "2": f"{ch}_FB"}
    assert design.comp("U6").pins == {
        "1": "CH1_SW_LO", "2": "CH1_OUT", "3": "CH2_GAIN_LO", "4": "AGND",
        "5": "CH2_OUT", "6": "CH2_SW_LO", "7": "CH1_GAIN_LO", "8": "+3V3_ANA",
    }
