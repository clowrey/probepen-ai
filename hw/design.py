"""The circuit: every component and every connection. Single source of truth for the schematic
(gen_sch.py), the board (gen_pcb.py), the JLC files (export_jlc.py), and firmware pin checks.

Pin numbers match KiCad symbol pin numbers and footprint pad numbers. Unconnected pins use "NC".
"""
from __future__ import annotations

import re
import uuid
from dataclasses import dataclass, field

from hw.parts import PARTS

NS = uuid.UUID("a3b8d19c-4e72-4d30-9f12-7b8e5c3a1f04")
ROOT_UUID = str(uuid.uuid5(NS, "root-sheet"))


@dataclass
class Comp:
    ref: str
    part: str | None              # key into hw.parts.PARTS; None for DNP test pads / mounting holes
    pins: dict[str, str]          # pin number -> net ("NC" = intentional no-connect)
    value: str = ""
    symbol: str = ""              # override for no-part items
    footprint: str = ""
    dnp: bool = False
    block: str = ""               # mcu, power, afe, adc, logic, lcd, ui, usb
    uuid: str = field(default="")

    def __post_init__(self):
        p = PARTS.get(self.part) if self.part else None
        if p:
            self.value = self.value or p.value
            self.symbol = self.symbol or p.symbol
            self.footprint = self.footprint or p.footprint
        self.uuid = str(uuid.uuid5(NS, self.ref))

    @property
    def lcsc(self) -> str:
        return PARTS[self.part].lcsc if self.part else ""


# ---- RP2354B GPIO allocation -----------------------------------------------------------------
# U1 is placed rotated -90 deg (regulator / USB side toward the tail), so its pins 16..48 face the
# ADC. One PIO block sees 32 consecutive GPIOs (GPIOBASE = 16 covers GPIO16..47): a 2-instruction
# `in pins, 32` loop captures both AD9288 channels in one word per sample, clocked by side-set.
#   word bit   0     = GPIO16 = ADC_CLK (ENCA, an output: read back, ignored)
#   word bits  1..8  = GPIO17..24 = ADCA_D7..D0 (bit-reversed: byte A = rbit8(word >> 1))
#   word bits 16..23 = GPIO32..39 = ADCB_D0..D7
# The pin order follows the board so the two 8-bit buses reach the MCU without crossing, and each encode
# clock is the outermost lane of its own bus (ENCA beside D7A on GPIO16, ENCB beside D7B on GPIO40): the
# AD9288's ENCA / ENCB pins sit on the outer side of its data pins, so the clocks run with their data, the
# same length and without crossing it.
# RP2354B ADC0..ADC7 are GPIO40..47 (not 5 V tolerant): DC sense and VBUS sense; three buttons use
# GPIO43..45 as plain inputs (the pins on the button side of the board), the fourth GPIO5 on the north side.
# POD_CH0..3 sit on 5 V tolerant GPIO0..3, the pins facing the side header (PIO1, GPIOBASE = 0).
GPIO = {
    "POD_CH0": 0,
    "POD_CH1": 1,
    "POD_CH2": 2,
    "POD_CH3": 3,
    "BTN_ASK_AI_N": 41,    # north pin 2: a plain input, so it leaves the ADC pins to the sense lines
    "LCD_BLK_GATE_N": 6,
    "CH2_RNG_X1": 13,      # range switches U8 / U11 and the offset PWMs (GPIO5: PWM slice 2 B, GPIO11: slice 5 B)
    "CH1_OFS_PWM": 5,
    "CH2_OFS_PWM": 11,
    "CH1_RNG_DIV": 7,
    "CH1_RNG_X1": 15,
    "CH2_RNG_DIV": 12,
    "CH1_GAIN_LO": 10,    # north side, beside CH2_GAIN_LO: both go to the gain switch U6
    "CH2_GAIN_LO": 14,
    "ADC_S1": 8,
    "ADC_S2": 9,
    "ADC_CLK": 16,        # ENCA: outermost lane of the A bus
    **{f"ADCA_D{i}": 24 - i for i in range(8)},
    # LCD on the ADC-facing side, in the same top-to-bottom order as the LCD flex pads under it (CS, RST, DC,
    # SCK, MOSI), each pin skipping a neighbour: every one drops through a via just inside the pin ring
    # (as on CellKeeper) and runs a few mm west on B.Cu to its pad (hw/escapes.py)
    "LCD_CS_N": 25,
    "LCD_RST_N": 27,
    "LCD_DC": 28,
    "LCD_SCK": 30,        # SPI1 SCK
    "LCD_MOSI": 31,       # SPI1 TX

    **{f"ADCB_D{i}": 32 + i for i in range(8)},
    "ADC_CLKB": 40,       # ENCB on its own pin, outermost lane of the B bus: in phase for 2 x 75 MS/s, 180 deg
                          # apart for 150 MS/s interleaved
    "CH1_DC_SENSE": 46,   # ADC1
    "CH2_DC_SENSE": 45,   # ADC2
    "BTN_DOWN_N": 44,     # buttons: on the MCU side that faces the button edge of the board
    "BTN_UP_N": 43,
    "BTN_MODE_N": 42,
    "VBUS_SENSE": 47,     # ADC6
}

# RP2354B QFN-80 pin -> GPIO number (RP2350 Datasheet Table 1674, QFN-80 column)
RP2354B_GPIO_PIN: dict[str, int] = {
    "77": 0, "78": 1, "79": 2, "80": 3,
    "1": 4, "2": 5, "3": 6, "4": 7,
    "6": 8, "7": 9, "8": 10, "9": 11,
    "11": 12, "12": 13, "13": 14, "14": 15,
    "16": 16, "17": 17, "18": 18, "19": 19,
    "20": 20, "21": 21, "22": 22, "23": 23,
    "25": 24, "26": 25, "27": 26, "28": 27,
    "36": 28, "37": 29, "38": 30, "39": 31,
    "40": 32, "42": 33, "43": 34, "44": 35,
    "45": 36, "46": 37, "47": 38, "48": 39,
    "49": 40, "52": 41, "53": 42, "54": 43,
    "55": 44, "56": 45, "57": 46, "58": 47,
}

_GPIO_NET_NAME = {"ADC_CLK": "ADC_CLK_MCU", "ADC_CLKB": "ADC_CLKB_MCU"}
_GPIO_NET_BY_NUM = {num: _GPIO_NET_NAME.get(name, name) for name, num in GPIO.items()}


def _rp2354b_pins() -> dict[str, str]:
    """Complete 81-pin mapping for RP2354B QFN-80 (RP2350 Datasheet Section 14.8)."""
    pins: dict[str, str] = {
        "5": "+3V3_DIG",    # IOVDD
        "15": "+3V3_DIG",   # IOVDD
        "24": "+3V3_DIG",   # IOVDD
        "29": "+3V3_DIG",   # IOVDD
        "41": "+3V3_DIG",   # IOVDD
        "50": "+3V3_DIG",   # IOVDD
        "60": "+3V3_DIG",   # IOVDD
        "76": "+3V3_DIG",   # IOVDD
        "10": "+1V1_CORE",  # DVDD
        "32": "+1V1_CORE",  # DVDD
        "51": "+1V1_CORE",  # DVDD
        "30": "XIN",
        "31": "XOUT_RAW",
        "33": "NC",         # SWCLK: no debug pads in this revision (programmed over USB)
        "34": "NC",         # SWDIO
        "35": "NC",         # RUN: on-chip ~50k pull-up to IOVDD, may be left floating (RP2350 datasheet)
        "59": "ADC_AVDD",   # +3V0_REF through R23 (3.000 V >= 2.97 V min for full ADC spec)
        "61": "VREG_AVDD",
        "62": "GND",        # VREG_PGND
        "63": "VREG_LX",
        "64": "+3V3_DIG",   # VREG_VIN
        "65": "+1V1_CORE",  # VREG_FB
        "66": "USB_DM",
        "67": "USB_DP",
        "68": "+3V3_DIG",   # USB_OTP_VDD
        "69": "+3V3_DIG",   # QSPI_IOVDD (RP2354 internal flash runs at 3.3 V)
        "70": "NC",         # QSPI_SD3 (internal 2 MB flash)
        "71": "NC",         # QSPI_SCLK
        "72": "NC",         # QSPI_SD0
        "73": "NC",         # QSPI_SD2
        "74": "NC",         # QSPI_SD1
        "75": "QSPI_SS_N",  # ~QSPI_SS (BOOTSEL strap)
        "81": "GND",        # Exposed thermal/ground pad
    }
    for pin, gpio in RP2354B_GPIO_PIN.items():
        pins[pin] = _GPIO_NET_BY_NUM.get(gpio, "NC")
    return pins


def _tp(ref: str, net: str, block: str) -> Comp:
    return Comp(
        ref, None, {"1": net}, value=net,
        symbol="Connector:TestPoint",
        footprint="TestPoint:TestPoint_Pad_D1.0mm",
        dnp=True, block=block,
    )


_RPI_C0402 = "rpi:RP2350_80QFN_minimal__C_0402_1005Metric_small_pads"

C = Comp
COMPONENTS: list[Comp] = [
    # ---- USB-C, ESD, CC pulldowns, PTC fuse (usb) --------------------------------------------
    C("J1", "usbc", {
        "A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "SH": "GND",
        "A4": "VBUS_RAW", "A9": "VBUS_RAW", "B4": "VBUS_RAW", "B9": "VBUS_RAW",
        "A5": "USB_CC1", "B5": "USB_CC2",
        "A6": "USB_CONN_DP", "B6": "USB_CONN_DP",
        "A7": "USB_CONN_DM", "B7": "USB_CONN_DM",
        "A8": "NC", "B8": "NC",
    }, block="usb"),
    C("F1", "ptc_500ma", {"1": "VBUS_RAW", "2": "+5V_VBUS"}, block="usb"),
    # SRV05-4: 1=IO1, 2=VN (GND), 3=IO2, 4=IO3, 5=VP, 6=IO4
    C("D1", "srv05_4", {
        "1": "USB_CONN_DP", "2": "GND", "3": "USB_CONN_DM",
        "4": "NC", "5": "VBUS_RAW", "6": "NC",
    }, block="usb"),
    C("R10", "r_5k1_0402", {"1": "USB_CC1", "2": "GND"}, block="usb"),
    C("R11", "r_5k1_0402", {"1": "USB_CC2", "2": "GND"}, block="usb"),
    C("R12", "r_22r_0603", {"1": "USB_CONN_DP", "2": "USB_DP"}, block="usb"),
    C("R13", "r_22r_0603", {"1": "USB_CONN_DM", "2": "USB_DM"}, block="usb"),
    C("C1", "c_100n_0402", {"1": "VBUS_RAW", "2": "GND"}, block="usb"),

    # ---- Power Tree: +3V3_DIG, +3V3_ANA, +3V0_REF (power) ------------------------------------
    # RT9013-33GB SOT-23-5: 1=VIN, 2=GND, 3=EN, 4=NC/BP, 5=VOUT (Richtek DS9013-10)
    C("U9", "rt9013", {"1": "+5V_VBUS", "2": "GND", "3": "+5V_VBUS", "4": "NC", "5": "+3V3_DIG"}, block="power"),
    C("C2", "c_10u_0603", {"1": "+5V_VBUS", "2": "GND"}, block="power"),
    C("C3", "c_10u_0603", {"1": "+3V3_DIG", "2": "GND"}, block="power"),

    C("FB1", "fb_600r", {"1": "+5V_VBUS", "2": "+5V_ANA_IN"}, block="power"),
    C("U10", "rt9013", {"1": "+5V_ANA_IN", "2": "AGND", "3": "+5V_ANA_IN", "4": "NC", "5": "+3V3_ANA"}, block="power"),
    C("C4", "c_10u_0603", {"1": "+5V_ANA_IN", "2": "AGND"}, block="power"),
    C("C5", "c_10u_0603", {"1": "+3V3_ANA", "2": "AGND"}, block="power"),

    # REF3030 SOT-23-3: 1=IN, 2=OUT, 3=GND (TI SBVS032)
    C("U5", "ref3030", {"1": "+3V3_ANA", "2": "+3V0_REF", "3": "AGND"}, block="power"),
    C("C7", "c_1u_0402", {"1": "+3V0_REF", "2": "AGND"}, block="power"),

    # Star ground bridge (AGND <-> GND) and VBUS 1:2 divider for ADC2
    C("NT1", None, {"1": "AGND", "2": "GND"}, value="AGND-GND",
      symbol="Device:NetTie_2", footprint="ppa:NetTie_2_THT_P1.27mm", dnp=True, block="power"),
    C("R17", "r_100k_0402", {"1": "+5V_VBUS", "2": "VBUS_SENSE"}, block="power"),
    C("R18", "r_100k_0402", {"1": "VBUS_SENSE", "2": "GND"}, block="power"),
    C("C12", "c_100n_0402", {"1": "VBUS_SENSE", "2": "GND"}, block="power"),

    # Unplated 2.2 mm M2 mounting holes & rail test pads
    C("H1", None, {}, value="M2_NPTH", symbol="Mechanical:MountingHole",
      footprint="MountingHole:MountingHole_2.2mm_M2", dnp=True, block="power"),
    C("H2", None, {}, value="M2_NPTH", symbol="Mechanical:MountingHole",
      footprint="MountingHole:MountingHole_2.2mm_M2", dnp=True, block="power"),
    _tp("TP_5V", "+5V_VBUS", "power"),
    _tp("TP_3V3D", "+3V3_DIG", "power"),
    _tp("TP_3V3A", "+3V3_ANA", "power"),
    _tp("TP_3V0R", "+3V0_REF", "power"),
    _tp("TP_1V1", "+1V1_CORE", "power"),
    _tp("TP_AGND", "AGND", "power"),
    _tp("TP_GND2", "GND", "power"),

    # ---- MCU Core: RP2354B, decoupling, crystal, BOOTSEL, RUN, SWD (mcu) ---------------------
    C("U1", "rp2354b", _rp2354b_pins(), block="mcu"),
    # IOVDD decoupling: 4x 100nF (C14..C17) outside the bus fan-outs + C23 4.7uF at VREG_VIN; the
    # other IOVDD pins reach the +3V3 plane through vias inside the pad ring
    *[C(f"C{14 + i}", "c_100n_0402", {"1": "+3V3_DIG", "2": "GND"}, block="mcu") for i in range(4)],
    # Core buck regulator (VREG_VIN, VREG_AVDD RC filter, L1 3.3uH, +1V1_CORE caps, ADC_AVDD)
    # Laid out exactly as on the owner's CellKeeper board (hw/regulator_ck.py): Raspberry Pi's small-pad
    # 0402 and polarised 2016 inductor footprints let the parts sit against pins 61-65.
    C("C23", "c_4u7_0402", {"1": "+3V3_DIG", "2": "GND"}, footprint=_RPI_C0402, block="mcu"),
    C("R19", "r_33r_0402", {"1": "+3V3_DIG", "2": "VREG_AVDD"}, block="mcu"),
    C("C24", "c_4u7_0402", {"1": "VREG_AVDD", "2": "GND"}, footprint=_RPI_C0402, block="mcu"),
    C("L1", "l_3u3", {"1": "+1V1_CORE", "2": "VREG_LX"}, block="mcu"),
    C("C25", "c_4u7_0402", {"1": "+1V1_CORE", "2": "GND"}, footprint=_RPI_C0402, block="mcu"),
    C("C26", "c_100n_0402", {"1": "+1V1_CORE", "2": "GND"}, block="mcu"),
    C("C28", "c_100n_0402", {"1": "+1V1_CORE", "2": "GND"}, block="mcu"),
    # ADC_AVDD: the 3.000 V reference through its own 33R + 1uF/100nF filter, so the MCU's ADC
    # supply current does not ride on the front-end reference
    C("R23", "r_33r_0402", {"1": "+3V0_REF", "2": "ADC_AVDD"}, block="mcu"),
    C("C29", "c_100n_0402", {"1": "ADC_AVDD", "2": "GND"}, block="mcu"),
    C("C20", "c_1u_0402", {"1": "ADC_AVDD", "2": "GND"}, block="mcu"),

    # 12 MHz ABM8-272-T3 (the Pico 2 crystal: CL = 10 pF, ESR <= 50R) with 15 pF load caps and 1k on XOUT,
    # as in Raspberry Pi's "Hardware design with RP2350"
    C("Y1", "xtal_12m", {"1": "XIN", "2": "GND", "3": "XOUT_XTAL", "4": "GND"}, block="mcu"),
    C("R20", "r_1k_0402", {"1": "XOUT_RAW", "2": "XOUT_XTAL"}, block="mcu"),
    C("C30", "c_15p_0402", {"1": "XIN", "2": "GND"}, block="mcu"),
    C("C31", "c_15p_0402", {"1": "XOUT_XTAL", "2": "GND"}, block="mcu"),

    # BOOTSEL (hold MODE while plugging USB-C), RUN pull-up, SWD test pads
    C("R21", "r_1k_0402", {"1": "QSPI_SS_N", "2": "BOOT_KEY"}, block="mcu"),
    C("D6", "d_1n4148ws", {"1": "BTN_MODE_N", "2": "BOOT_KEY"}, block="mcu"),  # 1=K, 2=A
    _tp("TP_BOOT", "BOOT_KEY", "mcu"),
    # No SWD / RUN test pads in this revision: the MCU is programmed over USB (BOOT_KEY), and the pads had no room
    # on the MCU's nose side beside the crystal and the LCD lines. SWCLK / SWDIO stay unconnected (internal pulls).
    _tp("TP_GND1", "GND", "mcu"),

    # ---- Analog Front End: Dual-Channel Single-Supply 2-Gain (CH1 & CH2) + 1.000 V Ref (afe) -
    # Nose: three R100-2S pogo-probe sleeves (CH1, ground, CH2) soldered along 14x2.8 mm F/B pads; P100 probes and a
    # ground lead plug into them. DNP: hand-soldered (accessories.csv), not stocked by LCSC/JLC
    C("J5", "probe_holders_r100", {"1": "CH1_TIP", "2": "AGND", "3": "CH2_TIP"}, dnp=True, block="afe"),

    # Shared mid-scale reference. REF_SET = 3.000 * 1k / (2k + 33R + 33R + 1k) = 0.9785 V, filtered by C36.
    # U7A buffers it: REF_MID_DRV takes the milliamp loads (CH2's U3 gain resistor R29B), and 22R
    # into the decoupled REF_MID node feeds everything that only needs microamps (the divider legs, the ADC
    # ~AINx pins). The divider legs return to REF_MID, so 0 V at the tip rests at mid-scale by construction,
    # and a DC input on one channel no longer moves the other channel's reference.
    C("R7", "r_2k_0402", {"1": "+3V0_REF", "2": "REF_T1"}, block="afe"),
    C("R7B", "r_33r_0402", {"1": "REF_T1", "2": "REF_T2"}, block="afe"),
    C("R7C", "r_33r_0402", {"1": "REF_T2", "2": "REF_SET"}, block="afe"),
    C("R8", "r_1k_0402", {"1": "REF_SET", "2": "AGND"}, block="afe"),
    C("C36", "c_1u_0402", {"1": "REF_SET", "2": "AGND"}, block="afe"),
    C("U7", "rs8752", {
        "1": "REF_MID_DRV", "2": "REF_MID_DRV", "3": "REF_SET", "4": "AGND",
        "5": "REF_MID", "6": "REFBUF_B", "7": "REFBUF_B", "8": "+3V3_ANA",   # B half: CH1's own gain-resistor return
    }, block="afe"),
    C("C38", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="afe"),
    C("R33", "r_22r_0402", {"1": "REF_MID_DRV", "2": "REF_MID"}, block="afe"),   # isolates U7A from the 200 nF
    C("C37A", "c_100n_0402", {"1": "REF_MID", "2": "AGND"}, block="adc"),
    C("C37B", "c_100n_0402", {"1": "REF_MID", "2": "AGND"}, block="adc"),

    # CH1: 940k top (2 x 470k, compensated by 2 x 12 pF in series = 6 pF) over two bottom legs to REF_MID:
    #   leg C, always on:            470k || node strays (~12 pF)  -> /3.00
    #   leg A, switched in by U8:    33k  || 100 + 68 pF (+ DNP pad) -> /31.5 with leg C
    C("R1", "r_470k_0805", {"1": "CH1_TIP", "2": "CH1_HV_MID"}, block="afe"),
    C("R2", "r_470k_0805", {"1": "CH1_HV_MID", "2": "CH1_VDIV"}, block="afe"),
    C("C32", "c_12p_0402", {"1": "CH1_TIP", "2": "CH1_HV_MID"}, block="afe"),
    C("C35", "c_12p_0402", {"1": "CH1_HV_MID", "2": "CH1_VDIV"}, block="afe"),
    C("R26", "r_470k_0805", {"1": "CH1_VDIV", "2": "REF_MID"}, block="afe"),
    # The /3.00 tap needs 12 pF at this node and the strays alone give it (open-switch leg A ~5.8 pF, BAV199 ~2.8, copper
    # ~2.7, U3 ~1): C43 stays empty, or it is over-compensated and the trimmer, which only adds, cannot correct it.
    C("C43", "c_2p2_0402", {"1": "CH1_VDIV", "2": "AGND"}, dnp=True, block="afe"),
    C("CT1", None, {"1": "CH1_VDIV", "2": "AGND"}, value="2-10pF DNP",
      symbol="Device:C_Trim", footprint="ppa:C_Trimmer_Knowles_JZ100_4.5x3.2mm",
      dnp=True, block="afe"),
    C("R27", "r_33k_0402", {"1": "CH1_VDIV", "2": "CH1_LEGA"}, block="afe"),
    C("C45", "c_100p_0402", {"1": "CH1_VDIV", "2": "CH1_LEGA"}, block="afe"),
    # Leg A needs 6 pF x 940k / 30.8k = 183 pF in all; 100 + 68 pF plus ~6.5 pF of node strays (BAV199, U3 input,
    # copper) is ~175 pF, 4 to 5 % under, so the DNP pad trims it up on the bench (2 x 100 pF over-compensated by 12 %).
    C("C48", "c_68p_0402", {"1": "CH1_VDIV", "2": "CH1_LEGA"}, block="afe"),
    C("C50", "c_22p_0402", {"1": "CH1_VDIV", "2": "CH1_LEGA"}, dnp=True, block="afe"),  # bench tuning pad
    C("D4", "bav199", {"1": "AGND", "2": "+3V3_ANA", "3": "CH1_VDIV"}, block="afe"),
    # U3 gain: Rf R28 over Rg R29 (to REFBUF_B, U7B) = 1 + 510/220 = x3.32 with U8's switch 2 open. With it closed
    # (CH1_RNG_X1 high) the switch shorts R28: Rf = Ron (6..15R) || 510R, x1.04, and U3 runs as a follower with a
    # few ohms of feedback, as RS8752 is characterised at G = +1 (RF = 24R). A 510R follower feedback resistor with the
    # several pF on -IN peaked by 5 to 13 dB at 30-70 MHz.
    C("R28", "r_510r_0402", {"1": "CH1_VBUF", "2": "CH1_FB"}, block="afe"),
    C("R29", "r_220r_0402", {"1": "CH1_FB", "2": "REFBUF_B"}, block="afe"),
    # offset: CH1_OFS_PWM (12-bit PWM at 36.6 kHz) -> 10k / 100n -> 1k -> pivot (20k to AGND, 100n): U4's
    # non-inverting pivot runs 0..2.1 V (REF_MID at ~46 % duty), so a DC level can be centred on any range
    C("R30", "r_10k_0402", {"1": "CH1_OFS_PWM", "2": "CH1_OFS1"}, block="afe"),
    C("C51", "c_100n_0402", {"1": "CH1_OFS1", "2": "AGND"}, block="afe"),
    C("R31", "r_1k_0402", {"1": "CH1_OFS1", "2": "CH1_PIVOT"}, block="afe"),
    C("R32", "r_20k_0402", {"1": "CH1_PIVOT", "2": "AGND"}, block="afe"),
    C("C53", "c_100n_0402", {"1": "CH1_PIVOT", "2": "AGND"}, block="afe"),
    # U8: range switches (74LVC2G66): switch 1 puts leg A on REF_MID, switch 2 shorts R28 (U3 at x1)
    C("U8", "lvc2g66", {
        "1": "CH1_LEGA", "2": "REF_MID", "3": "CH1_RNG_X1", "4": "AGND",
        "5": "CH1_VBUF", "6": "CH1_FB", "7": "CH1_RNG_DIV", "8": "+3V3_ANA",
    }, block="afe"),
    C("C54", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="afe"),
    # REF_MID decoupling at leg A's foot: the 6 pF top capacitor drives up to tens of mA into it on a fast edge. With only
    # the ADC's capacitors, 30-40 mm of shared track away, that reached the other channel (modelled 35 LSB at 30 MHz).
    C("C55", "c_100n_0402", {"1": "REF_MID", "2": "AGND"}, block="afe"),

    # CH2: 940k top (2 x 470k, compensated by 2 x 12 pF in series = 6 pF) over two bottom legs to REF_MID:
    #   leg C, always on:            470k || node strays (~12 pF)  -> /3.00
    #   leg A, switched in by U11:    33k  || 100 + 68 pF (+ DNP pad) -> /31.5 with leg C
    C("R1B", "r_470k_0805", {"1": "CH2_TIP", "2": "CH2_HV_MID"}, block="afe"),
    C("R2B", "r_470k_0805", {"1": "CH2_HV_MID", "2": "CH2_VDIV"}, block="afe"),
    C("C32B", "c_12p_0402", {"1": "CH2_TIP", "2": "CH2_HV_MID"}, block="afe"),
    C("C35B", "c_12p_0402", {"1": "CH2_HV_MID", "2": "CH2_VDIV"}, block="afe"),
    C("R26B", "r_470k_0805", {"1": "CH2_VDIV", "2": "REF_MID"}, block="afe"),
    # The /3.00 tap needs 12 pF at this node and the strays alone give it (open-switch leg A ~5.8 pF, BAV199 ~2.8, copper
    # ~2.7, U3 ~1): C43B stays empty, or it is over-compensated and the trimmer, which only adds, cannot correct it.
    C("C43B", "c_2p2_0402", {"1": "CH2_VDIV", "2": "AGND"}, dnp=True, block="afe"),
    C("CT2", None, {"1": "CH2_VDIV", "2": "AGND"}, value="2-10pF DNP",
      symbol="Device:C_Trim", footprint="ppa:C_Trimmer_Knowles_JZ100_4.5x3.2mm",
      dnp=True, block="afe"),
    C("R27B", "r_33k_0402", {"1": "CH2_VDIV", "2": "CH2_LEGA"}, block="afe"),
    C("C45B", "c_100p_0402", {"1": "CH2_VDIV", "2": "CH2_LEGA"}, block="afe"),
    # Leg A needs 6 pF x 940k / 30.8k = 183 pF in all; 100 + 68 pF plus ~6.5 pF of node strays (BAV199, U3 input,
    # copper) is ~175 pF, 4 to 5 % under, so the DNP pad trims it up on the bench (2 x 100 pF over-compensated by 12 %).
    C("C48B", "c_68p_0402", {"1": "CH2_VDIV", "2": "CH2_LEGA"}, block="afe"),
    C("C50B", "c_22p_0402", {"1": "CH2_VDIV", "2": "CH2_LEGA"}, dnp=True, block="afe"),  # bench tuning pad
    C("D4B", "bav199", {"1": "AGND", "2": "+3V3_ANA", "3": "CH2_VDIV"}, block="afe"),
    # U3 gain: Rf R28B over Rg R29B (to REF_MID_DRV, U7A) = 1 + 510/220 = x3.32 with U11's switch 2 open. With it closed
    # (CH2_RNG_X1 high) the switch shorts R28B: Rf = Ron (6..15R) || 510R, x1.04, and U3 runs as a follower with a
    # few ohms of feedback, as RS8752 is characterised at G = +1 (RF = 24R). A 510R follower feedback resistor with the
    # several pF on -IN peaked by 5 to 13 dB at 30-70 MHz.
    C("R28B", "r_510r_0402", {"1": "CH2_VBUF", "2": "CH2_FB"}, block="afe"),
    C("R29B", "r_220r_0402", {"1": "CH2_FB", "2": "REF_MID_DRV"}, block="afe"),
    # offset: CH2_OFS_PWM (12-bit PWM at 36.6 kHz) -> 10k / 100n -> 1k -> pivot (20k to AGND, 100n): U4's
    # non-inverting pivot runs 0..2.1 V (REF_MID at ~46 % duty), so a DC level can be centred on any range
    C("R30B", "r_10k_0402", {"1": "CH2_OFS_PWM", "2": "CH2_OFS1"}, block="afe"),
    C("C51B", "c_100n_0402", {"1": "CH2_OFS1", "2": "AGND"}, block="afe"),
    C("R31B", "r_1k_0402", {"1": "CH2_OFS1", "2": "CH2_PIVOT"}, block="afe"),
    C("R32B", "r_20k_0402", {"1": "CH2_PIVOT", "2": "AGND"}, block="afe"),
    C("C53B", "c_100n_0402", {"1": "CH2_PIVOT", "2": "AGND"}, block="afe"),
    # U11: range switches (74LVC2G66): switch 1 puts leg A on REF_MID, switch 2 shorts R28B (U3 at x1)
    C("U11", "lvc2g66", {
        "1": "CH2_LEGA", "2": "REF_MID", "3": "CH2_RNG_X1", "4": "AGND",
        "5": "CH2_VBUF", "6": "CH2_FB", "7": "CH2_RNG_DIV", "8": "+3V3_ANA",
    }, block="afe"),
    C("C54B", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="afe"),
    # REF_MID decoupling at leg A's foot: the 6 pF top capacitor drives up to tens of mA into it on a fast edge. With only
    # the ADC's capacitors, 30-40 mm of shared track away, that reached the other channel (modelled 35 LSB at 30 MHz).
    C("C55B", "c_100n_0402", {"1": "REF_MID", "2": "AGND"}, block="afe"),

    # U3: Shared Dual RS8752XM 250 MHz input buffer, x1.04 or x3.32 (A=CH1, B=CH2)
    C("U3", "rs8752", {
        "1": "CH1_VBUF", "2": "CH1_FB", "3": "CH1_VDIV", "4": "AGND",
        "5": "CH2_VDIV", "6": "CH2_FB", "7": "CH2_VBUF", "8": "+3V3_ANA",
    }, block="afe"),
    C("C34", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="afe"),

    # U4: Shared Dual RS8752XM inverting 2-gain PGA around REF_MID + U6 74LVC2G66DP gain switch
    # High gain (switch off): Rf = 1.5k / Rg = 510R = 2.941x          -> +/-5.0 V at the tip
    # Low gain  (switch on):  Rf = 1.5k || (330R + 6R) = 274R, 0.538x -> +/-27 V at the tip
    # Its non-inverting input is the channel's offset pivot (CHx_PIVOT), REF_MID when the offset is zero.
    # Eight ranges: divider /3.00 or /31.5, U3 x1.04 or x3.32, U4 x2.94 or x0.538 (the firmware uses /31.5, x1.04
    # and both U4 gains so far: firmware/src/afe_cal.c).
    C("U4", "rs8752", {
        "1": "CH1_OUT", "2": "CH1_INV", "3": "CH1_PIVOT", "4": "AGND",
        "5": "CH2_PIVOT", "6": "CH2_INV", "7": "CH2_OUT", "8": "+3V3_ANA",
    }, block="afe"),
    C("C39", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="afe"),

    C("R4A", "r_510r_0402", {"1": "CH1_VBUF", "2": "CH1_INV"}, block="afe"),
    C("R5A", "r_1k5_0402", {"1": "CH1_INV", "2": "CH1_OUT"}, block="afe"),
    C("C40A", "c_1p_0402", {"1": "CH1_INV", "2": "CH1_OUT"}, block="afe"),   # 1 pF: flattens the high-gain ranges
    C("R6A", "r_330r_0402", {"1": "CH1_INV", "2": "CH1_SW_LO"}, block="afe"),
    C("R24", "r_10k_0402", {"1": "CH1_OUT", "2": "CH1_DC_SENSE"}, block="afe"),
    C("C41", "c_10n_0402", {"1": "CH1_DC_SENSE", "2": "AGND"}, block="afe"),  # beside R24, on the analog ground island
    _tp("TP_CH1", "CH1_OUT", "afe"),

    C("R4B", "r_510r_0402", {"1": "CH2_VBUF", "2": "CH2_INV"}, block="afe"),
    C("R5B", "r_1k5_0402", {"1": "CH2_INV", "2": "CH2_OUT"}, block="afe"),
    C("C40B", "c_1p_0402", {"1": "CH2_INV", "2": "CH2_OUT"}, block="afe"),   # 1 pF: flattens the high-gain ranges
    C("R6B", "r_330r_0402", {"1": "CH2_INV", "2": "CH2_SW_LO"}, block="afe"),
    C("R24B", "r_10k_0402", {"1": "CH2_OUT", "2": "CH2_DC_SENSE"}, block="afe"),
    C("C41B", "c_10n_0402", {"1": "CH2_DC_SENSE", "2": "GND"}, block="afe"),   # beside R24B
    _tp("TP_CH2", "CH2_OUT", "afe"),
    _tp("TP_REFM", "REF_MID", "afe"),

    # U6: Nexperia 74LVC2G66DP dual independent SPST gain switch (1E=pin7 CH1, 2E=pin3 CH2).
    # The switches are bilateral, so Y/Z are assigned to suit the layout (the OUT pin is the one nearer U4).
    C("U6", "lvc2g66", {
        "1": "CH1_SW_LO", "2": "CH1_OUT", "3": "CH2_GAIN_LO", "4": "AGND",
        "5": "CH2_OUT", "6": "CH2_SW_LO", "7": "CH1_GAIN_LO", "8": "+3V3_ANA",
    }, block="afe"),

    # ---- Dual High-Speed ADC: AD9288BSTZ-80 / MXT2088 LQFP-48 DNP (user hand-solder) (adc) -
    C("R25A", "r_49r9_0402", {"1": "CH1_OUT", "2": "ADCA_INP"}, block="adc"),
    C("C42", "c_22p_0402", {"1": "ADCA_INP", "2": "AGND"}, block="adc"),  # 49.9R x 22pF = 145 MHz: kickback isolation, not a filter
    C("R25B", "r_49r9_0402", {"1": "CH2_OUT", "2": "ADCB_INP"}, block="adc"),
    C("C42B", "c_22p_0402", {"1": "ADCB_INP", "2": "AGND"}, block="adc"),
    C("U2", None, {
        "1": "AGND",      # GND (analog side)
        "2": "ADCA_INP",  # AINA
        "3": "REF_MID",  # ~AINA (single-ended mid-scale reference)
        "4": "AGND",      # DFS (0 = offset binary)
        "5": "ADC_VREF",  # REFINA
        "6": "ADC_VREF",  # REFOUT (1.25 V internal ref -> REFINA/REFINB = 1.024 Vpp diff span)
        "7": "ADC_VREF",  # REFINB
        "8": "ADC_S1",    # S1
        "9": "ADC_S2",    # S2
        "10": "REF_MID", # ~AINB (single-ended mid-scale reference)
        "11": "ADCB_INP", # AINB
        "12": "AGND",     # GND (analog side)
        "13": "+3V3_ANA", # VD
        "14": "ADC_ENCB", # ENCB
        "15": "+3V3_DIG", # VDD
        "16": "GND",      # GND (digital side)
        "17": "ADCB_D7",  # D7B (MSB)
        "18": "ADCB_D6",  # D6B
        "19": "ADCB_D5",  # D5B
        "20": "ADCB_D4",  # D4B
        "21": "ADCB_D3",  # D3B
        "22": "ADCB_D2",  # D2B
        "23": "ADCB_D1",  # D1B
        "24": "ADCB_D0",  # D0B (LSB)
        "25": "NC",
        "26": "NC",
        "27": "GND",      # GND
        "28": "+3V3_DIG", # VDD
        "29": "AGND",     # GND (near VD)
        "30": "+3V3_ANA", # VD
        "31": "+3V3_ANA", # VD
        "32": "AGND",     # GND (near VD)
        "33": "+3V3_DIG", # VDD
        "34": "GND",      # GND
        "35": "NC",
        "36": "NC",
        "37": "ADCA_D0",  # D0A (LSB)
        "38": "ADCA_D1",  # D1A
        "39": "ADCA_D2",  # D2A
        "40": "ADCA_D3",  # D3A
        "41": "ADCA_D4",  # D4A
        "42": "ADCA_D5",  # D5A
        "43": "ADCA_D6",  # D6A
        "44": "ADCA_D7",  # D7A (MSB)
        "45": "GND",      # GND
        "46": "+3V3_DIG", # VDD
        "47": "ADC_ENCA", # ENCA
        "48": "+3V3_ANA", # VD
    }, value="AD9288BSTZ-80 DNP", symbol="ppa:AD9288", footprint="Package_QFP:LQFP-48_7x7mm_P0.5mm",
      dnp=True, block="adc"),
    # Direct 16-bit data bus to RP2354B over L2 GND plane; R36A/R36B damp the two encode clocks. ENCB has its
    # own MCU pin (GPIO28), so the firmware can clock channel B in phase or 180 deg out of phase (interleaved)
    C("R36A", "r_33r_0402", {"1": "ADC_CLK_MCU", "2": "ADC_ENCA"}, block="adc"),
    C("R36B", "r_33r_0402", {"1": "ADC_CLKB_MCU", "2": "ADC_ENCB"}, block="adc"),
    # AD9288 reference & consolidated supply decoupling (4-layer power/ground planes)
    C("C44", "c_1u_0402", {"1": "ADC_VREF", "2": "AGND"}, block="adc"),
    C("C46", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="adc"),
    C("C47", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="adc"),
    C("C49", "c_100n_0402", {"1": "+3V3_ANA", "2": "AGND"}, block="adc"),
    C("C52A", "c_100n_0402", {"1": "+3V3_DIG", "2": "GND"}, block="adc"),
    C("C52B", "c_100n_0402", {"1": "+3V3_DIG", "2": "GND"}, block="adc"),
    C("C52C", "c_100n_0402", {"1": "+3V3_DIG", "2": "GND"}, block="adc"),

    # ---- 6-Pin Bidirectional GPIO Expansion Header (logic) ----------------------------------
    # JST-SH 6P + shared PTC + 1k + SRV05-4 (VP open) to 5V-tolerant GPIO0..3
    C("J3", "jst_sh6", {
        "1": "GND", "2": "+3V3_POD",
        "3": "POD_CH0_RAW", "4": "POD_CH1_RAW", "5": "POD_CH2_RAW", "6": "POD_CH3_RAW",
        "MP": "GND",
    }, block="logic"),
    C("F2", "ptc_500ma", {"1": "+3V3_DIG", "2": "+3V3_POD"}, block="logic"),
    C("C56", "c_100n_0402", {"1": "+3V3_POD", "2": "GND"}, block="logic"),
    # 1k: limits the current into GPIO0..3 when a pod line is driven while the pen is unpowered (the pins are
    # 5 V tolerant only with IOVDD up)
    *[C(f"R{43 + i}", "r_1k_0402", {"1": f"POD_CH{i}_RAW", "2": f"POD_CH{i}"}, block="logic") for i in range(4)],
    C("D2", "srv05_4", {
        "1": "POD_CH1_RAW", "2": "GND", "3": "POD_CH0_RAW",
        "4": "POD_CH2_RAW", "5": "NC", "6": "POD_CH3_RAW",
    }, block="logic"),   # VP open: the internal TVS still clamps; tied to VBUS it fed a live target into the pen

    # ---- LCD: 1.14"/0.96" 13P 0.70 mm Solder FPC on B.Cu + AO3401A high-side backlight (lcd) -
    # AO3401A SOT-23: 1=G, 2=S, 3=D
    C("Q1", "ao3401a", {"1": "LCD_BLK_GATE_N", "2": "+3V3_DIG", "3": "LCD_BLK_SW"}, block="lcd"),
    C("R47", "r_47k_0402", {"1": "+3V3_DIG", "2": "LCD_BLK_GATE_N"}, block="lcd"),
    C("R48", "r_33r_0603", {"1": "LCD_BLK_SW", "2": "LCD_LEDA"}, block="lcd"),
    C("J4", None, {
        "1": "NC", "2": "NC", "3": "LCD_MOSI", "4": "LCD_SCK",
        "5": "LCD_DC", "6": "LCD_RST_N", "7": "LCD_CS_N", "8": "GND",
        "9": "NC", "10": "+3V3_DIG", "11": "GND", "12": "LCD_LEDA", "13": "GND",
    }, value="LCD_13P_0.7mm", symbol="Connector_Generic:Conn_01x13",
      footprint="ppa:LCD_FPC_13P_P0.70mm_Solder", dnp=True, block="lcd"),
    C("C58", "c_1u_0402", {"1": "+3V3_DIG", "2": "GND"}, block="lcd"),

    # ---- User Interface: 4x side buttons + 2x front XL-3806UWC worklight LEDs (ui) --------
    C("SW1", "button", {"1": "BTN_ASK_AI_N", "2": "GND", "MP": "GND"}, value="ASK_AI", block="ui"),
    C("SW2", "button", {"1": "BTN_MODE_N", "2": "GND", "MP": "GND"}, value="MODE", block="ui"),
    C("SW3", "button", {"1": "BTN_UP_N", "2": "GND", "MP": "GND"}, value="UP", block="ui"),
    C("SW4", "button", {"1": "BTN_DOWN_N", "2": "GND", "MP": "GND"}, value="DOWN", block="ui"),
    # Always-on DC white worklight LEDs on B.Cu nose tip (220R ~8-9 mA each; DNP hand-solder).
    # They are fed from the filtered analog 5 V and return to AGND: a constant current, so no
    # digital supply or ground has to run under the high-impedance input section.
    C("R51A", "r_220r_0402", {"1": "+5V_ANA_IN", "2": "LED1_A"}, block="ui"),
    C("R51B", "r_220r_0402", {"1": "+5V_ANA_IN", "2": "LED2_A"}, block="ui"),
    C("LED1", None, {"1": "AGND", "2": "LED1_A"}, value="XL-3806UWC DNP",
      symbol="Device:LED", footprint="ppa:LED_Side_XL3806_3.8x1.0mm", dnp=True, block="ui"),
    C("LED2", None, {"1": "AGND", "2": "LED2_A"}, value="XL-3806UWC DNP",
      symbol="Device:LED", footprint="ppa:LED_Side_XL3806_3.8x1.0mm", dnp=True, block="ui"),
]


def _sort_key(c: Comp) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z]+)(\d+)([A-Za-z]*)$", c.ref)
    if m:
        return (m.group(1), int(m.group(2)), m.group(3))
    return (c.ref, 0, c.ref)


COMPONENTS.sort(key=_sort_key)
_BY_REF = {c.ref: c for c in COMPONENTS}


def comp(ref: str) -> Comp:
    return _BY_REF[ref]


def pin_net(ref: str, pin: str) -> str:
    return _BY_REF[ref].pins[pin]


NETS: dict[str, list[tuple[str, str]]] = {}
NC_PINS: list[tuple[str, str]] = []
for _c in COMPONENTS:
    for _p, _n in _c.pins.items():
        if _n == "NC":
            NC_PINS.append((_c.ref, _p))
        else:
            NETS.setdefault(_n, []).append((_c.ref, _p))

NETCLASS: dict[str, str] = {}
for _n in NETS:
    if _n in (
        "VBUS_RAW", "+5V_VBUS", "+5V_ANA_IN", "+3V3_DIG", "+3V3_ANA", "+3V3_POD",
        "+3V0_REF", "+1V1_CORE", "VREG_AVDD", "VREG_LX", "ADC_AVDD",
        "GND", "AGND",
    ):
        NETCLASS[_n] = "POWER"
    elif _n in ("USB_CONN_DP", "USB_CONN_DM", "USB_DP", "USB_DM"):
        NETCLASS[_n] = "USB"
    elif _n in (
        "CH1_TIP", "CH1_HV_MID", "CH1_VDIV", "CH1_VBUF", "CH1_INV", "CH1_OUT", "CH1_SW_LO",
        "CH1_DC_SENSE", "ADCA_INP",
        "CH2_TIP", "CH2_HV_MID", "CH2_VDIV", "CH2_VBUF", "CH2_INV", "CH2_OUT", "CH2_SW_LO",
        "CH2_DC_SENSE", "ADCB_INP",
        "REF_MID", "REF_T1", "REF_T2", "ADC_VREF",
    ):
        NETCLASS[_n] = "ANALOG"
    elif _n.startswith(("ADCA_D", "ADCB_D", "ADC_CLK", "ADC_ENC")) or _n in ("LCD_SCK", "LCD_MOSI"):
        NETCLASS[_n] = "HIGHSPEED"
    else:
        NETCLASS[_n] = "LV"
