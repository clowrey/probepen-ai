"""Write hw/probepen_ai.kicad_pcb (125 x 17.6 mm S-curve tapered outline, 4-layer stackup,
placement, rules, zones) and hw/out/board_features.json from hw/design.py and hardware/pcb_datum.py.

Routing & placement rule: before routing traces, always check and optimize component rotations and
non-fixed support placement for direct signal flow (only nose J5/LEDs and tail USB-C J1 stay fixed).

Run with KiCad's Python after hw/gen_sch.py:
    kicad-python hw/gen_pcb.py

Coordinates in PLACE: mm relative to board datum (origin nose-tip center, +X toward USB-C tail,
Y centered -7.0..+7.0 nose tapering via smooth C1 S-curve x=18..28 to -8.80..+8.80 body, Y-down in KiCad).
On the KiCad page the board sits shifted by (OX, OY).
hw/out/board_features.json converts to right-handed CAD coordinates (origin nose-tip center, Y-up).
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from hardware.pcb_datum import PCB as DATUM, half_width_at, point_in_pcb, scurve_params  # noqa: E402
from hw import design  # noqa: E402
from hw import rails, regulator_ck  # noqa: E402
from hw.parts import PARTS  # noqa: E402

PCB_FILE = HERE / "probepen_ai.kicad_pcb"
DRU_FILE = HERE / "probepen_ai.kicad_dru"
FEATURES_FILE = HERE / "out" / "board_features.json"

_DEFAULT_FP_DIRS = (
    Path("/usr/share/kicad/footprints"),
    Path.home() / ".local" / "share" / "kicad" / "10.0" / "footprints",
)


def _find_kicad_fp() -> Path:
    env = os.environ.get("KICAD_FOOTPRINT_DIR")
    if env:
        return Path(env)
    for d in _DEFAULT_FP_DIRS:
        if d.is_dir():
            return d
    return _DEFAULT_FP_DIRS[-1]


KICAD_FP = _find_kicad_fp()
LOCAL_FP = HERE / "lib" / "ppa.pretty"

# Board mechanical envelope (from hardware/pcb_datum.py)
L = float(DATUM["length"])            # 125.0 mm (X: 0 .. 125)
W_NOSE = float(DATUM["nose_width"])   # 14.0 mm  (X: 0 .. 18)
HN_Y = W_NOSE / 2.0                   # 7.0 mm
TX0, TX1 = (float(v) for v in DATUM["taper_x"])  # 18.0 .. 28.0
W = float(DATUM["width"])             # 17.60 mm (X: 28 .. 125, exact 1.14" LCD glass width)
HW_Y = W / 2.0                        # 8.80 mm
THK = float(DATUM["thickness"])       # 1.6 mm
R_NOSE = float(DATUM["nose_radius"])  # 2.0 mm
R_TAIL = float(DATUM["tail_radius"])  # 2.0 mm

# KiCad drawing-sheet origin for datum (0, 0)
OX, OY = 20.0, 50.0

ISL_NOTCH_X, ISL_NOTCH_Y = float(DATUM["ad9288_xy"][0]) - 5.8, -4.4   # AGND island notch north of the ADC (straddled by NT1)
AFE_X0, AFE_X1 = DATUM["afe_cutout_x"]
AFE_Y0, AFE_Y1 = DATUM["afe_cutout_y"]
LCD_X0, LCD_X1 = DATUM["lcd_glass_x"]

MM = pcbnew.FromMM


def P(x: float, y: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def to_features(x: float, y: float) -> tuple[float, float]:
    """KiCad datum (x right, y down) -> right-handed CAD datum (x right, y up)."""
    return round(x, 3), round(-y, 3)


def NET(name: str) -> str:
    return "/" + name


# ----------------------------------------------------------------------------------------------
# Component placement: ref -> (x, y, rot_deg) on F.Cu, or (x, y, rot_deg, "B") for B.Cu
# All populated SMT parts stay on F.Cu (single-sided JLCPCB assembly); no PCB mounting holes.
# J4 (13P solder-on LCD FPC landing), CT1 (optional DNP compensation trimmer), and digital TP_*
# sit on B.Cu cleanly separated from the LCD glass/FPC, while analog TP_* sit on F.Cu.
# ----------------------------------------------------------------------------------------------
def _jst_kicad_xy() -> tuple[float, float]:
    sx, sy_cad = DATUM["side_jst_xy"]
    return sx, -sy_cad  # CAD Y-up (+5.4) -> KiCad Y-down (-5.4)


PLACE: dict[str, tuple] = {
    # ---- Nose (x = 0..31): 3-in-1 terminal, worklight LEDs, HV dividers and their shunt parts
    "J5":   (*DATUM["nose_term_xy"], 0),
    "LED1": (*DATUM["led_top_xy"], 270, "B"),
    "LED2": (*DATUM["led_bot_xy"], 270, "B"),
    "R1":   (19.3, -2.4, 0),
    "R2":   (23.0, -2.4, 0),
    "C32":  (19.3, -4.1, 0),
    "C35":  (23.0, -4.1, 0),
    "D4":   (29.3, -4.4, 0),
    "R1B":  (19.3, 2.4, 0),
    "R2B":  (23.0, 2.4, 0),
    "C32B": (19.3, 4.1, 0),
    "C35B": (23.0, 4.1, 0),
    "D4B":  (29.3, 4.4, 0),
    "CT1":  (21.2, -3.5, 0, "B"),
    "CT2":  (21.2, 3.5, 0, "B"),
    "H1":   (*DATUM["mount_hole_front_xy"], 0),

    # ---- Input buffer (x = 33): U3 turned so both inputs face the nose and both outputs the tail
    "U3":   (33.6, 0.0, 270),
    "C34":  (36.45, 2.20, 0),

    # ---- Analog supply and reference (x = 36..60, north strip; buttons own the south strip) ----
    "R51A": (40.70, -7.60, 180),
    "R51B": (38.65, -7.55, 180),
    "FB1":  (43.35, -7.55, 180),
    "C4":   (45.75, -6.45, 270),
    "U10":  (49.10, -5.90, 0),
    "C5":   (53.45, -7.65, 0),
    "U5": (41.70, -0.80, 180),
    "C7": (44.45, -1.10, 270),
    "R7": (51.60, 0.60, 0),
    "R7B": (53.10, -1.35, 90),
    "R7C": (53.15, -4.15, 180),
    "R8": (46.15, 1.15, 270),
    "C36": (47.75, 0.60, 0),

    "SW1":  (*DATUM["btn_ask_ai_xy"], 0),
    "SW2":  (*DATUM["btn_mode_xy"], 0),
    "SW3":  (*DATUM["btn_up_xy"], 0),
    "SW4":  (*DATUM["btn_down_xy"], 0),

    "TP_3V3A": (32.40, -4.45, 180),
    "TP_AGND": (32.40, -7.25, 180),
    "TP_3V0R": (29.60, 5.90, 0, "B"),
    "TP_REFM": (29.60, -5.90, 0, "B"),
    "TP_CH1": (62.20, -4.70, 270),
    "TP_CH2": (47.00, 5.45, 0),

    # ---- Gain stage (x = 63..72): U4 + U6 turned like U3, feedback parts stacked on the pins ----
    # analog front end additions (docs/analog-frontend-review.md): range switches U8 / U11, the REF_MID
    # buffer U7, divider legs, U3 gain resistors and the offset networks; placed by courtyard search
    "U8": (41.30, -4.70, 0),
    "U11": (41.30, 2.95, 0),
    "R26": (26.20, -4.20, 90),
    "C43": (26.20, -6.40, 0),
    "R28": (35.25, -3.85, 180),
    "R29": (36.85, -3.85, 270),
    "R27": (34.55, -7.15, 270),
    "C45": (35.70, -7.10, 270),
    "C48": (34.90, -5.55, 0),
    "C50": (36.85, -6.90, 270),
    "C54": (44.95, -3.20, 270),
    "C55": (37.85, -4.70, 270),   # REF_MID runs through its pad 1 to U8.2
    "R26B": (26.20, 4.20, 90),
    "C43B": (26.20, 6.40, 0),
    "R28B": (35.25, 3.85, 180),
    "R29B": (36.85, 3.85, 90),
    "R27B": (36.60, 0.50, 0),
    "C45B": (38.65, -1.70, 0),
    "C48B": (37.05, -1.05, 270),
    "C50B": (38.25, -0.10, 270),
    "C54B": (45.25, 3.20, 270),
    "C55B": (39.70, 0.50, 180),   # on the REF_MID track beside U11
    "U7": (48.80, -1.90, 0),
    "C38": (53.15, -3.00, 0),
    "R33": (45.00, 1.10, 270),
    "R31": (59.15, -7.30, 180),
    "R32": (54.15, -5.80, 0),
    "C53": (52.55, -5.70, 270),
    "R30": (63.00, -7.70, 180),
    "C51": (61.05, -7.15, 270),
    "R31B": (49.65, 2.55, 270),
    "R32B": (53.20, 1.75, 90),
    "C53B": (50.75, 3.35, 270),
    "R30B": (51.45, 1.75, 180),
    "C51B": (48.05, 1.90, 180),
    "U4": (56.00, -0.05, 270),
    "C39": (57.50, 4.15, 0),
    "R4A": (55.80, -6.45, 270),
    "R5A": (55.55, -4.25, 0),
    "C40A": (59.65, -5.30, 270),
    "R6A": (58.55, -4.60, 270),
    "R4B": (53.30, 4.25, 0),
    "R5B": (55.35, 4.25, 0),
    "C40B": (55.20, 5.40, 0),
    "R6B": (62.30, 2.05, 270),
    "U6": (59.80, -0.10, 270),
    "R24": (62.80, -0.45, 270),
    "R24B": (63.25, 5.55, 270),

    # ---- ADC (x = 73..90): input filters and reference caps at its pins, star ground beside it --
    "R25A": (65.10, -4.15, 270),
    "C42": (64.00, -3.35, 90),
    "C37A": (65.15, 1.30, 90),
    "C44": (65.20, -0.75, 90),
    "C37B": (64.05, -1.30, 270),
    "R25B": (65.15, 3.45, 90),
    "C42B": (64.00, 3.25, 270),
    "U2":   (*DATUM["ad9288_xy"], 0),
    "C46": (66.90, -5.6, 180),
    "R36A": (69.45, -6.95, 180),   # MCU side east: ADC_CLK leaves along the edge, outside the A bus
    "C47": (66.90, 5.6, 180),
    "R36B": (69.45, 6.95, 180),
    "C52A": (69.75, -5.80, 0),
    "C52B": (69.75, 5.80, 0),
    "C49": (77.65, -0.25, 90),
    "C52C": (77.65, 1.95, 90),
    "NT1": (65.35, -6.85, 0),    # THT star-ground net tie straddling AGND/GND seam north of ADC & FPC
    "J4":   (*DATUM["lcd_fpc_xy"], 180, "B"),

    # LCD backlight switch: compact south-side pocket east of core regulator L1/R19 (rroute --place)
    "Q1":   (107.10, 2.75, 90),
    "R48":  (104.75, 0.95, 180),
    "R47":  (106.65, 5.35, 180),
    "C58":  (109.90, 4.20, 270),  # LCD supply bulk cap

    # ---- MCU (x = 84..108): crystal on the ADC side at pins 30/31, regulator on the tail side ---
    "Y1": (80.3, 0.0, 180),
    "C30": (82.9, -0.9, 270),    # XIN load cap stood up between the crystal and U1 (the A bus needs the lane below)
    "C31": (79.2, 2.35, 0),
    "R20": (81.7, 2.6, 180),     # below the ABM8: XOUT_RAW comes down between the crystal and U1
    "U1":   (*DATUM["rp2354b_xy"], 270),
    "C14": (91.7, -6.7, 90),
    "C15": (88.25, -7.95, 0),
    "C16": (91.4, 8.0, 180),
    "C17": (96.2, -3.4, 0),
    "C26": (89.7, -6.7, 90),
    "C28": (89.42, 6.7, 270),
    "C20": (93.4, 8.0, 0),
    "C29": (93.4, 7.0, 0),
    "R23": (96, 7.8, 0),
    "C41": (63.90, 0.75, 270),
    "C41B": (64.60, 7.45, 180),
    # Core regulator, copied from the owner's proven RP2354B layout (offsets from U1's centre)
    "R21": (96.10, -0.70, 270),
    "D6": (96.50, -7.15, 0),
    "R12": (100.65, -0.25, 180),
    "R13": (100.65, 1.35, 180),

    # ---- Tail (x = 99..125): rroute --place Stage 3 winner (pod resistors, digital LDO, USB protection, USB-C) ---
    "J3":   (*_jst_kicad_xy(), 180),
    "R46":  (96.15, -4.55, 180),
    "R45":  (99.20, -6.90, 180),
    "R44":  (96.20, -2.30, 180),
    "R43":  (97.70, -0.90, 180),
    "D2":   (99.40, -3.60, 90),
    "F2":   (109.40, -0.20, 90),
    "C56":  (107.75, -1.05, 270),
    "C3":   (100.55, 3.75, 90),
    "U9":   (103.50, 4.30, 90),
    "C2":   (104.10, 7.55, 0),
    "H2":   (*DATUM["mount_hole_rear_xy"], 0),
    "D1":   (113.35, -5.70, 0),
    "F1":   (114.80, 4.30, 270),
    "C1":   (116.40, 3.05, 270),
    "R10":  (119.10, 6.75, 0),
    "R11":  (117.80, -7.25, 180),
    "J1":   (*DATUM["usbc_xy"], 90),
    "R17":  (100.25, 6.35, 180),
    "R18":  (101.00, 7.50, 0),
    "C12":  (98.80, 7.50, 0),

    # ---- Bottom-side DNP test pads (outside the LCD glass / FPC, x = 32..80) -------------------
    "TP_5V":   (119.85, 0.60, 0, "B"),
    "TP_GND1": (81.2, 7.6, 0, "B"),   # east of the back-mounted LCD (x > 80)
    "TP_3V3D": (104.55, 0.70, 0, "B"),
    "TP_BOOT": (96.75, -0.70, 0, "B"),
    "TP_1V1":  (96.50, -4.65, 0, "B"),
    "TP_GND2": (98.90, 1.80, 0, "B"),
}


# Core regulator parts: CellKeeper's offsets from the centre of U1 (hw/regulator_ck.py)
_U1X, _U1Y = DATUM["rp2354b_xy"]
PLACE.update({ref: (round(_U1X + dx, 4), round(_U1Y + dy, 4), rot) for ref, (dx, dy, rot) in regulator_ck.PARTS.items()})

# 3D models: every one is in the project's library, hw/lib/ppa.3dshapes (README.md there lists their sources).
# By part: the RP2354B and inductor models from the CellKeeper board library.
LOCAL_MODELS = {
    "U1": "RP2354B_QFN80.step",
    "L1": "Inductor_2016_AOTA-B201610.step",
}


def model_file(ref: str, footprint: str) -> str | None:
    """Path of a part's model inside hw/lib/ppa.3dshapes: by part (LOCAL_MODELS), else the KiCad library model of
    its footprint (copied in by hw/tools/localize_models.py), else the build123d model (hw/gen_3d.py, in gen/)."""
    from hw.tools.localize_models import ALIASES
    lib = HERE / "lib" / "ppa.3dshapes"
    name = footprint.split(":", 1)[-1]
    if ref in LOCAL_MODELS:
        return LOCAL_MODELS[ref]
    if name in ALIASES:
        return ALIASES[name]
    for rel in (f"{name}.step", f"gen/{name}.step"):
        if (lib / rel).is_file():
            return rel
    return None

# ----------------------------------------------------------------------------------------------
_io = pcbnew.PCB_IO_KICAD_SEXPR()


def load_fp(fpid: str) -> pcbnew.FOOTPRINT:
    lib, name = fpid.split(":")
    path = LOCAL_FP if lib == "ppa" else HERE / "lib" / "rpi.pretty" if lib == "rpi" else KICAD_FP / f"{lib}.pretty"
    fp = _io.FootprintLoad(str(path), name)
    if fp is None:
        raise FileNotFoundError(f"Footprint not found: {fpid} (searched {path})")
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def seg(board: pcbnew.BOARD, layer: int, a, b, w: float = 0.1):
    s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
    s.SetLayer(layer)
    s.SetStart(P(*a))
    s.SetEnd(P(*b))
    s.SetWidth(MM(w))
    board.Add(s)
    return s


def arc_geom(board: pcbnew.BOARD, layer: int, start, mid, end, w: float = 0.1):
    s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_ARC)
    s.SetLayer(layer)
    s.SetArcGeometry(P(*start), P(*mid), P(*end))
    s.SetWidth(MM(w))
    board.Add(s)
    return s


def outline(board: pcbnew.BOARD):
    """Closed 125 x 17.60 mm pen outline (untapered when W_NOSE == W, otherwise C1 S-curve taper)."""
    rn, rt, k = R_NOSE, R_TAIL, 1.0 - math.sqrt(0.5)
    e = pcbnew.Edge_Cuts

    if abs(W - W_NOSE) < 1e-6:
        hb = HW_Y
        seg(board, e, (rn, -hb), (L - rt, -hb))
        arc_geom(board, e, (L - rt, -hb), (L - rt * k, -hb + rt * k), (L, -hb + rt))
        seg(board, e, (L, -hb + rt), (L, hb - rt))
        arc_geom(board, e, (L, hb - rt), (L - rt * k, hb - rt * k), (L - rt, hb))
        seg(board, e, (L - rt, hb), (rn, hb))
        arc_geom(board, e, (rn, hb), (rn * k, hb - rn * k), (0.0, hb - rn))
        seg(board, e, (0.0, hb - rn), (0.0, -hb + rn))
        arc_geom(board, e, (0.0, -hb + rn), (rn * k, -hb + rn * k), (rn, -hb))
        return

    tx0, tx1, x_mid, y_mid, r_s, hb = scurve_params()
    theta = math.atan2(x_mid - tx0, r_s - (y_mid - HN_Y))
    ht = 0.5 * theta
    # Midpoints of Arc 1 (18..23) and Arc 2 (23..28) along their circles
    x_m1 = tx0 + r_s * math.sin(ht)
    y_m1 = HN_Y + r_s - r_s * math.cos(ht)
    x_m2 = tx1 - r_s * math.sin(ht)
    y_m2 = hb - r_s + r_s * math.cos(ht)

    # Top edge (KiCad -Y), left -> right
    seg(board, e, (rn, -HN_Y), (tx0, -HN_Y))
    arc_geom(board, e, (tx0, -HN_Y), (x_m1, -y_m1), (x_mid, -y_mid))
    arc_geom(board, e, (x_mid, -y_mid), (x_m2, -y_m2), (tx1, -hb))
    seg(board, e, (tx1, -hb), (L - rt, -hb))
    # Tail end
    arc_geom(board, e, (L - rt, -hb), (L - rt * k, -hb + rt * k), (L, -hb + rt))
    seg(board, e, (L, -hb + rt), (L, hb - rt))
    arc_geom(board, e, (L, hb - rt), (L - rt * k, hb - rt * k), (L - rt, hb))
    # Bottom edge (KiCad +Y), right -> left
    seg(board, e, (L - rt, hb), (tx1, hb))
    arc_geom(board, e, (tx1, hb), (x_m2, y_m2), (x_mid, y_mid))
    arc_geom(board, e, (x_mid, y_mid), (x_m1, y_m1), (tx0, HN_Y))
    seg(board, e, (tx0, HN_Y), (rn, HN_Y))
    # Nose end
    arc_geom(board, e, (rn, HN_Y), (rn * k, HN_Y - rn * k), (0.0, HN_Y - rn))
    seg(board, e, (0.0, HN_Y - rn), (0.0, -HN_Y + rn))
    arc_geom(board, e, (0.0, -HN_Y + rn), (rn * k, -HN_Y + rn * k), (rn, -HN_Y))


def text(board: pcbnew.BOARD, s: str, x: float, y: float, size: float = 0.9,
         layer: int = pcbnew.F_SilkS, rot: float = 0, bold: bool = False):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(P(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(size * (0.2 if bold else 0.15)))
    t.SetTextAngleDegrees(rot)
    if layer in (pcbnew.B_SilkS, pcbnew.B_Fab):
        t.SetMirrored(True)
    board.Add(t)
    return t


def zone(board: pcbnew.BOARD, net, layers: list[int], pts: list[tuple[float, float]],
         priority: int = 0, rule_area: bool = False, full: bool = False,
         clearance: float = 0.2, name: str = "", min_thickness: float = 0.2):
    z = pcbnew.ZONE(board)
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(layer)
    z.SetLayerSet(ls)
    poly = z.Outline()
    poly.NewOutline()
    for x, y in pts:
        poly.Append(MM(OX + x), MM(OY + y))
    if rule_area:
        z.SetIsRuleArea(True)
        z.SetDoNotAllowTracks(False)
        z.SetDoNotAllowVias(False)
        z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False)
    else:
        z.SetNet(net)
        z.SetAssignedPriority(priority)
        z.SetMinThickness(MM(min_thickness))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if full else pcbnew.ZONE_CONNECTION_THT_THERMAL)
        z.SetThermalReliefGap(MM(0.25))
        z.SetThermalReliefSpokeWidth(MM(0.35))
        z.SetLocalClearance(MM(clearance))
    if name:
        z.SetZoneName(name)
    board.Add(z)
    return z


def write_dru():
    """JLCPCB 4-layer design rules plus USB / high-speed / AFE clearances."""
    dru = """(version 1)
# Generated by hw/gen_pcb.py. JLCPCB JLC04161H-7628 4-layer manufacturing rules.
(rule "JLC 4-layer baseline"
  # JLC 4-layer 3.5-mil (0.092mm; 5-mil 0.127mm nominal)
  (constraint clearance (min 0.092mm))
  (constraint track_width (min 0.092mm))
  (constraint via_diameter (min 0.45mm))
  # JLC: no via surcharge for a 0.2 or 0.25 mm hole once the pad is 0.45 mm or more: 0.10 mm ring
  (constraint annular_width (min 0.1mm))
  (constraint hole_clearance (min 0.25mm))
  (constraint edge_clearance (min 0.30mm))
  # No silk_clearance here: the board setup's 0.0 mm applies (what was in force until 2026-12-10, while KiCad ignored
  # this file). At 0.15 mm the library 0402 outlines (0.10 mm from their pads) and ~200 reference labels fail;
  # JLC clips silk off pads. Tidying the silkscreen is a separate job.
)
(rule "JLC via drill"
  # KiCad has no `via_drill` constraint (an unknown name makes KiCad ignore this whole file): hole_size on vias
  (condition "A.Type == 'Via'")
  (constraint hole_size (min 0.25mm))
)
(rule "POWER netclass"
  (condition "A.NetClass == 'POWER'")
  (constraint track_width (min 0.12mm))
)
(rule "USB diff pair"
  (condition "A.NetClass == 'USB'")
  (constraint track_width (min 0.12mm))
)
(rule "HV divider to ground and LV"
  (condition "(A.NetName == '/CH1_TIP' || A.NetName == '/CH1_HV_MID' || A.NetName == '/CH2_TIP' || A.NetName == '/CH2_HV_MID') && (B.NetName != A.NetName)")
  (constraint clearance (min 0.40mm))
)
"""
    DRU_FILE.write_text(dru, encoding="utf8", newline="\n")


def _find_kicad_cli() -> str:
    return (
        os.environ.get("KICAD_CLI")
        or shutil.which("kicad-cli")
        or str(Path.home() / ".local" / "bin" / "kicad-cli")
    )


def schematic_nets() -> dict[tuple[str, str], str]:
    """(ref, pin) -> net name exported from hw/probepen_ai.kicad_sch."""
    out = Path(tempfile.gettempdir()) / "probepen_ai_netlist.net"
    subprocess.run(
        [_find_kicad_cli(), "sch", "export", "netlist", "--format", "kicadsexpr",
         "-o", str(out), str(HERE / "probepen_ai.kicad_sch")],
        check=True, capture_output=True, text=True,
    )
    txt = out.read_text(encoding="utf8")
    pins: dict[tuple[str, str], str] = {}
    for m in re.finditer(r'\(net\s+\(code "?\d+"?\)\s+\(name "([^"]*)"\)(.*?)(?=\n\s*\(net\s|\Z)', txt, re.S):
        for ref, pin in re.findall(r'\(node\s+\(ref "([^"]+)"\)\s+\(pin "([^"]+)"\)', m.group(2)):
            pins[(ref, pin)] = m.group(1)
    return pins


# ----------------------------------------------------------------------------------------------
# Silkscreen collision avoidance
# ----------------------------------------------------------------------------------------------
SILK_GAP = 0.2


def _silk_obstacles(board: pcbnew.BOARD, layer: int, skip=None):
    edge_clearance = 0.4
    shapes = []
    for d in board.Drawings():
        if d.GetLayer() in (layer, pcbnew.Edge_Cuts) and (skip is None or d.m_Uuid != skip.m_Uuid):
            shapes.append(d.GetEffectiveShape())
    for fp in board.GetFootprints():
        for it in fp.GraphicalItems():
            if it.GetLayer() in (layer, pcbnew.Edge_Cuts):
                shapes.append(it.GetEffectiveShape())
        for pad in fp.Pads():
            cu_layer = pcbnew.B_Cu if layer == pcbnew.B_SilkS else pcbnew.F_Cu
            if pad.IsOnLayer(cu_layer):
                shapes.append(pad.GetEffectiveShape(cu_layer))
            if pad.GetDrillSizeX():
                shapes.append(pad.GetEffectiveHoleShape())
    return shapes, edge_clearance


def _inside_board(bb, margin: float = 0.4) -> bool:
    x0 = bb.GetLeft() / 1e6 - OX
    x1 = bb.GetRight() / 1e6 - OX
    y0 = bb.GetTop() / 1e6 - OY
    y1 = bb.GetBottom() / 1e6 - OY
    for cx in (x0, x1):
        for cy in (y0, y1):
            if not point_in_pcb(cx, cy, margin=margin):
                return False
    for sx in range(int(math.ceil(max(x0, TX0))), int(math.floor(min(x1, TX1))) + 1):
        for cy in (y0, y1):
            if not point_in_pcb(float(sx), cy, margin=margin):
                return False
    return True


def _clear(item, obstacles, gap: float = SILK_GAP, margin: float = 0.4) -> bool:
    if not _inside_board(item.GetBoundingBox(), margin=margin):
        return False
    me = item.GetEffectiveShape()
    return not any(me.Collide(o, MM(gap)) for o in obstacles)


def place_references(board: pcbnew.BOARD):
    """Place visible reference designators cleanly clear of pads/silk/edge; hide crowded 0402 refs."""
    for silk_layer in (pcbnew.F_SilkS, pcbnew.B_SilkS):
        fps = sorted(
            (
                fp for fp in board.GetFootprints()
                if fp.Reference().IsVisible()
                and ((fp.GetLayer() == pcbnew.B_Cu) == (silk_layer == pcbnew.B_SilkS))
            ),
            key=lambda f: f.GetBoundingBox(False).GetArea(),
        )
        obstacles, margin = _silk_obstacles(board, silk_layer)
        placed = []
        hidden = []
        for fp in fps:
            ref = fp.Reference()
            if _clear(ref, obstacles + placed, margin=margin):
                placed.append(ref.GetEffectiveShape())
                continue
            bb = fp.GetBoundingBox(False)
            cx, cy = bb.GetCenter().x, bb.GetCenter().y
            hw, hh = bb.GetWidth() / 2, bb.GetHeight() / 2
            ok = False
            for d in (0.15, 0.4, 0.8, 1.2):
                gap = MM(d + 0.5)
                spots = [
                    (cx, cy - hh - gap, 0), (cx, cy + hh + gap, 0),
                    (cx - hw - gap, cy, 90), (cx + hw + gap, cy, 90),
                    (cx - hw - gap - MM(0.7), cy, 0), (cx + hw + gap + MM(0.7), cy, 0),
                ]
                for x, y, rot in spots:
                    ref.SetTextAngleDegrees(rot)
                    ref.SetPosition(pcbnew.VECTOR2I(int(x), int(y)))
                    if _clear(ref, obstacles + placed, margin=margin):
                        ok = True
                        break
                if ok:
                    break
            if ok:
                placed.append(ref.GetEffectiveShape())
            else:
                ref.SetVisible(False)
                hidden.append(fp.GetReference())
        if hidden:
            print(f"{board.GetLayerName(silk_layer)}: hid {len(hidden)} crowded refs")


def fit_text(board: pcbnew.BOARD, t: pcbnew.PCB_TEXT, spots, what: str) -> bool:
    layer = t.GetLayer()
    obstacles, margin = _silk_obstacles(board, layer, skip=t)
    for x, y, rot, size in spots:
        t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
        t.SetTextThickness(MM(size * (0.2 if t.IsBold() else 0.15)))
        t.SetTextAngleDegrees(rot)
        t.SetPosition(P(x, y))
        if _clear(t, obstacles, margin=margin):
            return True
    board.Remove(t)
    print(f"skipped silk label {what!r} (no clear spot)")
    return False


def silkscreen(board: pcbnew.BOARD):
    """Top and bottom functional labels fitted away from pads and edges."""
    F, B = pcbnew.F_SilkS, pcbnew.B_SilkS
    for lbl, ny in (("CH1", -4.0), ("GND", 0.0), ("CH2", 4.0)):
        tf = text(board, lbl, 16.8, ny, 0.8, layer=F, bold=True)
        fit_text(board, tf, [(x, ny + dy, 0, 0.8) for x in (17.2, 16.4, 15.8) for dy in (0, -1.8, 1.8)], f"nose_f_{lbl}")
        tb = text(board, lbl, 17.5, ny, 0.8, layer=B, bold=True)
        fit_text(board, tb, [(x, ny + dy, 0, 0.8) for x in (17.6, 16.8, 2.2) for dy in (0, -1.8, 1.8)], f"nose_b_{lbl}")

    btn_labels = [
        ("AI", DATUM["btn_ask_ai_xy"][0]),
        ("MODE", DATUM["btn_mode_xy"][0]),
        ("UP", DATUM["btn_up_xy"][0]),
        ("DN", DATUM["btn_down_xy"][0]),
    ]
    for lbl, sx in btn_labels:
        t = text(board, lbl, sx, 4.8, 0.8, layer=F, bold=True)
        fit_text(board, t, [(sx + dx, y, 0, 0.8) for y in (4.8, 4.3, 3.6, 5.2, 5.6, 7.6) for dx in (0, -2.5, 2.5, 4.0, -4.0)], lbl)

    # Back side labels strictly outside LCD glass (x=32..63) & FPC (63..78.85)
    title = text(board, "ProbePen-AI v1.0", 90.0, -0.5, 1.05, layer=B, bold=True)
    fit_text(board, title, [(x, y, 0, s) for s in (1.05, 0.9) for y in (-0.5, 0.5, -1.6, 1.6, -6.5, 6.5)
                            for x in (90.0, 92.5, 96.0, 100.0, 104.0, 108.0, 25.0)], "title")
    j3_x = PLACE["J3"][0]
    pod = text(board, "IO0-3 3V3 GND", j3_x, -2.0, 0.8, layer=B, bold=True)
    fit_text(board, pod, [(j3_x + dx, y, 0, 0.8) for y in (-2.0, -1.0, -6.8) for dx in (0, -2.0, 2.0)], "POD")
    lcd_hint = text(board, "1.14/0.96 13P LCD", 89.5, 2.2, 0.8, layer=B, bold=True)
    fit_text(board, lcd_hint, [(x, y, 0, 0.8) for y in (2.2, 3.1, 1.3) for x in (89.5, 92.5)], "LCD")

    # Short names next to each test pad on its own layer (analog on F, digital on B)
    tp_labels = {
        "TP_AGND": "AGND", "TP_3V3A": "3V3A", "TP_3V0R": "3V0R",
        "TP_CH1": "CH1", "TP_CH2": "CH2", "TP_REFM": "REF",
        "TP_3V3D": "3V3D", "TP_5V": "5V", "TP_1V1": "1V1",
        "TP_GND2": "GND",
        "TP_BOOT": "BOOT", "TP_GND1": "GND",
    }
    for ref, lbl in tp_labels.items():
        loc = PLACE[ref]
        tx, ty = loc[0], loc[1]
        lay = B if (len(loc) > 3 and loc[3] == "B") else F
        t = text(board, lbl, tx, ty + 1.3, 0.8, layer=lay)
        spots = [(tx, ty + dy, 0, 0.8) for dy in (1.3, -1.3, 1.7, -1.7)] + [
            (tx + dx, ty, 0, 0.8) for dx in (2.1, -2.1, 2.7, -2.7)
        ] + [(tx + dx, ty + dy, 0, 0.8) for dx in (-1.9, 1.9) for dy in (-1.3, 1.3)] + [
            (tx + dx, ty + dy, 90, 0.8) for dx in (-1.7, 0.0, 1.7) for dy in (-1.7, 0.0, 1.7)
        ]
        fit_text(board, t, spots, ref)


# ----------------------------------------------------------------------------------------------
def build() -> pcbnew.BOARD:
    board = pcbnew.NewBoard(str(PCB_FILE))
    board.SetCopperLayerCount(4)
    ds = board.GetDesignSettings()
    ds.SetBoardThickness(MM(THK))
    ds.SetAuxOrigin(P(0.0, HW_Y))
    ds.m_TrackMinWidth = MM(0.092)
    ds.m_MinClearance = MM(0.092)
    ds.m_ViasMinSize = MM(0.45)
    ds.m_ViasMinDrill = MM(0.25)
    ds.m_ViasMinAnnularWidth = MM(0.10)
    ds.m_CopperEdgeClearance = MM(0.30)
    ds.m_HoleClearance = MM(0.25)
    ds.m_HoleToHoleMin = MM(0.25)

    pin_nets = schematic_nets()
    nets: dict[str, pcbnew.NETINFO_ITEM] = {}
    for name in sorted(set(pin_nets.values())):
        n = pcbnew.NETINFO_ITEM(board, name)
        board.Add(n)
        nets[name.lstrip("/")] = n

    outline(board)

    seen_refs = set()
    for c in design.COMPONENTS:
        assert c.ref in PLACE, f"Missing PLACE entry for {c.ref}"
        seen_refs.add(c.ref)
        loc = PLACE[c.ref]
        x, y, rot = loc[0], loc[1], loc[2]
        side = loc[3] if len(loc) > 3 else "F"

        fp = load_fp(c.footprint)
        fp.SetReference(c.ref)
        fp.SetValue(c.value)
        board.Add(fp)
        fp.SetPosition(P(x, y))
        fp.SetOrientationDegrees(rot)
        if side == "B":
            fp.Flip(P(x, y), False)
        fp.SetPath(pcbnew.KIID_PATH(f"/{design.ROOT_UUID}/{c.uuid}"))

        if c.part:
            fp.SetField("LCSC", c.lcsc)
            fp.GetField("LCSC").SetVisible(False)
            fp.SetField("MPN", PARTS[c.part].mpn)
            fp.GetField("MPN").SetVisible(False)

        if c.ref in ("J1", "J3", "J4", "J5", "U1", "NT1"):
            fp.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        if c.ref in ("LED1", "LED2"):                 # hand-soldered: thermal relief to any pour
            fp.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        # 3D model from the project's library (model_file)
        model = model_file(c.ref, c.footprint)
        if model:
            fp.Models().clear()
            m3d = pcbnew.FP_3DMODEL()
            m3d.m_Filename = "${KIPRJMOD}/lib/ppa.3dshapes/" + model
            fp.Models().push_back(m3d)
        if c.ref == "J1":
            for it in list(fp.GraphicalItems()):
                if it.GetLayer() == pcbnew.F_SilkS and it.GetBoundingBox().GetRight() / 1e6 - OX > L - 0.15:
                    fp.Remove(it)

        attrs = fp.GetAttributes()
        if c.dnp:
            attrs |= pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_DNP
        fp.SetAttributes(attrs)
        if c.dnp:
            fp.SetDNP(True)

        for pad in fp.Pads():
            net = pin_nets.get((c.ref, pad.GetNumber()))
            if net:
                if not net.startswith("unconnected-"):
                    assert net.lstrip("/") == c.pins.get(pad.GetNumber(), net.lstrip("/")), (c.ref, pad.GetNumber(), net)
                pad.SetNet(nets[net.lstrip("/")])

        fp.Reference().SetTextSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
        fp.Reference().SetTextThickness(MM(0.12))
        if c.ref in ("J1", "J3", "J4", "J5", "SW1", "SW2", "SW3", "SW4", "H1", "H2") or c.ref.startswith("TP_"):
            fp.Reference().SetVisible(False)

    extra_place = set(PLACE) - seen_refs
    assert not extra_place, f"Unused PLACE entries: {extra_place}"

    # ---- Keepouts & 4-layer copper planes (In1=GND/AGND, In2=+3V3_DIG/+3V3_ANA) ----------
    def _circle_pts(cx: float, cy: float, r: float, steps: int = 24) -> list[tuple[float, float]]:
        return [
            (round(cx + r * math.cos(2.0 * math.pi * k / steps), 4),
             round(cy + r * math.sin(2.0 * math.pi * k / steps), 4))
            for k in range(steps)
        ]

    inner_layers = [pcbnew.In1_Cu, pcbnew.In2_Cu]
    afe_ko_poly = [
        (AFE_X0, AFE_Y0),
        (AFE_X1, AFE_Y0),
        (AFE_X1, -1.50),
        (1.40, -1.50),
        (1.40, 1.50),
        (AFE_X1, 1.50),
        (AFE_X1, AFE_Y1),
        (AFE_X0, AFE_Y1),
    ]
    afe_ko = zone(
        board, None, inner_layers,
        afe_ko_poly,
        rule_area=True, name="AFE high-Z keepout",
    )
    afe_ko.SetDoNotAllowTracks(True)                 # no inner-layer jumpers under the probe pads and dividers
    # named area inside the RP2354B pad ring. KiCad bans nothing there: signal tracks may pass under the chip
    # (the exposed pad is F.Cu copper, so ordinary clearance keeps them off it). The routers (hw/tools/rroute,
    # hw/tools/tidy_routes.py) still use it to prefer keeping the core pours whole.
    ux, uy = DATUM["rp2354b_xy"]
    core = zone(board, None, [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu],
                [(ux - 4.4, uy - 4.4), (ux + 4.4, uy - 4.4), (ux + 4.4, uy + 4.4), (ux - 4.4, uy + 4.4)],
                rule_area=True, name="mcu_core_b")
    core.SetDoNotAllowZoneFills(False)
    for href in ("H1", "H2"):
        hx, hy = PLACE[href][:2]
        r_npth_m2 = 1.45  # 1.10 mm radius + 0.35 mm circular inner-plane clearance around unplated M2 hole
        zone(
            board, None, inner_layers,
            _circle_pts(hx, hy, r_npth_m2),
            rule_area=True, name=f"{href} NPTH keepout",
        )
    jx = DATUM["usbc_xy"][0] - 2.6
    for sign, tag in ((-1, "top"), (1, "bot")):
        jy = sign * 2.89
        r_npth = 0.65
        zone(
            board, None, inner_layers,
            _circle_pts(jx, jy, r_npth),
            rule_area=True, name=f"J1 NPTH keepout {tag}",
        )

    inset = 0.45
    rn_i = max(0.2, R_NOSE - inset)
    rt_i = max(0.2, R_TAIL - inset)
    def _arc_pts(cx, cy, r, a0_deg, a1_deg, steps=6):
        return [
            (round(cx + r * math.cos(math.radians(a0_deg + (a1_deg - a0_deg) * k / steps)), 4),
             round(cy + r * math.sin(math.radians(a0_deg + (a1_deg - a0_deg) * k / steps)), 4))
            for k in range(steps + 1)
        ]

    # Sample smooth S-curve inset polygon points along x=18..28
    taper_xs = [TX0 + (TX1 - TX0) * k / 10.0 for k in range(11)]
    taper_top = [(round(x, 4), round(-half_width_at(x, margin=inset), 4)) for x in taper_xs]
    taper_bot = [(round(x, 4), round(half_width_at(x, margin=inset), 4)) for x in reversed(taper_xs)]

    # CH1/CH2 probe pads and 1 Mohm dividers see no inner plane, while a center AGND tongue
    # (y=-1.40..+1.40 under J5.2, tapering to -1.15..+1.15 between dividers) connects J5.2's
    # 12 PTH barrels solidly to the main AGND planes.
    body_xs = [AFE_X1 + (TX1 - AFE_X1) * k / 4.0 for k in range(5)]
    body_top = [(round(x, 4), round(-half_width_at(x, margin=inset), 4)) for x in body_xs]
    body_bot = [(round(x, 4), round(half_width_at(x, margin=inset), 4)) for x in reversed(body_xs)]
    gnd_in1_poly = [
        *body_top,
        *_arc_pts(L - R_TAIL, -HW_Y + R_TAIL, rt_i, 270, 360),
        *_arc_pts(L - R_TAIL, HW_Y - R_TAIL, rt_i, 0, 90),
        *body_bot,
    ]
    zone(board, nets["GND"], [pcbnew.In1_Cu], gnd_in1_poly, priority=0, clearance=0.22, name="In1 GND", min_thickness=0.14)

    # Analog island: everything nose-side of the ADC's digital half, except the south strip that
    # carries the buttons. AGND on In1.Cu, +3V3_ANA on In2.Cu, and AGND again as a pour on F.Cu and
    # B.Cu. Digital GND / +3V3_DIG own the rest of the board, with GND pours on F.Cu and B.Cu.
    isl_x1, isl_y1 = float(DATUM["ad9288_xy"][0]) + 1.7, 4.45
    island = [
        *body_top,
        # notch north of the ADC body: its digital side (data bus, digital supply decoupling) sits over GND
        (ISL_NOTCH_X, round(-HW_Y + inset, 4)), (ISL_NOTCH_X, ISL_NOTCH_Y), (isl_x1, ISL_NOTCH_Y),
        (isl_x1, isl_y1), (31.0, isl_y1), (31.0, round(HW_Y - inset, 4)),
        *body_bot,
        # Center AGND tongue under J5.2 (all 12 PTH barrels) back to main AGND planes
        (AFE_X1, 1.15), (17.45, 1.15), (17.20, 1.40), (1.40, 1.40),
        (1.40, -1.40), (17.20, -1.40), (17.45, -1.15), (AFE_X1, -1.15),
    ]
    island_b = [
        *body_top,
        (ISL_NOTCH_X, round(-HW_Y + inset, 4)), (ISL_NOTCH_X, ISL_NOTCH_Y), (isl_x1, ISL_NOTCH_Y),
        (isl_x1, isl_y1), (31.0, isl_y1), (31.0, round(HW_Y - inset, 4)),
        *body_bot,
        # Center AGND tongue on B.Cu starting at J5.2's B.Cu pad (x=4.20), clear of LED1/LED2 at x=2.20
        (AFE_X1, 1.15), (17.45, 1.15), (17.20, 1.40), (4.20, 1.40),
        (4.20, -1.40), (17.20, -1.40), (17.45, -1.15), (AFE_X1, -1.15),
    ]
    zone(board, nets["AGND"], [pcbnew.In1_Cu], island, priority=1, clearance=0.40, name="In1 AGND", min_thickness=0.14)
    # In2.Cu is ground as well (GND, AGND under the front end), with the supply rails of hw/rails.py drawn on it as tracks (hw/route.py)
    zone(board, nets["GND"], [pcbnew.In2_Cu], gnd_in1_poly, priority=0, clearance=0.22, name="In2 GND", min_thickness=0.14)
    zone(board, nets["AGND"], [pcbnew.In2_Cu], island, priority=1, clearance=0.40, name="In2 AGND", min_thickness=0.14)
    ix0, iy0, ix1, iy1 = rails.IN2_POUR_3V3
    zone(board, nets["+3V3_DIG"], [pcbnew.In2_Cu], [(ix0, iy0), (ix1, iy0), (ix1, iy1), (ix0, iy1)], priority=5,
         clearance=0.20, name="In2 +3V3_DIG under MCU", min_thickness=0.15)
    zone(board, nets["GND"], [pcbnew.F_Cu], gnd_in1_poly, priority=0, clearance=0.20, name="F GND pour", min_thickness=0.15)
    zone(board, nets["AGND"], [pcbnew.F_Cu], island, priority=1, clearance=0.25, name="F AGND pour", min_thickness=0.15)
    zone(board, nets["GND"], [pcbnew.B_Cu], gnd_in1_poly, priority=0, clearance=0.20, name="B GND pour", min_thickness=0.15)
    zone(board, nets["AGND"], [pcbnew.B_Cu], island_b, priority=1, clearance=0.25, name="B AGND pour", min_thickness=0.15)

    # ---- Core regulator copper copied from CellKeeper: local pours, +1V1 inside the pad ring, cut-outs ----
    def rel(pts):
        return [(round(_U1X + x, 4), round(_U1Y + y, 4)) for x, y in pts]

    for net_name, prio, pts in regulator_ck.ZONES_F:
        zone(board, nets[net_name], [pcbnew.F_Cu], rel(pts), priority=prio, full=True, clearance=0.15,
             name=f"regulator {net_name}", min_thickness=0.1)
    zone(board, None, [pcbnew.F_Cu], rel(regulator_ck.NO_POUR_F), rule_area=True, name="regulator inductor no-pour")
    ko = zone(board, None, inner_layers, rel(regulator_ck.NO_INNER), rule_area=True, name="regulator switch-node cut-out")
    ko.SetDoNotAllowTracks(True)
    ko.SetDoNotAllowVias(True)

    silkscreen(board)
    place_references(board)
    turn_back_silk(board)
    return board


def turn_back_silk(board: pcbnew.BOARD):
    """Turn every bottom-silk text 180 degrees about its own centre (same footprint on the board, so the
    clearance fitting above still holds). The bottom is the screen side: this makes the labels read the
    same way up as the display when the pen is held in the right hand."""
    items = [d for d in board.GetDrawings() if isinstance(d, pcbnew.PCB_TEXT)]
    for fp in board.GetFootprints():
        items += [fp.Reference(), fp.Value()]
        items += [g for g in (i.Cast() for i in fp.GraphicalItems()) if isinstance(g, pcbnew.PCB_TEXT)]
    for t in items:
        if t.GetLayer() == pcbnew.B_SilkS and t.IsVisible():
            t.SetKeepUpright(False)               # footprint text would otherwise flip itself back
            t.Rotate(t.GetBoundingBox().GetCenter(), pcbnew.EDA_ANGLE(180.0, pcbnew.DEGREES_T))


def features(board: pcbnew.BOARD) -> dict:
    """Export mechanical anchors in right-handed CAD coordinates (origin nose-tip center, Y-up)."""
    fps = {fp.GetReference(): fp for fp in board.GetFootprints()}

    def _cad_box_from_kicad(bx0, by0, bx1, by1):
        return [round(bx0, 3), round(-by1, 3), round(bx1, 3), round(-by0, 3)]

    x1, y1 = PLACE["J1"][:2]
    x3, y3 = PLACE["J3"][:2]
    x4, y4 = PLACE["J4"][:2]
    x5, y5 = PLACE["J5"][:2]
    _NH = DATUM["nose_holder"]
    cons = [
        {
            "ref": "J1", "kind": "usbc", "edge": "tail",
            "x": to_features(x1, y1)[0], "y": to_features(x1, y1)[1],
            "w": 9.0, "h": 7.35, "z_max": 3.25,
            "plug_envelope": [round(L, 3), -5.0, -0.5, round(L + 16.0, 3), 5.0, 5.0],
        },
        {
            "ref": "J5", "kind": "pogo_probe_holders", "edge": "nose",
            "x": to_features(x5, y5)[0], "y": to_features(x5, y5)[1],
            "w": round(_NH["length"], 3), "h": round(2 * _NH["pitch"] + _NH["collar_d"], 3), "z_max": _NH["collar_d"],
            # the sleeves and the probes in them, from the probe tips (~7 mm out) to the sleeves' rear ends
            "plug_envelope": [round(x5 + _NH["rear_dx"] - _NH["length"] - 8.0, 3), round(-_NH["pitch"] - 1.2, 3), -0.1,
                              round(x5 + _NH["rear_dx"], 3), round(_NH["pitch"] + 1.2, 3), round(_NH["collar_d"] + 0.1, 3)],
            "holders": {"y": [-_NH["pitch"], 0.0, _NH["pitch"]], "od": _NH["od"], "collar_d": _NH["collar_d"],
                        "collar_l": _NH["collar_l"], "mouth_x": round(x5 + _NH["rear_dx"] - _NH["length"], 3),
                        "rear_x": round(x5 + _NH["rear_dx"], 3)},
        },
        {
            "ref": "J3", "kind": "jst_sh6", "edge": "+y",
            "x": to_features(x3, y3)[0], "y": to_features(x3, y3)[1],
            "w": 8.0, "h": 4.25, "z_max": 2.9,
            "plug_envelope": [round(x3 - 5.0, 3), round(HW_Y - 1.5, 3), 1.4, round(x3 + 5.0, 3), round(HW_Y + 12.0, 3), 5.2],
        },
        {
            "ref": "J4", "kind": "lcd_fpc_13p", "edge": "internal", "side": "B",
            "x": to_features(x4, y4)[0], "y": to_features(x4, y4)[1],
            "w": 3.0, "h": 8.8, "z_max": 0.2,
            "plug_envelope": [round(LCD_X0, 3), round(-float(DATUM["lcd_glass_width"]) / 2.0, 3),
                              -float(DATUM["lcd_glass_thickness"]) - 0.2,
                              round(LCD_X1 + 15.85, 3), round(float(DATUM["lcd_glass_width"]) / 2.0, 3), 0.1],
        },
    ]

    centres = {}
    for ref, fp in fps.items():
        pads = list(fp.Pads())
        if not pads:
            continue
        xs = [b for p in pads for b in (p.GetBoundingBox().GetLeft(), p.GetBoundingBox().GetRight())]
        ys = [b for p in pads for b in (p.GetBoundingBox().GetTop(), p.GetBoundingBox().GetBottom())]
        centres[ref] = list(to_features((min(xs) + max(xs)) / 2e6 - OX, (min(ys) + max(ys)) / 2e6 - OY))

    lx0, lx1 = DATUM["lcd_active_x"]
    ahw = float(DATUM["lcd_active_width"]) / 2.0
    holes = []
    for href in ("H1", "H2"):
        hx, hy = to_features(*PLACE[href][:2])
        holes.append([hx, hy, 2.2])
    return {
        "outline_mm": [L, W],
        "nose_width": W_NOSE,
        "taper_x": [TX0, TX1],
        "thickness": THK,
        "nose_r": R_NOSE,
        "tail_r": R_TAIL,
        "holes": holes,
        "connectors": cons,
        "leds": [list(to_features(*PLACE[r][:2])) for r in ("LED1", "LED2")],
        "buttons": [list(to_features(*PLACE[r][:2])) for r in ("SW1", "SW2", "SW3", "SW4")],
        "lcd_side": "B",
        "lcd_glass": [LCD_X0, round(-float(DATUM["lcd_glass_width"]) / 2.0, 3),
                      LCD_X1, round(float(DATUM["lcd_glass_width"]) / 2.0, 3)],
        "lcd_window": [lx0, round(-ahw, 3), lx1, round(ahw, 3)],
        "afe_keepout": _cad_box_from_kicad(AFE_X0, AFE_Y0, AFE_X1, AFE_Y1),
        "part_centres": centres,
        "max_component_height": 3.3,
        "max_under_lcd_height": 0.0,
    }


def main():
    write_dru()
    board = build()
    board.BuildConnectivity()
    pcbnew.SaveBoard(str(PCB_FILE), board)
    FEATURES_FILE.parent.mkdir(exist_ok=True)
    FEATURES_FILE.write_text(json.dumps(features(board), indent=1), encoding="utf8")
    print("wrote", PCB_FILE, "and", FEATURES_FILE)


if __name__ == "__main__":
    main()
