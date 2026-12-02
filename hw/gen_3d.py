"""3D models (STEP, with colours), built with build123d, for the parts that KiCad's library has no model for.

hw/lib/ppa.3dshapes is the project's 3D model library and holds every model on the board (it is committed, so
a fresh clone renders the whole board; README.md there lists each model's source): at the top, KiCad's own
models of the standard parts (copied in by hw/tools/localize_models.py) and the RP2354B and inductor models
from the CellKeeper board library; in gen/, the models written here (side buttons, USB-C receptacle, work-light
LEDs, trimmers, nose terminal, LCD), each modelled from its real pads (hw/out/fp_geometry.json, written by
hw/tools/dump_fp_geometry.py) and the datasheet body sizes. Footprints with a library model are skipped.
hw/gen_pcb.py (model_file) points each footprint at its model; tests/test_models.py fails if any part's model is
missing. Re-run this after changing a model or footprint.

    kicad-python hw/tools/dump_fp_geometry.py && .venv/bin/python -m hw.gen_3d

Model frame (KiCad): origin at the footprint origin on the board surface, Z up, Y = -(footprint y).
"""
from __future__ import annotations

import json
from pathlib import Path

from build123d import Axis, Box, Color, Compound, Cylinder, Location, Plane, Polygon, export_step, extrude, fillet

ROOT = Path(__file__).resolve().parents[1]
GEOM = ROOT / "hw" / "out" / "fp_geometry.json"
OUT = ROOT / "hw" / "lib" / "ppa.3dshapes" / "gen"

BLACK = (0.10, 0.10, 0.11)
TIN = (0.80, 0.80, 0.82)
TAN = (0.76, 0.62, 0.42)
WHITE = (0.93, 0.93, 0.91)
GREY = (0.55, 0.56, 0.58)
SILVER = (0.82, 0.83, 0.86)
BEIGE = (0.95, 0.91, 0.80)
ORANGE = (0.96, 0.50, 0.10)
AMBER = (0.86, 0.56, 0.16)
GLASS = (0.04, 0.05, 0.07)
SCREEN = (0.10, 0.20, 0.42)
YELLOW = (1.00, 0.88, 0.35)
GREEN = (0.45, 0.60, 0.42)


def fbox(x0, y0, x1, y1, z0, z1, rgb, label="body"):
    """Box between footprint-frame corners (y flipped into the model frame)."""
    xa, xb = sorted((x0, x1))
    ya, yb = sorted((-y0, -y1))
    b = Location(((xa + xb) / 2, (ya + yb) / 2, (z0 + z1) / 2)) * Box(xb - xa, yb - ya, z1 - z0)
    b.color = Color(*rgb)
    b.label = label
    return b


def fcyl(x, y, z0, z1, d, rgb, label="body"):
    c = Location((x, -y, (z0 + z1) / 2)) * Cylinder(d / 2, z1 - z0)
    c.color = Color(*rgb)
    c.label = label
    return c


def save(name: str, parts: list) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{name}.step"
    export_step(Compound(children=parts, label=name), str(path))
    return path


# ---- generic packages --------------------------------------------------------------------------

CHIP = {  # name fragment -> (length, width)
    "0402": (1.0, 0.5), "0603": (1.6, 0.8), "0805": (2.0, 1.25),
}
CHIP_H = {"R": {"0402": 0.35, "0603": 0.45, "0805": 0.5}, "C": {"0402": 0.5, "0603": 0.8, "0805": 0.85},
          "L": {"0603": 0.8}, "F": {"0805": 0.85}}
CHIP_COL = {"R": BLACK, "C": TAN, "L": GREY, "F": GREEN}


def chip(kind: str, size: str):
    L, W = CHIP[size]
    H = CHIP_H[kind][size]
    t = {"0402": 0.2, "0603": 0.3, "0805": 0.4}[size]
    return [
        fbox(-L / 2 + t, -W / 2, L / 2 - t, W / 2, 0.0, H, CHIP_COL[kind]),
        fbox(-L / 2, -W / 2, -L / 2 + t, W / 2, 0.0, H, TIN, "term"),
        fbox(L / 2 - t, -W / 2, L / 2, W / 2, 0.0, H, TIN, "term"),
    ]


def gullwing(pads, bx, by, h, pin1=True, band_x=None):
    """Plastic body +-bx, +-by (footprint frame) and a flat lead from the body edge out to each pad."""
    parts = [fbox(-bx, -by, bx, by, 0.1, h, BLACK)]
    for p in pads:
        x, y, w, hh = p["x"], p["y"], p["w"], p["h"]
        if abs(x) > bx:                                     # lead leaves through a +-x side
            s = 1 if x > 0 else -1
            end = x + s * w * 0.35
            lw = min(hh * 0.65, 0.4)
            parts.append(fbox(s * bx, y - lw / 2, end, y + lw / 2, 0.0, 0.15, TIN, "lead"))
            parts.append(fbox(s * bx, y - lw / 2, s * (bx + 0.12), y + lw / 2, 0.15, 0.45, TIN, "lead"))
        else:                                               # through a +-y side
            s = 1 if y > 0 else -1
            end = y + s * hh * 0.35
            lw = min(w * 0.65, 0.4)
            parts.append(fbox(x - lw / 2, s * by, x + lw / 2, end, 0.0, 0.15, TIN, "lead"))
            parts.append(fbox(x - lw / 2, s * by, x + lw / 2, s * (by + 0.12), 0.15, 0.45, TIN, "lead"))
    if pin1:
        p1 = next((p for p in pads if p["num"] == "1"), pads[0])
        dx = 0.6 * bx * (1 if p1["x"] > 0 else -1) if abs(p1["x"]) > 1e-6 else 0.0
        dy = 0.6 * by * (1 if p1["y"] > 0 else -1) if abs(p1["y"]) > 1e-6 else 0.0
        parts.append(fcyl(dx, dy, h, h + 0.02, min(bx, by) * 0.35, WHITE, "pin1"))
    if band_x is not None:                                  # diode cathode band
        parts.append(fbox(band_x - 0.15, -by, band_x + 0.15, by, h, h + 0.02, GREY, "band"))
    return parts


# ---- specific parts ----------------------------------------------------------------------------

def crystal_2520():
    return [fbox(-1.25, -1.0, 1.25, 1.0, 0.0, 0.25, TAN), fbox(-1.1, -0.85, 1.1, 0.85, 0.25, 0.55, SILVER, "lid")]


def crystal_3225():
    return [fbox(-1.6, -1.25, 1.6, 1.25, 0.0, 0.25, TAN), fbox(-1.45, -1.1, 1.45, 1.1, 0.25, 0.75, SILVER, "lid")]


def jst_sh6_horizontal(pads):
    parts = [fbox(-4.0, -1.7, 4.0, 2.6, 0.0, 2.95, BEIGE)]
    parts.append(fbox(-3.0, 0.4, 3.0, 2.62, 0.55, 2.45, (0.35, 0.33, 0.30), "socket"))   # mating opening, +y side
    for p in pads:
        if p["num"] == "MP":
            parts.append(fbox(p["x"] - 0.5, p["y"] - 0.8, p["x"] + 0.5, p["y"] + 0.8, 0.0, 0.2, TIN, "tab"))
            parts.append(fbox(p["x"] - 0.5, p["y"] - 0.8, p["x"] + 0.5, p["y"] - 0.65, 0.2, 2.2, TIN, "tab"))
        else:
            parts.append(fbox(p["x"] - 0.15, -2.55, p["x"] + 0.15, -1.7, 0.0, 0.15, TIN, "lead"))
    return parts


def ts24ca(pads):
    parts = [fbox(-2.275, -1.225, 2.275, 1.075, 0.0, 1.75, BLACK),
             fbox(-2.275, -1.225, 2.275, 1.075, 1.75, 1.9, SILVER, "shield"),
             fbox(-1.0, -2.425, 1.0, -1.225, 0.45, 1.45, (0.85, 0.85, 0.85), "plunger")]
    for p in pads:
        parts.append(fbox(p["x"] - p["w"] * 0.35, p["y"] - p["h"] * 0.35, p["x"] + p["w"] * 0.35, p["y"] + p["h"] * 0.35,
                          0.0, 0.12, TIN, "term"))
    return parts


def skrt(pads):
    """ALPS SKRTLAE010, from the ALPS dimension drawing: a black housing (4.25 wide) inside a stainless cover
    (4.5 wide, 2.56 deep, 3.3 tall) over the top, both sides and the front face; a round 2.0 cream stem, centre 1.7
    above the board, standing 0.84 out of the front (+y) face; two 0.7 guide bosses 0.45 down into the board."""
    from build123d import Axis
    y0, y1 = -1.35, 1.21                       # back and front face (footprint frame); the stem points to +y
    t = 0.1                                    # cover sheet thickness
    parts = [fbox(-2.125, y0, 2.125, y1 - t, 0.0, 3.3 - t, BLACK, "housing"),
             fbox(-2.25, y0, 2.25, y1, 3.3 - t, 3.3, SILVER, "cover"),
             fbox(-2.25, y0, -2.125, y1, 0.35, 3.3 - t, SILVER, "cover"),
             fbox(2.125, y0, 2.25, y1, 0.35, 3.3 - t, SILVER, "cover")]
    front = fbox(-2.25, y1 - t, 2.25, y1, 0.45, 3.3 - t, SILVER, "cover")
    for x, z, d in ((0.0, 1.7, 2.3), (-1.75, 2.8, 0.55), (1.75, 2.8, 0.55)):    # stem opening, corner holes
        front = front - Location((x, -(y1 - t / 2), z)) * Cylinder(d / 2, 4 * t).rotate(Axis.X, 90)
    front.color = Color(*SILVER)
    front.label = "cover"
    parts.append(front)
    stem_y0, stem_y1 = y1 - 0.3, y1 + 0.84
    stem = (Location((0.0, -(stem_y0 + stem_y1) / 2, 1.7))
            * Cylinder(1.0, stem_y1 - stem_y0).rotate(Axis.X, 90))
    stem.color = Color(*BEIGE)
    stem.label = "stem"
    parts.append(stem)
    for x in (-2.125, 2.125):                  # guide bosses, into the footprint's NPTH holes
        parts.append(fcyl(x, 0.0, -0.45, 0.0, 0.7, BLACK, "boss"))
    for p in pads:
        if p["num"] in ("1", "2", "MP"):
            parts.append(fbox(p["x"] - p["w"] * 0.35, p["y"] - p["h"] * 0.35, p["x"] + p["w"] * 0.35,
                              p["y"] + p["h"] * 0.35, 0.0, 0.12, TIN, "term"))
    return parts


def rounded_tube(w, h, r, y0, y1, z0, rgb, label):
    """A box running along footprint y (y0..y1) from z0, w x h, its four long edges rounded to r."""
    b = Location((0.0, -(y0 + y1) / 2, z0 + h / 2)) * Box(w, abs(y1 - y0), h)
    b = fillet(b.edges().filter_by(Axis.Y), r)
    b.color = Color(*rgb)
    b.label = label
    return b


def usb_c_hro(pads):
    """HRO TYPE-C-31-M-12 USB-C receptacle, mouth towards footprint +y.

    From the HRO drawing: steel shell 8.94 wide, 7.35 long, 3.26 tall on the board; opening 8.34 wide;
    tongue 0.70 thick; two 0.50 locating pegs 5.78 apart; shell legs 1.10 (pin end) and 0.80 wide reaching 1.01
    below the seating plane, at the footprint's 8.64-apart slots; 16 SMD tails 0.20 wide reaching 0.40 past the
    shell (two per VBUS/GND pad), gold flashed. Not on the drawing, so taken from the vendor model this replaces:
    the ~1.0 outer corner radius, the side walls' raised bottom edge with the legs folded down out of them between
    relief slots, the crimp at the back of the roof (two windows, their tabs bent down into the body), the 6.6
    tongue width, the cavity depth (4.0; the black body fills the rear) and the peg length.

    The can is modelled as sheet metal: one 0.30 sheet throughout (8.94 - 2 x 0.30 = the 8.34 opening), formed
    round the corners (outer radius 1.0, inner 0.7) and closed by a dovetail seam along the bottom; the legs are
    the side walls carried straight on down, and each crimp tab is the roof cut from its window, bent down 35 deg
    about the window's inner edge. A uniform sheet makes the opening 2.66 tall (the drawing gives 2.56).
    """
    from build123d import Pos, Polyline, RectangleRounded, offset, trace
    t = 0.30                                        # sheet thickness
    length, height = 7.35, 3.26
    y_front, y_back = length / 2, -length / 2       # footprint y of the mouth and the rear of the shell
    z_in, h_in = t, height - 2 * t                  # opening floor and height
    outer = RectangleRounded(8.94, height, 1.0)
    section = outer - offset(outer, -t)             # the formed sheet's cross-section (constant thickness)
    shell = extrude(Plane.XZ * Pos(0, height / 2) * section, length / 2, both=True)
    # the bottom seam where the sheet's two edges meet, locked by a dovetail (model frame: y = -footprint y)
    seam = Polyline((0, -y_back + 0.1), (0, 0.9), (-0.35, 0.6), (-0.35, -0.6), (0, -0.9), (0, -y_front - 0.1))
    shell = shell - extrude(Pos(0, 0, -0.1) * trace(seam, line_width=0.05), t + 0.2)
    # Side walls: the bottom edge stands 0.55 off the board; the legs are tabs of the wall folded down, each beside
    # 0.4 relief slots up to 1.4. Rear leg (1.10) straight down at the pin end; front leg (0.80) the narrow end of a
    # 1.54 tab between two slots, narrowing along the fold.
    edge, slot_top = 0.55, 1.4
    rear = (y_back, y_back + 1.10)                  # footprint y extents of the legs
    front = (0.65, 1.45)
    for sx in (-1, 1):
        shell = shell - fbox(sx * 4.05, y_back - 0.1, sx * 4.6, y_front + 0.1, -0.1, edge, SILVER, "edge")
        for ya, yb in ((rear[1], rear[1] + 0.4), (front[1], front[1] + 0.4), (-0.5, -0.1)):
            shell = shell - fbox(sx * 4.05, ya, sx * 4.6, yb, edge - 0.05, slot_top, SILVER, "slot")
        # between its slots each tab stays flat where the can's bottom corner curves in (radius 1.0, so up to
        # z 1.0): the curved corner is cut away there and the flat tab (below) takes its place
        for ya, yb in ((rear[0] - 0.1, rear[1]), (-0.1, front[1])):
            shell = shell - fbox(sx * 3.95, ya, sx * 4.6, yb, -0.1, 1.0, SILVER, "tab seat")
    # Rear of the roof, where the shell is crimped onto the body: over the last 1.1, a window either side of a
    # centre strip (x 1.3..3.0); the roof cut from each window stays hinged on the strip's edge and is bent down
    # 35 deg into a pocket in the body.
    crimp = (y_back, y_back + 1.1)                  # footprint y extent of the crimp
    win = (1.3, 3.0)
    for sx in (-1, 1):
        shell = shell - fbox(sx * win[0], crimp[0] - 0.1, sx * win[1], crimp[1], height - t - 0.05, height + 0.1,
                             SILVER, "window")
    t0, t1 = height / 2 - 0.35, height / 2 + 0.35   # tongue faces
    body_y = y_front - 4.0
    body = rounded_tube(8.34, h_in, 0.7, y_back, body_y, z_in, BLACK, "body")
    for sx in (-1, 1):
        body = body - fbox(sx * (win[0] - 0.1), crimp[0] - 0.1, sx * (win[1] + 0.05), crimp[1], 1.8, height,
                           BLACK, "pocket")
    body.color = Color(*BLACK)
    body.label = "body"
    # The legs and crimp tabs are the same sheet bent: each is fused into the shell, so the can is one solid.
    metal = []
    for sx in (-1, 1):                              # crimp tabs: the window's roof piece, turned about its hinge
        ya, yb = crimp[0] + 0.02, crimp[1] - 0.08
        hinge = Axis((sx * win[0], 0.0, height - t / 2), (0, 1, 0))
        tab = fbox(sx * win[0], ya, sx * (win[1] - 0.05), yb, height - t, height, SILVER, "crimp tab")
        metal.append(tab.rotate(hinge, sx * 35))
        bend = Location((sx * win[0], -(ya + yb) / 2, height - t / 2)) * Cylinder(t / 2, yb - ya).rotate(Axis.X, 90)
        metal.append(bend)                          # the bend itself, rounding the hinge
    for sx in (-1, 1):                              # the folded-down legs, in line with the side walls
        x0 = 4.17 if sx > 0 else -4.47
        top = 1.05                                  # into the straight part of the wall, above the corner radius
        rear_tab = [(rear[0], top), (rear[1], top), (rear[1], -0.81), (rear[0], -0.81)]
        front_tab = [(-0.1, top), (front[1], top), (front[1], -0.81), (front[0], -0.81),
                     (front[0], 0.0), (-0.1, edge - 0.1)]                         # the fold's diagonal
        for outline in (rear_tab, front_tab):
            metal.append(extrude(Plane.YZ.offset(x0) * Polygon(*[(-y, z) for y, z in outline], align=None), 0.3))
        for ya, yb in (rear, front):                # tapered tips, for the slotted holes
            metal.append(fbox(sx * 4.22, ya + 0.1, sx * 4.42, yb - 0.1, -1.01, -0.80, SILVER, "leg tip"))
    for piece in metal:
        shell = shell + piece
    shell.color = Color(*SILVER)
    shell.label = "shell"
    parts = [shell, body, fbox(-3.3, body_y, 3.3, y_front - 0.3, t0, t1, BLACK, "tongue")]
    gold = (0.85, 0.70, 0.30)
    for k in range(12):                             # contacts, both faces of the tongue, 0.5 pitch
        x = -2.75 + 0.5 * k
        parts.append(fbox(x - 0.125, body_y, x + 0.125, y_front - 0.75, t1, t1 + 0.02, gold, "contact"))
        parts.append(fbox(x - 0.125, body_y, x + 0.125, y_front - 0.75, t0 - 0.02, t0, gold, "contact"))
    for sx in (-1, 1):                              # locating pegs
        parts.append(fcyl(sx * 2.89, -2.6, -0.6, 0.0, 0.50, BLACK, "peg"))
    tails = []
    for p in pads:                                  # VBUS/GND pads carry two tails, signal pads one
        if p["smd"]:
            tails += [p["x"] - 0.15, p["x"] + 0.15] if p["w"] > 0.5 else [p["x"]]
    for x in sorted({round(x, 3) for x in tails}):  # gold flash on the solder area (HRO note 2-1)
        parts.append(fbox(x - 0.10, y_back - 0.40, x + 0.10, y_back + 0.4, 0.0, 0.2, gold, "term"))
    return parts


def led_xl3806(pads):
    parts = [fbox(-1.9, -0.5, 1.9, 0.5, 0.0, 0.6, WHITE),
             fbox(-1.3, -0.52, 1.3, -0.40, 0.08, 0.52, YELLOW, "lens")]           # emits towards -y
    for p in pads:
        parts.append(fbox(p["x"] - 0.35, -0.5, p["x"] + 0.35, 0.5, 0.0, 0.1, TIN, "term"))
    return parts


def jz100():
    parts = [fbox(-2.25, -1.6, 2.25, 1.6, 0.0, 1.0, WHITE)]
    parts.append(fcyl(0.0, 0.0, 1.0, 1.3, 2.6, SILVER, "rotor"))
    parts.append(fbox(-1.0, -0.15, 1.0, 0.15, 1.3, 1.32, BLACK, "slot"))
    parts.append(fbox(-2.25, -1.6, -1.5, 1.6, 0.0, 1.02, TIN, "term"))
    parts.append(fbox(1.5, -1.6, 2.25, 1.6, 0.0, 1.02, TIN, "term"))
    return parts


def probe_holders_r100():
    """Three R100-2S pogo-probe sleeves (gold-plated brass: 1.67 OD, 1.85 x 2.5 collar at the mouth, 23.7 long) lying
    on the nose pads at 4.0 mm pitch, the rear end at the back of each pad, the mouth out in front of the board."""
    import sys
    sys.path.insert(0, str(ROOT))
    from hardware.pcb_datum import PCB
    h = PCB["nose_holder"]
    gold = (0.88, 0.70, 0.30)
    x_rear = h["rear_dx"]
    x_mouth = x_rear - h["length"]
    parts = []
    for y in (-h["pitch"], 0.0, h["pitch"]):
        sleeve = Location(((x_mouth + x_rear) / 2, -y, h["od"] / 2)) * Cylinder(h["od"] / 2, h["length"]).rotate(Axis.Y, 90)
        collar = (Location((x_mouth + h["collar_l"] / 2, -y, h["od"] / 2))
                  * Cylinder(h["collar_d"] / 2, h["collar_l"]).rotate(Axis.Y, 90))
        bore = Location((x_mouth, -y, h["od"] / 2)) * Cylinder(0.70, 6.0).rotate(Axis.Y, 90)   # 1.4 mm bore
        body = (sleeve + collar) - bore
        body.color = Color(*gold)
        body.label = "sleeve"
        parts.append(body)
    return parts


def lcd_114():
    """1.14in 135x240 IPS module on its 13-pin FPC, display side away from the board (+z)."""
    gx0, gx1, gy = -46.2, -15.2, 8.8
    parts = [
        fbox(gx0, -gy, gx1, gy, 0.2, 1.15, WHITE, "backlight"),
        fbox(gx0, -gy, gx1, gy, 1.15, 1.8, GLASS, "glass"),
        fbox(-44.6, -7.43, -19.69, 7.43, 1.8, 1.81, SCREEN, "active"),
        fbox(gx1 - 0.6, -6.2, gx1 + 0.1, 6.2, 0.0, 1.15, AMBER, "fpc_bend"),
        fbox(gx1, -6.2, 0.65, 6.2, 0.0, 0.12, AMBER, "fpc"),
    ]
    for i in range(13):
        y = -4.2 + 0.7 * i
        parts.append(fbox(-1.4, y - 0.15, 0.6, y + 0.15, 0.12, 0.16, (0.85, 0.7, 0.3), "finger"))
    return parts


# ---- footprint -> model ------------------------------------------------------------------------

def model_for(name: str, pads: list):
    if "_0402_" in name or "_0603_" in name or "_0805_" in name:
        size = next(s for s in CHIP if f"_{s}_" in name)
        kind = "R" if name.startswith("R_") else "L" if name.startswith("L_") else "F" if name.startswith("Fuse") else "C"
        return chip(kind, size)
    table = {
        "SOT-23": lambda: gullwing(pads, 0.65, 1.45, 1.0),
        "SOT-23-5": lambda: gullwing(pads, 0.8, 1.45, 1.1),
        "SOT-23-6": lambda: gullwing(pads, 0.8, 1.45, 1.1),
        "D_SOD-323": lambda: gullwing(pads, 0.85, 0.65, 0.9, pin1=False, band_x=-0.55),
        "MSOP-8_3x3mm_P0.65mm": lambda: gullwing(pads, 1.5, 1.5, 0.95),
        "TSSOP-8_3x3mm_P0.65mm": lambda: gullwing(pads, 1.5, 1.5, 1.0),
        "LQFP-48_7x7mm_P0.5mm": lambda: gullwing(pads, 3.5, 3.5, 1.4),
        "Crystal_SMD_2520-4Pin_2.5x2.0mm": crystal_2520,
        "Crystal_SMD_3225-4Pin_3.2x2.5mm": crystal_3225,
        "JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal": lambda: jst_sh6_horizontal(pads),
        "SW_Push_Side_SKRTLAE010": lambda: skrt(pads),
        "USB_C_Receptacle_HRO_TYPE-C-31-M-12": lambda: usb_c_hro(pads),
        "LED_Side_XL3806_3.8x1.0mm": lambda: led_xl3806(pads),
        "C_Trimmer_Knowles_JZ100_4.5x3.2mm": jz100,
        "Nose_ProbeHolders_R100x3": probe_holders_r100,
        "LCD_FPC_13P_P0.70mm_Solder": lcd_114,
    }
    f = table.get(name)
    return f() if f else None


def main() -> None:
    from hw.tools.localize_models import ALIASES
    geom = json.loads(GEOM.read_text(encoding="utf8"))
    made, skipped, library = [], [], []
    for fpid, g in geom.items():
        name = fpid.split(":", 1)[1]
        if name in ALIASES or (OUT.parent / f"{name}.step").is_file():
            library.append(name)                   # a KiCad library model (hw/tools/localize_models.py)
            continue
        parts = model_for(name, g["pads"])
        if parts is None:
            skipped.append(name)
            continue
        save(name, parts)
        made.append(name)
    print(f"wrote {len(made)} models to {OUT}; {len(library)} parts use a KiCad library model")
    print("no model (vendor model or bare pads):", ", ".join(skipped))


if __name__ == "__main__":
    main()
