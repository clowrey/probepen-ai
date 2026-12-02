"""Mockup: the pen probing a CellKeeper BMS board's isoSPI bus.

    .venv/bin/python docs/mockup_isospi.py <path to CellKeeper.kicad_pcb> [--glb-cache DIR]

The board is the CellKeeper BMS (github.com/cellkeeper-bms/cellkeeper-hardware). The pen is in its closed case,
with a P100 probe in the CH1 sleeve, tilted onto test point TP42 pad 1 (/iso+, beside the R142 termination
resistor by the isoSPI transceiver). A right-angle plug in the GND sleeve carries a lead to a micro hook clip on J12
pin 19, a GND pin of the BMS MCU header. Writes docs/img/mockup_isospi.png.

The probe, plug, lead and clip shapes are approximate: they are there to show size and reach, not exact parts.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import vtk
from build123d import Axis, Cone, Cylinder, Location, Sphere
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "docs"))

from case import case as casemod  # noqa: E402
from case_views import KCLI, PCB, BOT_COL, TOP_COL, board_actors, label, screen_actor, shape_actor, shift, stack  # noqa: E402

# CellKeeper points (KiCad board coordinates, mm, y down)
TARGET_XY = (251.65, 116.03)     # TP42 pad 1, /iso+
CLIP_PIN_XY = (266.73, 63.76)    # J12 pin 19, GND (2.54 mm header; free end of the row on the -x side)
CLIP_GRIP_Z = 6.8                # where the hook takes the pin (above the 2.5 mm header body)

PEN_TILT = 38.0                  # pen axis below horizontal, degrees
PEN_BEARING = (-0.97, -0.25)     # where the pen's tail lies from the tip, seen from above (world x, y)
SCREEN_UP = True                 # held LCD up: turned over about its long axis, the sleeves under the board edge
UP = -1.0 if SCREEN_UP else 1.0  # world "up" seen in the case frame's z

GOLD = (0.90, 0.72, 0.32)
STEEL = (0.80, 0.80, 0.78)
BLACK = (0.10, 0.10, 0.11)

# P100 probe beyond the sleeve mouth: exposed barrel, plunger, spear tip (approximate)
BARREL_OUT, BARREL_R = 2.0, 0.68
PLUNGER_L, PLUNGER_R = 6.0, 0.45
TIP_L = 1.3
PROBE_OUT = BARREL_OUT + PLUNGER_L + TIP_L

PLUG_R, PLUG_L, ELBOW_X, ELBOW_H = 1.3, 4.0, 3.0, 5.0     # right-angle GND plug, mm from the mouth


def export_glb(pcb: Path, out: Path, drill_origin: bool) -> Path:
    if not out.is_file():
        cmd = [str(KCLI), "pcb", "export", "glb", "--subst-models", "--include-tracks", "--include-pads",
               "--include-zones", "--include-silkscreen", "--include-soldermask", "-o", str(out), str(pcb)]
        if drill_origin:
            cmd.insert(4, "--drill-origin")
        subprocess.run(cmd, check=True, capture_output=True)
    return out


def bare_board(pcb: Path, out: Path) -> Path:
    """Copy of the CellKeeper board without its enclosure (lid, inlay and base ride on the board as footprint
    models), the project-relative model paths made absolute so the copy can live anywhere."""
    text = pcb.read_text(encoding="utf8")
    text = text.replace("${KIPRJMOD}/../enclosure/", "/nonexistent/enclosure/")
    text = text.replace("${KIPRJMOD}", str(pcb.resolve().parent))
    out.write_text(text, encoding="utf8")
    return out


def slab_bottom(actors) -> float:
    slabs = [a for a in actors if 1.4 < a.GetBounds()[5] - a.GetBounds()[4] < 1.8]
    return min(a.GetBounds()[4] for a in slabs) if slabs else 0.0


def along_x(r: float, x0: float, x1: float, y: float, z: float):
    """Cylinder of radius r on a line parallel to x, from x0 to x1."""
    return Location(((x0 + x1) / 2, y, z)) * Cylinder(r, abs(x1 - x0)).rotate(Axis.Y, 90)


def probe_and_plug(feat: dict):
    """CH1 P100 probe and the right-angle GND plug, in the case frame. Returns actors, the tip, and the lead's start
    point and direction."""
    h = {c["ref"]: c for c in feat["connectors"]}["J5"]["holders"]
    zc = feat["thickness"] + h["od"] / 2
    m = h["mouth_x"]
    y_ch1, y_gnd = 4.0, 0.0        # CH1 is pad 1 (+y in the case frame), AGND the middle sleeve
    barrel = along_x(BARREL_R, m - BARREL_OUT, m + 0.5, y_ch1, zc)
    plunger = along_x(PLUNGER_R, m - BARREL_OUT - PLUNGER_L, m - BARREL_OUT, y_ch1, zc)
    tip = Location((m - BARREL_OUT - PLUNGER_L - TIP_L / 2, y_ch1, zc)) * Cone(0.02, PLUNGER_R, TIP_L).rotate(Axis.Y, 90)
    boot = along_x(PLUG_R, m - PLUG_L, m, y_gnd, zc) + Location((m - PLUG_L, y_gnd, zc)) * Sphere(PLUG_R)
    # the elbow leans 45 deg away from the CH1 probe (toward the empty CH2 sleeve), so the lead leaves the tip in view
    tilt = 45.0 if UP > 0 else 135.0
    e = np.array([0.0, -math.sin(math.radians(tilt)), math.cos(math.radians(tilt))])
    base = np.array([m - ELBOW_X, y_gnd, zc])
    elbow = (Location(tuple(base + e * ELBOW_H / 2)) * Cylinder(PLUG_R, ELBOW_H).rotate(Axis.X, tilt)
             + Location(tuple(base + e * ELBOW_H)) * Sphere(PLUG_R))
    pin = along_x(0.66, m - 0.5, m + 3.0, y_gnd, zc)
    actors = [shape_actor(barrel, GOLD), shape_actor(plunger, GOLD), shape_actor(tip, GOLD),
              shape_actor(boot + elbow, BLACK), shape_actor(pin, GOLD)]
    tip_pt = np.array([m - PROBE_OUT, y_ch1, zc])
    lead_pt = base + e * (ELBOW_H + PLUG_R * 0.6)
    return actors, tip_pt, lead_pt, e


def pen_matrix(tip_case: np.ndarray, target: np.ndarray):
    """Rigid transform case frame -> world: the pen tilted PEN_TILT below horizontal, tail toward PEN_BEARING,
    top shell up (or the LCD, SCREEN_UP), the CH1 tip on target. Returns the 4x4 matrix and the 3x3 rotation."""
    t = math.radians(PEN_TILT)
    b = np.array([*PEN_BEARING, 0.0])
    b /= np.linalg.norm(b)
    xw = b * math.cos(t) + np.array([0, 0, math.sin(t)])          # case +x (nose -> tail)
    up = np.array([0.0, 0.0, 1.0])
    zw = up - up.dot(xw) * xw
    zw *= UP / np.linalg.norm(zw)
    yw = np.cross(zw, xw)
    rot = np.column_stack([xw, yw, zw])
    trans = target - rot @ tip_case
    mat = np.eye(4)
    mat[:3, :3] = rot
    mat[:3, 3] = trans
    return mat, rot


def apply(actors, mat: np.ndarray):
    vm = vtk.vtkMatrix4x4()
    for i in range(4):
        for j in range(4):
            vm.SetElement(i, j, mat[i, j])
    for a in actors:
        t = vtk.vtkTransform()
        t.PostMultiply()
        if a.GetUserTransform() is not None:
            t.Concatenate(a.GetUserTransform())
        t.Concatenate(vm)
        a.SetUserTransform(t)
    return actors


def tube(points, r: float, colour, sides: int = 20, smooth: bool = True) -> vtk.vtkActor:
    pts = vtk.vtkPoints()
    for p in points:
        pts.InsertNextPoint(*p)
    if smooth:
        spline = vtk.vtkParametricSpline()
        spline.SetPoints(pts)
        src = vtk.vtkParametricFunctionSource()
        src.SetParametricFunction(spline)
        src.SetUResolution(300)
        src.Update()
        line = src.GetOutput()
    else:
        line = vtk.vtkPolyData()
        line.SetPoints(pts)
        cell = vtk.vtkCellArray()
        cell.InsertNextCell(len(points))
        for i in range(len(points)):
            cell.InsertCellPoint(i)
        line.SetLines(cell)
    tf = vtk.vtkTubeFilter()
    tf.SetInputData(line)
    tf.SetRadius(r)
    tf.SetNumberOfSides(sides)
    tf.CappingOn()
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(tf.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(mapper)
    pr = a.GetProperty()
    pr.SetColor(*colour)
    pr.SetAmbient(0.18)
    pr.SetDiffuse(0.78)
    pr.SetSpecular(0.35)
    pr.SetSpecularPower(30)
    return a


def hook_clip(pin_world: np.ndarray, bearing_deg: float, rise_deg: float):
    """Micro hook clip gripping a vertical pin at pin_world. Built along -x from the pin (hook at the origin), then
    turned so the body leaves toward bearing_deg (from +x, counter-clockwise, seen from above) rising rise_deg.
    Returns actors and the point and direction where the lead leaves the plunger."""
    parts = []
    nose = Location((-5.5, 0, 0)) * Cone(2.0, 0.8, 5.0).rotate(Axis.Y, 90)
    body = along_x(2.0, -26.0, -8.0, 0, 0)
    flange = along_x(3.0, -27.4, -26.0, 0, 0)
    plunger = along_x(1.6, -33.0, -27.4, 0, 0)
    cap = along_x(2.3, -36.0, -33.0, 0, 0) + Location((-36.0, 0, 0)) * Sphere(2.3)
    parts.append(shape_actor(nose + body + flange + plunger + cap, BLACK))
    # J hook: out of the nose on one side of the pin, round its far side, the point back under the nose
    r = 0.55
    hook = [(-3.0, r, 0.0), (-1.0, r, 0.0), (0.0, r, 0.0)]
    hook += [(r * math.sin(a), r * math.cos(a), 0.0) for a in np.linspace(0.15, math.pi - 0.15, 12)]
    hook += [(0.0, -r, 0.0), (-1.2, -r, 0.0)]
    parts.append(tube(hook, 0.2, STEEL, smooth=True))

    rot_y = vtk.vtkTransform()
    rot_y.PostMultiply()
    rot_y.RotateY(rise_deg)         # body (-x) tips up
    rot_y.RotateZ(bearing_deg - 180.0)
    rot_y.Translate(*pin_world)
    for a in parts:
        a.SetUserTransform(rot_y)
    exit_local = (-38.3, 0.0, 0.0)
    p = np.array(rot_y.TransformPoint(exit_local))
    q = np.array(rot_y.TransformPoint((-39.3, 0.0, 0.0)))
    return parts, p, (q - p) / np.linalg.norm(q - p)


def render_view(actors, focal, position, size=(2400, 1500), angle=30.0) -> Image.Image:
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.SetBackgroundAlpha(0.0)
    for a in actors:
        ren.AddActor(a)
    kit = vtk.vtkLightKit()
    kit.SetKeyLightIntensity(0.95)
    kit.AddLightsToRenderer(ren)
    ren.UseFXAAOn()
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetAlphaBitPlanes(1)
    win.SetMultiSamples(0)
    win.SetSize(*size)
    win.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.SetViewAngle(angle)
    cam.SetFocalPoint(*focal)
    cam.SetPosition(*position)
    cam.SetViewUp(0, 0, 1)
    ren.ResetCameraClippingRange()
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    grab.SetInputBufferTypeToRGBA()
    grab.ReadFrontBufferOff()
    grab.Update()
    w, h, _ = grab.GetOutput().GetDimensions()
    from vtk.util.numpy_support import vtk_to_numpy
    arr = vtk_to_numpy(grab.GetOutput().GetPointData().GetScalars()).reshape(h, w, 4)[::-1]
    im = Image.fromarray(np.ascontiguousarray(arr), "RGBA")
    out = Image.new("RGBA", (w, h), (255, 255, 255, 255))
    out.alpha_composite(im)
    top = (im.getchannel("A").getbbox() or (0, 0, w, h))[1]
    return out.crop((0, max(top - 20, 0), w, h))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cellkeeper_pcb", type=Path)
    ap.add_argument("--glb-cache", type=Path, default=Path("/tmp/probepen-mockup"))
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "img" / "mockup_isospi.png")
    ap.add_argument("--quick", action="store_true", help="only the main view")
    args = ap.parse_args()
    args.glb_cache.mkdir(parents=True, exist_ok=True)

    feat = json.loads((ROOT / "hw" / "out" / "board_features.json").read_text(encoding="utf8"))
    parts = casemod.build_parts(feat)
    hw_y = feat["outline_mm"][1] / 2.0

    # CellKeeper, world frame: x right, y = -KiCad y, z up from the board's underside
    ck_glb = args.glb_cache / "cellkeeper.glb"
    if not ck_glb.is_file():
        export_glb(bare_board(args.cellkeeper_pcb, args.glb_cache / "cellkeeper_bare.kicad_pcb"), ck_glb,
                   drill_origin=False)

    def cellkeeper():
        acts = shift(board_actors(ck_glb), scale=1000.0)
        return shift(acts, dz=-slab_bottom(acts))

    ck = cellkeeper()
    # top of the board itself: the board-sized surfaces (slab, copper, mask), not a part that happens to be 1.6 mm tall
    ck_top = max(a.GetBounds()[5] for a in ck
                 if a.GetBounds()[1] - a.GetBounds()[0] > 100 and a.GetBounds()[5] - a.GetBounds()[4] < 1.8)

    # Pen in the case frame (x along the board from its nose end, y centred, z up from the board's underside)
    pen_glb = export_glb(PCB, args.glb_cache / "probepen.glb", drill_origin=True)
    pen_board = shift(board_actors(pen_glb), dy=-hw_y, scale=1000.0)
    pen_board = shift(pen_board, dz=-slab_bottom(pen_board))
    pen = (pen_board + screen_actor(feat, 0.0)
           + [shape_actor(parts["bottom_shell"], BOT_COL), shape_actor(parts["top_shell"], TOP_COL)])
    extra, tip_case, lead_case, lead_case_dir = probe_and_plug(feat)
    pen += extra

    target = np.array([TARGET_XY[0], -TARGET_XY[1], ck_top + 0.05])
    mat, rot = pen_matrix(tip_case, target)
    apply(pen, mat)
    lead_start = mat[:3, :3] @ lead_case + mat[:3, 3]
    lead_dir = rot @ lead_case_dir

    pin = np.array([CLIP_PIN_XY[0], -CLIP_PIN_XY[1], CLIP_GRIP_Z])
    to_pen = lead_start[:2] - pin[:2]
    bearing = math.degrees(math.atan2(to_pen[1], to_pen[0]))
    clip, lead_end, end_dir = hook_clip(pin, bearing_deg=bearing, rise_deg=18.0)

    # the lead rises out of the plug and drapes across to the clip's plunger
    a, b = lead_start + 4 * lead_dir, lead_end + 8 * end_dir
    sag = lambda f, z: np.array([*(a[:2] + f * (b[:2] - a[:2])), z])  # noqa: E731
    lead = tube([lead_start, a, sag(0.3, a[2] + 3.0), sag(0.65, 0.5 * (a[2] + b[2])), b, lead_end], 0.55, BLACK)

    def near(c, r):
        """The scene without the CellKeeper parts farther than r from c (the close-ups render much faster)."""
        keep = []
        for a in ck:
            b = a.GetBounds()
            d = [max(b[2 * i] - c[i], 0.0, c[i] - b[2 * i + 1]) for i in range(3)]
            if math.hypot(*d) < r:
                keep.append(a)
        return keep + pen + clip + [lead]

    tail = mat[:3, :3] @ np.array([feat["outline_mm"][0], 0.0, 4.0]) + mat[:3, 3]
    tip_world = mat[:3, :3] @ tip_case + mat[:3, 3]
    print("tip", tip_world.round(2), "target", target.round(2), "tail", tail.round(1), "lead", lead_start.round(1))
    focus = (target + pin + tail) / 3
    close = render_view(near(focus, 150.0), focus, focus + np.array([30.0, -230.0, 150.0]), size=(2400, 1500), angle=30)
    if args.quick:
        check = render_view(near(target, 25.0), target, target + np.array([0.0, -0.01, 45.0]), size=(900, 900), angle=30)
        close.convert("RGB").save(args.out, optimize=True)
        check.convert("RGB").save(args.out.with_name("check.png"))
        print(args.out, close.size)
        return
    tipview = render_view(near(target, 45.0), target + np.array([-3.0, 1.0, 2.5]),
                          target + np.array([10.0, -18.0, 48.0]), size=(1200, 900), angle=30)
    # the clip side-on, from the open end of the header row
    along = (lead_end - pin) / np.linalg.norm(lead_end - pin)
    side = np.array([along[1], -along[0], 0.0])
    side *= -1.0 if side[0] > 0 else 1.0
    clipview = render_view(near(pin, 50.0), pin + 14.0 * along,
                           pin + 14.0 * along + 52.0 * side + np.array([0.0, 0.0, 26.0]), size=(1200, 900), angle=30)
    sheet = stack([label(close, "CH1 probe on the isoSPI test pin (TP42, /iso+), GND lead clipped to a header GND pin"),
                   _row(label(tipview, "P100 tip on TP42 /iso+, GND plug in the middle sleeve"),
                        label(clipview, "Micro hook clip on J12 pin 19 (GND)"))], gap=16)
    sheet.convert("RGB").save(args.out, optimize=True)
    print(args.out, sheet.size)


def _row(a: Image.Image, b: Image.Image, gap: int = 0) -> Image.Image:
    out = Image.new("RGBA", (a.width + b.width + gap, max(a.height, b.height)), (255, 255, 255, 255))
    out.alpha_composite(a, (0, 0))
    out.alpha_composite(b, (a.width + gap, 0))
    return out


if __name__ == "__main__":
    main()
