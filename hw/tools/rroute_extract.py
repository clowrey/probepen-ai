"""Extract clean-slate board geometry and fixed CellKeeper MCU copper for the Rust router (rroute).

Reads a placed, unrouted board (hw/probepen_ai.kicad_pcb from hw/gen_pcb.py) and writes JSON
containing exact per-layer pad polygons, PTH/NPTH holes, board outline, rule areas, copper zones,
netclasses, and the fixed CellKeeper MCU regulator copper (hw/regulator_ck.py).

Run with KiCad's Python:
    kicad-python hw/tools/rroute_extract.py hw/probepen_ai.kicad_pcb hw/out/rroute_board.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hardware.pcb_datum import PCB as DATUM  # noqa: E402
from hw import design, regulator_ck  # noqa: E402
from hw.gen_pcb import OX, OY  # noqa: E402

LAYERS = {
    pcbnew.F_Cu: "F",
    pcbnew.In1_Cu: "In1",
    pcbnew.In2_Cu: "In2",
    pcbnew.B_Cu: "B",
}

EXTRA_ANALOG_NETS = {
    "CH1_FB", "CH2_FB", "CH1_GSW", "CH2_GSW", "CH1_LEGA", "CH2_LEGA",
    "REF_SET", "REF_MID_DRV", "REFBUF_B", "CH1_PIVOT", "CH2_PIVOT",
    "CH1_OFS1", "CH2_OFS1",
}


def mm(v: int) -> float:
    return v / 1e6


def pt(p) -> list[float]:
    return [round(mm(p.x) - OX, 4), round(mm(p.y) - OY, 4)]


def outlines(polyset: pcbnew.SHAPE_POLY_SET) -> list[list[list[float]]]:
    out = []
    for i in range(polyset.OutlineCount()):
        o = polyset.Outline(i)
        if o.PointCount() >= 3:
            out.append([pt(o.CPoint(k)) for k in range(o.PointCount())])
    return out


def clean_net(name: str) -> str:
    return name[1:] if name.startswith("/") else name


def extract(src: Path, dst: Path) -> None:
    board = pcbnew.LoadBoard(str(src))
    pads = []
    holes = []
    nc_idx = 0

    for fp in board.GetFootprints():
        ref = fp.GetReference()
        fp_clr = fp.GetLocalClearance() or 0
        pad_idx = 0
        for pad in fp.Pads():
            pad_idx += 1
            is_npth = pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
            is_pth = pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
            raw_net = clean_net(pad.GetNetname())
            if is_npth:
                if pad.HasHole():
                    d = pad.GetDrillSize()
                    holes.append({
                        "net": "",
                        "xy": pt(pad.GetPosition()),
                        "r": round(mm(max(d.x, d.y)) / 2.0, 4),
                        "npth": True,
                        "ref": ref,
                    })
                continue

            if not raw_net or raw_net.startswith("unconnected-"):
                nc_idx += 1
                net = f"__NC__{ref}_{pad.GetNumber() or pad_idx}_{nc_idx}"
            else:
                net = raw_net

            if pad.HasHole():
                d = pad.GetDrillSize()
                holes.append({
                    "net": net,
                    "xy": pt(pad.GetPosition()),
                    "r": round(mm(max(d.x, d.y)) / 2.0, 4),
                    "npth": False,
                    "ref": ref,
                })

            center = pt(pad.GetPosition())
            pad_num = pad.GetNumber()
            pad_clr = round(mm(max(fp_clr, pad.GetLocalClearance() or 0)), 4)
            for lid, lname in LAYERS.items():
                if not pad.IsOnLayer(lid):
                    continue
                ps = pcbnew.SHAPE_POLY_SET()
                pad.TransformShapeToPolygon(ps, lid, 0, pcbnew.FromMM(0.002), pcbnew.ERROR_INSIDE)
                for poly in outlines(ps):
                    xs = [p[0] for p in poly]
                    ys = [p[1] for p in poly]
                    pads.append({
                        "ref": ref,
                        "pad": pad_num,
                        "net": net,
                        "layer": lname,
                        "center": center,
                        "bbox": [min(xs), min(ys), max(xs), max(ys)],
                        "poly": poly,
                        "clr": pad_clr,
                        "pth": bool(is_pth),
                        "is_thermal_ep": bool(ref == "U1" and pad_num == "81"),
                    })

    areas = []
    zones = []
    for z in board.Zones():
        lays = [ln for lid, ln in LAYERS.items() if z.IsOnLayer(lid)]
        if not lays:
            continue
        if z.GetIsRuleArea():
            areas.append({
                "name": z.GetZoneName(),
                "layers": lays,
                "no_tracks": bool(z.GetDoNotAllowTracks()),
                "no_vias": bool(z.GetDoNotAllowVias()),
                "no_pour": bool(z.GetDoNotAllowZoneFills()),
                "polys": outlines(z.Outline()),
            })
        else:
            zones.append({
                "name": z.GetZoneName(),
                "net": clean_net(z.GetNetname()),
                "priority": int(z.GetAssignedPriority()),
                "clearance": round(mm(z.GetLocalClearance()), 4),
                "layers": lays,
                "polys": outlines(z.Outline()),
            })

    edge = pcbnew.SHAPE_POLY_SET()
    board.GetBoardPolygonOutlines(edge, False)

    netclass = dict(design.NETCLASS)
    for n in EXTRA_ANALOG_NETS:
        if n in design.NETS:
            netclass[n] = "ANALOG"
    for name, ni in board.GetNetsByName().items():
        cn = clean_net(str(name))
        if cn and not cn.startswith("unconnected-") and cn not in netclass:
            netclass[cn] = ni.GetNetClassName()

    ux, uy = (float(v) for v in DATUM["rp2354b_xy"])
    fixed_segments = [
        [net, layer, round(float(w), 4), round(ux + x1, 4), round(uy + y1, 4), round(ux + x2, 4), round(uy + y2, 4)]
        for net, layer, w, x1, y1, x2, y2 in regulator_ck.TRACKS
    ]
    fixed_vias = [
        [net, round(ux + x, 4), round(uy + y, 4), 0.45, 0.25]
        for net, x, y in regulator_ck.VIAS
    ]

    data = {
        "board": {
            "length": float(DATUM["length"]),
            "width": float(DATUM["width"]),
            "ux": ux,
            "uy": uy,
            "ad9288_xy": [float(v) for v in DATUM["ad9288_xy"]],
            "afe_cutout_x": [float(v) for v in DATUM["afe_cutout_x"]],
            "afe_cutout_y": [float(v) for v in DATUM["afe_cutout_y"]],
        },
        "edge": outlines(edge),
        "pads": pads,
        "holes": holes,
        "areas": areas,
        "zones": zones,
        "netclass": netclass,
        "fixed_segments": fixed_segments,
        "fixed_vias": fixed_vias,
    }
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(data), encoding="utf8")
    print(
        f"wrote {dst}: {len(pads)} pad shapes, {len(holes)} holes, "
        f"{len(areas)} rule areas, {len(zones)} zones, "
        f"{len(fixed_segments)} fixed segs, {len(fixed_vias)} fixed vias"
    )


if __name__ == "__main__":
    extract(Path(sys.argv[1]), Path(sys.argv[2]))
