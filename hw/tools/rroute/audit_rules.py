"""Audit hw/routes.py and the built PCB against docs/ROUTING_GUIDE.md rules."""
from __future__ import annotations

import importlib.util
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hardware.pcb_datum import PCB as DATUM  # noqa: E402
from hw import regulator_ck  # noqa: E402

SUPPLY_NETS = {"GND", "AGND", "+3V3_DIG", "+3V3_ANA", "+5V_VBUS", "+3V0_REF", "+1V1_CORE"}
FAST_NETS = {
    "USB_DP", "USB_DM", "USB_CONN_DP", "USB_CONN_DM",
    "ADC_CLK", "ADC_CLK_MCU", "ADC_CLKB", "ADC_CLKB_MCU", "ADC_ENCA", "ADC_ENCB",
    "LCD_SCK", "LCD_MOSI", "XIN", "XOUT_RAW", "XOUT_XTAL",
    *{f"ADCA_D{i}" for i in range(8)},
    *{f"ADCB_D{i}" for i in range(8)},
}
NOSE_NETS = {
    "CH1_TIP", "CH1_HV_MID", "CH1_VDIV", "CH2_TIP", "CH2_HV_MID", "CH2_VDIV",
    "REF_MID", "CH1_LEGA", "CH2_LEGA", "LED1_A", "LED2_A", "+3V0_REF", "AGND", "+3V3_ANA",
}


def connected_run_lengths(segs: list[tuple[float, float, float, float]]) -> list[float]:
    if not segs:
        return []
    adj = defaultdict(list)

    def key(x, y):
        return (round(x, 3), round(y, 3))

    for idx, (x1, y1, x2, y2) in enumerate(segs):
        adj[key(x1, y1)].append((idx, key(x2, y2)))
        adj[key(x2, y2)].append((idx, key(x1, y1)))

    seen_seg = set()
    lengths = []
    for idx in range(len(segs)):
        if idx in seen_seg:
            continue
        stack = [idx]
        total = 0.0
        while stack:
            cur = stack.pop()
            if cur in seen_seg:
                continue
            seen_seg.add(cur)
            x1, y1, x2, y2 = segs[cur]
            total += math.hypot(x2 - x1, y2 - y1)
            for k in (key(x1, y1), key(x2, y2)):
                for nxt, _ in adj[k]:
                    if nxt not in seen_seg:
                        stack.append(nxt)
        lengths.append(total)
    return lengths


def main() -> int:
    spec = importlib.util.spec_from_file_location("routes", ROOT / "hw" / "routes.py")
    routes = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(routes)

    board_json = ROOT / "hw" / "out" / "rroute_board.json"
    bdata = json.loads(board_json.read_text(encoding="utf8"))

    errors: list[str] = []

    # 1. Zero tracks on In1.Cu
    in1_segs = [s for s in routes.SEGMENTS if s[1] == "In1"]
    if in1_segs:
        errors.append(f"In1.Cu has {len(in1_segs)} tracks (must be 0)")

    # 2. Fast nets never on inner layers; slow signal nets <= 8.0 mm continuous run on In2.Cu
    in2_by_net = defaultdict(list)
    for net, lay, _w, x1, y1, x2, y2 in routes.SEGMENTS:
        if lay in ("In1", "In2"):
            if net in FAST_NETS:
                errors.append(f"Fast net {net} on inner layer {lay}")
            if lay == "In2" and net not in SUPPLY_NETS:
                in2_by_net[net].append((x1, y1, x2, y2))

    for net, segs in sorted(in2_by_net.items()):
        lens = connected_run_lengths(segs)
        mx = max(lens) if lens else 0.0
        if mx > 8.05:
            errors.append(f"{net} In2.Cu continuous run {mx:.2f} mm > 8.0 mm")

    # 3. Nose rule (x < 30.8) and AFE high-Z keepout on inner layers
    ax0, ax1 = DATUM["afe_cutout_x"]
    ay0, ay1 = DATUM["afe_cutout_y"]
    for net, lay, _w, x1, y1, x2, y2 in routes.SEGMENTS:
        if (x1 < 30.7 or x2 < 30.7) and net not in NOSE_NETS:
            errors.append(f"Non-nose net {net} on nose at ({x1:.2f},{y1:.2f})-({x2:.2f},{y2:.2f})")
        if lay in ("In1", "In2"):
            if (ax0 <= x1 <= ax1 and ay0 <= y1 <= ay1) or (ax0 <= x2 <= ax1 and ay0 <= y2 <= ay1):
                errors.append(f"Inner track {net} inside AFE high-Z keepout on {lay}")

    # 4. Zero vias inside SMD pads (except U1.81)
    smd_boxes = [
        p["bbox"] for p in bdata["pads"]
        if not p["pth"] and not p["is_thermal_ep"]
    ]
    for net, vx, vy, _sz, _dr in routes.VIAS:
        for x0, y0, x1, y1 in smd_boxes:
            if x0 <= vx <= x1 and y0 <= vy <= y1:
                errors.append(f"Via for {net} at ({vx:.3f},{vy:.3f}) inside SMD pad [{x0},{y0},{x1},{y1}]")
                break

    # 5. CellKeeper regulator_ck tracks and vias preserved
    ux, uy = (float(v) for v in DATUM["rp2354b_xy"])
    seg_set = {(n, l, round(w, 3), round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4))
               for n, l, w, x1, y1, x2, y2 in routes.SEGMENTS}
    seg_set_rev = {(n, l, round(w, 3), round(x2, 4), round(y2, 4), round(x1, 4), round(y1, 4))
                   for n, l, w, x1, y1, x2, y2 in routes.SEGMENTS}
    for n, l, w, x1, y1, x2, y2 in regulator_ck.TRACKS:
        cand = (n, l, round(w, 3), round(ux + x1, 4), round(uy + y1, 4), round(ux + x2, 4), round(uy + y2, 4))
        if cand not in seg_set and cand not in seg_set_rev:
            errors.append(f"Missing regulator_ck track: {cand}")

    via_set = {(n, round(vx, 3), round(vy, 3)) for n, vx, vy, _s, _d in routes.VIAS}
    for n, vx, vy in regulator_ck.VIAS:
        cand = (n, round(ux + vx, 3), round(uy + vy, 3))
        if cand not in via_set:
            errors.append(f"Missing regulator_ck via: {cand}")

    if errors:
        print(f"AUDIT FAILED ({len(errors)} issues):")
        for e in errors[:30]:
            print("  -", e)
        return 1

    print(
        f"AUDIT PASSED: {len(routes.SEGMENTS)} segments, {len(routes.ARCS)} arcs, {len(routes.VIAS)} vias; "
        f"{len(in2_by_net)} slow nets with short In2 jumpers (max {max((max(connected_run_lengths(v)) for v in in2_by_net.values()), default=0.0):.2f} mm)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
