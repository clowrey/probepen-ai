"""Trim supply copper that runs past its last connection, in hw/routes.py.

The In2 supply rails (hw/rails.py) are drawn as fixed strips along the board, and the router's supply
tracks can overshoot too. Where a strip runs on past its last via, pad or joining track it is only an
antenna that splits the ground plane around it. For every track of a supply net, each end that touches
nothing of its own net is pulled back to the farthest point along the track where something does
connects (the centre of that via, or the joining track's end); a track that connects only at one end is removed. Repeats until
nothing changes, since removing one piece can leave the next one open.

Run: python3 hw/tools/trim_stubs.py [--dry-run]   (after kicad-python hw/tools/tidy_extract.py)
hw/tools/tidy.sh runs it before straightening.
"""
from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hw" / "tools"))
from tidy_routes import in_poly, pt_seg, seg_poly  # noqa: E402

SUPPLY = ("+", "GND", "AGND", "VBUS_RAW")
EPS = 0.02          # touching tolerance, mm


def is_supply(net):
    return net.startswith(SUPPLY) or net in SUPPLY


def main():
    dry = "--dry-run" in sys.argv
    spec = importlib.util.spec_from_file_location("routes", ROOT / "hw/routes.py")
    routes = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(routes)
    obst = json.loads((ROOT / "hw/out/tidy_obstacles.json").read_text())
    segs = [list(t) for t in routes.SEGMENTS]
    arcs = list(routes.ARCS)
    vias = list(routes.VIAS)
    pads = {}
    for p in obst["pads"]:
        pads.setdefault((p["net"], p["layer"]), []).append([tuple(q) for q in p["poly"]])
    zones = {}
    for z in obst["zones"]:
        for lay in z["layers"]:
            zones.setdefault((z["net"], lay), []).extend([tuple(q) for q in poly] for poly in z["polys"])

    def contacts(i):
        """(t along track i in mm, reach) for everything of its net touching it, and the track length."""
        n, lay, w, x1, y1, x2, y2 = segs[i]
        a, b = (x1, y1), (x2, y2)
        L = math.dist(a, b)
        u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L) if L > 1e-9 else (1.0, 0.0)
        hw = w / 2
        out = []

        def along(p):
            return (p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1]

        for vn, vx, vy, size, _ in vias:
            if vn == n and pt_seg((vx, vy), a, b) < size / 2 + hw + EPS:
                out.append((along((vx, vy)), size / 2))
        for j, s in enumerate(segs):
            if j == i or s[0] != n or s[1] != lay:
                continue
            c, d = (s[3], s[4]), (s[5], s[6])
            reach = s[2] / 2
            for e in (c, d):
                if pt_seg(e, a, b) < reach + hw + EPS:
                    out.append((along(e), reach))
            for e in (a, b):                       # our end on its body (a tee)
                if pt_seg(e, c, d) < reach + hw + EPS:
                    # the junction is where our centre line meets theirs: copper past it is overshoot
                    k = max(2, int(L / 0.02))
                    ds = [(pt_seg((a[0] + u[0] * L * m / k, a[1] + u[1] * L * m / k), c, d), L * m / k)
                          for m in range(k + 1)]
                    dmin = min(x[0] for x in ds)
                    te = along(e)
                    out.append((min((t for dd, t in ds if dd <= dmin + 1e-3), key=lambda t: abs(t - te)), 0.0))
        for t in arcs:
            if t[0] == n and t[1] == lay:
                for e in ((t[3], t[4]), (t[7], t[8])):
                    if pt_seg(e, a, b) < t[2] / 2 + hw + EPS:
                        out.append((along(e), t[2] / 2))
        for poly in pads.get((n, lay), []) + zones.get((n, lay), []):
            if seg_poly(a, b, poly) < hw + EPS:
                # the stretch of the track over the pad / zone: sample it
                k = max(2, int(L / 0.05))
                ts = [L * m / k for m in range(k + 1)]
                hit = [t for t in ts if in_poly((a[0] + u[0] * t, a[1] + u[1] * t), poly)
                       or seg_poly((a[0] + u[0] * t, a[1] + u[1] * t), (a[0] + u[0] * t, a[1] + u[1] * t), poly) < hw]
                if hit:
                    out += [(min(hit), 0.0), (max(hit), 0.0)]
        return out, L, a, u

    changed = []
    for _ in range(20):
        n_before = len(changed)
        keep = []
        for i in range(len(segs)):
            if segs[i] is None or not is_supply(segs[i][0]):
                continue
            c, L, a, u = contacts(i)
            if not c:
                continue                            # floating: not ours to judge
            lo = min(t for t, _ in c)               # new ends sit on the connecting item's centre
            hi = max(t for t, _ in c)
            lo, hi = max(lo, 0.0), min(hi, L)
            if lo <= EPS and hi >= L - EPS:
                continue                            # both ends connected
            old = tuple(segs[i])
            if hi - lo < max(segs[i][2], 0.05):
                segs[i] = None                      # connects at a single point: the whole track is a stub
                changed.append((old, None))
                continue
            p0 = (round(a[0] + u[0] * lo, 4), round(a[1] + u[1] * lo, 4))
            p1 = (round(a[0] + u[0] * hi, 4), round(a[1] + u[1] * hi, 4))
            segs[i] = [old[0], old[1], old[2], *p0, *p1]
            changed.append((old, tuple(segs[i])))
        if len(changed) == n_before:
            break
    for old, new in changed:
        cut = math.dist(old[3:5], old[5:7]) - (math.dist(new[3:5], new[5:7]) if new else 0)
        print(f"  {old[0]:12s} {old[1]:3s} w{old[2]}  {'removed' if new is None else 'trimmed'} {cut:.2f} mm"
              f"  ({old[3]:.2f},{old[4]:.2f})-({old[5]:.2f},{old[6]:.2f})")
    print(f"{len(changed)} supply tracks trimmed or removed")
    if dry or not changed:
        return
    src = (ROOT / "hw/routes.py").read_text()
    header = src[:src.index("SEGMENTS = [")]
    out = [header + "SEGMENTS = ["] + [f"    {tuple(t)!r}," for t in sorted(tuple(s) for s in segs if s)]
    out += ["]", "", "ARCS = ["] + [f"    {t!r}," for t in arcs] + ["]", "", "VIAS = ["] + [f"    {t!r}," for t in vias] + ["]", ""]
    (ROOT / "hw/routes.py").write_text("\n".join(out))
    print("wrote hw/routes.py")


if __name__ == "__main__":
    main()
