"""Remove In2 supply rail pieces that connect nothing that is not already connected, in hw/routes.py.

hw/rails.py lays the In2 supply rails out as generous strips, and some of them close loops or end in bars
that no via needs. Every such piece is a cut through the ground plane on In2 for nothing. For each supply
net on In2 this keeps its vias (the points where the rail actually feeds something) connected over In2 and
removes the pieces that are not needed for that, trying the largest pieces (width x length) first, so the
narrowest set of strips that still reaches every via stays. hw/tools/trim_stubs.py then shortens what is
left to its last via.

Run: python3 hw/tools/prune_rails.py [--dry-run]     (hw/tools/tidy.sh runs it)
"""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hw" / "tools"))
import json  # noqa: E402

import tidy_routes as T  # noqa: E402
from tidy_routes import pt_seg, seg_seg  # noqa: E402

LAYER = "In2"
NETS = ("+3V3_ANA", "+3V3_DIG", "+5V_VBUS", "+3V0_REF", "+1V1_CORE")
EPS = -0.02         # copper must overlap by this much to count as joined (edges that only meet don't)
SHORTCUT = 2.0       # mm: a rail via is offered a straight stub to any rail of its net this close
STUB_W = 0.5         # mm, or the rail's width if narrower
MIN_PIECE = 1.0      # mm: shorter pieces are joints between strips; removing them frees no plane


def merge(pieces):
    """Join pieces that continue one another (same width, same direction) back into single tracks."""
    out = [list(p) for p in pieces]
    changed = True
    while changed:
        changed = False
        for i in range(len(out)):
            for j in range(len(out)):
                if i == j or out[i] is None or out[j] is None:
                    continue
                a, b = out[i], out[j]
                if a[2] != b[2] or math.dist(a[5:7], b[3:5]) > 1e-3:
                    continue
                d1 = (a[5] - a[3], a[6] - a[4])
                d2 = (b[5] - b[3], b[6] - b[4])
                if abs(d1[0] * d2[1] - d1[1] * d2[0]) > 1e-6 or d1[0] * d2[0] + d1[1] * d2[1] <= 0:
                    continue
                a[5], a[6] = b[5], b[6]
                out[j] = None
                changed = True
    return [tuple(p) for p in out if p]


def fuse(tracks):
    """Merge strips of one width that lie on one line and overlap or touch into a single strip."""
    lines = {}
    for t in tracks:
        a, b = sorted((t[3:5], t[5:7]))
        L = math.dist(a, b)
        if L < 1e-6:
            continue
        u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
        off = round(a[0] * -u[1] + a[1] * u[0], 3)
        key = (t[0], t[1], t[2], round(u[0], 4), round(u[1], 4), off)
        lines.setdefault(key, []).append((a[0] * u[0] + a[1] * u[1], b[0] * u[0] + b[1] * u[1], a, u))
    out = []
    for key, spans in lines.items():
        spans.sort()
        cur = None
        for k0, k1, a, u in spans:
            if cur and k0 <= cur[1] + 1e-4:
                cur[1] = max(cur[1], k1)
                continue
            if cur:
                out.append((key, cur))
            cur = [k0, k1, a, u]
        out.append((key, cur))
    res = []
    for key, (k0, k1, a, u) in out:
        ka = a[0] * u[0] + a[1] * u[1]
        p0 = (a[0] + u[0] * (k0 - ka), a[1] + u[1] * (k0 - ka))
        p1 = (a[0] + u[0] * (k1 - ka), a[1] + u[1] * (k1 - ka))
        res.append((key[0], key[1], key[2], round(p0[0], 4), round(p0[1], 4), round(p1[0], 4), round(p1[1], 4)))
    return res


def main():
    dry = "--dry-run" in sys.argv
    spec = importlib.util.spec_from_file_location("routes", ROOT / "hw/routes.py")
    routes = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(routes)
    segs = list(routes.SEGMENTS)
    obst = ROOT / "hw/out/tidy_obstacles.json"
    bd = T.Board(routes, json.loads(obst.read_text())) if obst.is_file() else None
    removed = []
    added = []
    for net in NETS:
        vias = [(v[1], v[2], v[3] / 2) for v in routes.VIAS if v[0] == net]
        mine = fuse([t for t in segs if t[0] == net and t[1] == LAYER])
        if not mine:
            continue
        # split every strip where a via or another strip of the net meets it, so a loop or bar can lose
        # just the stretch between two junctions
        pieces = []
        for t in mine:
            a, b = t[3:5], t[5:7]
            L = math.dist(a, b)
            u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
            cuts = {0.0, L}
            pts = [v[:2] for v in vias if pt_seg(v[:2], a, b) < t[2] / 2 + v[2] + EPS]
            for o in mine:
                if o is t:
                    continue
                for e in (o[3:5], o[5:7]):
                    if pt_seg(e, a, b) < (t[2] + o[2]) / 2 + EPS:
                        pts.append(e)
            for q in pts:
                k = (q[0] - a[0]) * u[0] + (q[1] - a[1]) * u[1]
                if 0.0 < k < L:
                    cuts.add(round(k, 4))
            cs = sorted(cuts)
            for k0, k1 in zip(cs, cs[1:]):
                if k1 - k0 > 1e-3:
                    pieces.append((t[0], t[1], t[2], round(a[0] + u[0] * k0, 4), round(a[1] + u[1] * k0, 4),
                                   round(a[0] + u[0] * k1, 4), round(a[1] + u[1] * k1, 4)))
        # a via that hangs on a long detour (a bar and a finger round to it) may sit right beside another rail
        # of its net: offer it a straight stub there; the pruning below keeps whichever way is smaller
        if bd is not None:
            new = []
            for v in vias:
                on = [p for p in pieces if pt_seg(v[:2], p[3:5], p[5:7]) < p[2] / 2 + v[2] + EPS]
                if not on:
                    continue
                for p in pieces:
                    if p in on:
                        continue
                    # already linked straight to that strip by a piece of its own
                    if any(seg_seg(o[3:5], o[5:7], p[3:5], p[5:7]) < (o[2] + p[2]) / 2 + EPS for o in on):
                        continue
                    (x1, y1), (x2, y2) = p[3:5], p[5:7]
                    if abs(y1 - y2) < 1e-6 and min(x1, x2) <= v[0] <= max(x1, x2):
                        q = (v[0], y1)
                    elif abs(x1 - x2) < 1e-6 and min(y1, y2) <= v[1] <= max(y1, y2):
                        q = (x1, v[1])
                    else:
                        continue
                    d = math.dist(v[:2], q)
                    w = min(STUB_W, p[2])
                    if 0.05 < d <= SHORTCUT and bd.clear(net, LAYER, v[:2], q, w):
                        new.append((net, LAYER, w, round(v[0], 4), round(v[1], 4), round(q[0], 4), round(q[1], 4)))
            pieces += [t for t in dict.fromkeys(new) if t not in pieces]
            added += [t for t in dict.fromkeys(new) if t not in added]
        pieces = list(dict.fromkeys(pieces))      # overlapping copies of a strip count once
        n = len(pieces)

        def touch_via(i, v):
            t = pieces[i]
            return pt_seg(v[:2], t[3:5], t[5:7]) < t[2] / 2 + v[2] + EPS

        def touch(i, j):
            a, b = pieces[i], pieces[j]
            return seg_seg(a[3:5], a[5:7], b[3:5], b[5:7]) < (a[2] + b[2]) / 2 + EPS

        adj = {i: [j for j in range(n) if j != i and touch(i, j)] for i in range(n)}
        terms = [v for v in vias if any(touch_via(i, v) for i in range(n))]
        vhits = [[i for i in range(n) if touch_via(i, v)] for v in terms]

        def groups(alive):
            """Partition of the terminal vias by what joins them over the live pieces; None if one is cut off."""
            comp, c = {}, 0
            for i in alive:
                if i in comp:
                    continue
                stack = [i]
                comp[i] = c
                while stack:
                    x = stack.pop()
                    for y in adj[x]:
                        if y in alive and y not in comp:
                            comp[y] = c
                            stack.append(y)
                c += 1
            out = []
            for hits in vhits:
                live = [comp[h] for h in hits if h in alive]
                if not live:
                    return None
                out.append(min(live))
            # canonical form: which terminals share a group
            return tuple(out.index(g) for g in out)

        alive = set(range(n))
        want = groups(alive)
        order = sorted(range(n), key=lambda i: -pieces[i][2] * math.dist(pieces[i][3:5], pieces[i][5:7]))
        for i in order:
            if math.dist(pieces[i][3:5], pieces[i][5:7]) < MIN_PIECE:
                continue
            if groups(alive - {i}) == want:
                alive.discard(i)
                removed.append(pieces[i])
        # pieces left joined to none of the net's vias (short joints next to a removed stretch) go too
        reach, stack = set(), [h for hits in vhits for h in hits if h in alive]
        while stack:
            x = stack.pop()
            if x in reach:
                continue
            reach.add(x)
            stack += [y for y in adj[x] if y in alive and y not in reach]
        for i in sorted(alive - reach):
            removed.append(pieces[i])
        alive &= reach
        kept = [pieces[i] for i in sorted(alive)]
        segs = [t for t in segs if not (t[0] == net and t[1] == LAYER)] + merge(kept)
    for t in removed:
        print(f"  {t[0]:10s} w{t[2]:<4} removed  ({t[3]:.2f},{t[4]:.2f})-({t[5]:.2f},{t[6]:.2f})"
              f"  {math.dist(t[3:5], t[5:7]):.1f} mm")
    kept_new = [t for t in added if t not in removed]
    for t in kept_new:
        print(f"  {t[0]:10s} w{t[2]:<4} direct stub  ({t[3]:.2f},{t[4]:.2f})-({t[5]:.2f},{t[6]:.2f})")
    removed = [t for t in removed if t not in added]
    print(f"{len(removed)} In2 rail pieces not needed to join their vias, {len(kept_new)} direct stubs instead")
    if dry or not (removed or kept_new):
        return
    src = (ROOT / "hw/routes.py").read_text()
    header = src[:src.index("SEGMENTS = [")]
    out = [header + "SEGMENTS = ["] + [f"    {t!r}," for t in sorted(segs)]
    out += ["]", "", "ARCS = ["] + [f"    {t!r}," for t in routes.ARCS] + ["]", "", "VIAS = ["]
    out += [f"    {t!r}," for t in routes.VIAS] + ["]", ""]
    (ROOT / "hw/routes.py").write_text("\n".join(out))
    print("wrote hw/routes.py")


if __name__ == "__main__":
    main()
