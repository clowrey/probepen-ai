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
# One width per supply net on In2, so the rails are ordinary tracks rather than strips of five widths joined
# by thin links. Enough for what they carry (tens to a few hundred mA on 0.5 oz inner copper).
WIDTH = {"+5V_VBUS": 0.8, "+3V3_DIG": 0.6, "+3V3_ANA": 0.5, "+3V0_REF": 0.3, "+1V1_CORE": 0.6}
SHORTCUT = 2.0       # mm: a rail via is offered a straight stub to any rail of its net this close
STUB_W = 0.5         # mm, or the rail's width if narrower
MIN_PIECE = 1.0      # mm: shorter pieces are joints between strips; removing them frees no plane


def merge(pieces):
    """Join pieces that continue one another at degree-2 corners back into single tracks."""
    out = [list(p) for p in pieces]
    changed = True
    while changed:
        changed = False
        deg = {}
        for p in out:
            if p is None:
                continue
            for pt in (p[3:5], p[5:7]):
                k = (round(pt[0], 3), round(pt[1], 3))
                deg[k] = deg.get(k, 0) + 1
        for i in range(len(out)):
            for j in range(len(out)):
                if i == j or out[i] is None or out[j] is None:
                    continue
                a, b = out[i], out[j]
                if a[2] != b[2] or math.dist(a[5:7], b[3:5]) > 1e-3:
                    continue
                if deg.get((round(a[5], 3), round(a[6], 3)), 0) != 2:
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


def _cross(a, b, c, d):
    """Intersection of the lines a-b and c-d, or None if parallel."""
    r = (b[0] - a[0], b[1] - a[1])
    q = (d[0] - c[0], d[1] - c[1])
    den = r[0] * q[1] - r[1] * q[0]
    if abs(den) < 1e-9:
        return None
    k = ((c[0] - a[0]) * q[1] - (c[1] - a[1]) * q[0]) / den
    return (a[0] + r[0] * k, a[1] + r[1] * k)


def centre_joins(pieces, vias, width):
    """Make every join a centre-line join, so it survives narrowing: a strip end that lies inside another strip
    is moved along its own line onto that strip's centre line, and a via that only the width of a strip
    reached gets a stub to the strip's centre line."""
    out = [list(t) for t in pieces if math.dist(t[3:5], t[5:7]) > 1e-6]
    for t in out:
        for end in (0, 1):
            e = tuple(t[3:5]) if end == 0 else tuple(t[5:7])
            if any(o is not t and pt_seg(e, o[3:5], o[5:7]) < 0.03 for o in out):
                continue                    # already a centre-line join: leave it
            for o in out:
                if o is t:
                    continue
                d = pt_seg(e, o[3:5], o[5:7])
                if d < 0.01 or d >= (t[2] + o[2]) / 2:
                    continue
                x = _cross(t[3:5], t[5:7], o[3:5], o[5:7])
                if x is None or pt_seg(x, o[3:5], o[5:7]) > 0.01 or math.dist(x, e) > (t[2] + o[2]) / 2:
                    continue
                if end == 0:
                    t[3], t[4] = round(x[0], 4), round(x[1], 4)
                else:
                    t[5], t[6] = round(x[0], 4), round(x[1], 4)
                break
    # two parallel strips that overlap only by their widths (a jog in the rail): a 45-degree connector from the
    # end of one onto the other's centre line
    for t in list(out):
        for end in (0, 1):
            e = tuple(t[3:5]) if end == 0 else tuple(t[5:7])
            for o in list(out):
                if o is t or _cross(t[3:5], t[5:7], o[3:5], o[5:7]) is not None:
                    continue
                if pt_seg(e, o[3:5], o[5:7]) >= (t[2] + o[2]) / 2:
                    continue
                a, b = o[3:5], o[5:7]
                L = math.dist(a, b)
                if L < 1e-6:
                    continue
                u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
                k = (e[0] - a[0]) * u[0] + (e[1] - a[1]) * u[1]
                off = abs((e[0] - a[0]) * -u[1] + (e[1] - a[1]) * u[0])
                if off < 0.01:
                    continue
                kq = k + off if k + off <= L else k - off       # step toward the inside of the other strip
                if not 0.0 <= kq <= L:
                    continue
                q = (round(a[0] + u[0] * kq, 4), round(a[1] + u[1] * kq, 4))
                out.append([t[0], t[1], min(t[2], o[2]), e[0], e[1], q[0], q[1]])
                break
    for v in vias:
        if any(pt_seg(v[:2], t[3:5], t[5:7]) < width / 2 + v[2] + EPS for t in out):
            continue
        near = min((t for t in out if math.dist(t[3:5], t[5:7]) > 1e-6), key=lambda t: pt_seg(v[:2], t[3:5], t[5:7]))
        a, b = near[3:5], near[5:7]
        L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
        k = max(0.0, min(1.0, ((v[0] - a[0]) * (b[0] - a[0]) + (v[1] - a[1]) * (b[1] - a[1])) / L2))
        q = (round(a[0] + k * (b[0] - a[0]), 4), round(a[1] + k * (b[1] - a[1]), 4))
        out.append([near[0], near[1], width, round(v[0], 4), round(v[1], 4), q[0], q[1]])
    return [tuple(t) for t in out if math.dist(t[3:5], t[5:7]) > 1e-3]


def _touch(a, b):
    return seg_seg(a[3:5], a[5:7], b[3:5], b[5:7]) < (a[2] + b[2]) / 2 + EPS


def _centre(a, b):
    """A track join: an end of one lies on the other's centre line (not just copper that overlaps at the edges,
    which leaves a notch the plane fills)."""
    return any(pt_seg(e, b[3:5], b[5:7]) < 0.03 for e in (a[3:5], a[5:7])) or \
        any(pt_seg(e, a[3:5], a[5:7]) < 0.03 for e in (b[3:5], b[5:7]))


def _on(v, t):
    return pt_seg(v[:2], t[3:5], t[5:7]) < t[2] / 2 + v[2] + EPS


def partition(pieces, terms, alive, joined=_touch):
    """Which terminal vias the live pieces join together (canonical form); None if one has no copper.
    A via's pad is copper on this layer too, so pieces that touch the same via are joined through it."""
    par = {i: i for i in alive}

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x
    al = sorted(alive)
    for a in range(len(al)):
        for b in range(a + 1, len(al)):
            if joined(pieces[al[a]], pieces[al[b]]):
                par[find(al[a])] = find(al[b])
    lab = []
    for v in terms:
        live = [i for i in al if _on(v, pieces[i])]
        if not live:
            return None
        for i in live[1:]:
            par[find(i)] = find(live[0])
        lab.append(live[0])
    roots = [find(x) for x in lab]
    return tuple(roots.index(g) for g in roots)


def prune(pieces, terms, want, min_piece, joined=_touch):
    """Drop pieces, largest first, while the vias stay joined as in `want`; then pieces no via reaches."""
    alive = set(range(len(pieces)))
    gone = []
    for i in sorted(alive, key=lambda i: -pieces[i][2] * math.dist(pieces[i][3:5], pieces[i][5:7])):
        if math.dist(pieces[i][3:5], pieces[i][5:7]) < min_piece:
            continue
        if partition(pieces, terms, alive - {i}, joined) == want:
            alive.discard(i)
            gone.append(pieces[i])
    reach, stack = set(), [i for i in alive if any(_on(v, pieces[i]) for v in terms)]
    while stack:
        x = stack.pop()
        if x in reach:
            continue
        reach.add(x)
        stack += [y for y in alive if y not in reach and joined(pieces[x], pieces[y])]
    gone += [pieces[i] for i in sorted(alive - reach)]
    return [pieces[i] for i in sorted(reach) if math.dist(pieces[i][3:5], pieces[i][5:7]) > 1e-3], gone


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
    resized = []
    for net in NETS:
        vias = [(v[1], v[2], v[3] / 2) for v in routes.VIAS if v[0] == net]
        mine = [t for t in fuse([t for t in segs if t[0] == net and t[1] == LAYER]) if math.dist(t[3:5], t[5:7]) > 1e-6]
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
        terms = [v for v in vias if any(pt_seg(v[:2], t[3:5], t[5:7]) < t[2] / 2 + v[2] + EPS for t in pieces)]
        want = partition(pieces, terms, set(range(len(pieces))))
        kept, gone = prune(pieces, terms, want, MIN_PIECE)
        removed += gone
        # ordinary tracks: centre-line joins, one width for the net (narrowing only frees plane; a thin link is
        # widened only where it clears), then a second pass that drops joints the new joins made redundant
        target = WIDTH.get(net)
        if target is not None:
            sized = []
            for t in centre_joins(kept, terms, target):
                w = target
                if w > t[2] and bd is not None and not bd.clear(net, LAYER, t[3:5], t[5:7], w):
                    w = t[2]
                sized.append((t[0], t[1], w) + tuple(t[3:]))
            sized = list(dict.fromkeys(sized))
            if partition(sized, terms, set(range(len(sized))), _centre) == want:
                sized, _ = prune(sized, terms, want, 0.0, _centre)
                resized.extend(b for b in sized if b not in kept)
                kept = sized
            else:
                print(f"  {net}: one width would leave a via or a join without copper; widths kept")
        segs = [t for t in segs if not (t[0] == net and t[1] == LAYER)] + merge(kept)
    for t in removed:
        print(f"  {t[0]:10s} w{t[2]:<4} removed  ({t[3]:.2f},{t[4]:.2f})-({t[5]:.2f},{t[6]:.2f})"
              f"  {math.dist(t[3:5], t[5:7]):.1f} mm")
    kept_new = [t for t in added if t not in removed]
    for t in kept_new:
        print(f"  {t[0]:10s} w{t[2]:<4} direct stub  ({t[3]:.2f},{t[4]:.2f})-({t[5]:.2f},{t[6]:.2f})")
    removed = [t for t in removed if t not in added]
    print(f"{len(removed)} In2 rail pieces not needed to join their vias, {len(kept_new)} direct stubs instead,"
          f" {len(resized)} resized to the net's width")
    if dry or not (removed or kept_new or resized):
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
