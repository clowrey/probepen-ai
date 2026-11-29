"""Stitch stranded outer-layer ground pour pieces to the inner ground planes.

After the zones are filled, every piece of a GND / AGND pour on F.Cu or B.Cu that holds no via of its net gets one,
at a point that is
  - inside the piece, at least 0.22 mm from its edge (the pour already keeps its clearance to other nets, so the
    via pad and drill then keep theirs on that layer),
  - over a filled zone of the same net on an inner layer (so the via actually ties the piece to a plane),
  - at least 0.35 mm (0.10 drill radius + 0.25 hole clearance) from every other net's copper on every other layer,
  - outside rule areas that forbid vias.

With --inner it does the same for the inner planes: a pocket of In1 / In2 ground that rails and tracks
fence in has no via, so KiCad's island removal deletes it and leaves a hole in the plane. Island removal is
switched off for the fill, each such pocket gets a via (to ground on another layer), and removal is switched
back on, so pockets that found no site still go.

Run with KiCad's Python:
    kicad-python hw/tools/stitch_islands.py IN.kicad_pcb OUT.kicad_pcb [--inner]
"""
import math
import sys

import pcbnew

NETS = ("/GND", "/AGND")
VIA, DRILL = 0.45, 0.25
EDGE_IN = 0.22
CLEAR = 0.38
VIA_PAD_CLEAR = VIA / 2 + 0.02
MM, TO = pcbnew.FromMM, pcbnew.ToMM
OUTER = (pcbnew.F_Cu, pcbnew.B_Cu)
INNER = (pcbnew.In1_Cu, pcbnew.In2_Cu)


def seg_dist(px, py, ax, ay, bx, by):
    l2 = (bx - ax) ** 2 + (by - ay) ** 2
    k = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / l2))
    return math.hypot(px - ax - k * (bx - ax), py - ay - k * (by - ay))


def main(src, dst, inner=False):
    b = pcbnew.LoadBoard(src)
    layers = INNER if inner else OUTER
    saved = []
    if inner:
        for z in b.Zones():
            if not z.GetIsRuleArea() and z.GetNetname() in NETS and any(z.IsOnLayer(il) for il in INNER):
                saved.append((z, z.GetIslandRemovalMode()))
                z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    tracks = list(b.GetTracks())
    pads = [p for fp in b.GetFootprints() for p in fp.Pads()]
    no_via = [z for z in b.Zones() if z.GetIsRuleArea() and z.GetDoNotAllowVias()]
    added = 0
    for zone in b.Zones():
        net = zone.GetNetname()
        if zone.GetIsRuleArea() or net not in NETS:
            continue
        for layer in layers:
            if not zone.IsOnLayer(layer):
                continue
            fill = zone.GetFilledPolysList(layer)
            for k in range(fill.OutlineCount()):
                piece = pcbnew.SHAPE_POLY_SET()
                piece.AddOutline(fill.Outline(k))
                if any(t.GetClass() == "PCB_VIA" and t.GetNetname() == net and piece.Contains(t.GetPosition())
                       for t in tracks):
                    continue
                if any(p.GetNetname() == net and p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and piece.Contains(p.GetPosition())
                       for p in pads):
                    continue
                inner = pcbnew.SHAPE_POLY_SET(piece)
                inner.Deflate(MM(EDGE_IN), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, MM(0.01))
                cands = []
                for o in range(inner.OutlineCount()):
                    line = inner.Outline(o)
                    cands += [line.CPoint(i) for i in range(line.PointCount())]
                # then a 0.25 mm grid over the piece, so a pocket with no usable corner still finds a spot
                bb = inner.BBox()
                gx = bb.GetLeft()
                while gx <= bb.GetRight():
                    gy = bb.GetTop()
                    while gy <= bb.GetBottom():
                        q = pcbnew.VECTOR2I(int(gx), int(gy))
                        if inner.Contains(q):
                            cands.append(q)
                        gy += MM(0.25)
                    gx += MM(0.25)
                site = None
                for c in cands:
                    cx, cy = TO(c.x), TO(c.y)
                    if any(
                        z.Outline().Contains(c)
                        or any(
                            z.Outline().Contains(pcbnew.VECTOR2I(
                                int(c.x + MM(VIA_PAD_CLEAR * math.cos(2 * math.pi * k / 8))),
                                int(c.y + MM(VIA_PAD_CLEAR * math.sin(2 * math.pi * k / 8))),
                            ))
                            for k in range(8)
                        )
                        for z in no_via
                    ):
                        continue
                    tie = [il for il in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu) if il != layer] \
                        if inner else INNER
                    if not any(z.GetNetname() == net and not z.GetIsRuleArea() and z.IsOnLayer(il)
                               and z.GetFilledPolysList(il).Contains(c) for z in b.Zones() for il in tie):
                        continue
                    ok = True
                    for t in tracks:
                        if t.GetNetname() == net:
                            continue
                        if t.GetClass() == "PCB_VIA":
                            q = t.GetPosition()
                            if math.hypot(TO(q.x) - cx, TO(q.y) - cy) < CLEAR + VIA / 2 + 0.05:
                                ok = False
                                break
                            continue
                        s, e = t.GetStart(), t.GetEnd()
                        if seg_dist(cx, cy, TO(s.x), TO(s.y), TO(e.x), TO(e.y)) < CLEAR + TO(t.GetWidth()) / 2:
                            ok = False
                            break
                    if not ok:
                        continue
                    for p in pads:
                        bb = p.GetBoundingBox()
                        if p.GetNetname() == net:
                            if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and p.GetNumber() not in ("EP", "81", "49", "9", "17", "25"):
                                if TO(bb.GetLeft()) - 0.05 <= cx <= TO(bb.GetRight()) + 0.05 and TO(bb.GetTop()) - 0.05 <= cy <= TO(bb.GetBottom()) + 0.05:
                                    ok = False
                                    break
                            continue
                        dx = max(TO(bb.GetLeft()) - cx, 0, cx - TO(bb.GetRight()))
                        dy = max(TO(bb.GetTop()) - cy, 0, cy - TO(bb.GetBottom()))
                        if math.hypot(dx, dy) < CLEAR:
                            ok = False
                            break
                    if ok:
                        site = c
                        break
                if site is None:
                    print(f"no site: {net} piece on {b.GetLayerName(layer)} near "
                          f"({TO(piece.BBox().GetCenter().x) - 20:.1f}, {TO(piece.BBox().GetCenter().y) - 50:.1f})")
                    continue
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(site)
                v.SetWidth(MM(VIA))
                v.SetDrill(MM(DRILL))
                v.SetNet(zone.GetNet())
                b.Add(v)
                tracks.append(v)
                added += 1
    for z, mode in saved:
        z.SetIslandRemovalMode(mode)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(dst, b)
    print("stitched", added, "pour pieces")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], "--inner" in sys.argv[3:])
