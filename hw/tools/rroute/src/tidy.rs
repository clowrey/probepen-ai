use std::collections::{HashMap, HashSet};

use crate::geom::{
    dist, in_poly, octi_dir, octi_turn_steps, pt_poly_boundary_dist, pt_poly_dist,
    pt_poly_signed_dist, pt_seg_dist, seg_poly_dist, seg_seg_dist, BBox, Pt, SpatialGrid,
};
use crate::grid::{wx, wy};
use crate::model::{ArcSeg, BoardModel, Pad, Seg, Via, LAYER_B, LAYER_IN1, LAYER_IN2, VIA_DRILL_R, VIA_PAD_R};
use crate::solver::NetRoute;

const BEND_COST: f64 = 0.45;
const OFF_ANGLE_COST: f64 = 1.0;
const MIN_GAIN: f64 = 0.04;

/// Returns `Some(true)` for horizontally elongated pads, `Some(false)` for vertically elongated pads,
/// and `None` for compact, thermal-EP, or giant bus pads (> 2.0 mm minor axis).
pub fn pad_elongation(p: &Pad) -> Option<bool> {
    if p.is_thermal_ep {
        return None;
    }
    let sx = p.bbox.x1 - p.bbox.x0;
    let sy = p.bbox.y1 - p.bbox.y0;
    if sx.min(sy) > 2.0 {
        return None;
    }
    if sx >= 1.15 && sx >= sy * 1.8 {
        Some(true)
    } else if sy >= 1.15 && sy >= sx * 1.8 {
        Some(false)
    } else {
        None
    }
}

#[inline]
pub fn pkey(p: Pt) -> (i64, i64) {
    ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64)
}

#[inline]
pub fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

pub fn routes_to_segments(
    board: &BoardModel,
    routes: &[NetRoute],
) -> (Vec<Seg>, Vec<ArcSeg>, Vec<Via>, HashSet<usize>) {
    let mut segs: Vec<Seg> = board.fixed_segs.clone();
    let mut pre_arcs: Vec<ArcSeg> = Vec::new();
    let mut locked_nets: HashSet<usize> = HashSet::new();
    let mut vias: Vec<Via> = board.fixed_vias.clone();

    let fixed_vpts: Vec<(usize, Pt)> = board
        .fixed_vias
        .iter()
        .map(|v| (v.net_id, v.xy))
        .collect();
    let mut seen_seg: HashSet<(usize, usize, (i64, i64), (i64, i64))> = HashSet::new();

    for r in routes {
        if !r.pre_segs.is_empty() || !r.pre_arcs.is_empty() {
            locked_nets.insert(r.net_id);
            segs.extend(r.pre_segs.iter().cloned());
            pre_arcs.extend(r.pre_arcs.iter().cloned());
        }
        let mut net_vpts: Vec<Pt> = fixed_vpts
            .iter()
            .filter(|(nid, _)| *nid == r.net_id)
            .map(|(_, p)| *p)
            .collect();
        for &(ix, iy) in &r.vias {
            let vp = Pt::new(round4(wx(ix)), round4(wy(iy)));
            net_vpts.push(vp);
            vias.push(Via {
                net_id: r.net_id,
                xy: vp,
                size: crate::model::VIA_DIAM,
                drill: crate::model::VIA_DRILL,
                fixed: false,
            });
        }

        let snap_pt = |mut pt: Pt| -> Pt {
            pt.x = round4(pt.x);
            pt.y = round4(pt.y);
            for &vp in &net_vpts {
                if dist(pt, vp) < 0.04 {
                    return vp;
                }
            }
            for s in &board.fixed_segs {
                if s.net_id == r.net_id {
                    if dist(pt, s.a) < 0.045 {
                        return s.a;
                    }
                    if dist(pt, s.b) < 0.045 {
                        return s.b;
                    }
                }
            }
            pt
        };

        for (gp_idx, gp) in r.paths.iter().enumerate() {
            if gp.cells.len() < 2 {
                continue;
            }
            let net_pads_on_layer: Vec<&Pad> = board.nets[r.net_id]
                .pad_ids
                .iter()
                .map(|&pid| &board.pads[pid])
                .filter(|p| {
                    p.layer == gp.layer
                        && !p.is_thermal_ep
                        && (p.bbox.x1 - p.bbox.x0).min(p.bbox.y1 - p.bbox.y0) <= 2.0
                })
                .collect();
            let is_pin_or_via = |q: Pt| -> bool {
                net_vpts.iter().any(|&vp| dist(q, vp) < 0.045)
                    || board.fixed_segs.iter().any(|s| {
                        s.net_id == r.net_id && (dist(q, s.a) < 0.045 || dist(q, s.b) < 0.045)
                    })
                    || net_pads_on_layer
                        .iter()
                        .any(|p| dist(q, p.center) < 0.04)
            };

            // Merge collinear grid points (preserving via and pad-center vertices)
            let mut pts: Vec<Pt> = Vec::new();
            for &(ix, iy) in &gp.cells {
                let p = Pt::new(wx(ix), wy(iy));
                if pts.len() >= 2 {
                    let a = pts[pts.len() - 2];
                    let b = pts[pts.len() - 1];
                    if !is_pin_or_via(b) {
                        let d1 = octi_dir(b.x - a.x, b.y - a.y);
                        let d2 = octi_dir(p.x - b.x, p.y - b.y);
                        if d1.is_some() && d1 == d2 {
                            pts.pop();
                        }
                    }
                }
                pts.push(p);
            }

            let end_touches_other_path = |ep: Pt| -> bool {
                r.paths.iter().enumerate().any(|(i2, gp2)| {
                    i2 != gp_idx
                        && gp2.layer == gp.layer
                        && gp2.cells.iter().any(|&(ix2, iy2)| {
                            let q = Pt::new(wx(ix2), wy(iy2));
                            dist(q, ep) < 1e-4
                        })
                })
            };

            // Drop redundant intra-pad paths that never leave one pad or hit a via/fixed_seg/other path
            if pts.len() >= 2 {
                let end_touches_via_or_fixed = |ep: Pt| -> bool {
                    net_vpts.iter().any(|&vp| dist(ep, vp) < 0.045)
                        || board.fixed_segs.iter().any(|s| {
                            s.net_id == r.net_id && (dist(ep, s.a) < 0.045 || dist(ep, s.b) < 0.045)
                        })
                };
                if !end_touches_via_or_fixed(pts[0])
                    && !end_touches_via_or_fixed(*pts.last().unwrap())
                    && !end_touches_other_path(pts[0])
                    && !end_touches_other_path(*pts.last().unwrap())
                    && net_pads_on_layer.iter().any(|p| {
                        pts.iter().all(|&q| in_poly(q, &p.poly))
                    })
                {
                    continue;
                }
            }

            let normalize_pad_end = |path: &mut Vec<Pt>, skip_pad_id: Option<usize>| -> Option<usize> {
                if path.is_empty()
                    || end_touches_other_path(path[0])
                    || net_vpts.iter().any(|&vp| dist(path[0], vp) < 0.045)
                    || board.fixed_segs.iter().any(|s| {
                        s.net_id == r.net_id
                            && (dist(path[0], s.a) < 0.045 || dist(path[0], s.b) < 0.045)
                    })
                {
                    return None;
                }
                let best_pad = net_pads_on_layer
                    .iter()
                    .copied()
                    .filter(|p| Some(p.id) != skip_pad_id)
                    .filter_map(|p| {
                        let d_poly = pt_poly_dist(path[0], &p.poly);
                        if d_poly <= gp.width * 0.5 + 0.03 {
                            Some((p, d_poly, dist(path[0], p.center)))
                        } else {
                            None
                        }
                    })
                    .min_by(|a, b| {
                        a.1.partial_cmp(&b.1)
                            .unwrap()
                            .then_with(|| a.2.partial_cmp(&b.2).unwrap())
                    })
                    .map(|x| x.0);
                let Some(p) = best_pad else {
                    return None;
                };
                while path.len() >= 2
                    && pt_poly_dist(path[1], &p.poly) <= 0.015
                    && !end_touches_other_path(path[0])
                    && !net_vpts.iter().any(|&vp| dist(path[1], vp) < 0.045)
                    && !net_pads_on_layer
                        .iter()
                        .any(|o| o.id != p.id && pt_poly_dist(path[1], &o.poly) <= 0.02)
                {
                    path.remove(0);
                }
                let pc = Pt::new(round4(p.center.x), round4(p.center.y));
                match pad_elongation(p) {
                    Some(true) if (path[0].x - pc.x).abs() >= 0.18 => {
                        let margin =
                            (gp.width * 0.5 + 0.05).min((p.bbox.x1 - p.bbox.x0) * 0.3);
                        let ex = round4(path[0].x.clamp(p.bbox.x0 + margin, p.bbox.x1 - margin));
                        let exit_pt = Pt::new(ex, pc.y);
                        if dist(path[0], exit_pt) < 1e-4 {
                            path.insert(0, pc);
                        } else {
                            path.insert(0, exit_pt);
                            path.insert(0, pc);
                        }
                    }
                    Some(false) if (path[0].y - pc.y).abs() >= 0.18 => {
                        let margin =
                            (gp.width * 0.5 + 0.05).min((p.bbox.y1 - p.bbox.y0) * 0.3);
                        let ey = round4(path[0].y.clamp(p.bbox.y0 + margin, p.bbox.y1 - margin));
                        let exit_pt = Pt::new(pc.x, ey);
                        if dist(path[0], exit_pt) < 1e-4 {
                            path.insert(0, pc);
                        } else {
                            path.insert(0, exit_pt);
                            path.insert(0, pc);
                        }
                    }
                    _ => {
                        if dist(path[0], pc) > 1e-4 {
                            path.insert(0, pc);
                        } else {
                            path[0] = pc;
                        }
                    }
                }
                Some(p.id)
            };

            let start_pad = normalize_pad_end(&mut pts, None);
            pts.reverse();
            let _end_pad = normalize_pad_end(&mut pts, start_pad);
            pts.reverse();
            pts.dedup_by(|a, b| dist(*a, *b) <= 1e-4);

            for &p in &net_pads_on_layer {
                if pts.iter().all(|&q| dist(q, p.center) >= 0.04) && pts.len() >= 2 {
                    let mut best_idx = None;
                    let mut best_d = gp.width * 0.5 + 0.02;
                    let mut best_proj = Pt::new(0.0, 0.0);
                    for (si, w) in pts.windows(2).enumerate() {
                        let d_seg = seg_poly_dist(w[0], w[1], &p.poly);
                        if d_seg <= best_d {
                            let dx = w[1].x - w[0].x;
                            let dy = w[1].y - w[0].y;
                            let l2 = dx * dx + dy * dy;
                            let t = if l2 > 1e-8 {
                                (((p.center.x - w[0].x) * dx + (p.center.y - w[0].y) * dy) / l2).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let pr = Pt::new(round4(w[0].x + dx * t), round4(w[0].y + dy * t));
                            if pt_poly_dist(pr, &p.poly) <= gp.width * 0.5 + 0.02 {
                                best_d = d_seg;
                                best_idx = Some(si);
                                best_proj = pr;
                            }
                        }
                    }
                    if let Some(si) = best_idx {
                        if dist(best_proj, pts[si]) > 0.02 && dist(best_proj, pts[si + 1]) > 0.02 {
                            pts.insert(si + 1, best_proj);
                        }
                        let a = snap_pt(best_proj);
                        let b = Pt::new(round4(p.center.x), round4(p.center.y));
                        if dist(a, b) > 1e-4 {
                            let ka = pkey(a);
                            let kb = pkey(b);
                            let edge = if ka <= kb { (ka, kb) } else { (kb, ka) };
                            if seen_seg.insert((r.net_id, gp.layer, edge.0, edge.1)) {
                                segs.push(Seg {
                                    net_id: r.net_id,
                                    layer: gp.layer,
                                    width: gp.width,
                                    a,
                                    b,
                                    fixed: false,
                                });
                            }
                        }
                    }
                }
            }

            for w in pts.windows(2) {
                let a = snap_pt(w[0]);
                let b = snap_pt(w[1]);
                if dist(a, b) > 1e-4 {
                    let ka = pkey(a);
                    let kb = pkey(b);
                    let edge = if ka <= kb { (ka, kb) } else { (kb, ka) };
                    if seen_seg.insert((r.net_id, gp.layer, edge.0, edge.1)) {
                        segs.push(Seg {
                            net_id: r.net_id,
                            layer: gp.layer,
                            width: gp.width,
                            a,
                            b,
                            fixed: false,
                        });
                    }
                }
            }
        }
    }
    (segs, pre_arcs, vias, locked_nets)
}

pub struct ClearEnv<'a> {
    board: &'a BoardModel,
    vias: &'a [Via],
    via_grid: SpatialGrid,
    reg_zones: Vec<(usize, usize, BBox, Vec<Pt>)>,
    no_track_areas: Vec<(usize, BBox, Vec<Pt>)>,
    mcu_core_polys: Vec<(BBox, Vec<Pt>)>,
    b3v3_spokes: Vec<(Pt, Pt)>,
    mcu_3v3_layer: usize,
}

impl<'a> ClearEnv<'a> {
    pub fn new(board: &'a BoardModel, vias: &'a [Via]) -> Self {
        let mut via_grid = SpatialGrid::new(1.0);
        for (i, v) in vias.iter().enumerate() {
            via_grid.insert(i, BBox::from_pts(&[v.xy]).expanded(0.4));
        }
        let mut reg_zones = Vec::new();
        for z in &board.zones {
            if z.name.starts_with("regulator ") && !(z.name == "regulator +1V1_CORE" && z.priority >= 14) {
                for poly in &z.polys {
                    let bb = BBox::from_pts(poly);
                    for l in 0..4 {
                        if z.layers[l] {
                            reg_zones.push((l, z.net_id, bb, poly.clone()));
                        }
                    }
                }
            }
        }
        let mut no_track_areas = Vec::new();
        for a in &board.areas {
            if a.no_tracks {
                for poly in &a.polys {
                    let bb = BBox::from_pts(poly);
                    for l in 0..4 {
                        if a.layers[l] {
                            no_track_areas.push((l, bb, poly.clone()));
                        }
                    }
                }
            }
        }
        let inner_core = vec![
            Pt::new(board.ux - 2.85, board.uy - 2.85),
            Pt::new(board.ux + 2.85, board.uy - 2.85),
            Pt::new(board.ux + 2.85, board.uy + 2.85),
            Pt::new(board.ux - 2.85, board.uy + 2.85),
        ];
        let mcu_core_polys = vec![(BBox::from_pts(&inner_core), inner_core)];
        let b3v3_spokes: Vec<(Pt, Pt)> = board
            .fixed_vias
            .iter()
            .filter(|v| {
                board.net_name(v.net_id) == "+3V3_DIG"
                    && (v.xy.x - board.ux).abs() < 4.4
                    && (v.xy.y - board.uy).abs() < 4.4
            })
            .map(|v| {
                (
                    v.xy,
                    Pt::new(
                        v.xy.x.clamp(board.ux - 1.5, board.ux + 1.5),
                        v.xy.y.clamp(board.uy - 1.5, board.uy + 1.5),
                    ),
                )
            })
            .collect();
        let mcu_3v3_layer = if board
            .zones
            .iter()
            .any(|z| z.name == "In2 +3V3_DIG under MCU" && z.layers[LAYER_IN2])
        {
            LAYER_IN2
        } else {
            LAYER_B
        };
        Self {
            board,
            vias,
            via_grid,
            reg_zones,
            no_track_areas,
            mcu_core_polys,
            b3v3_spokes,
            mcu_3v3_layer,
        }
    }

    /// Return true if straight segment `(a, b)` satisfies every clearance and keepout constraint.
    pub fn seg_clear(
        &self,
        net_id: usize,
        layer: usize,
        a: Pt,
        b: Pt,
        w: f64,
        segs: &[Option<Seg>],
        seg_grids: &[SpatialGrid; 4],
    ) -> bool {
        self.seg_clear_impl(net_id, layer, a, b, w, segs, seg_grids, None)
    }

    /// Variant for tangent-arc fillet chords: enforces the physical DRC clearance floor unconditionally
    /// and permits a chord closer than the soft router margin (`min_clearance`) only when it stays at
    /// least as clear as the original corner legs `(leg1, leg2)`.
    pub fn seg_clear_fillet(
        &self,
        net_id: usize,
        layer: usize,
        a: Pt,
        b: Pt,
        w: f64,
        orig_leg1: (Pt, Pt),
        orig_leg2: (Pt, Pt),
        segs: &[Option<Seg>],
        seg_grids: &[SpatialGrid; 4],
    ) -> bool {
        self.seg_clear_impl(net_id, layer, a, b, w, segs, seg_grids, Some((orig_leg1, orig_leg2)))
    }

    fn hard_clearance(&self, net_a: usize, net_b: usize) -> f64 {
        if net_a == net_b {
            return 0.0;
        }
        let na = &self.board.nets[net_a];
        let nb = &self.board.nets[net_b];
        if na.is_hv || nb.is_hv {
            0.42
        } else {
            0.104
        }
    }

    fn seg_clear_impl(
        &self,
        net_id: usize,
        layer: usize,
        a: Pt,
        b: Pt,
        w: f64,
        segs: &[Option<Seg>],
        seg_grids: &[SpatialGrid; 4],
        orig_legs: Option<((Pt, Pt), (Pt, Pt))>,
    ) -> bool {
        if layer == LAYER_IN1 {
            return false;
        }
        let hw = w * 0.5;
        let net = &self.board.nets[net_id];

        // Nose rule
        if (a.x < 30.8 || b.x < 30.8) && !net.is_nose_ok {
            return false;
        }

        // PTH & NPTH holes
        for h in &self.board.holes {
            if h.npth || h.net_id != Some(net_id) {
                let hole_clr = if orig_legs.is_some() { 0.252 } else { 0.255 };
                if h.dist_from_seg(a, b) < hole_clr + hw {
                    return false;
                }
            }
        }

        let bb = BBox::from_pts(&[a, b]).expanded(hw + 0.50);

        // Rule areas
        for (al, abb, poly) in &self.no_track_areas {
            if *al == layer && bb.overlaps(abb) && seg_poly_dist(a, b, poly) < hw {
                return false;
            }
        }
        if !matches!(net.name.as_str(), "+3V3_DIG" | "+1V1_CORE" | "GND") {
            for (mbb, poly) in &self.mcu_core_polys {
                if bb.overlaps(mbb) && seg_poly_dist(a, b, poly) < hw + 0.01 {
                    return false;
                }
            }
        }
        if layer == self.mcu_3v3_layer && net.name != "+3V3_DIG" {
            for &(sa, sb) in &self.b3v3_spokes {
                if seg_seg_dist(a, b, sa, sb) < hw + 0.48 {
                    return false;
                }
            }
        }
        for (rl, rnid, rbb, poly) in &self.reg_zones {
            if *rl == layer && *rnid != net_id && bb.overlaps(rbb) {
                let d_arc = seg_poly_dist(a, b, poly);
                let hard_need = hw + self.hard_clearance(net_id, *rnid);
                if d_arc < hard_need {
                    return false;
                }
                let env_need = hw + self.board.min_clearance(net_id, *rnid);
                if d_arc < env_need {
                    if let Some((l1, l2)) = orig_legs {
                        let d_orig = seg_poly_dist(l1.0, l1.1, poly).min(seg_poly_dist(l2.0, l2.1, poly));
                        if d_arc < d_orig - 0.0005 {
                            return false;
                        }
                    } else {
                        return false;
                    }
                }
            }
        }

        // Vias
        let mut cand = Vec::new();
        let mut seen_v = vec![0u32; self.vias.len()];
        self.via_grid.query_bbox(bb, &mut cand, &mut seen_v, 1);
        for &vid in &cand {
            let v = &self.vias[vid];
            if v.net_id == net_id {
                continue;
            }
            let d_arc = pt_seg_dist(v.xy, a, b);
            let hard_need = (VIA_PAD_R + self.hard_clearance(net_id, v.net_id)).max(VIA_DRILL_R + 0.252) + hw;
            if d_arc < hard_need {
                return false;
            }
            let env_need = (VIA_PAD_R + self.board.min_clearance(net_id, v.net_id)).max(VIA_DRILL_R + 0.255) + hw;
            if d_arc < env_need {
                if let Some((l1, l2)) = orig_legs {
                    let d_orig = pt_seg_dist(v.xy, l1.0, l1.1).min(pt_seg_dist(v.xy, l2.0, l2.1));
                    if d_arc < d_orig - 0.0005 {
                        return false;
                    }
                } else {
                    return false;
                }
            }
        }

        // Pads on same layer
        let mut cand_p = Vec::new();
        let mut seen_p = vec![0u32; self.board.pads.len()];
        self.board.pad_grid[layer].query_bbox(bb, &mut cand_p, &mut seen_p, 1);
        for &pid in &cand_p {
            let p = &self.board.pads[pid];
            if p.net_id == net_id || !bb.overlaps(&p.bbox) {
                continue;
            }
            let d_arc = seg_poly_dist(a, b, &p.poly);
            let hard_need = hw + self.hard_clearance(net_id, p.net_id).max(p.clr);
            if d_arc < hard_need {
                return false;
            }
            let env_need = hw + self.board.min_clearance(net_id, p.net_id).max(p.clr);
            if d_arc < env_need {
                if let Some((l1, l2)) = orig_legs {
                    let d_orig = seg_poly_dist(l1.0, l1.1, &p.poly).min(seg_poly_dist(l2.0, l2.1, &p.poly));
                    if d_arc < d_orig - 0.0005 {
                        return false;
                    }
                } else {
                    return false;
                }
            }
        }

        // Tracks on same layer
        let mut cand_s = Vec::new();
        let mut seen_s = vec![0u32; segs.len()];
        seg_grids[layer].query_bbox(bb, &mut cand_s, &mut seen_s, 1);
        for &sid in &cand_s {
            if let Some(s) = &segs[sid] {
                if s.net_id == net_id {
                    continue;
                }
                let d_arc = seg_seg_dist(a, b, s.a, s.b);
                let hard_need = hw + s.width * 0.5 + self.hard_clearance(net_id, s.net_id);
                if d_arc < hard_need {
                    return false;
                }
                let env_need = hw + s.width * 0.5 + self.board.min_clearance(net_id, s.net_id);
                if d_arc < env_need {
                    if let Some((l1, l2)) = orig_legs {
                        let d_orig = seg_seg_dist(l1.0, l1.1, s.a, s.b).min(seg_seg_dist(l2.0, l2.1, s.a, s.b));
                        if d_arc < d_orig - 0.0005 {
                            return false;
                        }
                    } else {
                        return false;
                    }
                }
            }
        }
        // Board edge check (after fast spatial-grid checks, with fast interior AABB accept)
        let edge_clr = if orig_legs.is_some() { 0.305 } else { 0.31 };
        if a.x >= 31.6
            && b.x >= 31.6
            && a.x <= 131.2
            && b.x <= 131.2
            && a.y.abs() <= 8.35 - hw
            && b.y.abs() <= 8.35 - hw
        {
            let mid = Pt::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
            for p in [a, mid, b] {
                if !self.board.edge.iter().any(|ep| pt_poly_signed_dist(p, ep) >= edge_clr + hw) {
                    return false;
                }
            }
        } else {
            let l = dist(a, b);
            let n = ((l / 0.1).ceil() as usize).max(2);
            for k in 0..=n {
                let t = (k as f64) / (n as f64);
                let p = Pt::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
                let mut inside = false;
                for ep in &self.board.edge {
                    if pt_poly_signed_dist(p, ep) >= edge_clr + hw {
                        inside = true;
                        break;
                    }
                }
                if !inside {
                    return false;
                }
            }
        }
        true
    }
}

fn octi_paths(a: Pt, b: Pt) -> Vec<Vec<Pt>> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    if octi_dir(dx, dy).is_some() {
        return vec![vec![a, b]];
    }
    let sx = if dx >= 0.0 { 1.0 } else { -1.0 };
    let sy = if dy >= 0.0 { 1.0 } else { -1.0 };
    if dx.abs() >= dy.abs() {
        let c1 = Pt::new(a.x + sx * dy.abs(), b.y);
        let c2 = Pt::new(b.x - sx * dy.abs(), a.y);
        vec![vec![a, c1, b], vec![a, c2, b]]
    } else {
        let c1 = Pt::new(b.x, a.y + sy * dx.abs());
        let c2 = Pt::new(a.x, b.y - sy * dx.abs());
        vec![vec![a, c1, b], vec![a, c2, b]]
    }
}

fn bend_cost(din: Option<u8>, dnew: Option<u8>) -> Option<f64> {
    match (din, dnew) {
        (Some(a), Some(b)) => {
            let t = octi_turn_steps(a, b);
            if t > 2 {
                None
            } else if t == 0 {
                Some(0.0)
            } else if t == 1 {
                Some(BEND_COST)
            } else {
                Some(1.5 * BEND_COST)
            }
        }
        _ => Some(0.0),
    }
}

pub fn tidy_segments(
    board: &BoardModel,
    segs_in: Vec<Seg>,
    pre_arcs: &[ArcSeg],
    vias: &[Via],
    locked_nets: &HashSet<usize>,
) -> Vec<Seg> {
    let env = ClearEnv::new(board, vias);
    let mut segs: Vec<Option<Seg>> = segs_in.into_iter().map(Some).collect();
    let real_len = segs.len();
    let mut pre_chord_ids: Vec<usize> = Vec::new();
    for arc in pre_arcs {
        for cw in arc.to_chords(0.06).windows(2) {
            pre_chord_ids.push(segs.len());
            segs.push(Some(Seg {
                net_id: arc.net_id,
                layer: arc.layer,
                width: arc.width,
                a: cw[0],
                b: cw[1],
                fixed: true,
            }));
        }
    }
    let mut seg_grids = [
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
    ];
    for (sid, s_opt) in segs.iter().enumerate() {
        if let Some(s) = s_opt {
            seg_grids[s.layer].insert(sid, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5));
        }
    }

    let mut pairs: Vec<(usize, usize)> = {
        let mut set = HashSet::new();
        for s in segs.iter().take(real_len).flatten() {
            if !s.fixed && !locked_nets.contains(&s.net_id) {
                set.insert((s.net_id, s.layer));
            }
        }
        let mut v: Vec<_> = set.into_iter().collect();
        v.sort();
        v
    };

    for rnd in 0..4 {
        let mut changed = 0usize;
        for &(net_id, layer) in &pairs {
            let net_vias: Vec<Pt> = vias
                .iter()
                .filter(|v| v.net_id == net_id)
                .map(|v| v.xy)
                .collect();
            let net_pad_objs: Vec<&Pad> = board.nets[net_id]
                .pad_ids
                .iter()
                .map(|&pid| &board.pads[pid])
                .filter(|p| p.layer == layer)
                .collect();
            let net_pads: Vec<&[Pt]> = net_pad_objs.iter().map(|p| p.poly.as_slice()).collect();

            // Collect movable segment IDs for (net_id, layer)
            let tids: Vec<usize> = segs
                .iter()
                .enumerate()
                .filter_map(|(sid, so)| {
                    so.as_ref()
                        .filter(|s| s.net_id == net_id && s.layer == layer && !s.fixed)
                        .map(|_| sid)
                })
                .collect();
            if tids.is_empty() {
                continue;
            }

            let mut ends: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
            for &t in &tids {
                let s = segs[t].as_ref().unwrap();
                ends.entry(pkey(s.a)).or_default().push(t);
                ends.entry(pkey(s.b)).or_default().push(t);
            }

            // Detect true mid-segment T-junctions (skipping own pad/via terminals and adjacent segments)
            let mut frozen = HashSet::new();
            let mut tee = HashSet::new();
            for &t in &tids {
                let st = segs[t].as_ref().unwrap();
                let ea = pkey(st.a);
                let eb = pkey(st.b);
                for &ep in &[st.a, st.b] {
                    let k = pkey(ep);
                    if ends.get(&k).map_or(0, |v| v.len()) != 1 {
                        continue;
                    }
                    if net_vias.iter().any(|&vp| dist(ep, vp) < 0.045)
                        || net_pad_objs
                            .iter()
                            .any(|pad| pt_poly_dist(ep, &pad.poly) <= st.width * 0.5 + 0.02)
                    {
                        continue;
                    }
                    for &u in &tids {
                        if u == t {
                            continue;
                        }
                        let su = segs[u].as_ref().unwrap();
                        let (ua, ub) = (pkey(su.a), pkey(su.b));
                        if ua == ea || ub == ea || ua == eb || ub == eb {
                            continue;
                        }
                        if pt_seg_dist(ep, su.a, su.b) < (st.width + su.width) * 0.5 {
                            frozen.insert(u);
                            tee.insert(k);
                        }
                    }
                }
            }
            let mut frozen_ends = HashSet::new();
            for &u in &frozen {
                let su = segs[u].as_ref().unwrap();
                frozen_ends.insert(pkey(su.a));
                frozen_ends.insert(pkey(su.b));
            }

            let is_anchor = |k: (i64, i64)| -> bool {
                let ts = match ends.get(&k) {
                    Some(v) => v,
                    None => return true,
                };
                if ts.len() != 2 || tee.contains(&k) || frozen_ends.contains(&k) {
                    return true;
                }
                let s0 = segs[ts[0]].as_ref().unwrap();
                let s1 = segs[ts[1]].as_ref().unwrap();
                if (s0.width - s1.width).abs() > 1e-6 {
                    return true;
                }
                let p = Pt::new(k.0 as f64 / 1000.0, k.1 as f64 / 1000.0);
                let w = s0.width.max(s1.width);
                if net_vias.iter().any(|&vp| dist(p, vp) < 0.035) {
                    return true;
                }
                let o0 = if pkey(s0.a) == k { s0.b } else { s0.a };
                let o1 = if pkey(s1.a) == k { s1.b } else { s1.a };
                if net_pad_objs.iter().any(|pad| {
                    dist(p, pad.center) < 0.035
                        || (pt_poly_dist(p, &pad.poly) <= w * 0.5 + 0.02
                            && (pad.is_thermal_ep
                                || (pad.bbox.x1 - pad.bbox.x0).min(pad.bbox.y1 - pad.bbox.y0) > 2.0
                                || (dist(o0, pad.center) >= 0.04 && dist(o1, pad.center) >= 0.04)))
                        || (pad_elongation(pad).is_some()
                            && in_poly(p, &pad.poly)
                            && dist(p, pad.center) >= 0.18
                            && (dist(s0.a, pad.center) < 0.04
                                || dist(s0.b, pad.center) < 0.04
                                || dist(s1.a, pad.center) < 0.04
                                || dist(s1.b, pad.center) < 0.04))
                }) {
                    return true;
                }
                false
            };

            let mut seen = HashSet::new();
            let mut chains: Vec<(Vec<(usize, bool)>, Vec<Pt>)> = Vec::new();
            let mut anchor_keys: Vec<(i64, i64)> = ends.keys().copied().filter(|&k| is_anchor(k)).collect();
            anchor_keys.sort();

            for start_k in anchor_keys {
                for &t0 in &ends[&start_k] {
                    if seen.contains(&t0) {
                        continue;
                    }
                    let mut chain = Vec::new();
                    let mut pts = Vec::new();
                    let mut t = t0;
                    let mut cur_k = start_k;
                    let s0 = segs[t0].as_ref().unwrap();
                    pts.push(if pkey(s0.a) == cur_k { s0.a } else { s0.b });

                    loop {
                        seen.insert(t);
                        let st = segs[t].as_ref().unwrap();
                        let fwd = pkey(st.a) == cur_k;
                        let nxt_pt = if fwd { st.b } else { st.a };
                        let nxt_k = pkey(nxt_pt);
                        chain.push((t, fwd));
                        pts.push(nxt_pt);
                        if is_anchor(nxt_k) {
                            break;
                        }
                        let nxt_t = ends[&nxt_k].iter().copied().find(|&u| u != t);
                        match nxt_t {
                            Some(nt) if !seen.contains(&nt) => {
                                t = nt;
                                cur_k = nxt_k;
                            }
                            _ => break,
                        }
                    }
                    if !chain.iter().any(|(tid, _)| frozen.contains(tid)) {
                        chains.push((chain, pts));
                    }
                }
            }

            for (mut chain, mut pts) in chains {
                if rnd % 2 == 1 {
                    chain = chain.into_iter().rev().map(|(t, f)| (t, !f)).collect();
                    pts.reverse();
                }
                let n = chain.len();
                let w = segs[chain[0].0].as_ref().unwrap().width;

                // Skip runs wholly within one pad or threading through an intermediate own pad
                if net_pads.iter().any(|poly| {
                    (in_poly(pts[0], poly) && in_poly(pts[n], poly))
                        || (pt_poly_dist(pts[0], poly) > w * 0.5 + 0.02
                            && pt_poly_dist(pts[n], poly) > w * 0.5 + 0.02
                            && (1..n).any(|k| pt_poly_dist(pts[k], poly) <= w * 0.5 + 0.02))
                }) {
                    continue;
                }

                let mut orig_best: Vec<HashMap<Option<u8>, f64>> = vec![HashMap::new(); n + 1];
                orig_best[0].insert(None, 0.0);
                for i in 0..n {
                    let (t, fwd) = chain[i];
                    let st = segs[t].as_ref().unwrap();
                    let (pa, pb) = if fwd { (st.a, st.b) } else { (st.b, st.a) };
                    let d = octi_dir(pb.x - pa.x, pb.y - pa.y);
                    let sl = dist(pa, pb);
                    let off = if d.is_none() && sl > 0.05 { OFF_ANGLE_COST } else { 0.0 };
                    let entries: Vec<_> = orig_best[i].iter().map(|(&k, &v)| (k, v)).collect();
                    for (din, c) in entries {
                        if let Some(bc) = bend_cost(din, d) {
                            let cc = c + sl + bc + off;
                            let cur = orig_best[i + 1].entry(d).or_insert(f64::INFINITY);
                            if cc < *cur {
                                *cur = cc;
                            }
                        }
                    }
                }

                #[derive(Clone)]
                enum Step {
                    Orig(usize),
                    New(Vec<Pt>),
                }
                let mut best: Vec<HashMap<Option<u8>, (f64, usize, Option<u8>, Step)>> =
                    vec![HashMap::new(); n + 1];
                best[0].insert(None, (0.0, 0, None, Step::Orig(0)));

                for i in 0..n {
                    if best[i].is_empty() {
                        continue;
                    }
                    let (t, fwd) = chain[i];
                    let st = segs[t].as_ref().unwrap();
                    let (pa, pb) = if fwd { (st.a, st.b) } else { (st.b, st.a) };
                    let d_orig = octi_dir(pb.x - pa.x, pb.y - pa.y);
                    let sl = dist(pa, pb);
                    let off = if d_orig.is_none() && sl > 0.05 {
                        OFF_ANGLE_COST
                    } else {
                        0.0
                    };

                    let entries: Vec<_> = best[i].iter().map(|(&k, v)| (k, v.0)).collect();
                    for (din, c) in entries {
                        if let Some(bc) = bend_cost(din, d_orig) {
                            let cc = c + sl + bc + off;
                            let better = best[i + 1]
                                .get(&d_orig)
                                .map_or(true, |v| cc < v.0);
                            if better {
                                best[i + 1].insert(d_orig, (cc, i, din, Step::Orig(i)));
                            }
                        }

                        for j in (i + 1)..=n {
                            for path in octi_paths(pts[i], pts[j]) {
                                if j == i + 1 && path.len() == 2 && d_orig.is_some() {
                                    continue;
                                }
                                let dirs: Vec<Option<u8>> = path
                                    .windows(2)
                                    .map(|pw| octi_dir(pw[1].x - pw[0].x, pw[1].y - pw[0].y))
                                    .collect();
                                if dirs.iter().any(|d| d.is_none()) {
                                    continue;
                                }
                                let mut bc_tot = match bend_cost(din, dirs[0]) {
                                    Some(b) => b,
                                    None => continue,
                                };
                                let mut ok = true;
                                for k in 1..dirs.len() {
                                    match bend_cost(dirs[k - 1], dirs[k]) {
                                        Some(b) => bc_tot += b,
                                        None => {
                                            ok = false;
                                            break;
                                        }
                                    }
                                }
                                if !ok {
                                    continue;
                                }
                                let l_tot: f64 = path.windows(2).map(|pw| dist(pw[0], pw[1])).sum();
                                let cc = c + l_tot + bc_tot;
                                let last_d = *dirs.last().unwrap();
                                if cc >= best[j].get(&last_d).map_or(f64::INFINITY, |v| v.0) {
                                    continue;
                                }
                                if path.windows(2).all(|pw| {
                                    env.seg_clear(net_id, layer, pw[0], pw[1], w, &segs, &seg_grids)
                                }) {
                                    best[j].insert(last_d, (cc, i, din, Step::New(path)));
                                }
                            }
                        }
                    }
                }

                // Pad-entry slide on P[n] (disabled when endpoint is anchored at pad center or non-deg-1)
                let end_p = pts[n];
                let end_at_center = ends.get(&pkey(end_p)).map_or(0, |v| v.len()) != 1
                    || net_pad_objs.iter().any(|pad| dist(end_p, pad.center) < 0.04);
                if !end_at_center {
                    if let Some(&pad_poly) = net_pads.iter().find(|poly| in_poly(end_p, poly)) {
                    let deep_inside = |q: Pt| -> bool {
                        in_poly(q, pad_poly) && pt_poly_boundary_dist(q, pad_poly) >= w * 0.5 + 0.02
                    };
                    for i in 0..n {
                        let entries: Vec<_> = best[i].iter().map(|(&k, v)| (k, v.0)).collect();
                        for (din, c) in entries {
                            for dd in 0u8..8 {
                                let ang = (dd as f64) * std::f64::consts::FRAC_PI_4;
                                let ux = ang.cos();
                                let uy = ang.sin();
                                let tt = (end_p.x - pts[i].x) * ux + (end_p.y - pts[i].y) * uy;
                                if tt <= 0.05 {
                                    continue;
                                }
                                let q = Pt::new(round4(pts[i].x + ux * tt), round4(pts[i].y + uy * tt));
                                if !deep_inside(q) {
                                    continue;
                                }
                                let bc = match bend_cost(din, Some(dd)) {
                                    Some(b) => b,
                                    None => continue,
                                };
                                let cc = c + tt + bc - 0.01;
                                if cc >= best[n].get(&Some(dd)).map_or(f64::INFINITY, |v| v.0) {
                                    continue;
                                }
                                if env.seg_clear(net_id, layer, pts[i], q, w, &segs, &seg_grids) {
                                    best[n].insert(
                                        Some(dd),
                                        (cc, i, din, Step::New(vec![pts[i], q])),
                                    );
                                }
                            }
                        }
                    }
                    }
                }

                let (dend, cnew) = match best[n].iter().min_by(|a, b| a.1 .0.partial_cmp(&b.1 .0).unwrap()) {
                    Some((&d, v)) => (d, v.0),
                    None => continue,
                };
                let corig = orig_best[n].values().copied().fold(f64::INFINITY, f64::min);
                if cnew > corig - MIN_GAIN {
                    continue;
                }

                let mut steps = Vec::new();
                let mut j = n;
                let mut d = dend;
                while j > 0 {
                    let (_, pi, pd, stp) = best[j][&d].clone();
                    steps.push(stp);
                    j = pi;
                    d = pd;
                }
                steps.reverse();
                if steps.iter().all(|s| matches!(s, Step::Orig(_))) {
                    continue;
                }

                let mut keep = HashSet::new();
                for s in &steps {
                    if let Step::Orig(idx) = s {
                        keep.insert(chain[*idx].0);
                    }
                }
                for &(tid, _) in &chain {
                    if !keep.contains(&tid) {
                        segs[tid] = None;
                    }
                }

                // Merge consecutive collinear pieces
                let mut pieces: Vec<Option<(Pt, Pt)>> = Vec::new();
                for s in steps {
                    match s {
                        Step::New(path) => {
                            for pw in path.windows(2) {
                                pieces.push(Some((pw[0], pw[1])));
                            }
                        }
                        Step::Orig(_) => pieces.push(None),
                    }
                }
                let mut merged: Vec<(Pt, Pt)> = Vec::new();
                for pc in pieces {
                    if let Some((a, b)) = pc {
                        if let Some(last) = merged.last_mut() {
                            let d1 = octi_dir(last.1.x - last.0.x, last.1.y - last.0.y);
                            let d2 = octi_dir(b.x - a.x, b.y - a.y);
                            if d1.is_some() && d1 == d2 && dist(last.1, a) < 1e-3 {
                                last.1 = b;
                                continue;
                            }
                        }
                        merged.push((a, b));
                    }
                }
                for (a, b) in merged {
                    let a = Pt::new(round4(a.x), round4(a.y));
                    let b = Pt::new(round4(b.x), round4(b.y));
                    if dist(a, b) > 1e-4 {
                        let sid = segs.len();
                        segs.push(Some(Seg {
                            net_id,
                            layer,
                            width: w,
                            a,
                            b,
                            fixed: false,
                        }));
                        seg_grids[layer].insert(sid, BBox::from_pts(&[a, b]).expanded(w * 0.5));
                    }
                }
                changed += 1;
            }
        }
        eprintln!("[tidy] round {rnd}: {changed} runs straightened");
        if changed == 0 {
            break;
        }
        pairs.reverse();
    }

    for id in pre_chord_ids {
        segs[id] = None;
    }
    let mut out: Vec<Seg> = segs.into_iter().flatten().collect();
    prune_dangling_stubs(board, &mut out, vias, locked_nets);
    out
}

fn prune_dangling_stubs(
    board: &BoardModel,
    segs: &mut Vec<Seg>,
    vias: &[Via],
    locked_nets: &HashSet<usize>,
) {
    // Snap near-via endpoints to exact via centers and drop zero-length stubs
    for s in segs.iter_mut() {
        if s.fixed || locked_nets.contains(&s.net_id) { continue; }
        for v in vias {
            if v.net_id == s.net_id {
                if dist(s.a, v.xy) < 0.055 { s.a = v.xy; }
                if dist(s.b, v.xy) < 0.055 { s.b = v.xy; }
            }
        }
    }
    segs.retain(|s| s.fixed || locked_nets.contains(&s.net_id) || dist(s.a, s.b) > 1e-3);

    // Iteratively remove non-fixed degree-1 segments whose free end is disconnected
    loop {
        let n = segs.len();
        let mut keep = vec![true; n];
        let mut removed = 0usize;
        for i in 0..n {
            let s = &segs[i];
            if s.fixed || locked_nets.contains(&s.net_id) { continue; }
            let hw = s.width * 0.5;
            let mut both_ok = true;
            let touches_external = |ep: Pt| -> bool {
                if vias.iter().any(|v| v.net_id == s.net_id && dist(ep, v.xy) <= v.size * 0.5 + hw + 0.02) {
                    return true;
                }
                if board.holes.iter().any(|h| !h.npth && h.net_id == Some(s.net_id) && h.dist_from_pt(ep) <= 0.25) {
                    return true;
                }
                for j in 0..n {
                    if i == j || !keep[j] { continue; }
                    let o = &segs[j];
                    if o.layer == s.layer && o.net_id == s.net_id
                        && pt_seg_dist(ep, o.a, o.b) <= hw + o.width * 0.5 + 0.015
                    {
                        return true;
                    }
                }
                false
            };
            for ep in [s.a, s.b] {
                let mut ok = board.pads.iter().any(|p| {
                    p.layer == s.layer && p.net_id == s.net_id && pt_poly_dist(ep, &p.poly) <= hw + 0.02
                });
                if !ok {
                    ok = touches_external(ep);
                }
                if !ok {
                    both_ok = false;
                    break;
                }
            }
            if both_ok
                && board.pads.iter().any(|p| {
                    !p.is_thermal_ep
                        && p.layer == s.layer
                        && p.net_id == s.net_id
                        && pt_poly_dist(s.a, &p.poly) <= 0.02
                        && pt_poly_dist(s.b, &p.poly) <= 0.02
                })
                && !touches_external(s.a)
                && !touches_external(s.b)
            {
                both_ok = false;
            }
            if !both_ok {
                keep[i] = false;
                removed += 1;
            }
        }
        if removed == 0 { break; }
        let mut idx = 0usize;
        segs.retain(|_| { let k = keep[idx]; idx += 1; k });
    }
}

/// Connect any dangling fixed-copper stub endpoint (e.g. from `regulator_ck`) to a nearby
/// same-net via within `0.85 mm` when clear of foreign copper and arcs.
pub fn tie_dangling_fixed_stubs(
    board: &BoardModel,
    segs: &mut Vec<Seg>,
    arcs: &[ArcSeg],
    vias: &[Via],
) {
    let fixed_indices: Vec<usize> = segs
        .iter()
        .enumerate()
        .filter(|(_, s)| s.fixed)
        .map(|(i, _)| i)
        .collect();
    if fixed_indices.is_empty() {
        return;
    }

    let endpoint_connected = |segs_cur: &[Seg], si: usize, ep: Pt| -> bool {
        let s = &segs_cur[si];
        let hw = s.width * 0.5;
        if board.pads.iter().any(|p| {
            p.layer == s.layer && p.net_id == s.net_id && pt_poly_dist(ep, &p.poly) <= hw + 0.02
        }) {
            return true;
        }
        if vias.iter().any(|v| v.net_id == s.net_id && dist(ep, v.xy) <= v.size * 0.5 + hw + 0.02) {
            return true;
        }
        if arcs.iter().any(|a| {
            a.layer == s.layer
                && a.net_id == s.net_id
                && (dist(ep, a.start) <= hw + a.width * 0.5 + 0.02
                    || dist(ep, a.end) <= hw + a.width * 0.5 + 0.02)
        }) {
            return true;
        }
        segs_cur.iter().enumerate().any(|(j, o)| {
            j != si
                && o.layer == s.layer
                && o.net_id == s.net_id
                && pt_seg_dist(ep, o.a, o.b) <= hw + o.width * 0.5 + 0.02
        })
    };

    let mut dangling: Vec<(usize, usize, usize, Pt, Pt, f64)> = Vec::new();
    for si in fixed_indices {
        let s = &segs[si];
        for (ep, other_ep) in [(s.a, s.b), (s.b, s.a)] {
            if !endpoint_connected(segs, si, ep) {
                dangling.push((si, s.net_id, s.layer, ep, other_ep, s.width));
            }
        }
    }
    if dangling.is_empty() {
        return;
    }

    let env = ClearEnv::new(board, vias);
    let mut opt_segs: Vec<Option<Seg>> = segs.iter().cloned().map(Some).collect();
    let mut seg_grids = [
        SpatialGrid::new(0.8),
        SpatialGrid::new(0.8),
        SpatialGrid::new(0.8),
        SpatialGrid::new(0.8),
    ];
    for (idx, s) in segs.iter().enumerate() {
        seg_grids[s.layer].insert(idx, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5 + 0.25));
    }

    for (si, net_id, layer, ep, other_ep, w) in dangling {
        if endpoint_connected(segs, si, ep) {
            continue;
        }
        let mut cands: Vec<(f64, Pt)> = Vec::new();
        let mut push_cand = |pt: Pt| {
            let d = dist(ep, pt);
            if d > 0.05 && d <= 1.50 && dist(other_ep, pt) > 0.15 {
                cands.push((d, pt));
            }
        };
        for v in vias.iter().filter(|v| v.net_id == net_id) {
            push_cand(v.xy);
        }
        for o in segs
            .iter()
            .filter(|o| !o.fixed && o.layer == layer && o.net_id == net_id)
        {
            push_cand(o.a);
            push_cand(o.b);
        }
        for a in arcs
            .iter()
            .filter(|a| a.layer == layer && a.net_id == net_id)
        {
            push_cand(a.start);
            push_cand(a.end);
        }
        cands.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_d, target) in cands {
            if !env.seg_clear(net_id, layer, ep, target, w, &opt_segs, &seg_grids) {
                continue;
            }
            let arc_ok = !arcs.iter().any(|a| {
                a.layer == layer
                    && a.net_id != net_id
                    && a.to_chords(0.08)
                        .windows(2)
                        .any(|cw| seg_seg_dist(ep, target, cw[0], cw[1]) < 0.5 * (w + a.width) + 0.11)
            });
            if arc_ok {
                let tie = Seg {
                    net_id,
                    layer,
                    width: w,
                    a: ep,
                    b: target,
                    fixed: false,
                };
                let idx = opt_segs.len();
                seg_grids[layer].insert(idx, BBox::from_pts(&[ep, target]).expanded(w * 0.5 + 0.25));
                opt_segs.push(Some(tie.clone()));
                segs.push(tie);
                break;
            }
        }
    }
}
