use std::collections::{HashMap, HashSet};
use std::time::Instant;

use crate::geom::{dist, in_poly, pt_poly_dist, pt_seg_dist, BBox, Pt, SpatialGrid};
use crate::gpu::GpuRubberVertex;
use crate::grid::{cidx, gx, gy, wx, wy, FLG_NO_TRACK, GH, GW, NCELLS, TOTAL_CELLS, RoutingGrid};
use crate::model::{ArcSeg, BoardModel, NetRole, Pad, Seg, Via, LAYER_IN1, LAYER_IN2, VIA_PAD_R};
use crate::tidy::{pad_elongation, pkey, round4, ClearEnv};

fn proj_pt_seg_param(p: Pt, a: Pt, b: Pt) -> Option<(f64, Pt)> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len_sq = dx * dx + dy * dy;
    if len_sq <= 1e-8 {
        return None;
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len_sq).clamp(0.0, 1.0);
    let q = Pt::new(round4(a.x + dx * t), round4(a.y + dy * t));
    Some((t, q))
}

/// Split trunk segments at exact mid-segment T-junctions before chain extraction so true branch
/// points become degree-3 anchors instead of freezing entire trunks and leaving V-tail jogs.
fn split_midsegment_tees(
    board: &BoardModel,
    vias: &[Via],
    locked_nets: &HashSet<usize>,
    segs: &mut Vec<Seg>,
) {
    let mut by_net_layer: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (idx, s) in segs.iter().enumerate() {
        if s.fixed || locked_nets.contains(&s.net_id) {
            continue;
        }
        let role = board.nets[s.net_id].role;
        if role == NetRole::UnusedNc || (role == NetRole::In2SupplyRail && s.layer == LAYER_IN2) {
            continue;
        }
        by_net_layer.entry((s.net_id, s.layer)).or_default().push(idx);
    }

    let mut new_segs: Vec<Seg> = Vec::new();
    for ((net_id, layer), tids) in by_net_layer {
        if tids.len() < 2 {
            continue;
        }
        let net_vias: Vec<Pt> = vias.iter().filter(|v| v.net_id == net_id).map(|v| v.xy).collect();
        let net_pads: Vec<&Pad> = board.nets[net_id]
            .pad_ids
            .iter()
            .map(|&pid| &board.pads[pid])
            .filter(|p| p.layer == layer)
            .collect();

        let mut ends: HashMap<(i64, i64), usize> = HashMap::new();
        for &t in &tids {
            *ends.entry(pkey(segs[t].a)).or_insert(0) += 1;
            *ends.entry(pkey(segs[t].b)).or_insert(0) += 1;
        }

        let mut trunk_splits: HashMap<usize, Vec<(f64, Pt, usize, bool)>> = HashMap::new();
        for &t in &tids {
            let st = &segs[t];
            let (ea, eb) = (pkey(st.a), pkey(st.b));
            for (is_a, ep) in [(true, st.a), (false, st.b)] {
                let k = pkey(ep);
                if ends.get(&k).copied().unwrap_or(0) != 1 {
                    continue;
                }
                if net_vias.iter().any(|&vp| dist(ep, vp) < 0.045)
                    || net_pads
                        .iter()
                        .any(|pad| pt_poly_dist(ep, &pad.poly) <= st.width * 0.5 + 0.02)
                {
                    continue;
                }
                for &u in &tids {
                    if u == t {
                        continue;
                    }
                    let su = &segs[u];
                    if (su.width - st.width).abs() > 1e-6 {
                        continue;
                    }
                    let (ua, ub) = (pkey(su.a), pkey(su.b));
                    if ua == ea || ub == ea || ua == eb || ub == eb {
                        continue;
                    }
                    if let Some((param, q)) = proj_pt_seg_param(ep, su.a, su.b) {
                        if dist(ep, q) <= 0.015 && dist(q, su.a) > 0.02 && dist(q, su.b) > 0.02 {
                            trunk_splits.entry(u).or_default().push((param, q, t, is_a));
                            break;
                        }
                    }
                }
            }
        }

        for (u, mut splits) in trunk_splits {
            splits.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            let mut split_pts: Vec<Pt> = Vec::new();
            let mut snaps: Vec<(usize, bool, Pt)> = Vec::with_capacity(splits.len());
            for (_param, q, t, is_a) in splits {
                let q_kept = if let Some(&prev) = split_pts.last() {
                    if dist(prev, q) <= 0.015 {
                        prev
                    } else {
                        split_pts.push(q);
                        q
                    }
                } else {
                    split_pts.push(q);
                    q
                };
                snaps.push((t, is_a, q_kept));
            }
            for (t, is_a, q_kept) in snaps {
                if is_a {
                    segs[t].a = q_kept;
                } else {
                    segs[t].b = q_kept;
                }
            }
            if let Some(&first_q) = split_pts.first() {
                let orig = segs[u].clone();
                segs[u].b = first_q;
                let mut prev = first_q;
                for &q in &split_pts[1..] {
                    new_segs.push(Seg {
                        net_id: orig.net_id,
                        layer: orig.layer,
                        width: orig.width,
                        a: prev,
                        b: q,
                        fixed: orig.fixed,
                    });
                    prev = q;
                }
                new_segs.push(Seg {
                    net_id: orig.net_id,
                    layer: orig.layer,
                    width: orig.width,
                    a: prev,
                    b: orig.b,
                    fixed: orig.fixed,
                });
            }
        }
    }
    segs.extend(new_segs);
}

/// Split segments whose interior brushes within copper-touch distance of a same-net via so the
/// via's contact point becomes a pinned chain anchor while surrounding corners remain curve-eligible.
fn split_midsegment_vias(
    board: &BoardModel,
    vias: &[Via],
    locked_nets: &HashSet<usize>,
    segs: &mut Vec<Seg>,
) {
    let mut by_net_layer: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (idx, s) in segs.iter().enumerate() {
        if s.fixed || locked_nets.contains(&s.net_id) {
            continue;
        }
        let role = board.nets[s.net_id].role;
        if role == NetRole::UnusedNc || (role == NetRole::In2SupplyRail && s.layer == LAYER_IN2) {
            continue;
        }
        by_net_layer.entry((s.net_id, s.layer)).or_default().push(idx);
    }

    let mut new_segs: Vec<Seg> = Vec::new();
    for ((net_id, _layer), tids) in by_net_layer {
        let net_vias: Vec<Pt> = vias.iter().filter(|v| v.net_id == net_id).map(|v| v.xy).collect();
        let uncentered_vias: Vec<Pt> = net_vias
            .into_iter()
            .filter(|&vp| !tids.iter().any(|&u| dist(segs[u].a, vp) < 0.045 || dist(segs[u].b, vp) < 0.045))
            .collect();
        if uncentered_vias.is_empty() {
            continue;
        }
        for &u in &tids {
            let st = &segs[u];
            let via_touch_r = VIA_PAD_R + st.width * 0.5 + 0.02;
            let mut splits: Vec<(f64, Pt)> = Vec::new();
            for &vp in &uncentered_vias {
                if dist(st.a, vp) <= via_touch_r || dist(st.b, vp) <= via_touch_r {
                    continue;
                }
                if pt_seg_dist(vp, st.a, st.b) <= via_touch_r {
                    if let Some((param, q)) = proj_pt_seg_param(vp, st.a, st.b) {
                        if dist(q, st.a) > 0.02 && dist(q, st.b) > 0.02 {
                            splits.push((param, q));
                        }
                    }
                }
            }
            if splits.is_empty() {
                continue;
            }
            splits.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            let mut split_pts: Vec<Pt> = Vec::new();
            for (_, q) in splits {
                if split_pts.last().map_or(true, |&prev| dist(prev, q) > 0.02) {
                    split_pts.push(q);
                }
            }
            if let Some(&first_q) = split_pts.first() {
                let orig = segs[u].clone();
                segs[u].b = first_q;
                let mut prev = first_q;
                for &q in &split_pts[1..] {
                    new_segs.push(Seg {
                        net_id: orig.net_id,
                        layer: orig.layer,
                        width: orig.width,
                        a: prev,
                        b: q,
                        fixed: orig.fixed,
                    });
                    prev = q;
                }
                new_segs.push(Seg {
                    net_id: orig.net_id,
                    layer: orig.layer,
                    width: orig.width,
                    a: prev,
                    b: orig.b,
                    fixed: orig.fixed,
                });
            }
        }
    }
    segs.extend(new_segs);
}

fn visibility_tighten(
    raw_pts: &[Pt],
    net_id: usize,
    layer: usize,
    w: f64,
    env: &ClearEnv<'_>,
    segs: &[Option<Seg>],
    seg_grids: &[SpatialGrid; 4],
    allow_orig_adjacent: bool,
) -> Vec<Pt> {
    let mut raw_rounded: Vec<Pt> = Vec::with_capacity(raw_pts.len());
    for &p in raw_pts {
        let q = Pt::new(round4(p.x), round4(p.y));
        if raw_rounded.last().map_or(true, |&prev| dist(prev, q) > 1e-4) {
            raw_rounded.push(q);
        }
    }
    if raw_rounded.len() <= 2 {
        return raw_rounded;
    }
    let pts: Vec<Pt> = if !allow_orig_adjacent && raw_rounded.len() > 44 {
        let mut keep_idx = vec![0usize, raw_rounded.len() - 1];
        for i in 1..(raw_rounded.len() - 1) {
            let p = raw_rounded[i];
            let l1 = dist(raw_rounded[i - 1], p);
            let l2 = dist(p, raw_rounded[i + 1]);
            if l1 > 1e-4 && l2 > 1e-4 {
                let u1 = Pt::new((raw_rounded[i - 1].x - p.x) / l1, (raw_rounded[i - 1].y - p.y) / l1);
                let u2 = Pt::new((raw_rounded[i + 1].x - p.x) / l2, (raw_rounded[i + 1].y - p.y) / l2);
                let cos_phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
                let turn = std::f64::consts::PI - cos_phi.acos();
                if turn >= 5.0f64.to_radians() {
                    keep_idx.push(i);
                }
            }
        }
        let step = (raw_rounded.len() / 48).max(1);
        for k in (0..raw_rounded.len()).step_by(step) {
            keep_idx.push(k);
        }
        keep_idx.sort_unstable();
        keep_idx.dedup();
        if keep_idx.len() > 72 {
            let m = keep_idx.len();
            keep_idx = (0..72)
                .map(|k| keep_idx[(k * (m - 1)) / 71])
                .collect();
            keep_idx.sort_unstable();
            keep_idx.dedup();
        }
        let mut sub = Vec::with_capacity(keep_idx.len());
        for idx in keep_idx {
            let q = raw_rounded[idx];
            if sub.last().map_or(true, |&p| dist(p, q) > 1e-4) {
                sub.push(q);
            }
        }
        sub
    } else {
        raw_rounded
    };
    let n = pts.len();
    if n <= 2 {
        return pts;
    }

    let mut dp = vec![f64::INFINITY; n];
    let mut parent = vec![usize::MAX; n];
    dp[0] = 0.0;

    for j in 1..n {
        for i in 0..j {
            if !dp[i].is_finite() {
                continue;
            }
            let edge_len = dist(pts[i], pts[j]);
            let cand_cost = dp[i] + edge_len + 0.002;
            if cand_cost + 1e-9 >= dp[j] {
                continue;
            }
            if (allow_orig_adjacent && j == i + 1)
                || edge_len <= 1e-4
                || env.seg_clear(net_id, layer, pts[i], pts[j], w, segs, seg_grids)
            {
                dp[j] = cand_cost;
                parent[j] = i;
            }
        }
    }

    if !dp[n - 1].is_finite() {
        return Vec::new();
    }
    let mut rev = Vec::new();
    let mut cur = n - 1;
    while cur != usize::MAX {
        rev.push(pts[cur]);
        if cur == 0 {
            break;
        }
        cur = parent[cur];
    }
    rev.reverse();

    // Remove strictly collinear vertices unconditionally (sub-micron deviation preserves clearance),
    // and near-collinear/micro-bend vertices when direct span clears obstacles
    loop {
        let mut merged_any = false;
        if rev.len() >= 3 {
            for i in 1..(rev.len() - 1) {
                let l1 = dist(rev[i - 1], rev[i]);
                let l2 = dist(rev[i], rev[i + 1]);
                let mut strict_collinear = l1 <= 1e-4 || l2 <= 1e-4;
                let mut near_collinear = strict_collinear;
                if !strict_collinear {
                    let u1 = Pt::new((rev[i].x - rev[i - 1].x) / l1, (rev[i].y - rev[i - 1].y) / l1);
                    let u2 = Pt::new((rev[i + 1].x - rev[i].x) / l2, (rev[i + 1].y - rev[i].y) / l2);
                    let dot = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
                    if dot > 0.9999 && pt_seg_dist(rev[i], rev[i - 1], rev[i + 1]) <= 0.0015 {
                        strict_collinear = true;
                    } else if dot.acos() < 3.5f64.to_radians() {
                        near_collinear = true;
                    }
                }
                if strict_collinear
                    || (near_collinear
                        && (dist(rev[i - 1], rev[i + 1]) <= 1e-4
                            || env.seg_clear(net_id, layer, rev[i - 1], rev[i + 1], w, segs, seg_grids)))
                {
                    rev.remove(i);
                    merged_any = true;
                    break;
                }
            }
        }
        if !merged_any {
            break;
        }
    }
    rev
}

/// Pure-Rust + GPU rubber-band tautness & tangent circular arc optimizer.
/// Replaces all octilinear staircase artifacts with smooth straight tangents + KiCad `PCB_ARC`s
/// hugging circular via/pad clearances, while strictly enforcing `ClearEnv` DRC safety.
pub fn rubberband_and_fit_arcs(
    board: &BoardModel,
    grid: &RoutingGrid,
    mut segs_in: Vec<Seg>,
    pre_arcs: &[ArcSeg],
    vias: &[Via],
    locked_nets: &HashSet<usize>,
) -> (Vec<Seg>, Vec<ArcSeg>) {
    let t0 = Instant::now();
    split_midsegment_tees(board, vias, locked_nets, &mut segs_in);
    split_midsegment_vias(board, vias, locked_nets, &mut segs_in);
    let env = ClearEnv::new(board, vias);

    let mut segs: Vec<Option<Seg>> = segs_in.into_iter().map(Some).collect();
    let mut obs_segs: Vec<Option<Seg>> = segs.clone();
    for arc in pre_arcs {
        for cw in arc.to_chords(0.06).windows(2) {
            obs_segs.push(Some(Seg {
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
    for (sid, s_opt) in obs_segs.iter().enumerate() {
        if let Some(s) = s_opt {
            seg_grids[s.layer].insert(sid, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5));
        }
    }

    // Extract chains across signal & supply nets (leaving fixed regulator_ck copper,
    // locked diff pairs, In1 planes, and fixed star-GND structures untouched).
    let pairs: Vec<(usize, usize, bool)> = {
        let mut set = HashSet::new();
        for s in segs.iter().flatten() {
            if s.fixed || locked_nets.contains(&s.net_id) || s.layer == LAYER_IN1 {
                continue;
            }
            let role = board.nets[s.net_id].role;
            if role == NetRole::UnusedNc {
                continue;
            }
            set.insert((s.net_id, s.layer, false));
        }
        let mut v: Vec<_> = set.into_iter().collect();
        v.sort();
        v
    };

    struct ChainInfo {
        net_id: usize,
        layer: usize,
        width: f64,
        tids: Vec<usize>,
        orig_pts: Vec<Pt>,
        v_start: usize,
        v_count: usize,
        pin_start_stem: bool,
        pin_end_stem: bool,
        fillet_only: bool,
        is_fixed: bool,
        is_in2_rail: bool,
    }

    let mut chains: Vec<ChainInfo> = Vec::new();
    let mut gpu_verts: Vec<GpuRubberVertex> = Vec::new();

    for &(net_id, layer, is_fixed_pass) in &pairs {
        let role = board.nets[net_id].role;
        let is_in2_rail = !is_fixed_pass && role == NetRole::In2SupplyRail && layer == LAYER_IN2;
        let fillet_only = is_fixed_pass || is_in2_rail;
        let net_vias: Vec<Pt> = vias.iter().filter(|v| v.net_id == net_id).map(|v| v.xy).collect();
        let net_pad_objs: Vec<&Pad> = board.nets[net_id]
            .pad_ids
            .iter()
            .map(|&pid| &board.pads[pid])
            .filter(|p| p.layer == layer)
            .collect();
        let net_pads: Vec<&[Pt]> = net_pad_objs.iter().map(|p| p.poly.as_slice()).collect();

        let tids: Vec<usize> = segs
            .iter()
            .enumerate()
            .filter_map(|(sid, so)| {
                so.as_ref()
                    .filter(|s| s.net_id == net_id && s.layer == layer && s.fixed == is_fixed_pass)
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

        let end_pts: Vec<Pt> = ends
            .keys()
            .map(|&k| Pt::new(k.0 as f64 / 1000.0, k.1 as f64 / 1000.0))
            .collect();
        let uncentered_vias: Vec<Pt> = net_vias
            .iter()
            .copied()
            .filter(|&vp| !end_pts.iter().any(|&ep| dist(ep, vp) < 0.045))
            .collect();
        let pad_wide_anchor: Vec<bool> = net_pad_objs
            .iter()
            .map(|pad| {
                pad.is_thermal_ep
                    || (pad.bbox.x1 - pad.bbox.x0).min(pad.bbox.y1 - pad.bbox.y0) > 2.0
                    || !end_pts.iter().any(|&ep| dist(ep, pad.center) < 0.045)
            })
            .collect();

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
            if net_vias.iter().any(|&vp| dist(p, vp) < 0.045)
                || uncentered_vias
                    .iter()
                    .any(|&vp| dist(p, vp) <= VIA_PAD_R + w * 0.5 + 0.022)
            {
                return true;
            }
            if net_pad_objs.iter().enumerate().any(|(pi, pad)| {
                dist(p, pad.center) < 0.045
                    || (pad_wide_anchor[pi] && pt_poly_dist(p, &pad.poly) <= w * 0.5 + 0.02)
            }) {
                return true;
            }
            false
        };

        let mut seen = HashSet::new();
        let mut anchor_keys: Vec<(i64, i64)> = ends.keys().copied().filter(|&k| is_anchor(k)).collect();
        anchor_keys.sort();

        for start_k in anchor_keys {
            for &t0 in &ends[&start_k] {
                if seen.contains(&t0) {
                    continue;
                }
                let mut chain_tids = Vec::new();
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
                    chain_tids.push(t);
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
                if chain_tids.iter().any(|tid| frozen.contains(tid)) || pts.len() < 2 {
                    continue;
                }
                let w = segs[chain_tids[0]].as_ref().unwrap().width;
                let last_pt = *pts.last().unwrap();
                // Skip chains wholly inside one pad or threading through an uncentered/large intermediate pad
                if net_pads.iter().enumerate().any(|(pi, poly)| {
                    (in_poly(pts[0], poly) && in_poly(last_pt, poly))
                        || (pad_wide_anchor[pi]
                            && pt_poly_dist(pts[0], poly) > w * 0.5 + 0.02
                            && pt_poly_dist(last_pt, poly) > w * 0.5 + 0.02
                            && (1..pts.len() - 1).any(|k| pt_poly_dist(pts[k], poly) <= w * 0.5 + 0.02))
                }) {
                    continue;
                }
                let via_touch_r = VIA_PAD_R + w * 0.5 + 0.02;
                if uncentered_vias.iter().any(|&vp| {
                    dist(pts[0], vp) > via_touch_r
                        && dist(last_pt, vp) > via_touch_r
                        && pts.windows(2).any(|pw| pt_seg_dist(vp, pw[0], pw[1]) <= via_touch_r)
                }) {
                    continue;
                }

                let pin_start_stem = pts.len() >= 3
                    && net_pad_objs.iter().any(|pad| {
                        pad_elongation(pad).is_some()
                            && dist(pts[0], pad.center) < 0.04
                            && in_poly(pts[1], &pad.poly)
                            && dist(pts[0], pts[1]) >= 0.18
                    });
                let min_len_end = if pin_start_stem { 4 } else { 3 };
                let pin_end_stem = pts.len() >= min_len_end
                    && net_pad_objs.iter().any(|pad| {
                        let prev = pts[pts.len() - 2];
                        pad_elongation(pad).is_some()
                            && dist(last_pt, pad.center) < 0.04
                            && in_poly(prev, &pad.poly)
                            && dist(prev, last_pt) >= 0.18
                    });

                let (v_start, v_count) = if !fillet_only {
                    // Subdivide exterior segments at 0.16 mm for GPU rubber-band relaxation
                    let mut sub = Vec::new();
                    sub.push(pts[0]);
                    let num_segs = pts.len() - 1;
                    for (si, seg_pts) in pts.windows(2).enumerate() {
                        if (pin_start_stem && si == 0) || (pin_end_stem && si + 1 == num_segs) {
                            sub.push(seg_pts[1]);
                            continue;
                        }
                        let l = dist(seg_pts[0], seg_pts[1]);
                        let steps = (l / 0.16).ceil().max(1.0) as usize;
                        for k in 1..=steps {
                            let tt = (k as f64) / (steps as f64);
                            sub.push(Pt::new(
                                seg_pts[0].x + (seg_pts[1].x - seg_pts[0].x) * tt,
                                seg_pts[0].y + (seg_pts[1].y - seg_pts[0].y) * tt,
                            ));
                        }
                    }
                    let vs = gpu_verts.len();
                    let vc = sub.len();
                    let clr = if board.nets[net_id].is_hv { 0.43 } else { 0.135 };
                    let req_obs = (w * 0.5 + clr) as f32;
                    for (k, &pt) in sub.iter().enumerate() {
                        let is_start_pin = k == 0 || (pin_start_stem && k == 1);
                        let is_end_pin = k + 1 == vc || (pin_end_stem && k + 2 == vc);
                        let pinned = if is_start_pin || is_end_pin { 1 } else { 0 };
                        gpu_verts.push(GpuRubberVertex {
                            x: pt.x as f32,
                            y: pt.y as f32,
                            half_w: (w * 0.5) as f32,
                            req_obs_mm: req_obs,
                            net_id: net_id as u32,
                            layer: layer as u32,
                            prev_idx: if k == 0 { -1 } else { (vs + k - 1) as i32 },
                            next_idx: if k + 1 == vc { -1 } else { (vs + k + 1) as i32 },
                            pinned,
                            _pad: 0,
                        });
                    }
                    (vs, vc)
                } else {
                    (0, 0)
                };
                chains.push(ChainInfo {
                    net_id,
                    layer,
                    width: w,
                    tids: chain_tids,
                    orig_pts: pts,
                    v_start,
                    v_count,
                    pin_start_stem,
                    pin_end_stem,
                    fillet_only,
                    is_fixed: is_fixed_pass,
                    is_in2_rail,
                });
            }
        }
    }

    // Build 4-layer obstacle bitmap + GPU JFA^2 nearest seed field for circular clearance hugging
    let mut gpu_used = false;
    if !gpu_verts.is_empty() {
        if let Some(eng) = crate::gpu::global() {
            let mut occ4 = vec![0u8; TOTAL_CELLS];
            for lay in 0..4 {
                let base = lay * NCELLS;
                for c in 0..NCELLS {
                    if (grid.flags[base + c] & FLG_NO_TRACK) != 0
                        || grid.edge_dist[c] < 0.30
                        || grid.npth_dist[c] < 0.25
                    {
                        occ4[base + c] = 1;
                    }
                }
            }
            for v in vias {
                let r = (VIA_PAD_R + 0.03).max(v.drill * 0.5 + 0.165);
                let i0 = (gx(v.xy.x - r) as isize).max(0) as usize;
                let i1 = (gx(v.xy.x + r) as isize).min((GW - 1) as isize) as usize;
                let j0 = (gy(v.xy.y - r) as isize).max(0) as usize;
                let j1 = (gy(v.xy.y + r) as isize).min((GH - 1) as isize) as usize;
                for iy in j0..=j1 {
                    let y = wy(iy);
                    for ix in i0..=i1 {
                        if (wx(ix) - v.xy.x).hypot(y - v.xy.y) <= r {
                            let c = cidx(ix, iy);
                            for lay in 0..4 {
                                occ4[lay * NCELLS + c] = 1;
                            }
                        }
                    }
                }
            }
            if let Ok((_d2, seeds)) = eng.edt_4layer_with_seeds_gpu(&occ4, GW, GH) {
                if eng.relax_polylines_gpu(&mut gpu_verts, &seeds, 36).is_ok() {
                    gpu_used = true;
                }
            }
        }
    }

    // Reconstruct each chain using clearance-checked RDP + smooth tangent circular ArcSegs
    let mut out_arcs: Vec<ArcSeg> = pre_arcs.to_vec();
    let mut arc_chains_fitted = 0usize;

    for ch in &chains {
        if ch.fillet_only && ch.orig_pts.len() < 3 {
            continue;
        }
        let orig_len: f64 = ch.orig_pts.windows(2).map(|w| dist(w[0], w[1])).sum();
        let cand_pts: Vec<Pt> = if !ch.fillet_only && gpu_used {
            (0..ch.v_count)
                .map(|k| {
                    let v = &gpu_verts[ch.v_start + k];
                    Pt::new(v.x as f64, v.y as f64)
                })
                .collect()
        } else {
            ch.orig_pts.clone()
        };

        // Temporarily remove old segments of this chain so self-overlap doesn't block shortcut/arc checks
        for &tid in &ch.tids {
            segs[tid] = None;
            obs_segs[tid] = None;
        }

        let tighten_with_stems = |pts_in: &[Pt], obs: &[Option<Seg>], allow_adj: bool| -> Vec<Pt> {
            let s_idx = if ch.pin_start_stem { 1 } else { 0 };
            let e_idx = if ch.pin_end_stem {
                pts_in.len().saturating_sub(1)
            } else {
                pts_in.len()
            };
            if e_idx <= s_idx + 1 {
                return Vec::new();
            }
            let mid = visibility_tighten(
                &pts_in[s_idx..e_idx],
                ch.net_id,
                ch.layer,
                ch.width,
                &env,
                obs,
                &seg_grids,
                allow_adj,
            );
            if mid.is_empty() {
                return Vec::new();
            }
            let mut out = Vec::with_capacity(mid.len() + 2);
            if ch.pin_start_stem {
                out.push(Pt::new(round4(pts_in[0].x), round4(pts_in[0].y)));
            }
            for &p in &mid {
                if out.last().map_or(true, |&prev| dist(prev, p) > 1e-4) {
                    out.push(p);
                }
            }
            if ch.pin_end_stem {
                let pend = Pt::new(
                    round4(pts_in[pts_in.len() - 1].x),
                    round4(pts_in[pts_in.len() - 1].y),
                );
                if out.last().map_or(true, |&prev| dist(prev, pend) > 1e-4) {
                    out.push(pend);
                }
            }
            // Merge collinear stem transition (< 1 deg, or strictly collinear <= 1.5 um unconditionally)
            if ch.pin_start_stem && out.len() >= 3 {
                let l1 = dist(out[0], out[1]);
                let l2 = dist(out[1], out[2]);
                if l1 > 1e-4 && l2 > 1e-4 {
                    let u1 = Pt::new((out[1].x - out[0].x) / l1, (out[1].y - out[0].y) / l1);
                    let u2 = Pt::new((out[2].x - out[1].x) / l2, (out[2].y - out[1].y) / l2);
                    let dot = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
                    let strict = dot > 0.9999 && pt_seg_dist(out[1], out[0], out[2]) <= 0.0015;
                    if strict
                        || (dot.acos() < 1.0f64.to_radians()
                            && env.seg_clear(ch.net_id, ch.layer, out[0], out[2], ch.width, obs, &seg_grids))
                    {
                        out.remove(1);
                    }
                }
            }
            if ch.pin_end_stem && out.len() >= 3 {
                let m = out.len();
                let l1 = dist(out[m - 3], out[m - 2]);
                let l2 = dist(out[m - 2], out[m - 1]);
                if l1 > 1e-4 && l2 > 1e-4 {
                    let u1 = Pt::new(
                        (out[m - 2].x - out[m - 3].x) / l1,
                        (out[m - 2].y - out[m - 3].y) / l1,
                    );
                    let u2 = Pt::new(
                        (out[m - 1].x - out[m - 2].x) / l2,
                        (out[m - 1].y - out[m - 2].y) / l2,
                    );
                    let dot = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
                    let strict = dot > 0.9999 && pt_seg_dist(out[m - 2], out[m - 3], out[m - 1]) <= 0.0015;
                    if strict
                        || (dot.acos() < 1.0f64.to_radians()
                            && env.seg_clear(ch.net_id, ch.layer, out[m - 3], out[m - 1], ch.width, obs, &seg_grids))
                    {
                        out.remove(m - 2);
                    }
                }
            }
            out
        };

        // 1. Any-angle visibility shortest-path string-tightening over GPU-relaxed curve
        let final_pts = if ch.fillet_only {
            ch.orig_pts.clone()
        } else {
            let simplified = tighten_with_stems(&cand_pts, &obs_segs, false);
            let simp_valid = simplified.len() >= 2
                && simplified
                    .windows(2)
                    .all(|pw| env.seg_clear(ch.net_id, ch.layer, pw[0], pw[1], ch.width, &obs_segs, &seg_grids));

            if simp_valid {
                if ch.layer == LAYER_IN2 {
                    let lnew: f64 = simplified.windows(2).map(|w| dist(w[0], w[1])).sum();
                    if lnew <= 7.95 || lnew <= orig_len {
                        simplified
                    } else {
                        ch.orig_pts.clone()
                    }
                } else {
                    simplified
                }
            } else {
                // Fall back cleanly to visibility-tightened subdivided original points (keeping tight
                // pad-exit original stubs intact while allowing shortcuts onto intermediate span points
                // and still letting step 2 fit DRC-checked circular fillets)
                let mut orig_sub = Vec::with_capacity(ch.orig_pts.len() * 2);
                orig_sub.push(ch.orig_pts[0]);
                let num_orig = ch.orig_pts.len() - 1;
                for (si, seg_pts) in ch.orig_pts.windows(2).enumerate() {
                    if (ch.pin_start_stem && si == 0) || (ch.pin_end_stem && si + 1 == num_orig) {
                        orig_sub.push(seg_pts[1]);
                        continue;
                    }
                    let l = dist(seg_pts[0], seg_pts[1]);
                    let steps = (l / 0.50).ceil().max(1.0) as usize;
                    for k in 1..=steps {
                        let tt = (k as f64) / (steps as f64);
                        orig_sub.push(Pt::new(
                            seg_pts[0].x + (seg_pts[1].x - seg_pts[0].x) * tt,
                            seg_pts[0].y + (seg_pts[1].y - seg_pts[0].y) * tt,
                        ));
                    }
                }
                let fb = tighten_with_stems(&orig_sub, &obs_segs, true);
                if fb.len() >= 2 {
                    fb
                } else {
                    ch.orig_pts.clone()
                }
            }
        };

        // 2. Fit maximum-radius sweeping tangent circular fillets via binary search (turn >= 2.5 deg)
        let n = final_pts.len();
        let mut fillet_arcs: HashMap<usize, (Pt, Pt, Pt)> = HashMap::new();
        let seg_lens: Vec<f64> = final_pts.windows(2).map(|pw| dist(pw[0], pw[1])).collect();
        let mut prev_used_d = 0.0f64;

        for i in 1..(n.saturating_sub(1)) {
            let l1 = seg_lens[i - 1];
            let l2 = seg_lens[i];
            if l1 < 0.05 || l2 < 0.05 {
                prev_used_d = 0.0;
                continue;
            }
            let p = final_pts[i];
            let leg1 = (final_pts[i - 1], p);
            let leg2 = (p, final_pts[i + 1]);
            let u1 = Pt::new((final_pts[i - 1].x - p.x) / l1, (final_pts[i - 1].y - p.y) / l1);
            let u2 = Pt::new((final_pts[i + 1].x - p.x) / l2, (final_pts[i + 1].y - p.y) / l2);
            let cos_phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
            let phi = cos_phi.acos();
            let turn = std::f64::consts::PI - phi;
            if turn < 2.5f64.to_radians() || phi < 12.0f64.to_radians() {
                prev_used_d = 0.0;
                continue;
            }
            let max_want_r: f64 = if ch.is_in2_rail {
                1.8
            } else if ch.layer == LAYER_IN2 {
                0.85
            } else if ch.is_fixed {
                1.2
            } else if turn < 25.0f64.to_radians() {
                5.5
            } else {
                2.6
            };
            let tan_half_turn = (turn * 0.5).tan();
            let avail_l1 = (l1 - prev_used_d - 0.005).max(0.0).min(l1 * 0.90);
            let avail_l2 = if i + 1 == n - 1 { l2 * 0.90 } else { l2 * 0.48 };
            let mut max_d = avail_l1.min(avail_l2);
            if (ch.pin_start_stem && i == 1 && l1 < 0.90)
                || (ch.pin_end_stem && i + 2 == n && l2 < 0.90)
            {
                max_d = max_d.min(0.22);
            }
            let r_hi = max_want_r.min(max_d / tan_half_turn);
            let r_lo = 0.05f64
                .max(0.02 / tan_half_turn)
                .max(0.03 / turn);
            if r_hi < r_lo {
                prev_used_d = 0.0;
                continue;
            }
            let bis = Pt::new(u1.x + u2.x, u1.y + u2.y);
            let bl = bis.x.hypot(bis.y);
            if bl < 1e-6 {
                prev_used_d = 0.0;
                continue;
            }

            let build_and_check = |r: f64| -> Option<(Pt, Pt, Pt, f64)> {
                let d = r * tan_half_turn;
                if d < 0.015 {
                    return None;
                }
                let t1 = Pt::new(round4(p.x + u1.x * d), round4(p.y + u1.y * d));
                let t2 = Pt::new(round4(p.x + u2.x * d), round4(p.y + u2.y * d));
                let to_mid = r / (phi * 0.5).sin() - r;
                let mid = Pt::new(round4(p.x + (bis.x / bl) * to_mid), round4(p.y + (bis.y / bl) * to_mid));
                let test_arc = ArcSeg {
                    net_id: ch.net_id,
                    layer: ch.layer,
                    width: ch.width,
                    start: t1,
                    mid,
                    end: t2,
                    fixed: ch.is_fixed,
                };
                if test_arc.length_mm() < 0.025 {
                    return None;
                }
                let chords = test_arc.to_chords(0.08);
                if chords.windows(2).all(|cw| {
                    env.seg_clear_fillet(
                        ch.net_id,
                        ch.layer,
                        cw[0],
                        cw[1],
                        ch.width,
                        leg1,
                        leg2,
                        &obs_segs,
                        &seg_grids,
                    )
                }) {
                    Some((t1, mid, t2, d))
                } else {
                    None
                }
            };

            if let Some((t1, mid, t2, d_used)) = build_and_check(r_hi) {
                fillet_arcs.insert(i, (t1, mid, t2));
                prev_used_d = d_used;
            } else {
                let mut best_opt: Option<(Pt, Pt, Pt, f64)> = None;
                let mut lo_ok = r_lo;
                let mut hi_bound = r_hi;
                for t in [0.0f64, 0.12, 0.28, 0.50, 0.75] {
                    let cand_r = r_lo + t * (r_hi - r_lo);
                    if let Some(cand) = build_and_check(cand_r) {
                        best_opt = Some(cand);
                        lo_ok = cand_r;
                    } else if best_opt.is_some() && cand_r > lo_ok && cand_r < hi_bound {
                        hi_bound = cand_r;
                    }
                }
                if let Some(mut best) = best_opt {
                    let mut lo = lo_ok;
                    let mut hi = hi_bound;
                    for _ in 0..8 {
                        let mid_r = 0.5 * (lo + hi);
                        if let Some(cand) = build_and_check(mid_r) {
                            best = cand;
                            lo = mid_r;
                        } else {
                            hi = mid_r;
                        }
                    }
                    fillet_arcs.insert(i, (best.0, best.1, best.2));
                    prev_used_d = best.3;
                } else {
                    let mut lo = r_lo;
                    let mut hi = r_hi;
                    let mut best: Option<(Pt, Pt, Pt, f64)> = None;
                    for _ in 0..8 {
                        let mid_r = 0.5 * (lo + hi);
                        if let Some(cand) = build_and_check(mid_r) {
                            best = Some(cand);
                            lo = mid_r;
                        } else {
                            hi = mid_r;
                        }
                    }
                    if let Some(b) = best {
                        fillet_arcs.insert(i, (b.0, b.1, b.2));
                        prev_used_d = b.3;
                    } else {
                        prev_used_d = 0.0;
                    }
                }
            }
        }

        // Emit tangent Segs and ArcSegs and register both segs and arc chords in obs_segs/seg_grids
        let mut cur = Pt::new(round4(final_pts[0].x), round4(final_pts[0].y));
        for i in 1..n {
            let end_pt = if let Some(&(t1, _, _)) = fillet_arcs.get(&i) {
                t1
            } else {
                Pt::new(round4(final_pts[i].x), round4(final_pts[i].y))
            };
            if dist(cur, end_pt) > 1e-4 {
                let s_new = Seg {
                    net_id: ch.net_id,
                    layer: ch.layer,
                    width: ch.width,
                    a: cur,
                    b: end_pt,
                    fixed: ch.is_fixed,
                };
                segs.push(Some(s_new.clone()));
                let oid = obs_segs.len();
                seg_grids[ch.layer].insert(oid, BBox::from_pts(&[s_new.a, s_new.b]).expanded(ch.width * 0.5));
                obs_segs.push(Some(s_new));
            }
            if let Some(&(t1, mid, t2)) = fillet_arcs.get(&i) {
                let arc = ArcSeg {
                    net_id: ch.net_id,
                    layer: ch.layer,
                    width: ch.width,
                    start: t1,
                    mid,
                    end: t2,
                    fixed: ch.is_fixed,
                };
                for cw in arc.to_chords(0.08).windows(2) {
                    let cs = Seg {
                        net_id: ch.net_id,
                        layer: ch.layer,
                        width: ch.width,
                        a: cw[0],
                        b: cw[1],
                        fixed: ch.is_fixed,
                    };
                    let oid = obs_segs.len();
                    seg_grids[ch.layer].insert(oid, BBox::from_pts(&[cs.a, cs.b]).expanded(ch.width * 0.5));
                    obs_segs.push(Some(cs));
                }
                out_arcs.push(arc);
                arc_chains_fitted += 1;
                cur = t2;
            } else {
                cur = Pt::new(round4(final_pts[i].x), round4(final_pts[i].y));
            }
        }
    }

    let _ = LAYER_IN1;
    let out_segs: Vec<Seg> = segs.into_iter().flatten().collect();
    eprintln!(
        "[rroute-rubberband] {} chains (gpu={}): {} segs, {} tangent arcs fitted in {:.1} ms",
        chains.len(),
        gpu_used,
        out_segs.len(),
        out_arcs.len(),
        t0.elapsed().as_secs_f64() * 1000.0
    );
    let _ = arc_chains_fitted;
    (out_segs, out_arcs)
}
