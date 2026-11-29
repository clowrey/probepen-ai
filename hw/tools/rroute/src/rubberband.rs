use std::collections::{HashMap, HashSet};
use std::time::Instant;

use crate::geom::{dist, in_poly, pt_poly_dist, pt_seg_dist, BBox, Pt, SpatialGrid};
use crate::gpu::GpuRubberVertex;
use crate::grid::{cidx, gx, gy, wx, wy, FLG_NO_TRACK, GH, GW, NCELLS, TOTAL_CELLS, RoutingGrid};
use crate::model::{ArcSeg, BoardModel, NetRole, Seg, Via, LAYER_IN1, LAYER_IN2, VIA_PAD_R};
use crate::tidy::{pkey, round4, ClearEnv};

fn rdp_clear(
    pts: &[Pt],
    eps: f64,
    net_id: usize,
    layer: usize,
    w: f64,
    env: &ClearEnv<'_>,
    segs: &[Option<Seg>],
    seg_grids: &[SpatialGrid; 4],
    out: &mut Vec<Pt>,
) {
    if pts.len() <= 2 {
        if out.is_empty() && !pts.is_empty() {
            out.push(pts[0]);
        }
        if pts.len() == 2 && dist(*out.last().unwrap(), pts[1]) > 1e-4 {
            out.push(pts[1]);
        }
        return;
    }
    let a = pts[0];
    let b = *pts.last().unwrap();
    let mut max_d = -1.0;
    let mut split = 1usize;
    for (i, &p) in pts.iter().enumerate().take(pts.len() - 1).skip(1) {
        let d = pt_seg_dist(p, a, b);
        if d > max_d {
            max_d = d;
            split = i;
        }
    }
    if max_d <= eps && dist(a, b) > 1e-4 && env.seg_clear(net_id, layer, a, b, w, segs, seg_grids) {
        if out.is_empty() {
            out.push(a);
        }
        if dist(*out.last().unwrap(), b) > 1e-4 {
            out.push(b);
        }
    } else {
        rdp_clear(&pts[..=split], eps, net_id, layer, w, env, segs, seg_grids, out);
        rdp_clear(&pts[split..], eps, net_id, layer, w, env, segs, seg_grids, out);
    }
}

/// Pure-Rust + GPU TopoR rubber-band tautness & tangent circular arc optimizer.
/// Replaces all octilinear staircase artifacts with smooth straight tangents + KiCad `PCB_ARC`s
/// hugging circular via/pad clearances, while strictly enforcing `ClearEnv` DRC safety.
pub fn rubberband_and_fit_arcs(
    board: &BoardModel,
    grid: &RoutingGrid,
    segs_in: Vec<Seg>,
    vias: &[Via],
) -> (Vec<Seg>, Vec<ArcSeg>) {
    let t0 = Instant::now();
    let env = ClearEnv::new(board, vias);

    let mut segs: Vec<Option<Seg>> = segs_in.into_iter().map(Some).collect();
    let mut obs_segs: Vec<Option<Seg>> = segs.clone();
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

    // Extract chains across signal & local power nets (leave fixed, GroundPlane, and In2SupplyRail untouched)
    let mut pairs: Vec<(usize, usize)> = {
        let mut set = HashSet::new();
        for s in segs.iter().flatten() {
            if s.fixed {
                continue;
            }
            let role = board.nets[s.net_id].role;
            if matches!(role, NetRole::GroundPlane | NetRole::In2SupplyRail | NetRole::UnusedNc) {
                continue;
            }
            set.insert((s.net_id, s.layer));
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
    }

    let mut chains: Vec<ChainInfo> = Vec::new();
    let mut gpu_verts: Vec<GpuRubberVertex> = Vec::new();

    for &(net_id, layer) in &pairs {
        let net_vias: Vec<Pt> = vias.iter().filter(|v| v.net_id == net_id).map(|v| v.xy).collect();
        let net_pads: Vec<&[Pt]> = board.nets[net_id]
            .pad_ids
            .iter()
            .map(|&pid| &board.pads[pid])
            .filter(|p| p.layer == layer)
            .map(|p| p.poly.as_slice())
            .collect();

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

        let mut frozen = HashSet::new();
        let mut tee = HashSet::new();
        for &t in &tids {
            let st = segs[t].as_ref().unwrap();
            for &ep in &[st.a, st.b] {
                let k = pkey(ep);
                if ends.get(&k).map_or(0, |v| v.len()) != 1 {
                    continue;
                }
                for &u in &tids {
                    if u == t {
                        continue;
                    }
                    let su = segs[u].as_ref().unwrap();
                    if pkey(su.a) == k || pkey(su.b) == k {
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
            if net_vias.iter().any(|&vp| dist(p, vp) < VIA_PAD_R + w * 0.5) {
                return true;
            }
            if net_pads.iter().any(|poly| pt_poly_dist(p, poly) < w * 0.5 + 0.01) {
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
                // Skip chains threading through own pads
                if net_pads.iter().any(|poly| {
                    (1..pts.len() - 1).any(|k| in_poly(pts[k], poly))
                        || (in_poly(pts[0], poly) && in_poly(*pts.last().unwrap(), poly))
                }) {
                    continue;
                }

                // Subdivide at 0.16 mm for GPU rubber-band relaxation
                let mut sub = Vec::new();
                sub.push(pts[0]);
                for seg_pts in pts.windows(2) {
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
                let v_start = gpu_verts.len();
                let v_count = sub.len();
                let clr = if board.nets[net_id].is_hv { 0.43 } else { 0.135 };
                let req_obs = (w * 0.5 + clr) as f32;
                for (k, &pt) in sub.iter().enumerate() {
                    let pinned = if k == 0 || k + 1 == v_count { 1 } else { 0 };
                    gpu_verts.push(GpuRubberVertex {
                        x: pt.x as f32,
                        y: pt.y as f32,
                        half_w: (w * 0.5) as f32,
                        req_obs_mm: req_obs,
                        net_id: net_id as u32,
                        layer: layer as u32,
                        prev_idx: if k == 0 { -1 } else { (v_start + k - 1) as i32 },
                        next_idx: if k + 1 == v_count { -1 } else { (v_start + k + 1) as i32 },
                        pinned,
                        _pad: 0,
                    });
                }
                chains.push(ChainInfo {
                    net_id,
                    layer,
                    width: w,
                    tids: chain_tids,
                    orig_pts: pts,
                    v_start,
                    v_count,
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
                let r = VIA_PAD_R.max(v.drill * 0.5 + 0.14);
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
    let mut out_arcs: Vec<ArcSeg> = Vec::new();
    let mut arc_chains_fitted = 0usize;
    let _ = &mut pairs;

    for ch in &chains {
        let orig_len: f64 = ch.orig_pts.windows(2).map(|w| dist(w[0], w[1])).sum();
        let cand_pts: Vec<Pt> = if gpu_used {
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
        let mut saved_segs = Vec::with_capacity(ch.tids.len());
        for &tid in &ch.tids {
            saved_segs.push((tid, segs[tid].take()));
            obs_segs[tid] = None;
        }

        // 1. Simplify with clearance-checked RDP
        let mut simplified = Vec::new();
        rdp_clear(
            &cand_pts,
            0.025,
            ch.net_id,
            ch.layer,
            ch.width,
            &env,
            &obs_segs,
            &seg_grids,
            &mut simplified,
        );
        let simp_valid = simplified.len() >= 2
            && simplified
                .windows(2)
                .all(|pw| env.seg_clear(ch.net_id, ch.layer, pw[0], pw[1], ch.width, &obs_segs, &seg_grids));

        let final_pts = if simp_valid {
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
            // Fall back cleanly to original tidy points
            let mut fb = Vec::new();
            rdp_clear(
                &ch.orig_pts,
                0.015,
                ch.net_id,
                ch.layer,
                ch.width,
                &env,
                &obs_segs,
                &seg_grids,
                &mut fb,
            );
            if fb.len() >= 2
                && fb
                    .windows(2)
                    .all(|pw| env.seg_clear(ch.net_id, ch.layer, pw[0], pw[1], ch.width, &obs_segs, &seg_grids))
            {
                fb
            } else {
                for (tid, so) in saved_segs {
                    obs_segs[tid] = so.clone();
                    segs[tid] = so;
                }
                continue;
            }
        };

        // 2. Fit tangent circular fillets at interior bends where turn >= 8 degrees
        let n = final_pts.len();
        let mut fillet_arcs: HashMap<usize, (Pt, Pt, Pt)> = HashMap::new();
        let want_r = if ch.layer == LAYER_IN2 {
            0.40
        } else {
            (0.42f64).max(2.2 * ch.width)
        };
        let seg_lens: Vec<f64> = final_pts.windows(2).map(|pw| dist(pw[0], pw[1])).collect();

        for i in 1..(n.saturating_sub(1)) {
            let l1 = seg_lens[i - 1];
            let l2 = seg_lens[i];
            if l1 < 0.08 || l2 < 0.08 {
                continue;
            }
            let p = final_pts[i];
            let u1 = Pt::new((final_pts[i - 1].x - p.x) / l1, (final_pts[i - 1].y - p.y) / l1);
            let u2 = Pt::new((final_pts[i + 1].x - p.x) / l2, (final_pts[i + 1].y - p.y) / l2);
            let cos_phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
            let phi = cos_phi.acos();
            let turn = std::f64::consts::PI - phi;
            if turn < 8.0f64.to_radians() || phi < 15.0f64.to_radians() {
                continue;
            }
            let tan_half_turn = (turn * 0.5).tan();
            let room = (l1 * 0.45).min(l2 * 0.45);
            let r = want_r.min(room / tan_half_turn);
            let d = r * tan_half_turn;
            if d < 0.05 || r < 0.14 {
                continue;
            }
            let t1 = Pt::new(round4(p.x + u1.x * d), round4(p.y + u1.y * d));
            let t2 = Pt::new(round4(p.x + u2.x * d), round4(p.y + u2.y * d));
            let bis = Pt::new(u1.x + u2.x, u1.y + u2.y);
            let bl = bis.x.hypot(bis.y);
            if bl < 1e-6 {
                continue;
            }
            let to_mid = r / (phi * 0.5).sin() - r;
            let mid = Pt::new(round4(p.x + (bis.x / bl) * to_mid), round4(p.y + (bis.y / bl) * to_mid));

            let test_arc = ArcSeg {
                net_id: ch.net_id,
                layer: ch.layer,
                width: ch.width,
                start: t1,
                mid,
                end: t2,
                fixed: false,
            };
            if test_arc.length_mm() < 0.08 {
                continue;
            }
            let chords = test_arc.to_chords(0.10);
            if chords
                .windows(2)
                .all(|cw| env.seg_clear(ch.net_id, ch.layer, cw[0], cw[1], ch.width, &obs_segs, &seg_grids))
            {
                fillet_arcs.insert(i, (t1, mid, t2));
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
                    fixed: false,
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
                    fixed: false,
                };
                for cw in arc.to_chords(0.14).windows(2) {
                    let cs = Seg {
                        net_id: ch.net_id,
                        layer: ch.layer,
                        width: ch.width,
                        a: cw[0],
                        b: cw[1],
                        fixed: false,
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
        "[rroute-rubberband] {} chains (gpu={}): {} segs, {} TopoR arcs fitted in {:.1} ms",
        chains.len(),
        gpu_used,
        out_segs.len(),
        out_arcs.len(),
        t0.elapsed().as_secs_f64() * 1000.0
    );
    let _ = arc_chains_fitted;
    (out_segs, out_arcs)
}
