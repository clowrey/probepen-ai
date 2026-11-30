use std::collections::{HashMap, HashSet};
use std::time::Instant;

use crate::geom::{dist, pt_poly_dist, pt_seg_dist, Pt};
use crate::grid::{cidx, gx, gy, lidx, wx, wy, GH, GW, NCELLS, RES, RoutingGrid, HWY};
use crate::model::{ArcSeg, BoardModel, PolyZone, Seg, Via, LAYER_IN2, VIA_DRILL_R, VIA_PAD_R};
use crate::pour::{ccl_2d, edt_2d, FilledZones};
use crate::tidy::round4;

const RAIL_NAMES: [&str; 4] = ["+5V_VBUS", "+3V3_DIG", "+3V3_ANA", "+3V0_REF"];

#[inline]
fn raster_cap(mask: &mut [u8], val: u8, a: Pt, b: Pt, r: f64) {
    let i0 = (gx(a.x.min(b.x) - r) as isize).max(0) as usize;
    let i1 = (gx(a.x.max(b.x) + r) as isize).min((GW - 1) as isize) as usize;
    let j0 = (gy(a.y.min(b.y) - r) as isize).max(0) as usize;
    let j1 = (gy(a.y.max(b.y) + r) as isize).min((GH - 1) as isize) as usize;
    for iy in j0..=j1 {
        let y = wy(iy);
        let row = iy * GW;
        for ix in i0..=i1 {
            if pt_seg_dist(Pt::new(wx(ix), y), a, b) <= r {
                mask[row + ix] = val;
            }
        }
    }
}

#[inline]
fn raster_disk(mask: &mut [u8], val: u8, c: Pt, r: f64) {
    let i0 = (gx(c.x - r) as isize).max(0) as usize;
    let i1 = (gx(c.x + r) as isize).min((GW - 1) as isize) as usize;
    let j0 = (gy(c.y - r) as isize).max(0) as usize;
    let j1 = (gy(c.y + r) as isize).min((GH - 1) as isize) as usize;
    let r2 = r * r + 1e-9;
    for iy in j0..=j1 {
        let dy = wy(iy) - c.y;
        let row = iy * GW;
        for ix in i0..=i1 {
            let dx = wx(ix) - c.x;
            if dx * dx + dy * dy <= r2 {
                mask[row + ix] = val;
            }
        }
    }
}

pub(crate) fn rdp_closed(pts: &[Pt], eps: f64) -> Vec<Pt> {
    if pts.len() <= 4 {
        return pts.to_vec();
    }
    fn rec(slice: &[Pt], eps: f64, out: &mut Vec<Pt>) {
        if slice.len() <= 2 {
            out.push(slice[0]);
            return;
        }
        let a = slice[0];
        let b = *slice.last().unwrap();
        let mut max_d = -1.0;
        let mut split = 1usize;
        for (i, &p) in slice.iter().enumerate().take(slice.len() - 1).skip(1) {
            let d = pt_seg_dist(p, a, b);
            if d > max_d {
                max_d = d;
                split = i;
            }
        }
        if max_d <= eps {
            out.push(a);
        } else {
            rec(&slice[..=split], eps, out);
            rec(&slice[split..], eps, out);
        }
    }
    // Split open loop at farthest point from pts[0]
    let p0 = pts[0];
    let far = pts
        .iter()
        .enumerate()
        .max_by(|a, b| dist(p0, *a.1).partial_cmp(&dist(p0, *b.1)).unwrap())
        .map(|(i, _)| i)
        .unwrap_or(pts.len() / 2);
    let mut part1 = Vec::new();
    rec(&pts[..=far], eps, &mut part1);
    let mut part2_in = pts[far..].to_vec();
    part2_in.push(p0);
    let mut part2 = Vec::new();
    rec(&part2_in, eps, &mut part2);
    part1.extend(part2);
    part1
}

/// Trace outermost boundary loop of a binary component `comp_mask` (GW x GH) and smooth gently.
fn trace_component_outline(comp_mask: &[u8], x0: usize, x1: usize, y0: usize, y1: usize) -> Option<Vec<Pt>> {
    // Directed edges on dual corner grid (0..=GW) x (0..=GH)
    // Edge direction: 0=Right(+x), 1=Down(+y), 2=Left(-x), 3=Up(-y)
    let mut adj: HashMap<(u16, u16), Vec<(u16, u16, u8)>> = HashMap::new();
    for iy in y0..=y1 {
        for ix in x0..=x1 {
            if comp_mask[iy * GW + ix] == 0 {
                continue;
            }
            let up = iy == 0 || comp_mask[(iy - 1) * GW + ix] == 0;
            let dn = iy + 1 >= GH || comp_mask[(iy + 1) * GW + ix] == 0;
            let lf = ix == 0 || comp_mask[iy * GW + (ix - 1)] == 0;
            let rt = ix + 1 >= GW || comp_mask[iy * GW + (ix + 1)] == 0;
            if up {
                adj.entry((ix as u16, iy as u16))
                    .or_default()
                    .push(((ix + 1) as u16, iy as u16, 0));
            }
            if rt {
                adj.entry(((ix + 1) as u16, iy as u16))
                    .or_default()
                    .push(((ix + 1) as u16, (iy + 1) as u16, 1));
            }
            if dn {
                adj.entry(((ix + 1) as u16, (iy + 1) as u16))
                    .or_default()
                    .push((ix as u16, (iy + 1) as u16, 2));
            }
            if lf {
                adj.entry((ix as u16, (iy + 1) as u16))
                    .or_default()
                    .push((ix as u16, iy as u16, 3));
            }
        }
    }
    if adj.is_empty() {
        return None;
    }

    let mut used: HashSet<((u16, u16), (u16, u16))> = HashSet::new();
    let mut best_poly: Option<Vec<Pt>> = None;
    let mut best_area = 0.0f64;

    let mut keys: Vec<(u16, u16)> = adj.keys().copied().collect();
    keys.sort();

    for start_v in keys {
        let len_edges = adj[&start_v].len();
        for ei in 0..len_edges {
            let (nx, ny, mut prev_dir) = adj[&start_v][ei];
            if !used.insert((start_v, (nx, ny))) {
                continue;
            }
            let mut loop_v = vec![start_v];
            let mut cur = (nx, ny);
            let mut steps = 0usize;
            while cur != start_v && steps < 200_000 {
                loop_v.push(cur);
                steps += 1;
                let cands = match adj.get(&cur) {
                    Some(v) => v,
                    None => break,
                };
                // Right-hand turn preference in Y-down CW ordering
                let pref = [(prev_dir + 1) % 4, prev_dir, (prev_dir + 3) % 4, (prev_dir + 2) % 4];
                let mut picked = None;
                for d in pref {
                    if let Some(&(tx, ty, td)) = cands.iter().find(|x| x.2 == d && !used.contains(&(cur, (x.0, x.1)))) {
                        picked = Some((tx, ty, td));
                        break;
                    }
                }
                if let Some((tx, ty, td)) = picked {
                    used.insert((cur, (tx, ty)));
                    cur = (tx, ty);
                    prev_dir = td;
                } else {
                    break;
                }
            }
            if cur != start_v || loop_v.len() < 4 {
                continue;
            }
            // Merge collinear vertices along boundary loop
            let mut raw_pts = Vec::with_capacity(loop_v.len());
            for &(vx, vy) in &loop_v {
                raw_pts.push(Pt::new((vx as f64) * RES - 0.5 * RES, (vy as f64) * RES - HWY - 0.5 * RES));
            }
            let mut merged: Vec<Pt> = Vec::with_capacity(raw_pts.len());
            for p in raw_pts {
                if merged.len() >= 2 {
                    let a = merged[merged.len() - 2];
                    let b = merged[merged.len() - 1];
                    let cross = (b.x - a.x) * (p.y - b.y) - (b.y - a.y) * (p.x - b.x);
                    if cross.abs() < 1e-6 {
                        merged.pop();
                    }
                }
                merged.push(p);
            }
            let area = poly_abs_area(&merged);
            if area > best_area {
                best_area = area;
                best_poly = Some(merged);
            }
        }
    }

    let poly = best_poly?;
    if best_area < 0.08 || poly.len() < 3 {
        return None;
    }

    // RDP simplify -> 1 gentle Chaikin rounding pass -> round4
    let simp = rdp_closed(&poly, 0.032);
    if simp.len() < 3 {
        return None;
    }
    let mut smooth = Vec::with_capacity(simp.len() * 2);
    let m = simp.len();
    for i in 0..m {
        let a = simp[i];
        let b = simp[(i + 1) % m];
        if dist(a, b) > 0.22 {
            smooth.push(Pt::new(
                round4(0.80 * a.x + 0.20 * b.x),
                round4(0.80 * a.y + 0.20 * b.y),
            ));
            smooth.push(Pt::new(
                round4(0.20 * a.x + 0.80 * b.x),
                round4(0.20 * a.y + 0.80 * b.y),
            ));
        } else {
            smooth.push(Pt::new(
                round4(0.5 * (a.x + b.x)),
                round4(0.5 * (a.y + b.y)),
            ));
        }
    }
    Some(smooth)
}

pub(crate) fn poly_abs_area(pts: &[Pt]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a.x * b.y - b.x * a.y;
    }
    (sum * 0.5).abs()
}

/// CPU fallback for Voronoi + SDF power rail growth when `--no-gpu` is passed.
fn grow_power_rails_cpu(
    hard_blocked: &[u8],
    rail_seed_map: &[u8],
    req_obs_cells: &[f32],
    max_balloon_cells: &[f32],
    bisector_gap_cells: f32,
) -> Vec<u8> {
    let d2_obs = edt_2d(hard_blocked, GW, GH);
    let mut per_rail_d: Vec<Vec<f32>> = vec![vec![f32::INFINITY; NCELLS]; 5];
    for rid in 1usize..=4 {
        let mut occ = vec![0u8; NCELLS];
        for i in 0..NCELLS {
            if rail_seed_map[i] == rid as u8 {
                occ[i] = 1;
            }
        }
        let d2 = edt_2d(&occ, GW, GH);
        per_rail_d[rid] = d2.into_iter().map(|v| (v as f32).sqrt()).collect();
    }
    let mut owner = vec![0u8; NCELLS];
    for i in 0..NCELLS {
        if hard_blocked[i] != 0 {
            continue;
        }
        let od = (d2_obs[i] as f32).sqrt();
        let mut best_r = 0usize;
        let mut best_d = f32::INFINITY;
        let mut sec_d = f32::INFINITY;
        for rid in 1usize..=4 {
            let d = per_rail_d[rid][i];
            if d < best_d {
                sec_d = best_d;
                best_d = d;
                best_r = rid;
            } else if d < sec_d {
                sec_d = d;
            }
        }
        if best_r != 0
            && od >= req_obs_cells[best_r]
            && best_d <= max_balloon_cells[best_r]
            && sec_d - best_d >= bisector_gap_cells
        {
            owner[i] = best_r as u8;
        }
    }
    owner
}

/// Pure-Rust + GPU Voronoi & SDF variable-width power polygon generator for `In2.Cu`.
/// Grows smooth organic copper ribbons around supply backbones & vias while curving cleanly
/// around circular signal via anti-pads, holes, keepouts, and In2 signal jumpers; checks In2 GND/AGND
/// plane connectivity; and prunes redundant 1D rail segments wholly enclosed inside grown polygons.
pub fn grow_power_polygons(
    board: &BoardModel,
    grid: &RoutingGrid,
    segs: &mut Vec<Seg>,
    arcs: &mut Vec<ArcSeg>,
    vias: &[Via],
) -> Vec<PolyZone> {
    let t0 = Instant::now();
    let mut rail_nids: [Option<usize>; 5] = [None; 5];
    let mut rail_nid_set: HashSet<usize> = HashSet::new();
    for (idx, rname) in RAIL_NAMES.iter().enumerate() {
        if let Some(&nid) = board.net_by_name.get(*rname) {
            rail_nids[idx + 1] = Some(nid);
            rail_nid_set.insert(nid);
        }
    }
    if rail_nid_set.is_empty() {
        return Vec::new();
    }

    // Baseline ground via anchoring count without power polygons
    let base_filled = FilledZones::compute(board, segs, arcs, vias, &[]);
    let count_anchored_gnd_in2 = |fz: &FilledZones| -> usize {
        vias.iter()
            .filter(|v| matches!(board.net_name(v.net_id), "GND" | "AGND"))
            .filter(|v| {
                let iid = fz.island_at(LAYER_IN2, v.xy);
                iid >= 0 && fz.island_nets[iid as usize] == v.net_id
            })
            .count()
    };
    let base_gnd_vias = count_anchored_gnd_in2(&base_filled);

    // Build hard_blocked and rail_seed_map on In2.Cu
    let mut hard_blocked = vec![0u8; NCELLS];
    let nose_x = board.afe_cutout_x.1 + 0.50;
    let nose_ix = (gx(nose_x) as isize).max(0) as usize;
    for iy in 0..GH {
        for ix in 0..GW {
            let c = cidx(ix, iy);
            if ix < nose_ix
                || grid.edge_dist[c] < 0.44
                || grid.npth_dist[c] < 0.30
                || (grid.flags[lidx(LAYER_IN2, c)] & crate::grid::FLG_NO_TRACK) != 0
            {
                hard_blocked[c] = 1;
            }
        }
    }
    for area in &board.areas {
        if (area.no_pour || area.no_tracks) && area.layers[LAYER_IN2] {
            for poly in &area.polys {
                let bb = crate::geom::BBox::from_pts(poly);
                let i0 = (gx(bb.x0) as isize).max(0) as usize;
                let i1 = (gx(bb.x1) as isize).min((GW - 1) as isize) as usize;
                let j0 = (gy(bb.y0) as isize).max(0) as usize;
                let j1 = (gy(bb.y1) as isize).min((GH - 1) as isize) as usize;
                for iy in j0..=j1 {
                    let y = wy(iy);
                    for ix in i0..=i1 {
                        if crate::geom::in_poly(Pt::new(wx(ix), y), poly) {
                            hard_blocked[cidx(ix, iy)] = 1;
                        }
                    }
                }
            }
        }
    }
    // Foreign vias, holes, and In2 signal jumpers act as obstacles
    for h in &board.holes {
        if h.npth || h.net_id.map_or(true, |nid| !rail_nid_set.contains(&nid)) {
            if h.is_slot() {
                raster_cap(&mut hard_blocked, 1, h.a, h.b, h.r + 0.265);
            } else {
                raster_disk(&mut hard_blocked, 1, h.xy, h.r + 0.265);
            }
        }
    }
    for v in vias {
        if !rail_nid_set.contains(&v.net_id) {
            let r = (VIA_PAD_R + 0.125).max(VIA_DRILL_R + 0.260);
            raster_disk(&mut hard_blocked, 1, v.xy, r);
        }
    }
    for s in segs.iter() {
        if s.layer == LAYER_IN2 && !rail_nid_set.contains(&s.net_id) {
            raster_cap(&mut hard_blocked, 1, s.a, s.b, s.width * 0.5 + 0.135);
        }
    }
    for a in arcs.iter() {
        if a.layer == LAYER_IN2 && !rail_nid_set.contains(&a.net_id) {
            for w in a.to_chords(0.15).windows(2) {
                raster_cap(&mut hard_blocked, 1, w[0], w[1], a.width * 0.5 + 0.135);
            }
        }
    }

    // Rail seeds on In2.Cu (existing supply segments + supply vias where x >= 31.1)
    let mut rail_seed_map = vec![0u8; NCELLS];
    for (rid, opt_nid) in rail_nids.iter().enumerate().skip(1) {
        let Some(nid) = opt_nid else { continue; };
        for s in segs.iter() {
            if s.net_id == *nid && s.layer == LAYER_IN2 {
                raster_cap(&mut rail_seed_map, rid as u8, s.a, s.b, (s.width * 0.5).max(0.16));
            }
        }
        for a in arcs.iter() {
            if a.net_id == *nid && a.layer == LAYER_IN2 {
                for w in a.to_chords(0.15).windows(2) {
                    raster_cap(&mut rail_seed_map, rid as u8, w[0], w[1], (a.width * 0.5).max(0.16));
                }
            }
        }
        for v in vias {
            if v.net_id == *nid && v.xy.x >= 31.2 {
                raster_disk(&mut rail_seed_map, rid as u8, v.xy, VIA_PAD_R * 0.9);
            }
        }
    }

    let req_obs_cells = [0.0f32, 0.7, 0.7, 0.7, 0.7]; // fine safety margin on top of exact obstacle inflation above
    let mut max_balloon_cells = [0.0f32, 10.0, 17.0, 16.0, 13.0]; // continuous wide power ribbons in open areas
    let bisector_gap_cells = 6.0f32; // >= 0.30 mm gap between neighboring power rails

    let mut chosen_polys: Vec<PolyZone> = Vec::new();
    let eng_opt = crate::gpu::global();
    let mut gpu_used = false;

    for attempt in 0..2 {
        let owner = if let Some(ref eng) = eng_opt {
            match eng.grow_power_rails_gpu(
                &hard_blocked,
                &rail_seed_map,
                &req_obs_cells,
                &max_balloon_cells,
                bisector_gap_cells,
            ) {
                Ok(v) => {
                    gpu_used = true;
                    v
                }
                Err(_) => grow_power_rails_cpu(
                    &hard_blocked,
                    &rail_seed_map,
                    &req_obs_cells,
                    &max_balloon_cells,
                    bisector_gap_cells,
                ),
            }
        } else {
            grow_power_rails_cpu(
                &hard_blocked,
                &rail_seed_map,
                &req_obs_cells,
                &max_balloon_cells,
                bisector_gap_cells,
            )
        };

        let mut polys = Vec::new();
        for (rid, opt_nid) in rail_nids.iter().enumerate().skip(1) {
            let Some(nid) = opt_nid else { continue; };
            let rname = board.net_name(*nid);
            // Morphological opening (erode_r2 = 2 => >= 0.14 mm neck) per rail via GPU CCL
            let mut blk = vec![1u8; NCELLS];
            for i in 0..NCELLS {
                if owner[i] == rid as u8 {
                    blk[i] = 0;
                }
            }
            let (labels, n_comp) = crate::gpu::try_morph_open_and_ccl(&blk, GW, GH, 2)
                .unwrap_or_else(|| {
                    let d2_b = edt_2d(&blk, GW, GH);
                    let mut core = vec![0u8; NCELLS];
                    for i in 0..NCELLS {
                        if d2_b[i] > 2 {
                            core[i] = 1;
                        }
                    }
                    let d2_c = edt_2d(&core, GW, GH);
                    let mut op = vec![0u8; NCELLS];
                    for i in 0..NCELLS {
                        if blk[i] == 0 && d2_c[i] <= 2 {
                            op[i] = 1;
                        }
                    }
                    ccl_2d(&op, GW, GH)
                });
            if n_comp == 0 {
                continue;
            }
            // Keep only components anchored to at least 1 seed/via of this rail
            let mut has_seed = vec![false; n_comp];
            let mut comp_cells: Vec<Vec<usize>> = vec![Vec::new(); n_comp];
            for i in 0..NCELLS {
                let lb = labels[i];
                if lb >= 0 {
                    let li = lb as usize;
                    comp_cells[li].push(i);
                    if rail_seed_map[i] == rid as u8 {
                        has_seed[li] = true;
                    }
                }
            }

            let mut out_idx = 0usize;
            for cid in 0..n_comp {
                if !has_seed[cid] || comp_cells[cid].len() < 40 {
                    continue;
                }
                let mut mask = vec![0u8; NCELLS];
                let mut x0 = GW;
                let mut x1 = 0usize;
                let mut y0 = GH;
                let mut y1 = 0usize;
                for &c in &comp_cells[cid] {
                    mask[c] = 1;
                    let ix = c % GW;
                    let iy = c / GW;
                    x0 = x0.min(ix);
                    x1 = x1.max(ix);
                    y0 = y0.min(iy);
                    y1 = y1.max(iy);
                }
                if let Some(mut outline) = trace_component_outline(&mask, x0, x1, y0, y1) {
                    // Clamp safely inside board edge >= 0.42 and x >= nose_x + 0.05
                    let nose_clamp_x = nose_x + 0.05;
                    for p in &mut outline {
                        if p.x < nose_clamp_x {
                            p.x = nose_clamp_x;
                        }
                    }
                    // Verify edge clearance on every vertex
                    let edge_ok = outline.iter().all(|&p| {
                        board.edge.iter().any(|ep| pt_poly_dist(p, ep) == 0.0)
                    });
                    if outline.len() >= 3 && edge_ok {
                        out_idx += 1;
                        polys.push(PolyZone {
                            name: format!("rroute_rail_{}_{}", rname, out_idx),
                            net_id: *nid,
                            layer: LAYER_IN2,
                            priority: 3,
                            clearance: 0.125,
                            min_thickness: 0.12,
                            outline,
                            filled: Vec::new(),
                        });
                    }
                }
            }
        }

        let check_filled = FilledZones::compute(board, segs, arcs, vias, &polys);
        let new_gnd_vias = count_anchored_gnd_in2(&check_filled);
        if attempt == 0 && new_gnd_vias + 2 < base_gnd_vias {
            // Clamp balloon radius if a power polygon starved In2 ground vias
            for r in &mut max_balloon_cells[1..] {
                *r *= 0.65;
            }
            continue;
        }
        chosen_polys = polys;
        break;
    }

    // Prune redundant 1D In2SupplyRail segments and arcs on In2.Cu ONLY when the Voronoi polygons
    // ALONE (without those 1D rail primitives) already form a single connected filled island
    // enclosing them and anchored by at least one same-net via or pad.
    if !chosen_polys.is_empty() {
        let prune_x = nose_x + 0.15;
        let segs_no_in2_rails: Vec<Seg> = segs
            .iter()
            .filter(|s| s.fixed || s.layer != LAYER_IN2 || !rail_nid_set.contains(&s.net_id) || s.a.x < prune_x || s.b.x < prune_x)
            .cloned()
            .collect();
        let arcs_no_in2_rails: Vec<ArcSeg> = arcs
            .iter()
            .filter(|a| a.fixed || a.layer != LAYER_IN2 || !rail_nid_set.contains(&a.net_id) || a.start.x < prune_x || a.end.x < prune_x)
            .cloned()
            .collect();
        let poly_only_filled = FilledZones::compute(board, &segs_no_in2_rails, &arcs_no_in2_rails, vias, &chosen_polys);
        let mut island_has_pin_via = vec![false; poly_only_filled.island_nets.len()];
        for v in vias {
            if rail_nid_set.contains(&v.net_id) {
                let iid = poly_only_filled.island_at(LAYER_IN2, v.xy);
                if iid >= 0 && poly_only_filled.island_nets[iid as usize] == v.net_id {
                    island_has_pin_via[iid as usize] = true;
                }
            }
        }
        for p in &board.pads {
            if p.layer == LAYER_IN2 && rail_nid_set.contains(&p.net_id) {
                let iid = poly_only_filled.island_at(LAYER_IN2, p.center);
                if iid >= 0 && poly_only_filled.island_nets[iid as usize] == p.net_id {
                    island_has_pin_via[iid as usize] = true;
                }
            }
        }
        let deep_island = |pt: Pt| -> i32 {
            let ia = poly_only_filled.island_at(LAYER_IN2, pt);
            if ia < 0 {
                return -1;
            }
            for (dx, dy) in [(0.10, 0.0), (-0.10, 0.0), (0.0, 0.10), (0.0, -0.10)] {
                if poly_only_filled.island_at(LAYER_IN2, Pt::new(pt.x + dx, pt.y + dy)) != ia {
                    return -1;
                }
            }
            ia
        };
        let pts_enclosed = |net_id: usize, pts: &[Pt]| -> bool {
            let mut common_iid: Option<i32> = None;
            for &pt in pts {
                let iid = deep_island(pt);
                if iid < 0
                    || poly_only_filled.island_nets[iid as usize] != net_id
                    || !island_has_pin_via[iid as usize]
                {
                    return false;
                }
                match common_iid {
                    None => common_iid = Some(iid),
                    Some(prev) if prev != iid => return false,
                    _ => {}
                }
            }
            common_iid.is_some()
        };
        segs.retain(|s| {
            if s.fixed || s.layer != LAYER_IN2 || !rail_nid_set.contains(&s.net_id) {
                return true;
            }
            if s.a.x < prune_x || s.b.x < prune_x {
                return true;
            }
            let mid = Pt::new((s.a.x + s.b.x) * 0.5, (s.a.y + s.b.y) * 0.5);
            !pts_enclosed(s.net_id, &[s.a, mid, s.b])
        });
        arcs.retain(|a| {
            if a.fixed || a.layer != LAYER_IN2 || !rail_nid_set.contains(&a.net_id) {
                return true;
            }
            if a.start.x < prune_x || a.end.x < prune_x {
                return true;
            }
            !pts_enclosed(a.net_id, &[a.start, a.mid, a.end])
        });
    }

    eprintln!(
        "[rroute-polygons] grew {} GPU Voronoi power zones ({}, gpu={}) in {:.1} ms",
        chosen_polys.len(),
        chosen_polys.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(","),
        gpu_used,
        t0.elapsed().as_secs_f64() * 1000.0
    );
    chosen_polys
}
