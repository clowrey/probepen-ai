use std::time::Instant;

use crate::geom::{dist, pt_poly_dist, pt_seg_dist, Pt};
use crate::grid::{cidx, lidx, wx, wy, FLG_IN_SMD_PAD, GH, GW, NCELLS, RoutingGrid};
use crate::model::{
    ArcSeg, BoardModel, PolyZone, Seg, Via, LAYER_B, LAYER_F, LAYER_IN1, LAYER_IN2, VIA_DIAM,
    VIA_DRILL, VIA_DRILL_R, VIA_PAD_R,
};
use crate::pour::FilledZones;

/// Pure-Rust + GPU pour island stitcher (replaces stitch_islands.py).
/// Finds unanchored outer-layer (F/B) and fenced-in inner-layer (In1/In2) GND/AGND pockets
/// and drops legal 0.45/0.25 mm stitching vias with strict hole-to-hole >= 0.26 mm clearance
/// against all vias (including same-net vias) and holes.
pub fn stitch_pour_islands(
    board: &BoardModel,
    grid: &RoutingGrid,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &mut Vec<Via>,
    power_polys: &[PolyZone],
) -> usize {
    let t0 = Instant::now();
    let gnd_id = board.net_by_name.get("GND").copied();
    let agnd_id = board.net_by_name.get("AGND").copied();
    if gnd_id.is_none() && agnd_id.is_none() {
        return 0;
    }

    let filled = FilledZones::compute_opts(board, segs, arcs, vias, power_polys, true);

    let arc_chords: Vec<(usize, usize, Pt, Pt, f64)> = arcs
        .iter()
        .flat_map(|a| {
            let pts = a.to_chords(0.18);
            pts.windows(2)
                .map(|w| (a.net_id, a.layer, w[0], w[1], a.width * 0.5))
                .collect::<Vec<_>>()
        })
        .collect();

    let smd_pads: Vec<&crate::model::Pad> = board
        .pads
        .iter()
        .filter(|p| !p.pth && !p.is_thermal_ep)
        .collect();

    // Index cells by island_id for unanchored GND/AGND pockets
    let n_isl = filled.island_nets.len();
    let mut isl_cells: Vec<Vec<usize>> = vec![Vec::new(); n_isl];
    for lay in 0..4 {
        let base = lay * NCELLS;
        for c in 0..NCELLS {
            let iid = filled.island_id[base + c];
            if iid >= 0 {
                let ii = iid as usize;
                if !filled.island_anchored[ii] {
                    let nid = filled.island_nets[ii];
                    if Some(nid) == gnd_id || Some(nid) == agnd_id {
                        isl_cells[ii].push(c);
                    }
                }
            }
        }
    }

    // Prioritize inner pockets first (F/B <- In1/In2), then outer pour islands
    let mut order: Vec<usize> = (0..n_isl).filter(|&i| !isl_cells[i].is_empty()).collect();
    order.sort_by_key(|&i| {
        let lay = filled.island_layers[i];
        let is_outer = lay == LAYER_F || lay == LAYER_B;
        (is_outer, std::cmp::Reverse(isl_cells[i].len()))
    });

    let outer_no_pour_bboxes: Vec<crate::geom::BBox> = board
        .areas
        .iter()
        .filter(|a| a.no_pour && (a.layers[LAYER_F] || a.layers[LAYER_B]))
        .flat_map(|a| a.polys.iter().map(|poly| crate::geom::BBox::from_pts(poly)))
        .collect();

    let mut added = 0usize;
    for ii in order {
        let nid = filled.island_nets[ii];
        let lay = filled.island_layers[ii];
        let cells = &isl_cells[ii];
        if cells.len() < 18 {
            continue; // tiny sliver < 0.045 mm^2
        }

        // Tie layers: outer pieces tie to anchored inner plane; inner pockets tie to anchored other plane or outer layer
        let tie_layers: &[usize] = if lay == LAYER_IN1 || lay == LAYER_IN2 {
            &[LAYER_IN1, LAYER_IN2, LAYER_F, LAYER_B]
        } else {
            &[LAYER_IN1, LAYER_IN2]
        };

        let mut best_site: Option<(Pt, i32)> = None;
        // Stride 2 (0.10 mm) first for fast scan, fallback stride 1 if needed
        for &stride in &[2usize, 1usize] {
            for &c in cells.iter().step_by(stride) {
                let ix = c % GW;
                let iy = c / GW;
                if ix < 6 || ix + 6 >= GW || iy < 6 || iy + 6 >= GH {
                    continue;
                }
                // Interior inset check: must stay >= 0.20 mm (4 cells) inside same island!
                let mut interior = true;
                for (dx, dy) in [(4isize, 0), (-4, 0), (0, 4), (0, -4), (3, 3), (-3, -3), (3, -3), (-3, 3)] {
                    let nc = cidx((ix as isize + dx) as usize, (iy as isize + dy) as usize);
                    if filled.island_id[lidx(lay, nc)] != ii as i32 {
                        interior = false;
                        break;
                    }
                }
                if !interior {
                    continue;
                }

                // Must tie to a *different* layer with same-net ground pour (preferably anchored)
                let mut tie_score = -1i32;
                for &tl in tie_layers {
                    if tl == lay {
                        continue;
                    }
                    let tiid = filled.island_id[lidx(tl, c)];
                    if tiid >= 0 && filled.island_nets[tiid as usize] == nid {
                        let anc = filled.island_anchored[tiid as usize];
                        let sc = if anc { 2 } else { 0 };
                        if sc > tie_score {
                            tie_score = sc;
                        }
                    }
                }
                if tie_score < 2 {
                    continue;
                }

                if (grid.flags[lidx(LAYER_F, c)] & FLG_IN_SMD_PAD) != 0
                    || !grid.static_via_legal(board, nid, c)
                {
                    continue;
                }

                let pt = Pt::new(wx(ix), wy(iy));
                if pt.x < board.afe_cutout_x.1 {
                    continue;
                }
                if outer_no_pour_bboxes
                    .iter()
                    .any(|bb| pt.x >= bb.x0 && pt.x <= bb.x1 && pt.y >= bb.y0 && pt.y <= bb.y1)
                {
                    continue;
                }
                // Strict no via in SMD pad bbox +/- 0.06 mm
                if smd_pads.iter().any(|p| {
                    pt.x >= p.bbox.x0 - 0.06
                        && pt.x <= p.bbox.x1 + 0.06
                        && pt.y >= p.bbox.y0 - 0.06
                        && pt.y <= p.bbox.y1 + 0.06
                }) {
                    continue;
                }

                // Strict >= 0.54 mm to ALL vias (same net AND foreign net!) -> hole-to-hole >= 0.29 mm > 0.25 mm
                if vias.iter().any(|v| dist(pt, v.xy) < 0.54) {
                    continue;
                }
                if power_polys.iter().any(|pz| {
                    pz.net_id != nid && pt_poly_dist(pt, &pz.outline) < VIA_PAD_R + pz.clearance + 0.05
                }) {
                    continue;
                }
                // Holes
                if board.holes.iter().any(|h| {
                    let d_hole = h.dist_from_pt(pt);
                    let h_gap = d_hole - VIA_DRILL_R;
                    if h_gap < 0.265 {
                        return true;
                    }
                    if h.npth || h.net_id != Some(nid) {
                        return d_hole - VIA_PAD_R < 0.265;
                    }
                    false
                }) {
                    continue;
                }

                // Foreign pads on all 4 layers
                let mut pad_ok = true;
                for p in &board.pads {
                    if p.net_id == nid {
                        continue;
                    }
                    if (pt.x - p.center.x).abs() > 2.5 || (pt.y - p.center.y).abs() > 2.5 {
                        continue;
                    }
                    let d = pt_poly_dist(pt, &p.poly);
                    let req = (VIA_PAD_R + board.min_clearance(nid, p.net_id).max(p.clr))
                        .max(VIA_DRILL_R + 0.265);
                    if d < req {
                        pad_ok = false;
                        break;
                    }
                }
                if !pad_ok {
                    continue;
                }

                // Foreign segments & arcs on all 4 layers
                let mut cu_ok = true;
                for s in segs {
                    if s.net_id == nid {
                        continue;
                    }
                    let hw = s.width * 0.5;
                    let req = (VIA_PAD_R + hw + board.min_clearance(nid, s.net_id))
                        .max(VIA_DRILL_R + hw + 0.265);
                    if pt_seg_dist(pt, s.a, s.b) < req {
                        cu_ok = false;
                        break;
                    }
                }
                if !cu_ok {
                    continue;
                }
                for &(anid, _alay, a, b, hw) in &arc_chords {
                    if anid == nid {
                        continue;
                    }
                    let req = (VIA_PAD_R + hw + board.min_clearance(nid, anid))
                        .max(VIA_DRILL_R + hw + 0.265);
                    if pt_seg_dist(pt, a, b) < req {
                        cu_ok = false;
                        break;
                    }
                }
                if !cu_ok {
                    continue;
                }

                // Deep interior bonus score (prefers spots far from any foreign copper)
                let mut depth_bonus = 0i32;
                for r in [6isize, 9] {
                    if [(r, 0), (-r, 0), (0, r), (0, -r)].iter().all(|&(dx, dy)| {
                        filled.island_id[lidx(lay, cidx((ix as isize + dx) as usize, (iy as isize + dy) as usize))] == ii as i32
                    }) {
                        depth_bonus += 1;
                    }
                }
                if best_site.map_or(true, |(_, bs)| depth_bonus > bs) {
                    best_site = Some((pt, depth_bonus));
                    if depth_bonus >= 2 {
                        break;
                    }
                }
            }
            if best_site.is_some() {
                break;
            }
        }

        if let Some((pt, _)) = best_site {
            vias.push(Via {
                net_id: nid,
                xy: pt,
                size: VIA_DIAM,
                drill: VIA_DRILL,
                fixed: false,
            });
            added += 1;
        }
    }

    eprintln!(
        "[rroute-stitch] stitched {} pour island vias in {:.1} ms",
        added,
        t0.elapsed().as_secs_f64() * 1000.0
    );
    added
}
