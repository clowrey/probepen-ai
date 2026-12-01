use std::collections::{HashSet, VecDeque};
use std::fs;
use std::path::{Path, PathBuf};

use crate::backend::PourReport;
use crate::clusters::NetTask;
use crate::geom::{dist, pt_poly_dist, pt_seg_dist, Pt};
use crate::grid::{cidx, gx, gy, lidx, wx, wy, GH, GW, NCELLS, RES, RoutingGrid};
use crate::model::{BoardModel, NetRole, LAYER_B, LAYER_F, LAYER_IN2, LAYERS};
use crate::plan::RoutingPlan;
use crate::solver::{
    allowed_layers_for_net, cluster_anchor_cells, route_single_task_alone, NetRoute,
};

#[derive(Clone)]
pub struct SolverLimits {
    pub max_iters: usize,
    pub max_stagnant: usize,
    pub max_secs: f64,
    pub stuck_dir: Option<PathBuf>,
    pub fail_on_stall: bool,
    pub pf_trials: usize,
    pub live: Option<std::sync::Arc<crate::drc::LiveEmitter>>,
}

impl Default for SolverLimits {
    fn default() -> Self {
        Self {
            max_iters: 80,
            max_stagnant: 16,
            max_secs: 180.0,
            stuck_dir: None,
            fail_on_stall: false,
            pf_trials: 1,
            live: None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Blocker {
    pub kind: &'static str,
    pub reference: String,
    pub movable: bool,
    pub layer: String,
    pub xy_mm: [f64; 2],
}

#[derive(Debug, Clone)]
pub struct CutLineReport {
    pub orientation: &'static str,
    pub coord_mm: f64,
    pub range_mm: [f64; 2],
    pub usable_layers: Vec<String>,
    pub supply_lanes: usize,
    pub demand_nets: usize,
    pub deficit_lanes: isize,
    pub deficit_mm: f64,
}

#[derive(Debug, Clone)]
pub struct PinSwapHint {
    pub group: String,
    pub swap: [String; 2],
    pub gain_mm: f64,
}

#[derive(Debug, Clone)]
pub struct HotspotReport {
    pub id: String,
    pub net: String,
    pub classification: &'static str,
    pub fails_alone: bool,
    pub pinch_center_mm: [f64; 2],
    pub bbox_mm: [f64; 4],
    pub min_barrier_mm: f64,
    pub cut_line: CutLineReport,
    pub blockers: Vec<Blocker>,
    pub recommended_pin_swap: Option<PinSwapHint>,
    pub suggested_tier: u8,
    pub crop_png: Option<String>,
}

#[derive(Debug, Clone)]
pub struct StuckReport {
    pub status: &'static str,
    pub reason: String,
    pub elapsed_ms: f64,
    pub unrouted_nets: Vec<String>,
    pub overlap_cells: usize,
    pub pour: PourReport,
    pub gpu_pin_swap_best: Option<crate::gpu::PinSwapEval>,
    pub hotspots: Vec<HotspotReport>,
}

fn is_fixed_ref(ref_name: &str) -> bool {
    matches!(
        ref_name,
        "J1" | "J3" | "J4" | "J5" | "SW1" | "SW2" | "SW3" | "SW4" | "LED1" | "LED2" | "H1" | "H2" | "LCD1"
    )
}

fn seed_clusters_for_net(
    board: &BoardModel,
    grid: &RoutingGrid,
    task: &NetTask,
    route: Option<&NetRoute>,
) -> (Vec<(usize, usize, usize)>, Vec<(usize, usize, usize)>) {
    if let Some(r) = route {
        if !r.failed_starts.is_empty() && !r.failed_targets.is_empty() {
            return (r.failed_starts.clone(), r.failed_targets.clone());
        }
    }
    let net_id = task.net_id;
    let net = &board.nets[net_id];
    if net.role == NetRole::GroundPlane {
        let mut src = Vec::new();
        for cl in &task.clusters {
            if !cl.has_inner_plane_tap {
                src.extend(cluster_anchor_cells(board, grid, net_id, cl));
                if !src.is_empty() {
                    break;
                }
            }
        }
        let mut dst = Vec::new();
        for v in &board.fixed_vias {
            if v.net_id == net_id {
                let ix = gx(v.xy.x).clamp(0, (GW - 1) as isize) as usize;
                let iy = gy(v.xy.y).clamp(0, (GH - 1) as isize) as usize;
                dst.push((LAYER_F, ix, iy));
                dst.push((LAYER_B, ix, iy));
            }
        }
        return (src, dst);
    }

    if task.clusters.len() >= 2 {
        let s = cluster_anchor_cells(board, grid, net_id, &task.clusters[0]);
        let mut d = Vec::new();
        for cl in &task.clusters[1..] {
            d.extend(cluster_anchor_cells(board, grid, net_id, cl));
        }
        return (s, d);
    }
    (Vec::new(), Vec::new())
}

fn dual_flood(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    net_id: usize,
    starts: &[(usize, usize, usize)],
    targets: &[(usize, usize, usize)],
    center_hint: Pt,
    ignore_peer_occ: bool,
) -> (HashSet<usize>, HashSet<usize>) {
    let net = &board.nets[net_id];
    let layers_ok = allowed_layers_for_net(plan, net.role, net_id, &net.name);
    let allow_via = !matches!(
        net.role,
        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus
    );

    let cx = gx(center_hint.x).clamp(0, (GW - 1) as isize) as usize;
    let cy = gy(center_hint.y).clamp(0, (GH - 1) as isize) as usize;
    let m = (10.0 / RES) as usize;
    let bx0 = cx.saturating_sub(m);
    let bx1 = (cx + m).min(GW - 1);
    let by0 = cy.saturating_sub(m);
    let by1 = (cy + m).min(GH - 1);

    let run_one = |seeds: &[(usize, usize, usize)]| -> HashSet<usize> {
        let mut vis = HashSet::new();
        let mut q = VecDeque::new();
        for &(l, ix, iy) in seeds {
            if ix >= bx0 && ix <= bx1 && iy >= by0 && iy <= by1 && layers_ok[l] {
                let li = lidx(l, cidx(ix, iy));
                if vis.insert(li) {
                    q.push_back(li);
                }
            }
        }
        const MAX_VIS: usize = 30_000;
        const DIRS: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
        while let Some(li) = q.pop_front() {
            if vis.len() >= MAX_VIS {
                break;
            }
            let lay = li / NCELLS;
            let c = li % NCELLS;
            let ix = c % GW;
            let iy = c / GW;
            let w = if lay == LAYER_IN2 { net.in2_width } else { net.outer_width };

            for &(dx, dy) in &DIRS {
                let nx_i = ix as isize + dx;
                let ny_i = iy as isize + dy;
                if nx_i < bx0 as isize || nx_i > bx1 as isize || ny_i < by0 as isize || ny_i > by1 as isize {
                    continue;
                }
                let nc = cidx(nx_i as usize, ny_i as usize);
                let nli = lidx(lay, nc);
                if vis.contains(&nli) {
                    continue;
                }
                let wx_n = wx(nx_i as usize);
                let wy_n = wy(ny_i as usize);
                let near_seed = seeds.iter().any(|&(sl, sx, sy)| {
                    sl == lay && dist(Pt::new(wx_n, wy_n), Pt::new(wx(sx), wy(sy))) <= 0.45
                });
                if !grid.static_track_legal(board, net_id, lay, nc, w, near_seed) {
                    continue;
                }
                if !ignore_peer_occ && grid.foreign_occ_count(nli, net_id) > 0 {
                    continue;
                }
                if vis.insert(nli) {
                    q.push_back(nli);
                }
            }
            if allow_via && grid.static_via_legal(board, net_id, c) {
                for nlay in 0..4 {
                    if nlay == lay || !layers_ok[nlay] {
                        continue;
                    }
                    let nli = lidx(nlay, c);
                    if vis.contains(&nli) {
                        continue;
                    }
                    let nw = if nlay == LAYER_IN2 { net.in2_width } else { net.outer_width };
                    if !grid.static_track_legal(board, net_id, nlay, c, nw, false) {
                        continue;
                    }
                    if !ignore_peer_occ && grid.foreign_occ_count(nli, net_id) > 0 {
                        continue;
                    }
                    if vis.insert(nli) {
                        q.push_back(nli);
                    }
                }
            }
        }
        vis
    };

    (run_one(starts), run_one(targets))
}

fn find_barrier(
    reach_src: &HashSet<usize>,
    reach_dst: &HashSet<usize>,
    fallback: Pt,
) -> (Pt, Pt, Pt, f64) {
    if reach_src.is_empty() || reach_dst.is_empty() {
        return (fallback, fallback, fallback, 0.0);
    }
    let sample_pts = |set: &HashSet<usize>| -> Vec<Pt> {
        let mut sorted: Vec<usize> = set.iter().copied().collect();
        sorted.sort_unstable();
        let mut pts: Vec<Pt> = sorted
            .into_iter()
            .map(|li| {
                let c = li % NCELLS;
                Pt::new(wx(c % GW), wy(c / GW))
            })
            .collect();
        if pts.len() > 900 {
            let step = pts.len() / 900;
            pts = pts.into_iter().step_by(step.max(1)).collect();
        }
        pts
    };
    let s_pts = sample_pts(reach_src);
    let d_pts = sample_pts(reach_dst);

    let mut best_d = f64::INFINITY;
    let mut best_a = fallback;
    let mut best_b = fallback;
    for &a in &s_pts {
        for &b in &d_pts {
            let d = dist(a, b);
            if d < best_d {
                best_d = d;
                best_a = a;
                best_b = b;
            }
        }
    }
    let mid = Pt::new((best_a.x + best_b.x) * 0.5, (best_a.y + best_b.y) * 0.5);
    (best_a, best_b, mid, best_d)
}

fn collect_blockers(
    board: &BoardModel,
    grid: &RoutingGrid,
    net_id: usize,
    pinch: Pt,
    src_pts: &[(usize, usize, usize)],
    dst_pts: &[(usize, usize, usize)],
    incomplete: bool,
) -> Vec<Blocker> {
    let mut out = Vec::new();
    let mut seen = HashSet::new();

    let mut probes = vec![pinch];
    if incomplete {
        if let Some(&(_, sx, sy)) = src_pts.first() {
            probes.push(Pt::new(wx(sx), wy(sy)));
        }
        if let Some(&(_, tx, ty)) = dst_pts.first() {
            probes.push(Pt::new(wx(tx), wy(ty)));
        }
    }

    // 1. Keepouts
    for area in &board.areas {
        if !area.no_tracks && !area.no_vias {
            continue;
        }
        for poly in &area.polys {
            if probes.iter().any(|&p| pt_poly_dist(p, poly) <= 0.95) {
                if seen.insert(format!("keepout:{}", area.name)) {
                    let lay_str = (0..4)
                        .filter(|&l| area.layers[l])
                        .map(|l| LAYERS[l])
                        .collect::<Vec<_>>()
                        .join(",");
                    out.push(Blocker {
                        kind: "keepout",
                        reference: area.name.clone(),
                        movable: false,
                        layer: lay_str,
                        xy_mm: [pinch.x, pinch.y],
                    });
                }
                break;
            }
        }
    }

    // 2. Pads (foreign)
    for p in &board.pads {
        if p.net_id == net_id {
            continue;
        }
        if probes.iter().any(|&q| pt_poly_dist(q, &p.poly) <= 0.95) {
            let label = format!("{}.{}", p.ref_name, p.pad_num);
            if seen.insert(format!("pad:{label}")) {
                out.push(Blocker {
                    kind: "pad",
                    reference: label,
                    movable: !is_fixed_ref(&p.ref_name),
                    layer: LAYERS[p.layer].to_string(),
                    xy_mm: [p.center.x, p.center.y],
                });
            }
        }
    }

    // 3. Locked copper (regulator_ck)
    for seg in &board.fixed_segs {
        if seg.net_id == net_id {
            continue;
        }
        if probes.iter().any(|&q| pt_seg_dist(q, seg.a, seg.b) <= seg.width * 0.5 + 0.95) {
            let nname = board.net_name(seg.net_id).to_string();
            if seen.insert(format!("locked:{nname}")) {
                out.push(Blocker {
                    kind: "locked",
                    reference: nname,
                    movable: false,
                    layer: LAYERS[seg.layer].to_string(),
                    xy_mm: [(seg.a.x + seg.b.x) * 0.5, (seg.a.y + seg.b.y) * 0.5],
                });
            }
        }
    }

    // 4. Dynamic peer nets & In2 rails in grid.occ around probe points
    for &probe in &probes {
        let cx = gx(probe.x);
        let cy = gy(probe.y);
        let rad = (0.95 / RES).round() as isize;
        for lay in 0..4 {
            for dy in -rad..=rad {
                for dx in -rad..=rad {
                    let nx = cx + dx;
                    let ny = cy + dy;
                    if nx < 0 || nx >= GW as isize || ny < 0 || ny >= GH as isize {
                        continue;
                    }
                    let li = lidx(lay, cidx(nx as usize, ny as usize));
                    let o = &grid.occ[li];
                    for k in 0..4 {
                        if o.nets[k] == 0 {
                            continue;
                        }
                        let bnid = (o.nets[k] - 1) as usize;
                        if bnid == net_id {
                            continue;
                        }
                        let bnet = &board.nets[bnid];
                        let is_rail = lay == LAYER_IN2 && bnet.role == NetRole::In2SupplyRail;
                        let key = if is_rail {
                            format!("rail:{}@In2", bnet.name)
                        } else {
                            format!("peer:{}", bnet.name)
                        };
                        if seen.insert(key) {
                            out.push(Blocker {
                                kind: if is_rail { "rail" } else { "peer" },
                                reference: if is_rail {
                                    format!("{}@In2", bnet.name)
                                } else {
                                    bnet.name.clone()
                                },
                                movable: true,
                                layer: LAYERS[lay].to_string(),
                                xy_mm: [wx(nx as usize), wy(ny as usize)],
                            });
                        }
                    }
                }
            }
        }
    }

    out.truncate(16);
    out
}

fn cut_line_capacity(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    net_id: usize,
    pinch: Pt,
    peer_count: usize,
) -> CutLineReport {
    let net = &board.nets[net_id];
    let layers_ok = allowed_layers_for_net(plan, net.role, net_id, &net.name);
    let pitch = net.outer_width + 0.105;
    let half_span = (2.0 / RES).round() as isize;

    let mut usable_layers = Vec::new();
    let mut v_lanes = 0usize;
    let mut h_lanes = 0usize;
    let cx = gx(pinch.x).clamp(0, (GW - 1) as isize);
    let cy = gy(pinch.y).clamp(0, (GH - 1) as isize);

    for lay in 0..4 {
        if !layers_ok[lay] {
            continue;
        }
        usable_layers.push(LAYERS[lay].to_string());
        let w = if lay == LAYER_IN2 { net.in2_width } else { net.outer_width };

        // Vertical cut at x = pinch.x
        let mut run = 0usize;
        for dy in -half_span..=half_span {
            let ny = cy + dy;
            let legal = if ny >= 0 && ny < GH as isize {
                let c = cidx(cx as usize, ny as usize);
                grid.static_track_legal(board, net_id, lay, c, w, false)
            } else {
                false
            };
            if legal {
                run += 1;
            } else if run > 0 {
                let mm = (run as f64) * RES;
                v_lanes += ((mm / pitch).floor() as usize).max(usize::from(mm >= net.outer_width));
                run = 0;
            }
        }
        if run > 0 {
            let mm = (run as f64) * RES;
            v_lanes += ((mm / pitch).floor() as usize).max(usize::from(mm >= net.outer_width));
        }

        // Horizontal cut at y = pinch.y
        let mut run_h = 0usize;
        for dx in -half_span..=half_span {
            let nx = cx + dx;
            let legal = if nx >= 0 && nx < GW as isize {
                let c = cidx(nx as usize, cy as usize);
                grid.static_track_legal(board, net_id, lay, c, w, false)
            } else {
                false
            };
            if legal {
                run_h += 1;
            } else if run_h > 0 {
                let mm = (run_h as f64) * RES;
                h_lanes += ((mm / pitch).floor() as usize).max(usize::from(mm >= net.outer_width));
                run_h = 0;
            }
        }
        if run_h > 0 {
            let mm = (run_h as f64) * RES;
            h_lanes += ((mm / pitch).floor() as usize).max(usize::from(mm >= net.outer_width));
        }
    }

    let demand = 1 + peer_count;
    let (orientation, coord_mm, range_mm, supply_lanes) = if v_lanes <= h_lanes {
        (
            "vertical",
            pinch.x,
            [(pinch.y - 2.0).max(-8.8), (pinch.y + 2.0).min(8.8)],
            v_lanes,
        )
    } else {
        (
            "horizontal",
            pinch.y,
            [(pinch.x - 2.0).max(0.0), (pinch.x + 2.0).min(board.length)],
            h_lanes,
        )
    };
    let deficit_lanes = demand as isize - supply_lanes as isize;
    let deficit_mm = if deficit_lanes > 0 {
        (deficit_lanes as f64) * pitch
    } else {
        0.0
    };

    CutLineReport {
        orientation,
        coord_mm,
        range_mm,
        usable_layers,
        supply_lanes,
        demand_nets: demand,
        deficit_lanes,
        deficit_mm,
    }
}

fn suggest_pin_swap(board: &BoardModel, plan: &RoutingPlan, net_id: usize) -> Option<PinSwapHint> {
    let mut best: Option<PinSwapHint> = None;
    for grp in &plan.pin_swap_groups {
        if !grp.net_ids.contains(&net_id) {
            continue;
        }
        // Collect (nid, u1_pt, other_pt)
        let mut endpoints: Vec<(usize, Pt, Pt)> = Vec::new();
        for &nid in &grp.net_ids {
            let pids = &board.nets[nid].pad_ids;
            let u1 = pids
                .iter()
                .find(|&&pid| board.pads[pid].ref_name == "U1")
                .map(|&pid| board.pads[pid].center);
            let other = pids
                .iter()
                .filter(|&&pid| board.pads[pid].ref_name != "U1")
                .map(|&pid| board.pads[pid].center)
                .next();
            if let (Some(a), Some(b)) = (u1, other) {
                endpoints.push((nid, a, b));
            }
        }
        let Some(me) = endpoints.iter().find(|e| e.0 == net_id).copied() else {
            continue;
        };
        let cur_sum_me = dist(me.1, me.2);
        for &peer in &endpoints {
            if peer.0 == net_id {
                continue;
            }
            let before = cur_sum_me + dist(peer.1, peer.2);
            let after = dist(peer.1, me.2) + dist(me.1, peer.2);
            let gain = before - after;
            if gain > 0.35 && best.as_ref().map_or(true, |b| gain > b.gain_mm) {
                best = Some(PinSwapHint {
                    group: grp.name.clone(),
                    swap: [
                        board.net_name(net_id).to_string(),
                        board.net_name(peer.0).to_string(),
                    ],
                    gain_mm: gain,
                });
            }
        }
    }
    best
}

// =========================================================================
// Zero-dependency 5x7 ASCII font + uncompressed-zlib RGBA PNG encoder
// =========================================================================

fn font_glyph(ch: u8) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        b'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        b'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        b'C' => [0b01111, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b01111],
        b'D' => [0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110],
        b'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        b'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        b'G' => [0b01111, 0b10000, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111],
        b'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        b'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        b'J' => [0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100],
        b'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        b'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        b'M' => [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001],
        b'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        b'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        b'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        b'Q' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101],
        b'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        b'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        b'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        b'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        b'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        b'W' => [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001],
        b'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        b'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        b'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],
        b'0' => [0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110],
        b'1' => [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        b'2' => [0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111],
        b'3' => [0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110],
        b'4' => [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010],
        b'5' => [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110],
        b'6' => [0b01110, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b01110],
        b'7' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000],
        b'8' => [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110],
        b'9' => [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001, 0b01110],
        b'.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100],
        b',' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000],
        b':' => [0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000],
        b'-' => [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000],
        b'+' => [0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000],
        b'_' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111],
        b'|' => [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        b'/' => [0b00001, 0b00010, 0b00010, 0b00100, 0b01000, 0b01000, 0b10000],
        b'=' => [0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000],
        b'(' => [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010],
        b')' => [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000],
        _ => [0; 7],
    }
}

pub(crate) fn draw_text(img: &mut [u8], w: usize, h: usize, x0: isize, y0: isize, text: &str, rgb: [u8; 3]) {
    let mut cx = x0;
    for b in text.bytes() {
        let g = font_glyph(b);
        for (ry, &row) in g.iter().enumerate() {
            let py = y0 + ry as isize;
            if py < 0 || py >= h as isize {
                continue;
            }
            for rx in 0..5 {
                if (row & (1 << (4 - rx))) != 0 {
                    let px = cx + rx as isize;
                    if px >= 0 && px < w as isize {
                        let idx = ((py as usize) * w + (px as usize)) * 3;
                        img[idx] = rgb[0];
                        img[idx + 1] = rgb[1];
                        img[idx + 2] = rgb[2];
                    }
                }
            }
        }
        cx += 6;
    }
}

fn blend_px(img: &mut [u8], idx: usize, rgb: [u8; 3], alpha: f32) {
    let ia = 1.0 - alpha;
    img[idx] = (img[idx] as f32 * ia + rgb[0] as f32 * alpha) as u8;
    img[idx + 1] = (img[idx + 1] as f32 * ia + rgb[1] as f32 * alpha) as u8;
    img[idx + 2] = (img[idx + 2] as f32 * ia + rgb[2] as f32 * alpha) as u8;
}

fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xffff_ffffu32;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            let mask = (c & 1).wrapping_neg();
            c = (c >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !c
}

fn write_png_chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(tag);
    out.extend_from_slice(data);
    let mut crc_in = Vec::with_capacity(4 + data.len());
    crc_in.extend_from_slice(tag);
    crc_in.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_in).to_be_bytes());
}

pub(crate) fn write_rgb_png(path: &Path, w: usize, h: usize, rgb: &[u8]) -> std::io::Result<()> {
    let mut raw = Vec::with_capacity((w * 3 + 1) * h);
    for y in 0..h {
        raw.push(0); // filter 0 = None
        let st = y * w * 3;
        raw.extend_from_slice(&rgb[st..st + w * 3]);
    }
    // Adler-32 of raw
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for &b in &raw {
        s1 = (s1 + b as u32) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    let adler = (s2 << 16) | s1;

    // Zlib stored blocks (no compression dependencies needed)
    let mut zlib = Vec::with_capacity(raw.len() + 64);
    zlib.push(0x78);
    zlib.push(0x01);
    let mut off = 0usize;
    while off < raw.len() {
        let len = (raw.len() - off).min(65535);
        let is_last = off + len == raw.len();
        zlib.push(if is_last { 0x01 } else { 0x00 });
        let l16 = len as u16;
        zlib.extend_from_slice(&l16.to_le_bytes());
        zlib.extend_from_slice(&(!l16).to_le_bytes());
        zlib.extend_from_slice(&raw[off..off + len]);
        off += len;
    }
    zlib.extend_from_slice(&adler.to_be_bytes());

    let mut png = Vec::with_capacity(zlib.len() + 128);
    png.extend_from_slice(b"\x89PNG\r\n\x1a\n");
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(2); // color type 2 = RGB
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    write_png_chunk(&mut png, b"IHDR", &ihdr);
    write_png_chunk(&mut png, b"IDAT", &zlib);
    write_png_chunk(&mut png, b"IEND", &[]);
    if let Some(par) = path.parent() {
        fs::create_dir_all(par)?;
    }
    fs::write(path, png)
}

fn render_stuck_png(
    path: &Path,
    board: &BoardModel,
    grid: &RoutingGrid,
    hs: &HotspotReport,
    net_id: usize,
    reach_src: &HashSet<usize>,
    reach_dst: &HashSet<usize>,
) -> std::io::Result<()> {
    // 12 x 12 mm crop centered on pinch_center_mm (clamped inside board)
    let cx = hs.pinch_center_mm[0].clamp(6.0, (board.length - 6.0).max(6.0));
    let cy = hs.pinch_center_mm[1].clamp(-8.8, 8.8);
    let x0 = cx - 6.0;
    let y0 = cy - 6.0;
    let panel = 240usize; // 20 px/mm (exact 1:1 with 0.05 mm cell grid!)
    let header_h = 26usize;
    let lhead_h = 14usize;
    let gap = 6usize;
    let w = panel + 20;
    let h = header_h + 4 * (lhead_h + panel + gap) + 8;
    let mut img = vec![20u8; w * h * 3];
    for p in img.chunks_exact_mut(3) {
        p[0] = 20;
        p[1] = 24;
        p[2] = 32;
    }

    let banner = format!(
        "{} {} {} barrier={:.2}mm",
        hs.id, hs.net, hs.classification, hs.min_barrier_mm
    );
    draw_text(&mut img, w, h, 8, 9, &banner, [235, 240, 248]);

    let ox = 10usize;
    for lay in 0..4 {
        let top_lbl = header_h + lay * (lhead_h + panel + gap);
        let top = top_lbl + lhead_h;
        draw_text(
            &mut img,
            w,
            h,
            ox as isize,
            top_lbl as isize + 3,
            &format!("{}.Cu", LAYERS[lay]),
            [200, 210, 225],
        );

        for py in 0..panel {
            let wy_mm = y0 + (py as f64) * RES;
            let iy = gy(wy_mm);
            for px in 0..panel {
                let wx_mm = x0 + (px as f64) * RES;
                let ix = gx(wx_mm);
                let idx = ((top + py) * w + (ox + px)) * 3;
                // 1 mm grid lines
                let is_grid = ((wx_mm * 1.0).round() - wx_mm).abs() < 0.026
                    || ((wy_mm * 1.0).round() - wy_mm).abs() < 0.026;
                if is_grid {
                    img[idx] = 34;
                    img[idx + 1] = 40;
                    img[idx + 2] = 52;
                }
                if ix < 0 || ix >= GW as isize || iy < 0 || iy >= GH as isize {
                    img[idx] = 12;
                    img[idx + 1] = 12;
                    img[idx + 2] = 16;
                    continue;
                }
                let c = cidx(ix as usize, iy as usize);
                let li = lidx(lay, c);
                let ed = grid.edge_dist[c];
                if ed < 0.0 {
                    img[idx] = 14;
                    img[idx + 1] = 14;
                    img[idx + 2] = 18;
                    continue;
                }
                let fl = grid.flags[li];
                if (fl & (crate::grid::FLG_NO_TRACK | crate::grid::FLG_MCU_CORE)) != 0
                    || grid.static_cu[li].foreign_dist(net_id) <= 0.01
                {
                    img[idx] = 165;
                    img[idx + 1] = 45;
                    img[idx + 2] = 55;
                } else if grid.foreign_occ_count(li, net_id) > 0 {
                    img[idx] = 95;
                    img[idx + 1] = 155;
                    img[idx + 2] = 85;
                }
                if reach_src.contains(&li) {
                    blend_px(&mut img, idx, [0, 229, 255], 0.72);
                }
                if reach_dst.contains(&li) {
                    blend_px(&mut img, idx, [255, 140, 0], 0.72);
                }
            }
        }

        // Component ref labels inside this crop & layer
        let mut labeled = HashSet::new();
        for p in &board.pads {
            if p.layer != lay || !labeled.insert(p.ref_name.clone()) {
                continue;
            }
            let lx = ((p.center.x - x0) / RES).round() as isize;
            let ly = ((p.center.y - y0) / RES).round() as isize;
            if lx >= 4 && lx < (panel as isize - 24) && ly >= 4 && ly < (panel as isize - 10) {
                draw_text(
                    &mut img,
                    w,
                    h,
                    ox as isize + lx - 6,
                    top as isize + ly - 3,
                    &p.ref_name,
                    [255, 255, 180],
                );
            }
        }

        // Barrier crosshair
        let bx = ((hs.pinch_center_mm[0] - x0) / RES).round() as isize;
        let by = ((hs.pinch_center_mm[1] - y0) / RES).round() as isize;
        for d in -8isize..=8 {
            if bx + d >= 0 && bx + d < panel as isize && by >= 0 && by < panel as isize {
                let idx = ((top + by as usize) * w + (ox + (bx + d) as usize)) * 3;
                img[idx] = 255;
                img[idx + 1] = 255;
                img[idx + 2] = 255;
            }
            if by + d >= 0 && by + d < panel as isize && bx >= 0 && bx < panel as isize {
                let idx = ((top + (by + d) as usize) * w + (ox + bx as usize)) * 3;
                img[idx] = 255;
                img[idx + 1] = 255;
                img[idx + 2] = 255;
            }
        }
    }

    write_rgb_png(path, w, h, &img)
}

fn json_esc(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for ch in s.chars() {
        match ch {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            _ => o.push(ch),
        }
    }
    o.push('"');
    o
}

fn write_stuck_json(rep: &StuckReport, path: &Path) -> std::io::Result<()> {
    let mut s = String::new();
    s.push_str("{\n");
    s.push_str(&format!("  \"status\": {},\n", json_esc(rep.status)));
    s.push_str(&format!("  \"reason\": {},\n", json_esc(&rep.reason)));
    s.push_str(&format!("  \"elapsed_ms\": {:.1},\n", rep.elapsed_ms));
    s.push_str(&format!(
        "  \"unrouted_nets\": [{}],\n",
        rep.unrouted_nets
            .iter()
            .map(|n| json_esc(n))
            .collect::<Vec<_>>()
            .join(", ")
    ));
    s.push_str(&format!("  \"overlap_cells\": {},\n", rep.overlap_cells));
    s.push_str(&format!(
        "  \"pour_connectivity\": {{\"b_3v3_components\": {}, \"f_1v1_components\": {}, \"ok\": {}}},\n",
        rep.pour.b_3v3_components, rep.pour.f_1v1_components, rep.pour.ok
    ));
    if let Some(gs) = &rep.gpu_pin_swap_best {
        s.push_str(&format!(
            "  \"gpu_pin_swap_best\": {{\"candidate_id\": {}, \"label\": {}, \"unrouted\": {}, \"overlap_cells\": {}, \"total_cost\": {}}},\n",
            gs.candidate_id, json_esc(&gs.label), gs.unrouted, gs.overlap_cells, gs.total_cost
        ));
    } else {
        s.push_str("  \"gpu_pin_swap_best\": null,\n");
    }
    s.push_str("  \"overlap_hotspots\": [\n");
    for (hi, h) in rep.hotspots.iter().enumerate() {
        let comma = if hi + 1 == rep.hotspots.len() { "" } else { "," };
        s.push_str("    {\n");
        s.push_str(&format!("      \"id\": {},\n", json_esc(&h.id)));
        s.push_str(&format!("      \"net\": {},\n", json_esc(&h.net)));
        s.push_str(&format!(
            "      \"classification\": {},\n",
            json_esc(h.classification)
        ));
        s.push_str(&format!("      \"fails_alone\": {},\n", h.fails_alone));
        s.push_str(&format!(
            "      \"pinch_center_mm\": [{:.3}, {:.3}],\n",
            h.pinch_center_mm[0], h.pinch_center_mm[1]
        ));
        s.push_str(&format!(
            "      \"bbox_mm\": [{:.3}, {:.3}, {:.3}, {:.3}],\n",
            h.bbox_mm[0], h.bbox_mm[1], h.bbox_mm[2], h.bbox_mm[3]
        ));
        s.push_str(&format!("      \"min_barrier_mm\": {:.3},\n", h.min_barrier_mm));
        let cl = &h.cut_line;
        let ul_s = cl
            .usable_layers
            .iter()
            .map(|l| json_esc(l))
            .collect::<Vec<_>>()
            .join(", ");
        s.push_str(&format!(
            "      \"cut_line\": {{\"orientation\": {}, \"coord_mm\": {:.3}, \"range_mm\": [{:.3}, {:.3}], \"usable_layers\": [{}], \"supply_lanes\": {}, \"demand_nets\": {}, \"deficit_lanes\": {}, \"deficit_mm\": {:.3}}},\n",
            json_esc(cl.orientation),
            cl.coord_mm,
            cl.range_mm[0],
            cl.range_mm[1],
            ul_s,
            cl.supply_lanes,
            cl.demand_nets,
            cl.deficit_lanes,
            cl.deficit_mm
        ));
        s.push_str("      \"blockers\": [\n");
        for (bi, b) in h.blockers.iter().enumerate() {
            let bc = if bi + 1 == h.blockers.len() { "" } else { "," };
            s.push_str(&format!(
                "        {{\"kind\": {}, \"ref\": {}, \"movable\": {}, \"layer\": {}, \"xy_mm\": [{:.3}, {:.3}]}}{}\n",
                json_esc(b.kind),
                json_esc(&b.reference),
                b.movable,
                json_esc(&b.layer),
                b.xy_mm[0],
                b.xy_mm[1],
                bc
            ));
        }
        s.push_str("      ],\n");
        if let Some(ps) = &h.recommended_pin_swap {
            s.push_str(&format!(
                "      \"recommended_pin_swap\": {{\"group\": {}, \"swap\": [{}, {}], \"gain_mm\": {:.3}}},\n",
                json_esc(&ps.group),
                json_esc(&ps.swap[0]),
                json_esc(&ps.swap[1]),
                ps.gain_mm
            ));
        } else {
            s.push_str("      \"recommended_pin_swap\": null,\n");
        }
        s.push_str(&format!("      \"suggested_tier\": {},\n", h.suggested_tier));
        if let Some(p) = &h.crop_png {
            s.push_str(&format!("      \"crop_png\": {}\n", json_esc(p)));
        } else {
            s.push_str("      \"crop_png\": null\n");
        }
        s.push_str(&format!("    }}{comma}\n"));
    }
    s.push_str("  ]\n}\n");
    if let Some(par) = path.parent() {
        fs::create_dir_all(par)?;
    }
    fs::write(path, s)
}

pub fn diagnose_stuck(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    tasks: &[NetTask],
    routes: &[Option<NetRoute>],
    pour: PourReport,
    reason: &str,
    elapsed_ms: f64,
    stuck_dir: Option<&Path>,
) -> StuckReport {
    let mut unrouted_nets = Vec::new();
    let mut hotspot_tasks: Vec<(usize, bool, usize)> = Vec::new(); // (task_idx, incomplete, shared_cnt)
    let mut total_shared = HashSet::new();

    for (ti, r_opt) in routes.iter().enumerate() {
        if let Some(r) = r_opt {
            let mut sh = 0usize;
            for &li in &r.stamped {
                if grid.is_shared(li) {
                    sh += 1;
                    total_shared.insert(li);
                }
            }
            if !r.complete {
                unrouted_nets.push(board.net_name(r.net_id).to_string());
                hotspot_tasks.push((ti, true, sh));
            } else if sh > 0 {
                hotspot_tasks.push((ti, false, sh));
            }
        }
    }
    hotspot_tasks.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| b.2.cmp(&a.2)));
    hotspot_tasks.truncate(6);

    let mut hotspots = Vec::with_capacity(hotspot_tasks.len());
    for (hi, (ti, incomplete, _sh)) in hotspot_tasks.into_iter().enumerate() {
        let task = &tasks[ti];
        let net_id = task.net_id;
        let net = &board.nets[net_id];
        let route_ref = routes[ti].as_ref();

        let alone_r = route_single_task_alone(board, grid, plan, task);
        let fails_alone = !alone_r.complete;

        let allow_via = !matches!(
            net.role,
            NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus
        );
        let classification = if fails_alone {
            "HARD_TRAP"
        } else if !allow_via {
            "CROSSING"
        } else {
            "CONGESTION"
        };

        let (src_cells, dst_cells) = seed_clusters_for_net(board, grid, task, route_ref);
        let fallback_pt = if let Some(r) = route_ref {
            if let Some(&li) = r.stamped.iter().find(|&&li| grid.is_shared(li)) {
                let c = li % NCELLS;
                Pt::new(wx(c % GW), wy(c / GW))
            } else if let Some(&(_, sx, sy)) = src_cells.first() {
                Pt::new(wx(sx), wy(sy))
            } else {
                Pt::new(board.ux, board.uy)
            }
        } else {
            Pt::new(board.ux, board.uy)
        };

        let (reach_src, reach_dst) = dual_flood(
            board,
            grid,
            plan,
            net_id,
            &src_cells,
            &dst_cells,
            fallback_pt,
            !incomplete,
        );
        let (_, _, pinch, min_barrier_mm) = find_barrier(&reach_src, &reach_dst, fallback_pt);
        let pinch_final = if incomplete { pinch } else { fallback_pt };

        let blockers = collect_blockers(board, grid, net_id, pinch_final, &src_cells, &dst_cells, incomplete);
        let peer_cnt = blockers
            .iter()
            .filter(|b| b.kind == "peer" || b.kind == "rail")
            .count();
        let cut_line = cut_line_capacity(board, grid, plan, net_id, pinch_final, peer_cnt);
        let recommended_pin_swap = suggest_pin_swap(board, plan, net_id);

        let all_fixed = !blockers.is_empty() && blockers.iter().all(|b| !b.movable);
        let suggested_tier = if all_fixed && fails_alone {
            4
        } else if recommended_pin_swap.is_some()
            || classification == "HARD_TRAP" && blockers.iter().any(|b| b.kind == "rail")
        {
            2
        } else if classification == "HARD_TRAP"
            && blockers.iter().any(|b| b.kind == "pad" && b.movable)
        {
            3
        } else if !fails_alone && cut_line.deficit_lanes <= 0 {
            1
        } else {
            2
        };

        let hid = format!("pinch_{hi}");
        let crop_png = if let Some(sdir) = stuck_dir {
            let ppath = sdir.join(format!("{hid}.png"));
            let _ = render_stuck_png(
                &ppath,
                board,
                grid,
                &HotspotReport {
                    id: hid.clone(),
                    net: net.name.clone(),
                    classification,
                    fails_alone,
                    pinch_center_mm: [pinch_final.x, pinch_final.y],
                    bbox_mm: [
                        (pinch_final.x - 6.0).max(0.0),
                        (pinch_final.y - 6.0).max(-8.8),
                        (pinch_final.x + 6.0).min(board.length),
                        (pinch_final.y + 6.0).min(8.8),
                    ],
                    min_barrier_mm,
                    cut_line: cut_line.clone(),
                    blockers: blockers.clone(),
                    recommended_pin_swap: recommended_pin_swap.clone(),
                    suggested_tier,
                    crop_png: None,
                },
                net_id,
                &reach_src,
                &reach_dst,
            );
            Some(ppath.to_string_lossy().to_string())
        } else {
            None
        };

        hotspots.push(HotspotReport {
            id: hid,
            net: net.name.clone(),
            classification,
            fails_alone,
            pinch_center_mm: [pinch_final.x, pinch_final.y],
            bbox_mm: [
                (pinch_final.x - 6.0).max(0.0),
                (pinch_final.y - 6.0).max(-8.8),
                (pinch_final.x + 6.0).min(board.length),
                (pinch_final.y + 6.0).min(8.8),
            ],
            min_barrier_mm,
            cut_line,
            blockers,
            recommended_pin_swap,
            suggested_tier,
            crop_png,
        });
    }

    let gpu_pin_swap_best = if !plan.pin_swap_groups.is_empty() {
        crate::gpu::global().and_then(|eng| {
            eng.sweep_pin_swaps_gpu(board, grid, plan, tasks, 12, 8)
                .ok()
                .and_then(|(evals, ms)| {
                    eprintln!("[rroute-triage] GPU 12-board pin-swap sweep in {ms:.1} ms");
                    evals.into_iter().find(|e| e.candidate_id > 0)
                })
        })
    } else {
        None
    };

    let rep = StuckReport {
        status: "stalled",
        reason: reason.to_string(),
        elapsed_ms,
        unrouted_nets,
        overlap_cells: total_shared.len(),
        pour,
        gpu_pin_swap_best,
        hotspots,
    };

    if let Some(sdir) = stuck_dir {
        let jpath = sdir.join("stuck_report.json");
        let _ = write_stuck_json(&rep, &jpath);
        eprintln!(
            "[rroute-triage] wrote {} ({} hotspots, reason={})",
            jpath.display(),
            rep.hotspots.len(),
            rep.reason
        );
    }
    rep
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn test_triage_hard_trap_from_kicad_pcb() {
        let pcb = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../probepen_ai.kicad_pcb");
        if !pcb.is_file() {
            return;
        }
        let mut board = crate::kicad_pcb::parse_kicad_pcb(&pcb).expect("parse probepen_ai.kicad_pcb");
        let enca_id = *board.net_by_name.get("ADC_ENCA").expect("ADC_ENCA net");
        let r36a_pad = board
            .pads
            .iter()
            .filter(|p| p.net_id == enca_id)
            .min_by(|a, b| a.center.y.total_cmp(&b.center.y))
            .expect("ADC_ENCA pad");
        let (cx, cy) = (r36a_pad.center.x, r36a_pad.center.y);
        board.areas.push(crate::model::RuleArea {
            name: "test_synthetic_trap".to_string(),
            layers: [true, true, true, true],
            no_tracks: true,
            no_vias: true,
            no_pour: false,
            no_footprints: false,
            polys: vec![vec![
                Pt::new(cx - 0.55, cy - 0.45),
                Pt::new(cx + 0.55, cy - 0.45),
                Pt::new(cx + 0.55, cy + 0.45),
                Pt::new(cx - 0.55, cy + 0.45),
            ]],
        });
        let mut grid = RoutingGrid::build(&board);
        let plan = RoutingPlan::empty(board.nets.len());
        let tasks = crate::clusters::build_net_tasks(&board);
        let out_dir = PathBuf::from("/tmp/pp_rroute_work/rust_triage_test");
        let _ = fs::remove_dir_all(&out_dir);
        let limits = SolverLimits {
            stuck_dir: Some(out_dir.clone()),
            max_stagnant: 3,
            max_iters: 10,
            max_secs: 20.0,
            fail_on_stall: true,
            ..SolverLimits::default()
        };
        let (_routes, stuck_opt) = crate::solver::solve_board(&board, &mut grid, &tasks, &plan, &limits);
        let rep = stuck_opt.expect("expected HARD_TRAP stuck report");
        assert!(rep.unrouted_nets.iter().any(|n| n == "ADC_ENCA"), "{:?}", rep.unrouted_nets);
        let hs = rep
            .hotspots
            .iter()
            .find(|h| h.net == "ADC_ENCA")
            .expect("ADC_ENCA hotspot");
        assert_eq!(hs.classification, "HARD_TRAP");
        assert!(hs.fails_alone);
        assert!(hs.blockers.iter().any(|b| b.reference == "test_synthetic_trap"));
        let png_path = out_dir.join("pinch_0.png");
        assert!(png_path.is_file());
        let png_hdr = fs::read(&png_path).unwrap();
        assert!(png_hdr.starts_with(b"\x89PNG\r\n\x1a\n"));
        let _ = fs::remove_dir_all(&out_dir);
    }
}
