use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap, HashMap, HashSet};
use std::time::Instant;

use rayon::prelude::*;

use crate::backend::{CpuRayonBackend, NetParams, RouterBackend};
use crate::clusters::{Cluster, NetTask};
use crate::geom::{dist, octi_turn_steps, pt_poly_dist, pt_poly_signed_dist, Pt};
use crate::gpu::{GpuSolverSession, HostCongestion, StaticFastTables};
use crate::grid::{
    cidx, gx, gy, lidx, make_disk_offsets, make_step_delta_offsets, wx, wy, FLG_AFE_TOP_DIG,
    FLG_B_3V3_CORE, FLG_MCU_COLLAR, FLG_VALID_AGND_VIA, FLG_VALID_GND_VIA, GH, GW, NCELLS, RES,
    TOTAL_CELLS, RoutingGrid,
};
use crate::model::{BoardModel, NetRole, LAYERS, LAYER_B, LAYER_F, LAYER_IN2};
use crate::plan::RoutingPlan;
use crate::triage::{diagnose_stuck, SolverLimits, StuckReport};

const DIRS: [(isize, isize, f64); 8] = [
    (1, 0, 1.0),
    (1, 1, std::f64::consts::SQRT_2),
    (0, 1, 1.0),
    (-1, 1, std::f64::consts::SQRT_2),
    (-1, 0, 1.0),
    (-1, -1, std::f64::consts::SQRT_2),
    (0, -1, 1.0),
    (1, -1, std::f64::consts::SQRT_2),
];

#[derive(Clone, Copy)]
struct HeapNode {
    f: f32,
    g: f32,
    li: u32,
    dir_in: u8,
    in2_steps: u16,
}

impl PartialEq for HeapNode {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f
    }
}
impl Eq for HeapNode {}
impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal)
    }
}
impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Debug, Clone)]
pub struct GridPath {
    pub layer: usize,
    pub width: f64,
    pub cells: Vec<(usize, usize)>,
}

#[derive(Debug, Clone)]
pub struct GroundTapSub {
    pub cl_idx: usize,
    pub paths: Vec<GridPath>,
    pub vias: Vec<(usize, usize)>,
    pub stamped: Vec<usize>,
    pub complete: bool,
}

#[derive(Debug, Clone)]
pub struct NetRoute {
    pub net_id: usize,
    pub paths: Vec<GridPath>,
    pub vias: Vec<(usize, usize)>,
    pub stamped: Vec<usize>,
    pub ground_subs: Vec<GroundTapSub>,
    pub complete: bool,
    pub failed_starts: Vec<(usize, usize, usize)>,
    pub failed_targets: Vec<(usize, usize, usize)>,
    pub pre_segs: Vec<crate::model::Seg>,
    pub pre_arcs: Vec<crate::model::ArcSeg>,
}

#[derive(Clone)]
struct WidthKernel {
    stamp: Vec<(isize, isize)>,
    check: Vec<(isize, isize)>,
    step_delta: [Vec<(isize, isize)>; 8],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct NodeState {
    node_gen: u32,
    closed_gen: u32,
    g_score: f32,
    parent_li: u32,
}

pub struct AstarScratch {
    gen_id: u32,
    nodes: Vec<NodeState>,
    last_via_li: Vec<u32>,
    in2_run: Vec<u16>,
    target_gen: u32,
    target_mark: Vec<u32>,
    near_own_gen: u32,
    near_own_mark: Vec<u32>,
    local_occ_gen: u32,
    local_occ_mark: Vec<u32>,
    hug_gen: u32,
    hug_mark: Vec<u32>,
    visited_gen: u32,
    visited_mark: Vec<u32>,
    via_block_gen: u32,
    via_block_mark: Vec<u32>,
    heap: BinaryHeap<HeapNode>,
    kernels: HashMap<u32, WidthKernel>,
}

impl AstarScratch {
    pub fn new() -> Self {
        Self {
            gen_id: 0,
            nodes: vec![
                NodeState {
                    node_gen: 0,
                    closed_gen: 0,
                    g_score: 0.0,
                    parent_li: u32::MAX,
                };
                TOTAL_CELLS
            ],
            last_via_li: vec![u32::MAX; TOTAL_CELLS],
            in2_run: vec![0; TOTAL_CELLS],
            target_gen: 0,
            target_mark: vec![0; TOTAL_CELLS],
            near_own_gen: 0,
            near_own_mark: vec![0; TOTAL_CELLS],
            local_occ_gen: 0,
            local_occ_mark: vec![0; TOTAL_CELLS],
            hug_gen: 0,
            hug_mark: vec![0; NCELLS],
            visited_gen: 0,
            visited_mark: vec![0; TOTAL_CELLS],
            via_block_gen: 0,
            via_block_mark: vec![0; NCELLS],
            heap: BinaryHeap::with_capacity(8192),
            kernels: HashMap::new(),
        }
    }

    fn kernel_for(&mut self, width: f64, extra_clr: f64) -> WidthKernel {
        let key = ((width + extra_clr) * 10000.0).round() as u32;
        if let Some(k) = self.kernels.get(&key) {
            return k.clone();
        }
        let r_half = width * 0.5 + 0.072 + extra_clr;
        let disk = make_disk_offsets(r_half);
        let k = WidthKernel {
            stamp: disk.clone(),
            check: disk,
            step_delta: make_step_delta_offsets(r_half),
        };
        self.kernels.insert(key, k.clone());
        k
    }
}

pub fn role_priority(role: NetRole) -> u8 {
    match role {
        NetRole::Crystal => 0,
        NetRole::HvInput => 1,
        NetRole::UsbMcuPair => 2,
        NetRole::AdcBus => 3,
        NetRole::AfeSumming => 4,
        NetRole::PowerLocal => 5,
        NetRole::AfeSignal => 6,
        NetRole::UsbConnPair => 7,
        NetRole::DigitalFast => 8,
        NetRole::DigitalSlow => 9,
        NetRole::In2SupplyRail => 10,
        NetRole::GroundPlane => 11,
        NetRole::UnusedNc => 12,
    }
}

pub fn allowed_layers(role: NetRole, net_name: &str) -> [bool; 4] {
    match role {
        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus => {
            [true, false, false, false]
        }
        NetRole::AfeSumming
        | NetRole::AfeSignal
        | NetRole::UsbConnPair
        | NetRole::DigitalFast => [true, false, false, true],
        NetRole::PowerLocal => {
            if net_name == "LCD_LEDA" {
                [true, false, true, true]
            } else {
                [true, false, false, true]
            }
        }
        NetRole::DigitalSlow | NetRole::In2SupplyRail => [true, false, true, true],
        NetRole::GroundPlane => [true, false, false, true],
        NetRole::UnusedNc => [false; 4],
    }
}

pub fn allowed_layers_for_net(
    plan: &RoutingPlan,
    role: NetRole,
    net_id: usize,
    net_name: &str,
) -> [bool; 4] {
    plan.allowed_layers_for(net_id, allowed_layers(role, net_name))
}

fn via_cost_mm(role: NetRole, net_name: &str) -> f64 {
    match role {
        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus => 1e9,
        NetRole::AfeSumming => 10.0,
        NetRole::AfeSignal => {
            if matches!(net_name, "REF_MID" | "CH1_VDIV" | "CH2_VDIV") {
                7.5
            } else {
                5.5
            }
        }
        NetRole::UsbConnPair | NetRole::DigitalFast => 4.5,
        NetRole::PowerLocal => 4.0,
        NetRole::DigitalSlow => 4.0,
        NetRole::In2SupplyRail => {
            if net_name == "+5V_VBUS" {
                8.0
            } else {
                1.0
            }
        }
        NetRole::GroundPlane => 0.8,
        NetRole::UnusedNc => 1e9,
    }
}

pub fn cluster_anchor_cells(
    board: &BoardModel,
    grid: &RoutingGrid,
    net_id: usize,
    cl: &Cluster,
) -> Vec<(usize, usize, usize)> {
    let net = &board.nets[net_id];
    let width = net.outer_width;
    let mut out = Vec::new();
    let mut seen = HashSet::new();

    for &pid in &cl.pad_ids {
        let p = &board.pads[pid];
        let span_x = p.bbox.x1 - p.bbox.x0;
        let span_y = p.bbox.y1 - p.bbox.y0;
        let mut all_cands: Vec<(usize, usize, f64, f64)> = Vec::new();
        let i0 = (gx(p.bbox.x0) - 1).max(0) as usize;
        let i1 = (gx(p.bbox.x1) + 1).min((GW - 1) as isize) as usize;
        let j0 = (gy(p.bbox.y0) - 1).max(0) as usize;
        let j1 = (gy(p.bbox.y1) + 1).min((GH - 1) as isize) as usize;
        for iy in j0..=j1 {
            for ix in i0..=i1 {
                let pt = Pt::new(wx(ix), wy(iy));
                if pt_poly_dist(pt, &p.poly) <= 0.02 {
                    let c = cidx(ix, iy);
                    if grid.static_track_legal(board, net_id, p.layer, c, width, true) {
                        let sd = pt_poly_signed_dist(pt, &p.poly);
                        all_cands.push((ix, iy, dist(pt, p.center), sd));
                    }
                }
            }
        }
        let inset = (width * 0.45).min(span_x.min(span_y) * 0.35);
        let mut cands: Vec<(usize, usize, f64)> = all_cands
            .iter()
            .filter(|v| v.3 >= inset)
            .map(|v| (v.0, v.1, v.2))
            .collect();
        if cands.is_empty() {
            cands = all_cands
                .iter()
                .filter(|v| v.3 >= 0.0)
                .map(|v| (v.0, v.1, v.2))
                .collect();
        }
        if cands.is_empty() {
            cands = all_cands.iter().map(|v| (v.0, v.1, v.2)).collect();
        }

        if cands.is_empty() {
            let ix = gx(p.center.x).clamp(0, (GW - 1) as isize) as usize;
            let iy = gy(p.center.y).clamp(0, (GH - 1) as isize) as usize;
            if seen.insert((p.layer, ix, iy)) {
                out.push((p.layer, ix, iy));
            }
        } else {
            cands.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap());
            let best = cands[0];
            if seen.insert((p.layer, best.0, best.1)) {
                out.push((p.layer, best.0, best.1));
            }
            if span_x > 1.2 && span_x >= span_y * 1.4 {
                let mut axis: Vec<_> = cands
                    .iter()
                    .copied()
                    .filter(|v| (wy(v.1) - p.center.y).abs() <= 0.03)
                    .collect();
                if axis.is_empty() {
                    axis = cands
                        .iter()
                        .copied()
                        .filter(|v| (wy(v.1) - p.center.y).abs() <= 0.06)
                        .collect();
                }
                if axis.is_empty() {
                    axis = cands.clone();
                }
                let tip_inset: Vec<_> = axis
                    .iter()
                    .copied()
                    .filter(|v| wx(v.0) >= p.bbox.x0 + 0.12 && wx(v.0) <= p.bbox.x1 - 0.12)
                    .collect();
                if !tip_inset.is_empty() {
                    axis = tip_inset;
                }
                if let Some(&min_x) = axis
                    .iter()
                    .min_by_key(|v| (v.0, ((wy(v.1) - p.center.y).abs() * 10000.0).round() as i64))
                {
                    if seen.insert((p.layer, min_x.0, min_x.1)) {
                        out.push((p.layer, min_x.0, min_x.1));
                    }
                }
                if let Some(&max_x) = axis
                    .iter()
                    .min_by_key(|v| (std::cmp::Reverse(v.0), ((wy(v.1) - p.center.y).abs() * 10000.0).round() as i64))
                {
                    if seen.insert((p.layer, max_x.0, max_x.1)) {
                        out.push((p.layer, max_x.0, max_x.1));
                    }
                }
            } else if span_y > 1.2 && span_y >= span_x * 1.4 {
                let mut axis: Vec<_> = cands
                    .iter()
                    .copied()
                    .filter(|v| (wx(v.0) - p.center.x).abs() <= 0.03)
                    .collect();
                if axis.is_empty() {
                    axis = cands
                        .iter()
                        .copied()
                        .filter(|v| (wx(v.0) - p.center.x).abs() <= 0.06)
                        .collect();
                }
                if axis.is_empty() {
                    axis = cands.clone();
                }
                let tip_inset: Vec<_> = axis
                    .iter()
                    .copied()
                    .filter(|v| wy(v.1) >= p.bbox.y0 + 0.12 && wy(v.1) <= p.bbox.y1 - 0.12)
                    .collect();
                if !tip_inset.is_empty() {
                    axis = tip_inset;
                }
                if let Some(&min_y) = axis
                    .iter()
                    .min_by_key(|v| (v.1, ((wx(v.0) - p.center.x).abs() * 10000.0).round() as i64))
                {
                    if seen.insert((p.layer, min_y.0, min_y.1)) {
                        out.push((p.layer, min_y.0, min_y.1));
                    }
                }
                if let Some(&max_y) = axis
                    .iter()
                    .min_by_key(|v| (std::cmp::Reverse(v.1), ((wx(v.0) - p.center.x).abs() * 10000.0).round() as i64))
                {
                    if seen.insert((p.layer, max_y.0, max_y.1)) {
                        out.push((p.layer, max_y.0, max_y.1));
                    }
                }
            } else if span_x > 1.8 && span_y > 1.8 {
                let min_x = cands
                    .iter()
                    .min_by_key(|v| (v.0, ((wy(v.1) - p.center.y).abs() * 10000.0).round() as i64))
                    .unwrap();
                let max_x = cands
                    .iter()
                    .min_by_key(|v| (std::cmp::Reverse(v.0), ((wy(v.1) - p.center.y).abs() * 10000.0).round() as i64))
                    .unwrap();
                let min_y = cands
                    .iter()
                    .min_by_key(|v| (v.1, ((wx(v.0) - p.center.x).abs() * 10000.0).round() as i64))
                    .unwrap();
                let max_y = cands
                    .iter()
                    .min_by_key(|v| (std::cmp::Reverse(v.1), ((wx(v.0) - p.center.x).abs() * 10000.0).round() as i64))
                    .unwrap();
                for &q in &[min_x, max_x, min_y, max_y] {
                    if seen.insert((p.layer, q.0, q.1)) {
                        out.push((p.layer, q.0, q.1));
                    }
                }
            }
        }
    }

    if net.name == "+3V3_DIG" || net.name == "+1V1_CORE" {
        let mut added_outer = false;
        for v in &board.fixed_vias {
            if v.net_id == net_id
                && ((v.xy.x - board.ux).abs() > 4.5 || (v.xy.y - board.uy).abs() > 4.5)
                && cl.anchors.iter().any(|&(_, pt)| dist(pt, v.xy) < 0.05)
            {
                let ix = gx(v.xy.x).clamp(0, (GW - 1) as isize) as usize;
                let iy = gy(v.xy.y).clamp(0, (GH - 1) as isize) as usize;
                for lay in [crate::model::LAYER_IN2, crate::model::LAYER_B] {
                    if seen.insert((lay, ix, iy)) {
                        out.push((lay, ix, iy));
                    }
                }
                added_outer = true;
            }
        }
        if !added_outer || cl.pad_ids.is_empty() {
            for &(lay, pt) in &cl.anchors {
                let ix = gx(pt.x).clamp(0, (GW - 1) as isize) as usize;
                let iy = gy(pt.y).clamp(0, (GH - 1) as isize) as usize;
                if seen.insert((lay, ix, iy)) {
                    out.push((lay, ix, iy));
                }
            }
        }
    } else if cl.pad_ids.is_empty() {
        for &(lay, pt) in &cl.anchors {
            let ix = gx(pt.x).clamp(0, (GW - 1) as isize) as usize;
            let iy = gy(pt.y).clamp(0, (GH - 1) as isize) as usize;
            if seen.insert((lay, ix, iy)) {
                out.push((lay, ix, iy));
            }
        }
    }
    out
}

fn mark_near_own(
    scratch: &mut AstarScratch,
    pad_anchors: &[(usize, usize, usize)],
) {
    scratch.near_own_gen += 1;
    let mg = scratch.near_own_gen;
    let r = 9isize;
    for &(l, ix, iy) in pad_anchors {
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy <= r * r {
                    let nx = ix as isize + dx;
                    let ny = iy as isize + dy;
                    if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                        let li = lidx(l, cidx(nx as usize, ny as usize));
                        scratch.near_own_mark[li] = mg;
                    }
                }
            }
        }
    }
}

thread_local! {
    static TLS_SCRATCH: std::cell::RefCell<AstarScratch> = std::cell::RefCell::new(AstarScratch::new());
}

#[inline]
fn stamp_via_hard_block(scratch: &mut AstarScratch, pts: &[Pt], min_r: f64, mark: u32) {
    let rad = (min_r / RES).ceil() as isize;
    let r2 = min_r * min_r;
    for &vp in pts {
        let cx = gx(vp.x);
        let cy = gy(vp.y);
        for dy in -rad..=rad {
            let ny = cy + dy;
            if ny < 0 || ny >= GH as isize {
                continue;
            }
            let vy = wy(ny as usize) - vp.y;
            for dx in -rad..=rad {
                let nx = cx + dx;
                if nx < 0 || nx >= GW as isize {
                    continue;
                }
                let vx = wx(nx as usize) - vp.x;
                if vx * vx + vy * vy < r2 {
                    scratch.via_block_mark[cidx(nx as usize, ny as usize)] = mark;
                }
            }
        }
    }
}

#[inline]
fn check_path_vias(scratch: &AstarScratch, start_li: usize, x: f64, y: f64) -> bool {
    let mut vli = scratch.last_via_li[start_li];
    while vli != u32::MAX {
        let c = (vli as usize) % NCELLS;
        if (x - wx(c % GW)).hypot(y - wy(c / GW)) < 0.54 {
            return false;
        }
        vli = scratch.last_via_li[vli as usize];
    }
    true
}

fn collect_stamped(
    grid: &RoutingGrid,
    scratch: &mut AstarScratch,
    extra_clr: f64,
    paths: &[GridPath],
    vias: &[(usize, usize)],
    out: &mut Vec<usize>,
) {
    scratch.visited_gen += 1;
    let vg = scratch.visited_gen;
    for p in paths {
        let k = scratch.kernel_for(p.width, extra_clr);
        for &(ix, iy) in &p.cells {
            for &(dx, dy) in &k.stamp {
                let nx = ix as isize + dx;
                let ny = iy as isize + dy;
                if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                    let li = lidx(p.layer, cidx(nx as usize, ny as usize));
                    if scratch.visited_mark[li] != vg {
                        scratch.visited_mark[li] = vg;
                        out.push(li);
                    }
                }
            }
        }
    }
    for &(ix, iy) in vias {
        for layer in 0..4 {
            for &(dx, dy) in &grid.via_stamp_offsets {
                let nx = ix as isize + dx;
                let ny = iy as isize + dy;
                if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                    let li = lidx(layer, cidx(nx as usize, ny as usize));
                    if scratch.visited_mark[li] != vg {
                        scratch.visited_mark[li] = vg;
                        out.push(li);
                    }
                }
            }
        }
    }
}

pub fn stamp_route(grid: &mut RoutingGrid, route: &NetRoute) {
    for &li in &route.stamped {
        grid.add_occ(li, route.net_id);
    }
}

pub fn rip_up_route(grid: &mut RoutingGrid, route: &NetRoute) {
    for &li in &route.stamped {
        grid.remove_occ(li, route.net_id);
    }
}

fn rasterize_pre_route_to_stamped(
    grid: &RoutingGrid,
    scratch: &mut AstarScratch,
    segs: &[crate::model::Seg],
    arcs: &[crate::model::ArcSeg],
) -> Vec<usize> {
    let mut paths: Vec<GridPath> = Vec::new();
    for s in segs {
        let l = dist(s.a, s.b);
        let steps = (l / (RES * 0.5)).ceil().max(1.0) as usize;
        let mut cells = Vec::with_capacity(steps + 1);
        for k in 0..=steps {
            let t = (k as f64) / (steps as f64);
            let ix = gx(s.a.x + (s.b.x - s.a.x) * t).clamp(0, (GW - 1) as isize) as usize;
            let iy = gy(s.a.y + (s.b.y - s.a.y) * t).clamp(0, (GH - 1) as isize) as usize;
            if cells.last() != Some(&(ix, iy)) {
                cells.push((ix, iy));
            }
        }
        paths.push(GridPath {
            layer: s.layer,
            width: s.width,
            cells,
        });
    }
    for arc in arcs {
        for cw in arc.to_chords(0.04).windows(2) {
            let l = dist(cw[0], cw[1]);
            let steps = (l / (RES * 0.5)).ceil().max(1.0) as usize;
            let mut cells = Vec::with_capacity(steps + 1);
            for k in 0..=steps {
                let t = (k as f64) / (steps as f64);
                let ix = gx(cw[0].x + (cw[1].x - cw[0].x) * t).clamp(0, (GW - 1) as isize) as usize;
                let iy = gy(cw[0].y + (cw[1].y - cw[0].y) * t).clamp(0, (GH - 1) as isize) as usize;
                if cells.last() != Some(&(ix, iy)) {
                    cells.push((ix, iy));
                }
            }
            paths.push(GridPath {
                layer: arc.layer,
                width: arc.width,
                cells,
            });
        }
    }
    let mut stamped = Vec::new();
    collect_stamped(grid, scratch, 0.0, &paths, &[], &mut stamped);
    stamped
}

struct SearchOpts<'a> {
    pres_factor: f64,
    in2_cost_mult: f64,
    via_cost_mult: f64,
    in2_max_steps: u16,
    allow_via: bool,
    bbox: (usize, usize, usize, usize),
    hug_cells: Option<&'a [usize]>,
    fixed_foreign_vias: &'a [Pt],
    same_net_vias: &'a [Pt],
    local_occ: &'a [usize],
    is_plane_tap: bool,
    plane_flag: u16,
    allow_target_cells: bool,
    ignore_peer_occ: bool,
    forbid_j5_corridor: bool,
    max_expansions: usize,
    host_cong: Option<&'a HostCongestion>,
    static_fast: Option<&'a StaticFastTables>,
}

#[inline(always)]
fn fast_static_track_legal(
    board: &BoardModel,
    grid: &RoutingGrid,
    static_fast: Option<&StaticFastTables>,
    use_rail: bool,
    net_id: usize,
    layer: usize,
    c: usize,
    nli: usize,
    width: f64,
    near_own: bool,
    leg_bit: u8,
    ill_bit: u8,
) -> bool {
    if let Some(sf) = static_fast {
        let m = if use_rail { sf.rail[nli] } else { sf.track[nli] };
        if (m & leg_bit) != 0 {
            return true;
        }
        if (m & ill_bit) != 0 {
            return false;
        }
    }
    grid.static_track_legal(board, net_id, layer, c, width, near_own)
}

#[inline(always)]
fn fast_static_via_legal(
    board: &BoardModel,
    grid: &RoutingGrid,
    static_fast: Option<&StaticFastTables>,
    net_id: usize,
    c: usize,
    leg_bit: u8,
    ill_bit: u8,
) -> bool {
    if let Some(sf) = static_fast {
        let m = sf.via[c];
        if (m & leg_bit) != 0 {
            return true;
        }
        if (m & ill_bit) != 0 {
            return false;
        }
    }
    grid.static_via_legal(board, net_id, c)
}

fn run_astar(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    net_id: usize,
    starts: &[(usize, usize, usize)],
    targets: &[(usize, usize, usize)],
    opts: &SearchOpts<'_>,
) -> Option<(Vec<GridPath>, Vec<(usize, usize)>)> {
    let net = &board.nets[net_id];
    let layers_ok = allowed_layers_for_net(plan, net.role, net_id, &net.name);
    let extra_clr = if net.is_hv {
        0.155
    } else if net.is_analog {
        0.018
    } else {
        0.0
    };
    let outer_w = net.outer_width;
    let in2_w = net.in2_width;
    let k_outer = scratch.kernel_for(outer_w, extra_clr);
    let k_in2 = scratch.kernel_for(in2_w, extra_clr);
    let v_cost = via_cost_mm(net.role, &net.name) * opts.via_cost_mult;

    scratch.gen_id += 1;
    let gid = scratch.gen_id;
    scratch.target_gen += 1;
    let tg = scratch.target_gen;
    scratch.heap.clear();

    let mg = scratch.near_own_gen;

    scratch.local_occ_gen += 1;
    let log = scratch.local_occ_gen;
    for &li in opts.local_occ {
        scratch.local_occ_mark[li] = log;
    }

    let has_hug = if let Some(hc) = opts.hug_cells {
        scratch.hug_gen += 1;
        let hg = scratch.hug_gen;
        for &c in hc {
            scratch.hug_mark[c] = hg;
        }
        true
    } else {
        false
    };
    let hg = scratch.hug_gen;

    let mut bins = [(GW, 0usize, GH, 0usize); 16];
    for &(l, ix, iy) in targets {
        let li = lidx(l, cidx(ix, iy));
        scratch.target_mark[li] = tg;
        let b = (iy * 4 / GH).min(3) * 4 + (ix * 4 / GW).min(3);
        bins[b].0 = bins[b].0.min(ix);
        bins[b].1 = bins[b].1.max(ix);
        bins[b].2 = bins[b].2.min(iy);
        bins[b].3 = bins[b].3.max(iy);
    }
    let mut active_bins = [(0usize, 0usize, 0usize, 0usize); 16];
    let mut n_bins = 0usize;
    for b in bins {
        if b.0 <= b.1 {
            active_bins[n_bins] = b;
            n_bins += 1;
        }
    }

    let heur_scale = match net.role {
        NetRole::In2SupplyRail => 1.05,
        NetRole::DigitalSlow
        | NetRole::DigitalFast
        | NetRole::PowerLocal
        | NetRole::UsbConnPair => 1.85,
        NetRole::GroundPlane => 1.15,
        _ => 0.99,
    };
    let h_step = (RES * heur_scale) as f32;
    let h_diag = ((std::f64::consts::SQRT_2 - 1.0) * RES * heur_scale) as f32;

    let heur = |ix: usize, iy: usize| -> f32 {
        let tgt_h = if n_bins > 0 && (!opts.is_plane_tap || opts.allow_target_cells) {
            let mut best = f32::INFINITY;
            for i in 0..n_bins {
                let (tx0, tx1, ty0, ty1) = active_bins[i];
                let dx = if ix < tx0 { tx0 - ix } else if ix > tx1 { ix - tx1 } else { 0 };
                let dy = if iy < ty0 { ty0 - iy } else if iy > ty1 { iy - ty1 } else { 0 };
                let (d_min, d_max) = if dx < dy { (dx, dy) } else { (dy, dx) };
                let d = (d_max as f32) * h_step + (d_min as f32) * h_diag;
                if d < best {
                    best = d;
                }
            }
            best
        } else {
            f32::INFINITY
        };
        if opts.is_plane_tap {
            let c = cidx(ix, iy);
            let p_h = if net.name == "AGND" {
                grid.agnd_via_dist[c]
            } else {
                grid.gnd_via_dist[c]
            };
            p_h.min(tgt_h)
        } else if tgt_h.is_finite() {
            tgt_h
        } else {
            0.0
        }
    };

    let crit_scale = match net.role {
        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus => 1.0,
        NetRole::AfeSumming | NetRole::AfeSignal => 0.9,
        _ => 1.0,
    };
    let is_special_net = matches!(
        net.name.as_str(),
        "+3V3_DIG" | "+1V1_CORE" | "GND" | "VREG_LX"
    );
    let mut use_rail = false;
    let mut out_leg = 0u8;
    let mut out_ill = 0u8;
    let mut in2_leg = 0u8;
    let mut in2_ill = 0u8;
    let mut via_leg = 0u8;
    let mut via_ill = 0u8;
    if net.name == "+3V3_DIG" {
        use_rail = true;
        out_leg = 0x01;
        out_ill = 0x02;
        in2_leg = 0x01;
        in2_ill = 0x02;
        via_leg = 0x10;
        via_ill = 0x20;
    } else if net.name == "+3V3_ANA" {
        use_rail = true;
        out_leg = 0x04;
        out_ill = 0x08;
        in2_leg = 0x04;
        in2_ill = 0x08;
        via_leg = 0x04;
        via_ill = 0x08;
    } else if net.name == "+3V0_REF" {
        use_rail = true;
        out_leg = 0x10;
        out_ill = 0x20;
        in2_leg = 0x10;
        in2_ill = 0x20;
        via_leg = 0x04;
        via_ill = 0x08;
    } else if !net.is_hv && !is_special_net && net.role != NetRole::Crystal {
        if !net.is_analog && !net.is_nose_ok {
            if (outer_w - 0.15).abs() < 1e-3 {
                out_leg = 0x01;
                out_ill = 0x02;
            } else if (outer_w - 0.25).abs() < 1e-3 {
                out_leg = 0x10;
                out_ill = 0x20;
            } else if (outer_w - 0.30).abs() < 1e-3 {
                out_leg = 0x40;
                out_ill = 0x80;
            }
            if (in2_w - 0.15).abs() < 1e-3 {
                in2_leg = 0x01;
                in2_ill = 0x02;
            } else if (in2_w - 0.25).abs() < 1e-3 {
                in2_leg = 0x10;
                in2_ill = 0x20;
            } else if (in2_w - 0.30).abs() < 1e-3 {
                in2_leg = 0x40;
                in2_ill = 0x80;
            }
            via_leg = 0x01;
            via_ill = 0x02;
        } else if net.is_analog && net.is_nose_ok {
            if (outer_w - 0.15).abs() < 1e-3 {
                out_leg = 0x04;
                out_ill = 0x08;
            }
            if (in2_w - 0.15).abs() < 1e-3 {
                in2_leg = 0x04;
                in2_ill = 0x08;
            }
            via_leg = 0x04;
            via_ill = 0x08;
        }
    }
    let has_own_in_occ = opts.is_plane_tap
        || board.fixed_vias.iter().any(|v| v.net_id == net_id)
        || board.fixed_segs.iter().any(|s| s.net_id == net_id);
    let outer_r2_i = ((outer_w * 0.5 + 0.072 + extra_clr).powi(2) * 400.0 + 1e-4).floor() as i32;
    let in2_r2_i = ((in2_w * 0.5 + 0.072 + extra_clr).powi(2) * 400.0 + 1e-4).floor() as i32;
    let outer_nz_bit: u8 = if outer_r2_i <= 8 {
        1
    } else if outer_r2_i <= 10 {
        2
    } else if outer_r2_i <= 42 {
        4
    } else {
        0
    };
    let in2_nz_bit: u8 = if in2_r2_i <= 8 {
        1
    } else if in2_r2_i <= 10 {
        2
    } else if in2_r2_i <= 42 {
        4
    } else {
        0
    };

    let agnd_net_id: Option<usize> = board.net_by_name.get("AGND").copied();
    let mut vbg = scratch.via_block_gen;
    if opts.allow_via || opts.is_plane_tap {
        scratch.via_block_gen += 1;
        vbg = scratch.via_block_gen;
        stamp_via_hard_block(scratch, opts.fixed_foreign_vias, 0.615, vbg);
        stamp_via_hard_block(scratch, opts.same_net_vias, 0.515, vbg);
    }

    for &(l, ix, iy) in starts {
        if !layers_ok[l] {
            continue;
        }
        let li = lidx(l, cidx(ix, iy));
        let k = if l == LAYER_IN2 { &k_in2 } else { &k_outer };
        let mut start_cong = 0.0f64;
        if !opts.ignore_peer_occ {
            for &(ox, oy) in &k.check {
                let cx = ix as isize + ox;
                let cy = iy as isize + oy;
                if cx >= 0 && cx < GW as isize && cy >= 0 && cy < GH as isize {
                    let cli = lidx(l, cidx(cx as usize, cy as usize));
                    if scratch.local_occ_mark[cli] != log {
                        let fc = grid.foreign_occ_count(cli, net_id);
                        let h = grid.hist[cli] as f64;
                        if fc > 0 || h > 0.0 {
                            let c_cell = (fc as f64) * opts.pres_factor * crit_scale + h;
                            if c_cell > start_cong {
                                start_cong = c_cell;
                            }
                        }
                    }
                }
            }
        }
        let sg = start_cong as f32;
        scratch.nodes[li] = NodeState {
            node_gen: gid,
            closed_gen: scratch.nodes[li].closed_gen,
            g_score: sg,
            parent_li: u32::MAX,
        };
        scratch.last_via_li[li] = u32::MAX;
        scratch.in2_run[li] = 0;
        scratch.heap.push(HeapNode {
            f: sg + heur(ix, iy),
            g: sg,
            li: li as u32,
            dir_in: 8,
            in2_steps: 0,
        });
    }

    let (bx0, by0, bx1, by1) = opts.bbox;
    let mut goal_li: Option<(usize, bool)> = None;
    let mut expansions = 0usize;
    let max_expansions = opts.max_expansions;
    let is_core_net = matches!(net.name.as_str(), "+3V3_DIG" | "+1V1_CORE" | "GND");

    while let Some(cur) = scratch.heap.pop() {
        let li = cur.li as usize;
        if cur.dir_in == 9 {
            goal_li = Some((li, true));
            break;
        }
        let ncur = &mut scratch.nodes[li];
        if ncur.closed_gen == gid {
            continue;
        }
        ncur.closed_gen = gid;
        if cur.g > ncur.g_score + 1e-4 {
            continue;
        }
        expansions += 1;
        if expansions > max_expansions {
            break;
        }

        let layer = li / NCELLS;
        let c = li % NCELLS;
        let iy = c / GW;
        let ix = c % GW;

        if scratch.target_mark[li] == tg {
            goal_li = Some((li, false));
            break;
        }
        if opts.is_plane_tap && (layer == LAYER_F || layer == LAYER_B) {
            if (grid.flags[li] & opts.plane_flag) != 0
                && scratch.via_block_mark[c] != vbg
                && fast_static_via_legal(board, grid, opts.static_fast, net_id, c, via_leg, via_ill)
            {
                let pt = Pt::new(wx(ix), wy(iy));
                if check_path_vias(scratch, li, pt.x, pt.y) {
                    let mut v_cong = 0.0f64;
                    let can_fast_zero = !opts.ignore_peer_occ
                        && ix >= 7
                        && ix + 7 < GW
                        && iy >= 7
                        && iy + 7 < GH
                        && opts.host_cong.map_or(false, |hc| hc.via_cong[c] == 0.0);
                    if !can_fast_zero {
                        for &(dx, dy) in &grid.via_check_offsets {
                            let nx = ix as isize + dx;
                            let ny = iy as isize + dy;
                            if nx < 0 || nx >= GW as isize || ny < 0 || ny >= GH as isize {
                                v_cong = 1e6;
                                break;
                            }
                            let vc = cidx(nx as usize, ny as usize);
                            for vl in 0..4 {
                                let vli = lidx(vl, vc);
                                if opts.ignore_peer_occ || scratch.local_occ_mark[vli] == log {
                                    continue;
                                }
                                let fc = grid.foreign_occ_count(vli, net_id);
                                let h = grid.hist[vli] as f64;
                                if fc > 0 || h > 0.0 {
                                    let c_cell = (fc as f64) * opts.pres_factor + h;
                                    if c_cell > v_cong {
                                        v_cong = c_cell;
                                    }
                                }
                            }
                        }
                    }
                    if v_cong < 1e5 && !opts.ignore_peer_occ && net.name == "AGND" {
                        // In1 AGND has 0.40 mm clearance + 0.14 mm min_thickness (anti-pad r = 0.625 mm):
                        // steer AGND plane-tap vias away from foreign In1 via anti-pads (19 cells = 0.95 mm)
                        'agnd_ring: for dy in (-19isize..=19).step_by(3) {
                            for dx in (-19isize..=19).step_by(3) {
                                if dx * dx + dy * dy > 361 {
                                    continue;
                                }
                                let nx = ix as isize + dx;
                                let ny = iy as isize + dy;
                                if nx < 0 || nx >= GW as isize || ny < 0 || ny >= GH as isize {
                                    continue;
                                }
                                let vli = lidx(crate::model::LAYER_IN1, cidx(nx as usize, ny as usize));
                                if scratch.local_occ_mark[vli] != log
                                    && grid.foreign_occ_count(vli, net_id) > 0
                                {
                                    v_cong = v_cong.max(40.0 * opts.pres_factor.max(1.0) + 12.0);
                                    break 'agnd_ring;
                                }
                            }
                        }
                    } else if v_cong < 1e5
                        && !opts.ignore_peer_occ
                        && net.name != "AGND"
                        && ((grid.flags[lidx(crate::model::LAYER_IN1, c)] & FLG_VALID_AGND_VIA) != 0
                            || (ix >= 16
                                && (grid.flags[lidx(crate::model::LAYER_IN1, cidx(ix - 16, iy))]
                                    & FLG_VALID_AGND_VIA)
                                    != 0))
                    {
                        if let Some(agnd_id) = agnd_net_id {
                            'agnd_tap_guard: for dy in (-19isize..=19).step_by(3) {
                                for dx in (-19isize..=19).step_by(3) {
                                    if dx * dx + dy * dy > 361 {
                                        continue;
                                    }
                                    let nx = ix as isize + dx;
                                    let ny = iy as isize + dy;
                                    if nx < 0 || nx >= GW as isize || ny < 0 || ny >= GH as isize {
                                        continue;
                                    }
                                    let vli = lidx(crate::model::LAYER_IN1, cidx(nx as usize, ny as usize));
                                    if grid.has_net_occ(vli, agnd_id) {
                                        v_cong = v_cong.max(40.0 * opts.pres_factor.max(1.0) + 12.0);
                                        break 'agnd_tap_guard;
                                    }
                                }
                            }
                        }
                    }
                    if v_cong < 1e5 {
                        let bus_via_pen = plan.via_penalty_mm(net_id, c);
                        let tap_cost = cur.g + (v_cost * 0.5 + v_cong + bus_via_pen) as f32;
                        scratch.heap.push(HeapNode {
                            f: tap_cost,
                            g: tap_cost,
                            li: li as u32,
                            dir_in: 9,
                            in2_steps: 0,
                        });
                    }
                }
            }
        }

        let w = if layer == LAYER_IN2 { in2_w } else { outer_w };
        let k = if layer == LAYER_IN2 { &k_in2 } else { &k_outer };

        // 1. 8-connected planar steps
        for (d_idx, &(dx, dy, step_len)) in DIRS.iter().enumerate() {
            let nx_i = ix as isize + dx;
            let ny_i = iy as isize + dy;
            if nx_i < bx0 as isize || nx_i > bx1 as isize || ny_i < by0 as isize || ny_i > by1 as isize {
                continue;
            }
            let nx = nx_i as usize;
            let ny = ny_i as usize;
            if opts.forbid_j5_corridor {
                let fx = wx(nx);
                let fy = wy(ny);
                // Keep LED1/LED2 AGND return out of J5 and the CT1/CT2 trimmer zone
                // (x = 3.4..26.0, |y| <= 5.55), forcing a dedicated outer-edge return
                // straight to the main AGND plane at x >= 26.2 mm.
                if fx >= 3.4 && fx <= 26.0 && fy.abs() <= 5.55 {
                    continue;
                }
            }
            let nc = cidx(nx, ny);
            let nli = lidx(layer, nc);
            if scratch.nodes[nli].closed_gen == gid {
                continue;
            }

            let turn_cost = if cur.dir_in < 8 {
                let ts = octi_turn_steps(cur.dir_in, d_idx as u8);
                if ts >= 3 {
                    continue;
                }
                match ts {
                    0 => 0.0,
                    1 => 0.30,
                    2 => 1.60,
                    _ => continue,
                }
            } else {
                0.0
            };

            let min_ng = cur.g + (step_len * RES * 0.40 + turn_cost) as f32;
            if scratch.nodes[nli].node_gen == gid && min_ng >= scratch.nodes[nli].g_score {
                continue;
            }

            let next_in2 = if layer == LAYER_IN2 {
                let add = if dx != 0 && dy != 0 { 2 } else { 1 };
                let tot = cur.in2_steps.saturating_add(add);
                if tot > opts.in2_max_steps {
                    continue;
                }
                tot
            } else {
                0
            };

            let near_own = scratch.near_own_mark[nli] == mg;
            let (t_leg, t_ill) = if layer == LAYER_IN2 {
                (in2_leg, in2_ill)
            } else {
                (out_leg, out_ill)
            };
            if !fast_static_track_legal(
                board,
                grid,
                opts.static_fast,
                use_rail,
                net_id,
                layer,
                nc,
                nli,
                w,
                near_own,
                t_leg,
                t_ill,
            ) {
                continue;
            }

            let mut cong = 0.0f64;
            let skip_planar = if let Some(hc) = opts.host_cong {
                let bit = if layer == LAYER_IN2 { in2_nz_bit } else { outer_nz_bit };
                bit != 0 && (hc.track_nz[nli] & bit) == 0
            } else {
                false
            };
            if !opts.ignore_peer_occ && !skip_planar {
                let check_list = if cur.dir_in == 8 {
                    &k.check
                } else {
                    &k.step_delta[d_idx]
                };
                for &(ox, oy) in check_list {
                    let cx = nx_i + ox;
                    let cy = ny_i + oy;
                    if cx < 0 || cx >= GW as isize || cy < 0 || cy >= GH as isize {
                        continue;
                    }
                    let cli = lidx(layer, cidx(cx as usize, cy as usize));
                    if scratch.local_occ_mark[cli] == log {
                        continue;
                    }
                    let fc = grid.foreign_occ_count(cli, net_id);
                    let h = grid.hist[cli] as f64;
                    if fc > 0 || h > 0.0 {
                        let c_cell = (fc as f64) * opts.pres_factor * crit_scale + h;
                        if c_cell > cong {
                            cong = c_cell;
                        }
                    }
                }
            }

            let mut step_cost = step_len * RES;
            let nfl = grid.flags[nli];
            if layer == LAYER_IN2 {
                if net.role == NetRole::In2SupplyRail {
                    let y = wy(ny);
                    let x = wx(nx);
                    if net.name == "+5V_VBUS" && x < board.length - 5.5 {
                        if y <= -7.3 {
                            step_cost *= 0.35;
                        } else if y <= -6.2 {
                            step_cost *= 0.70;
                        } else if x >= board.length - 9.5 {
                            // East drop from F1 down to U9 / R17
                            step_cost *= 0.75;
                        } else if y >= 2.0 {
                            step_cost *= 3.5;
                        } else {
                            step_cost *= 2.2;
                        }
                    } else if net.name == "+3V0_REF" {
                        if y >= 5.0 {
                            step_cost *= 0.55;
                        } else if y <= -4.0 {
                            step_cost *= 2.0;
                        } else {
                            step_cost *= opts.in2_cost_mult;
                        }
                    } else if y.abs() >= 5.2 {
                        step_cost *= 0.65;
                    } else if (x - board.ux).abs() < 6.0 && y.abs() < 5.0 {
                        step_cost *= 2.5;
                    } else {
                        step_cost *= opts.in2_cost_mult;
                    }
                } else {
                    step_cost *= opts.in2_cost_mult;
                }
            } else if net.role == NetRole::In2SupplyRail {
                step_cost *= 4.5;
            } else {
                if !is_core_net && (nfl & FLG_MCU_COLLAR) != 0 {
                    step_cost *= if layer == LAYER_F { 1.4 } else { 3.5 };
                }
                if layer == LAYER_F && (nfl & FLG_AFE_TOP_DIG) != 0 && !net.is_analog && !net.is_supply_plane && !near_own {
                    step_cost *= 6.0;
                }
                if layer == grid.mcu_3v3_layer && (nfl & FLG_B_3V3_CORE) != 0 && net.name != "+3V3_DIG" {
                    step_cost *= 1.45;
                }
            }

            if has_hug && (layer == LAYER_F || layer == LAYER_B) && scratch.hug_mark[nc] == hg {
                step_cost *= 0.65;
            }
            step_cost *= plan.step_mult(net_id, layer, nc, near_own);
            if layer == LAYER_F {
                let x = wx(nx);
                let y = wy(ny);
                if net.role == NetRole::AdcBus
                    && (((x - board.ad9288_xy.x).abs() < 3.40
                        && (y - board.ad9288_xy.y).abs() < 3.40)
                        || ((x - board.ux).abs() < 4.45
                            && (y - board.uy).abs() < 4.45))
                {
                    continue;
                }
                if (net.name == "ADC_CLK_MCU" && (68.0..=89.0).contains(&x) && y <= -7.6)
                    || (net.name == "ADC_CLKB_MCU" && (68.0..=90.0).contains(&x) && y >= 7.6)
                {
                    step_cost *= 0.55;
                }
            }

            let ng = cur.g + (step_cost + turn_cost + cong) as f32;
            let nst = &mut scratch.nodes[nli];
            let better = nst.node_gen != gid || ng < nst.g_score;
            if better {
                nst.node_gen = gid;
                nst.g_score = ng;
                nst.parent_li = li as u32;
                scratch.last_via_li[nli] = scratch.last_via_li[li];
                scratch.in2_run[nli] = next_in2;
                scratch.heap.push(HeapNode {
                    f: ng + heur(nx, ny),
                    g: ng,
                    li: nli as u32,
                    dir_in: d_idx as u8,
                    in2_steps: next_in2,
                });
            }
        }

        // 2. Layer transitions (vias) — pre-gate candidate target layers before scanning via neighborhood
        if opts.allow_via
            && scratch.via_block_mark[c] != vbg
            && fast_static_via_legal(board, grid, opts.static_fast, net_id, c, via_leg, via_ill)
        {
            let bus_via_pen = plan.via_penalty_mm(net_id, c);
            let base_via_g = cur.g + (v_cost + bus_via_pen) as f32;
            let mut cand_layers = [usize::MAX; 4];
            let mut n_cand = 0usize;
            for nlayer in 0..4 {
                if nlayer == layer || !layers_ok[nlayer] {
                    continue;
                }
                let nli = lidx(nlayer, c);
                let nst = &scratch.nodes[nli];
                if nst.closed_gen == gid {
                    continue;
                }
                if nst.node_gen == gid && base_via_g >= nst.g_score {
                    continue;
                }
                let nw = if nlayer == LAYER_IN2 { in2_w } else { outer_w };
                let (nl_leg, nl_ill) = if nlayer == LAYER_IN2 {
                    (in2_leg, in2_ill)
                } else {
                    (out_leg, out_ill)
                };
                if !fast_static_track_legal(
                    board,
                    grid,
                    opts.static_fast,
                    use_rail,
                    net_id,
                    nlayer,
                    c,
                    nli,
                    nw,
                    false,
                    nl_leg,
                    nl_ill,
                ) {
                    continue;
                }
                cand_layers[n_cand] = nlayer;
                n_cand += 1;
            }
            if n_cand > 0 {
                let pt = Pt::new(wx(ix), wy(iy));
                if check_path_vias(scratch, li, pt.x, pt.y) {
                    let mut v_cong = 0.0f64;
                    let mut need_via_scan = !opts.ignore_peer_occ;
                    if need_via_scan {
                        if let Some(hc) = opts.host_cong {
                            let raw_vc = hc.via_cong[c];
                            if raw_vc == 0.0 {
                                need_via_scan = false;
                            } else if !has_own_in_occ
                                && (crit_scale - 1.0).abs() < 1e-3
                                && opts.local_occ.is_empty()
                            {
                                v_cong = raw_vc as f64;
                                need_via_scan = false;
                            }
                        }
                    }
                    if need_via_scan {
                        for vl in 0..4 {
                            let base_vl = vl * NCELLS;
                            for &(dx, dy) in &grid.via_check_offsets {
                                let vx = ix as isize + dx;
                                let vy = iy as isize + dy;
                                if vx < 0 || vx >= GW as isize || vy < 0 || vy >= GH as isize {
                                    continue;
                                }
                                let vli = base_vl + cidx(vx as usize, vy as usize);
                                if scratch.local_occ_mark[vli] == log {
                                    continue;
                                }
                                let fc = grid.foreign_occ_count(vli, net_id);
                                let h = grid.hist[vli] as f64;
                                if fc > 0 || h > 0.0 {
                                    let c_cell = (fc as f64) * opts.pres_factor * crit_scale + h;
                                    if c_cell > v_cong {
                                        v_cong = c_cell;
                                    }
                                }
                            }
                        }
                    }
                    if !opts.ignore_peer_occ
                        && net.name != "AGND"
                        && ((grid.flags[lidx(crate::model::LAYER_IN1, c)] & FLG_VALID_AGND_VIA) != 0
                            || (ix >= 16
                                && (grid.flags[lidx(crate::model::LAYER_IN1, cidx(ix - 16, iy))]
                                    & FLG_VALID_AGND_VIA)
                                    != 0))
                    {
                        if let Some(agnd_id) = agnd_net_id {
                            'agnd_guard: for dy in (-19isize..=19).step_by(3) {
                                for dx in (-19isize..=19).step_by(3) {
                                    if dx * dx + dy * dy > 361 {
                                        continue;
                                    }
                                    let vx = ix as isize + dx;
                                    let vy = iy as isize + dy;
                                    if vx < 0 || vx >= GW as isize || vy < 0 || vy >= GH as isize {
                                        continue;
                                    }
                                    let vli = lidx(crate::model::LAYER_IN1, cidx(vx as usize, vy as usize));
                                    if grid.has_net_occ(vli, agnd_id) {
                                        v_cong = v_cong.max(40.0 * opts.pres_factor.max(1.0) + 12.0);
                                        break 'agnd_guard;
                                    }
                                }
                            }
                        }
                    }
                    let ng = base_via_g + v_cong as f32;
                    let hv = heur(ix, iy);
                    for ci in 0..n_cand {
                        let nlayer = cand_layers[ci];
                        let nli = lidx(nlayer, c);
                        let nst = &mut scratch.nodes[nli];
                        let better = nst.node_gen != gid || ng < nst.g_score;
                        if better {
                            nst.node_gen = gid;
                            nst.g_score = ng;
                            nst.parent_li = li as u32;
                            scratch.last_via_li[nli] = li as u32;
                            scratch.in2_run[nli] = 0;
                            scratch.heap.push(HeapNode {
                                f: ng + hv,
                                g: ng,
                                li: nli as u32,
                                dir_in: 8,
                                in2_steps: 0,
                            });
                        }
                    }
                }
            }
        }
    }

    let (end_li, needs_end_via) = goal_li?;

    let mut rev_nodes = Vec::new();
    let mut cur_li = end_li;
    while cur_li != u32::MAX as usize {
        rev_nodes.push(cur_li);
        let p = scratch.nodes[cur_li].parent_li;
        if p == u32::MAX {
            break;
        }
        cur_li = p as usize;
    }
    rev_nodes.reverse();

    let mut paths: Vec<GridPath> = Vec::new();
    let mut vias: Vec<(usize, usize)> = Vec::new();
    let mut cur_layer = rev_nodes[0] / NCELLS;
    let mut cur_cells: Vec<(usize, usize)> = Vec::new();

    for &nli in &rev_nodes {
        let lay = nli / NCELLS;
        let c = nli % NCELLS;
        let ix = c % GW;
        let iy = c / GW;
        if lay != cur_layer {
            if cur_cells.len() >= 2 {
                let w = if cur_layer == LAYER_IN2 { in2_w } else { outer_w };
                paths.push(GridPath {
                    layer: cur_layer,
                    width: w,
                    cells: std::mem::take(&mut cur_cells),
                });
            } else {
                cur_cells.clear();
            }
            vias.push((ix, iy));
            cur_layer = lay;
        }
        cur_cells.push((ix, iy));
    }
    if cur_cells.len() >= 2 {
        let w = if cur_layer == LAYER_IN2 { in2_w } else { outer_w };
        paths.push(GridPath {
            layer: cur_layer,
            width: w,
            cells: cur_cells,
        });
    }
    if needs_end_via {
        let c = end_li % NCELLS;
        vias.push((c % GW, c / GW));
    }
    Some((paths, vias))
}

pub fn route_single_task(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    task: &NetTask,
    pres_factor: f64,
    in2_cost_mult: f64,
    hug_cells: Option<&[usize]>,
) -> NetRoute {
    route_single_task_impl(
        board,
        grid,
        plan,
        scratch,
        task,
        pres_factor,
        in2_cost_mult,
        1.0,
        hug_cells,
        None,
        false,
        None,
        None,
        None,
        false,
    )
}

pub fn route_single_task_guided(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    task: &NetTask,
    pres_factor: f64,
    in2_cost_mult: f64,
    hug_cells: Option<&[usize]>,
    corridor_bbox: Option<(usize, usize, usize, usize)>,
    host_cong: Option<&HostCongestion>,
    static_fast: Option<&StaticFastTables>,
) -> NetRoute {
    route_single_task_impl(
        board,
        grid,
        plan,
        scratch,
        task,
        pres_factor,
        in2_cost_mult,
        1.0,
        hug_cells,
        corridor_bbox,
        false,
        host_cong,
        static_fast,
        None,
        false,
    )
}

fn route_single_task_viaopt(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    task: &NetTask,
    pres_factor: f64,
    in2_cost_mult: f64,
    via_cost_mult: f64,
    static_fast: Option<&StaticFastTables>,
    max_expansions: usize,
    forbid_in2: bool,
) -> NetRoute {
    route_single_task_impl(
        board,
        grid,
        plan,
        scratch,
        task,
        pres_factor,
        in2_cost_mult,
        via_cost_mult,
        None,
        None,
        false,
        None,
        static_fast,
        Some(max_expansions),
        forbid_in2,
    )
}

pub fn route_single_task_alone(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    task: &NetTask,
) -> NetRoute {
    let mult = NetParams::from_net(board, task.net_id).in2_cost_mult as f64;
    TLS_SCRATCH.with(|cell| {
        let mut scratch = cell.borrow_mut();
        route_single_task_impl(board, grid, plan, &mut scratch, task, 0.8, mult, 1.0, None, None, true, None, None, None, false)
    })
}

fn route_single_task_impl(
    board: &BoardModel,
    grid: &RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    task: &NetTask,
    pres_factor: f64,
    in2_cost_mult: f64,
    via_cost_mult: f64,
    hug_cells: Option<&[usize]>,
    corridor_bbox: Option<(usize, usize, usize, usize)>,
    ignore_peer_occ: bool,
    host_cong: Option<&HostCongestion>,
    static_fast: Option<&StaticFastTables>,
    max_expansions_override: Option<usize>,
    forbid_in2: bool,
) -> NetRoute {
    let net_id = task.net_id;
    let net = &board.nets[net_id];
    let extra_clr = if net.is_hv {
        0.155
    } else if net.is_analog {
        0.018
    } else {
        0.0
    };
    let in2_max_steps = if forbid_in2 {
        0
    } else {
        plan.in2_max_steps_for(
            net_id,
            net.role,
            match net.role {
                NetRole::In2SupplyRail => u16::MAX,
                NetRole::DigitalSlow | NetRole::PowerLocal => 105,
                _ => 0,
            },
        )
    };
    let allow_via = !matches!(
        net.role,
        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::AdcBus
    );

    let fixed_foreign_vias: Vec<Pt> = board
        .fixed_vias
        .iter()
        .filter(|v| v.net_id != net_id)
        .map(|v| v.xy)
        .collect();
    let mut same_net_vias: Vec<Pt> = board
        .fixed_vias
        .iter()
        .filter(|v| v.net_id == net_id)
        .map(|v| v.xy)
        .collect();

    let mut paths_acc: Vec<GridPath> = Vec::new();
    let mut vias_acc: Vec<(usize, usize)> = Vec::new();
    let mut local_occ_vec: Vec<usize> = Vec::new();
    let mut local_occ_seen: HashSet<usize> = HashSet::new();
    let mut complete = true;
    let mut failed_starts: Vec<(usize, usize, usize)> = Vec::new();
    let mut failed_targets: Vec<(usize, usize, usize)> = Vec::new();

    if net.role == NetRole::GroundPlane {
        let plane_flag = if net.name == "AGND" {
            FLG_VALID_AGND_VIA
        } else {
            FLG_VALID_GND_VIA
        };
        let is_nose_led_cluster = |cl: &Cluster| -> bool {
            net.name == "AGND"
                && cl.pad_ids.iter().any(|&pid| matches!(board.pads[pid].ref_name.as_str(), "LED1" | "LED2"))
        };
        let mut tree_cells: Vec<(usize, usize, usize, bool)> = Vec::new();
        for v in &board.fixed_vias {
            if v.net_id == net_id {
                let ix = gx(v.xy.x) as usize;
                let iy = gy(v.xy.y) as usize;
                tree_cells.push((LAYER_F, ix, iy, false));
                tree_cells.push((LAYER_B, ix, iy, false));
            }
        }
        let mut todo: Vec<&Cluster> = task.clusters.iter().filter(|c| !c.has_inner_plane_tap).collect();
        todo.sort_by_key(|c| {
            let is_nose_led = is_nose_led_cluster(c);
            let is_led2 = c.pad_ids.iter().any(|&pid| board.pads[pid].ref_name == "LED2");
            (c.on_nose, is_nose_led, is_led2, c.id)
        });
        let mut todo_anchors: Vec<Vec<(usize, usize, usize)>> = Vec::with_capacity(todo.len());
        let mut all_pad_anchors: Vec<(usize, usize, usize)> = Vec::new();
        for cl in &todo {
            let anc = cluster_anchor_cells(board, grid, net_id, cl);
            all_pad_anchors.extend_from_slice(&anc);
            todo_anchors.push(anc);
        }
        mark_near_own(scratch, &all_pad_anchors);

        let mut ground_subs: Vec<GroundTapSub> = Vec::with_capacity(todo.len());
        for (cl, starts) in todo.into_iter().zip(todo_anchors.into_iter()) {
            let is_nose_led = is_nose_led_cluster(cl);
            if starts.is_empty() {
                if !ignore_peer_occ && pres_factor < 0.9 {
                    if let Some(&pid) = cl.pad_ids.first() {
                        let p = &board.pads[pid];
                        eprintln!("[rroute] iter0 fail (no anchors): {} pad {}.{}@({:.2},{:.2})", net.name, p.ref_name, p.pad_num, p.center.x, p.center.y);
                    }
                }
                ground_subs.push(GroundTapSub {
                    cl_idx: cl.id,
                    paths: Vec::new(),
                    vias: Vec::new(),
                    stamped: Vec::new(),
                    complete: false,
                });
                complete = false;
                continue;
            }
            let is_cap = cl.pad_ids.iter().any(|&pid| board.pads[pid].ref_name.starts_with('C'));
            let min_x = starts.iter().map(|s| s.1).min().unwrap();
            let max_x = starts.iter().map(|s| s.1).max().unwrap();
            let min_y = starts.iter().map(|s| s.2).min().unwrap();
            let max_y = starts.iter().map(|s| s.2).max().unwrap();

            let pad_mm = if cl.on_nose { 32.0 } else { 8.0 };
            let m = (pad_mm / RES) as usize;
            let bbox = (
                min_x.saturating_sub(m),
                min_y.saturating_sub(m),
                (max_x + m).min(GW - 1),
                (max_y + m).min(GH - 1),
            );

            let max_join = if cl.on_nose {
                100.0
            } else if is_cap {
                1.0
            } else {
                2.0
            };
            let s0 = Pt::new(wx(starts[0].1), wy(starts[0].2));
            let near_targets: Vec<(usize, usize, usize)> = tree_cells
                .iter()
                .copied()
                .filter(|&(_, tx, ty, from_led)| {
                    if cl.on_nose {
                        if is_nose_led {
                            if !from_led && wx(tx) < board.afe_cutout_x.1 {
                                return false;
                            }
                        } else if from_led && wx(tx) < board.afe_cutout_x.1 {
                            return false;
                        }
                    }
                    dist(s0, Pt::new(wx(tx), wy(ty))) <= max_join
                })
                .map(|(l, tx, ty, _)| (l, tx, ty))
                .collect();

            let opts = SearchOpts {
                pres_factor,
                in2_cost_mult,
                via_cost_mult,
                in2_max_steps: 0,
                allow_via: true,
                bbox,
                hug_cells: None,
                fixed_foreign_vias: &fixed_foreign_vias,
                same_net_vias: &same_net_vias,
                local_occ: &local_occ_vec,
                is_plane_tap: true,
                plane_flag,
                allow_target_cells: !near_targets.is_empty(),
                ignore_peer_occ,
                forbid_j5_corridor: is_nose_led,
                max_expansions: 250_000,
                host_cong,
                static_fast,
            };

            let res = run_astar(board, grid, plan, scratch, net_id, &starts, &near_targets, &opts).or_else(|| {
                let full_opts = SearchOpts {
                    bbox: (0, 0, GW - 1, GH - 1),
                    max_expansions: 1_000_000,
                    ..opts
                };
                run_astar(board, grid, plan, scratch, net_id, &starts, &near_targets, &full_opts)
            });

            if let Some((ps, vs)) = res {
                let mut tmp = Vec::new();
                collect_stamped(grid, scratch, extra_clr, &ps, &vs, &mut tmp);
                let mut sub_stamped = Vec::new();
                for li in tmp {
                    if local_occ_seen.insert(li) {
                        local_occ_vec.push(li);
                        sub_stamped.push(li);
                    }
                }
                for p in &ps {
                    for &(ix, iy) in &p.cells {
                        tree_cells.push((p.layer, ix, iy, is_nose_led));
                    }
                }
                for &(vx, vy) in &vs {
                    same_net_vias.push(Pt::new(wx(vx), wy(vy)));
                    tree_cells.push((LAYER_F, vx, vy, is_nose_led));
                    tree_cells.push((LAYER_B, vx, vy, is_nose_led));
                }
                paths_acc.extend(ps.iter().cloned());
                vias_acc.extend(vs.iter().copied());
                ground_subs.push(GroundTapSub {
                    cl_idx: cl.id,
                    paths: ps,
                    vias: vs,
                    stamped: sub_stamped,
                    complete: true,
                });
            } else {
                if !ignore_peer_occ && pres_factor < 0.9 {
                    if let Some(&pid) = cl.pad_ids.first() {
                        let p = &board.pads[pid];
                        eprintln!("[rroute] iter0 fail (plane tap): {} pad {}.{}@({:.2},{:.2})", net.name, p.ref_name, p.pad_num, p.center.x, p.center.y);
                    }
                }
                if failed_starts.is_empty() {
                    failed_starts = starts;
                    failed_targets = near_targets;
                }
                ground_subs.push(GroundTapSub {
                    cl_idx: cl.id,
                    paths: Vec::new(),
                    vias: Vec::new(),
                    stamped: Vec::new(),
                    complete: false,
                });
                complete = false;
            }
        }
        return NetRoute {
            net_id,
            paths: paths_acc,
            vias: vias_acc,
            stamped: local_occ_vec,
            ground_subs,
            complete,
            failed_starts,
            failed_targets,
            pre_segs: Vec::new(),
            pre_arcs: Vec::new(),
        };
    }

    let mut cl_anchors: Vec<Vec<(usize, usize, usize)>> = task
        .clusters
        .iter()
        .map(|c| cluster_anchor_cells(board, grid, net_id, c))
        .collect();

    if cl_anchors.len() <= 1 {
        return NetRoute {
            net_id,
            paths: paths_acc,
            vias: vias_acc,
            stamped: Vec::new(),
            ground_subs: Vec::new(),
            complete: true,
            failed_starts,
            failed_targets,
            pre_segs: Vec::new(),
            pre_arcs: Vec::new(),
        };
    }

    let mut all_pad_anchors: Vec<(usize, usize, usize)> = Vec::new();
    for a in &cl_anchors {
        all_pad_anchors.extend_from_slice(a);
    }
    mark_near_own(scratch, &all_pad_anchors);

    let seed_idx = task
        .clusters
        .iter()
        .position(|c| c.anchors.len() > c.pad_ids.len())
        .unwrap_or(0);
    let mut tree_cells: Vec<(usize, usize, usize)> = cl_anchors[seed_idx].clone();
    let mut remaining: Vec<usize> = (0..cl_anchors.len()).filter(|&i| i != seed_idx).collect();

    while !remaining.is_empty() {
        let mut best_pos = 0usize;
        let mut best_d2 = isize::MAX;
        let mut nearest_tgt = tree_cells[0];
        let t_step = (tree_cells.len() / 256).max(1);
        for (pos, &ci) in remaining.iter().enumerate() {
            for &(_, sx, sy) in &cl_anchors[ci] {
                let sx_i = sx as isize;
                let sy_i = sy as isize;
                for &tc in tree_cells.iter().step_by(t_step) {
                    let dx = sx_i - tc.1 as isize;
                    let dy = sy_i - tc.2 as isize;
                    let d2 = dx * dx + dy * dy;
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_pos = pos;
                        nearest_tgt = tc;
                    }
                }
            }
        }
        let ci = remaining.swap_remove(best_pos);
        let fail_pad = task.clusters[ci].pad_ids.first().copied();
        let starts = std::mem::take(&mut cl_anchors[ci]);
        if starts.is_empty() {
            if pres_factor < 0.9 {
                if let Some(pid) = fail_pad {
                    let p = &board.pads[pid];
                    eprintln!("[rroute] iter0 fail (no anchors): {} pad {}.{}@({:.2},{:.2})", net.name, p.ref_name, p.pad_num, p.center.x, p.center.y);
                }
            }
            complete = false;
            continue;
        }

        let sx0 = starts.iter().map(|v| v.1).min().unwrap().min(nearest_tgt.1);
        let sx1 = starts.iter().map(|v| v.1).max().unwrap().max(nearest_tgt.1);
        let sy0 = starts.iter().map(|v| v.2).min().unwrap().min(nearest_tgt.2);
        let sy1 = starts.iter().map(|v| v.2).max().unwrap().max(nearest_tgt.2);
        let m45 = (4.5 / RES) as usize;
        let tight_bbox = (
            sx0.saturating_sub(m45),
            sy0.saturating_sub(m45),
            (sx1 + m45).min(GW - 1),
            (sy1 + m45).min(GH - 1),
        );
        let first_bbox = if let Some(cb) = corridor_bbox {
            if !ignore_peer_occ && ((sx1 - sx0) > 120 || (sy1 - sy0) > 120) {
                let m35 = (3.5 / RES) as usize;
                (
                    sx0.saturating_sub(m35).min(cb.0),
                    sy0.saturating_sub(m35).min(cb.1),
                    (sx1 + m35).max(cb.2).min(GW - 1),
                    (sy1 + m35).max(cb.3).min(GH - 1),
                )
            } else {
                tight_bbox
            }
        } else {
            tight_bbox
        };

        let all_x = starts.iter().chain(tree_cells.iter()).map(|v| v.1);
        let all_y = starts.iter().chain(tree_cells.iter()).map(|v| v.2);
        let x0 = all_x.clone().min().unwrap();
        let x1 = all_x.max().unwrap();
        let y0 = all_y.clone().min().unwrap();
        let y1 = all_y.max().unwrap();
        let margin = (12.0 / RES) as usize;
        let med_bbox = (
            x0.saturating_sub(margin),
            y0.saturating_sub(margin),
            (x1 + margin).min(GW - 1),
            (y1 + margin).min(GH - 1),
        );
        let viaopt_margin = (8.0 / RES) as usize;
        let viaopt_bbox = (
            x0.saturating_sub(viaopt_margin),
            y0.saturating_sub(viaopt_margin),
            (x1 + viaopt_margin).min(GW - 1),
            (y1 + viaopt_margin).min(GH - 1),
        );

        let default_init = if via_cost_mult > 1.01 { 450_000 } else { 500_000 };
        let init_max_exp = max_expansions_override.unwrap_or(default_init);
        let init_bbox = if via_cost_mult > 1.01 { viaopt_bbox } else { first_bbox };
        let med_max_exp = max_expansions_override
            .filter(|&m| m < 450_000)
            .unwrap_or(900_000);
        let full_max_exp = max_expansions_override
            .filter(|&m| m < 450_000)
            .map(|m| m.saturating_mul(3) / 2)
            .unwrap_or(1_400_000);
        let opts = SearchOpts {
            pres_factor,
            in2_cost_mult,
            via_cost_mult,
            in2_max_steps,
            allow_via,
            bbox: init_bbox,
            hug_cells,
            fixed_foreign_vias: &fixed_foreign_vias,
            same_net_vias: &same_net_vias,
            local_occ: &local_occ_vec,
            is_plane_tap: false,
            plane_flag: 0,
            allow_target_cells: true,
            ignore_peer_occ,
            forbid_j5_corridor: false,
            max_expansions: init_max_exp,
            host_cong,
            static_fast,
        };

        let res = run_astar(board, grid, plan, scratch, net_id, &starts, &tree_cells, &opts)
            .or_else(|| {
                let med_opts = SearchOpts {
                    bbox: med_bbox,
                    max_expansions: med_max_exp,
                    ..opts
                };
                run_astar(board, grid, plan, scratch, net_id, &starts, &tree_cells, &med_opts)
            })
            .or_else(|| {
                let full_opts = SearchOpts {
                    bbox: (0, 0, GW - 1, GH - 1),
                    max_expansions: full_max_exp,
                    ..opts
                };
                run_astar(board, grid, plan, scratch, net_id, &starts, &tree_cells, &full_opts)
            });

        if let Some((ps, vs)) = res {
            let mut tmp = Vec::new();
            collect_stamped(grid, scratch, extra_clr, &ps, &vs, &mut tmp);
            for li in tmp {
                if local_occ_seen.insert(li) {
                    local_occ_vec.push(li);
                }
            }
            for p in &ps {
                for &(ix, iy) in &p.cells {
                    tree_cells.push((p.layer, ix, iy));
                }
            }
            for &(vx, vy) in &vs {
                same_net_vias.push(Pt::new(wx(vx), wy(vy)));
                for l in 0..4 {
                    if allowed_layers_for_net(plan, net.role, net_id, &net.name)[l] {
                        tree_cells.push((l, vx, vy));
                    }
                }
            }
            tree_cells.extend(starts);
            paths_acc.extend(ps);
            vias_acc.extend(vs);
        } else {
            if !ignore_peer_occ && pres_factor < 0.9 {
                if let Some(pid) = fail_pad {
                    let p = &board.pads[pid];
                    eprintln!("[rroute] iter0 fail (astar): {} pad {}.{}@({:.2},{:.2})", net.name, p.ref_name, p.pad_num, p.center.x, p.center.y);
                }
            }
            if failed_starts.is_empty() {
                failed_starts = starts;
                failed_targets = tree_cells.clone();
            }
            complete = false;
        }
    }

    NetRoute {
        net_id,
        paths: paths_acc,
        vias: vias_acc,
        stamped: local_occ_vec,
        ground_subs: Vec::new(),
        complete,
        failed_starts,
        failed_targets,
        pre_segs: Vec::new(),
        pre_arcs: Vec::new(),
    }
}

/// Incrementally rip up and re-route only dirty `GroundPlane` stubs whose stamped cells are shared
/// or previously failed, leaving all clean stubs stamped untouched in `grid`.
fn reroute_dirty_ground_taps(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    task: &NetTask,
    prev: NetRoute,
    pres_factor: f64,
    in2_cost_mult: f64,
    host_cong: Option<&HostCongestion>,
    static_fast: Option<&StaticFastTables>,
) -> NetRoute {
    let net_id = task.net_id;
    let net = &board.nets[net_id];
    let plane_flag = if net.name == "AGND" {
        FLG_VALID_AGND_VIA
    } else {
        FLG_VALID_GND_VIA
    };
    let fixed_foreign_vias: Vec<Pt> = board
        .fixed_vias
        .iter()
        .filter(|v| v.net_id != net_id)
        .map(|v| v.xy)
        .collect();
    let mut same_net_vias: Vec<Pt> = board
        .fixed_vias
        .iter()
        .filter(|v| v.net_id == net_id)
        .map(|v| v.xy)
        .collect();

    let mut clean_subs = Vec::new();
    let mut dirty_subs = Vec::new();
    for sub in prev.ground_subs {
        let is_dirty = !sub.complete || sub.vias.is_empty() || sub.stamped.iter().any(|&li| grid.is_shared(li));
        if is_dirty {
            dirty_subs.push(sub);
        } else {
            clean_subs.push(sub);
        }
    }

    let is_nose_led_cluster = |cl: &Cluster| -> bool {
        net.name == "AGND"
            && cl.pad_ids.iter().any(|&pid| matches!(board.pads[pid].ref_name.as_str(), "LED1" | "LED2"))
    };
    let mut clean_ids: HashSet<usize> = HashSet::new();
    let mut local_occ_vec: Vec<usize> = Vec::new();
    let mut local_occ_seen: HashSet<usize> = HashSet::new();
    let mut paths_acc: Vec<GridPath> = Vec::new();
    let mut vias_acc: Vec<(usize, usize)> = Vec::new();
    let mut tree_cells: Vec<(usize, usize, usize, bool)> = Vec::new();
    for v in &board.fixed_vias {
        if v.net_id == net_id {
            let ix = gx(v.xy.x) as usize;
            let iy = gy(v.xy.y) as usize;
            tree_cells.push((LAYER_F, ix, iy, false));
            tree_cells.push((LAYER_B, ix, iy, false));
        }
    }

    for sub in &clean_subs {
        clean_ids.insert(sub.cl_idx);
        let sub_is_led = task
            .clusters
            .iter()
            .find(|c| c.id == sub.cl_idx)
            .map(is_nose_led_cluster)
            .unwrap_or(false);
        for &li in &sub.stamped {
            if local_occ_seen.insert(li) {
                local_occ_vec.push(li);
            }
        }
        for p in &sub.paths {
            for &(ix, iy) in &p.cells {
                tree_cells.push((p.layer, ix, iy, sub_is_led));
            }
        }
        for &(vx, vy) in &sub.vias {
            same_net_vias.push(Pt::new(wx(vx), wy(vy)));
            tree_cells.push((LAYER_F, vx, vy, sub_is_led));
            tree_cells.push((LAYER_B, vx, vy, sub_is_led));
        }
        paths_acc.extend(sub.paths.iter().cloned());
        vias_acc.extend(sub.vias.iter().copied());
    }

    for sub in dirty_subs {
        for &li in &sub.stamped {
            if !local_occ_seen.contains(&li) {
                grid.remove_occ(li, net_id);
            }
        }
    }

    let mut todo: Vec<&Cluster> = task
        .clusters
        .iter()
        .filter(|c| !c.has_inner_plane_tap && !clean_ids.contains(&c.id))
        .collect();
    todo.sort_by_key(|c| {
        let is_nose_led = is_nose_led_cluster(c);
        let is_led2 = c.pad_ids.iter().any(|&pid| board.pads[pid].ref_name == "LED2");
        (c.on_nose, is_nose_led, is_led2, c.id)
    });
    let mut todo_anchors: Vec<Vec<(usize, usize, usize)>> = Vec::with_capacity(todo.len());
    let mut all_pad_anchors: Vec<(usize, usize, usize)> = Vec::new();
    for cl in &todo {
        let anc = cluster_anchor_cells(board, grid, net_id, cl);
        all_pad_anchors.extend_from_slice(&anc);
        todo_anchors.push(anc);
    }
    mark_near_own(scratch, &all_pad_anchors);

    let mut complete = true;
    let mut failed_starts: Vec<(usize, usize, usize)> = Vec::new();
    let mut failed_targets: Vec<(usize, usize, usize)> = Vec::new();
    let mut ground_subs = clean_subs;

    for (cl, starts) in todo.into_iter().zip(todo_anchors.into_iter()) {
        let is_nose_led = is_nose_led_cluster(cl);
        if starts.is_empty() {
            ground_subs.push(GroundTapSub {
                cl_idx: cl.id,
                paths: Vec::new(),
                vias: Vec::new(),
                stamped: Vec::new(),
                complete: false,
            });
            complete = false;
            continue;
        }
        let is_cap = cl.pad_ids.iter().any(|&pid| board.pads[pid].ref_name.starts_with('C'));
        let min_x = starts.iter().map(|s| s.1).min().unwrap();
        let max_x = starts.iter().map(|s| s.1).max().unwrap();
        let min_y = starts.iter().map(|s| s.2).min().unwrap();
        let max_y = starts.iter().map(|s| s.2).max().unwrap();
        let pad_mm = if cl.on_nose { 32.0 } else { 8.0 };
        let m = (pad_mm / RES) as usize;
        let bbox = (
            min_x.saturating_sub(m),
            min_y.saturating_sub(m),
            (max_x + m).min(GW - 1),
            (max_y + m).min(GH - 1),
        );
        let max_join = if cl.on_nose { 100.0 } else if is_cap { 1.0 } else { 2.0 };
        let s0 = Pt::new(wx(starts[0].1), wy(starts[0].2));
        let near_targets: Vec<(usize, usize, usize)> = tree_cells
            .iter()
            .copied()
            .filter(|&(_, tx, ty, from_led)| {
                if cl.on_nose {
                    if is_nose_led {
                        if !from_led && wx(tx) < board.afe_cutout_x.1 {
                            return false;
                        }
                    } else if from_led && wx(tx) < board.afe_cutout_x.1 {
                        return false;
                    }
                }
                dist(s0, Pt::new(wx(tx), wy(ty))) <= max_join
            })
            .map(|(l, tx, ty, _)| (l, tx, ty))
            .collect();
        let opts = SearchOpts {
            pres_factor,
            in2_cost_mult,
            via_cost_mult: 1.0,
            in2_max_steps: 0,
            allow_via: true,
            bbox,
            hug_cells: None,
            fixed_foreign_vias: &fixed_foreign_vias,
            same_net_vias: &same_net_vias,
            local_occ: &local_occ_vec,
            is_plane_tap: true,
            plane_flag,
            allow_target_cells: !near_targets.is_empty(),
            ignore_peer_occ: false,
            forbid_j5_corridor: is_nose_led,
            max_expansions: 250_000,
            host_cong,
            static_fast,
        };
        let res = run_astar(board, grid, plan, scratch, net_id, &starts, &near_targets, &opts).or_else(|| {
            let full_opts = SearchOpts {
                bbox: (0, 0, GW - 1, GH - 1),
                max_expansions: 1_000_000,
                ..opts
            };
            run_astar(board, grid, plan, scratch, net_id, &starts, &near_targets, &full_opts)
        });
        if let Some((ps, vs)) = res {
            let mut tmp = Vec::new();
            collect_stamped(grid, scratch, 0.0, &ps, &vs, &mut tmp);
            let mut sub_stamped = Vec::new();
            for li in tmp {
                if local_occ_seen.insert(li) {
                    local_occ_vec.push(li);
                    sub_stamped.push(li);
                    grid.add_occ(li, net_id);
                }
            }
            for p in &ps {
                for &(ix, iy) in &p.cells {
                    tree_cells.push((p.layer, ix, iy, is_nose_led));
                }
            }
            for &(vx, vy) in &vs {
                same_net_vias.push(Pt::new(wx(vx), wy(vy)));
                tree_cells.push((LAYER_F, vx, vy, is_nose_led));
                tree_cells.push((LAYER_B, vx, vy, is_nose_led));
            }
            paths_acc.extend(ps.iter().cloned());
            vias_acc.extend(vs.iter().copied());
            ground_subs.push(GroundTapSub {
                cl_idx: cl.id,
                paths: ps,
                vias: vs,
                stamped: sub_stamped,
                complete: true,
            });
        } else {
            if failed_starts.is_empty() {
                failed_starts = starts;
                failed_targets = near_targets;
            }
            ground_subs.push(GroundTapSub {
                cl_idx: cl.id,
                paths: Vec::new(),
                vias: Vec::new(),
                stamped: Vec::new(),
                complete: false,
            });
            complete = false;
        }
    }

    NetRoute {
        net_id,
        paths: paths_acc,
        vias: vias_acc,
        stamped: local_occ_vec,
        ground_subs,
        complete,
        failed_starts,
        failed_targets,
        pre_segs: Vec::new(),
        pre_arcs: Vec::new(),
    }
}

fn ring_hug_cells(route: &NetRoute, layer: usize, min_mm: f64, max_mm: f64) -> Vec<usize> {
    let mut set = HashSet::new();
    let r_min = (min_mm / RES).max(1.0);
    let r_max = max_mm / RES;
    let rad = r_max.ceil() as isize;
    for p in &route.paths {
        if p.layer != layer {
            continue;
        }
        for &(ix, iy) in &p.cells {
            for dy in -rad..=rad {
                for dx in -rad..=rad {
                    let d = ((dx * dx + dy * dy) as f64).sqrt();
                    if d >= r_min && d <= r_max {
                        let nx = ix as isize + dx;
                        let ny = iy as isize + dy;
                        if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                            set.insert(cidx(nx as usize, ny as usize));
                        }
                    }
                }
            }
        }
    }
    set.into_iter().collect()
}

fn usb_hug_cells(route: &NetRoute) -> Vec<usize> {
    ring_hug_cells(route, LAYER_F, 0.28, 0.44)
}

fn parallel_hug_cells(route: &NetRoute, layer: usize, pitch_mm: f64) -> Vec<usize> {
    ring_hug_cells(
        route,
        layer,
        (pitch_mm - 0.025).max(RES),
        pitch_mm + 0.055,
    )
}

/// Automatically discover contiguous parallel bundles of 2-pin single-layer signals by pure pin-row
/// and direction geometry (no hardcoded net names), ordered innermost-to-outermost.
fn discover_parallel_bundles(
    board: &BoardModel,
    tasks: &[NetTask],
    routes: &[Option<NetRoute>],
    locked_diff_nets: &HashSet<usize>,
) -> Vec<(usize, Vec<usize>)> {
    #[derive(Clone, Copy)]
    struct DirectedPin {
        ti: usize,
        src: Pt,
        dst: Pt,
        dir: (f64, f64),
    }

    let mut groups: HashMap<(usize, u8, i32), Vec<DirectedPin>> = HashMap::new();
    for (ti, task) in tasks.iter().enumerate() {
        let net = &board.nets[task.net_id];
        if locked_diff_nets.contains(&net.id)
            || matches!(
                net.role,
                NetRole::GroundPlane | NetRole::In2SupplyRail | NetRole::UnusedNc
            )
            || task.clusters.len() != 2
            || task.clusters[0].pad_ids.len() != 1
            || task.clusters[1].pad_ids.len() != 1
        {
            continue;
        }
        let Some(r) = routes[ti].as_ref() else {
            continue;
        };
        if !r.complete || !r.vias.is_empty() || r.paths.is_empty() {
            continue;
        }
        let lay = r.paths[0].layer;
        if (lay != LAYER_F && lay != LAYER_B) || r.paths.iter().any(|p| p.layer != lay) {
            continue;
        }
        let pa = board.pads[task.clusters[0].pad_ids[0]].center;
        let pb = board.pads[task.clusters[1].pad_ids[0]].center;
        for (src, dst) in [(pa, pb), (pb, pa)] {
            let len = dist(src, dst);
            if len <= 1e-4 {
                continue;
            }
            let dir = ((dst.x - src.x) / len, (dst.y - src.y) / len);
            let h_bucket = (src.y / 0.15).round() as i32;
            groups.entry((lay, 0u8, h_bucket)).or_default().push(DirectedPin {
                ti,
                src,
                dst,
                dir,
            });
            let v_bucket = (src.x / 0.15).round() as i32;
            groups.entry((lay, 1u8, v_bucket)).or_default().push(DirectedPin {
                ti,
                src,
                dst,
                dir,
            });
        }
    }

    let mut cand_runs: Vec<(usize, Vec<DirectedPin>)> = Vec::new();
    let mut keys: Vec<(usize, u8, i32)> = groups.keys().copied().collect();
    keys.sort_unstable();
    for k in keys {
        let (lay, axis, _) = k;
        let entries = groups.get_mut(&k).unwrap();
        entries.sort_by(|a, b| {
            let cmp = if axis == 0 {
                a.src.x.total_cmp(&b.src.x)
            } else {
                a.src.y.total_cmp(&b.src.y)
            };
            cmp.then_with(|| a.ti.cmp(&b.ti))
        });

        let mut start = 0usize;
        for i in 1..=entries.len() {
            let cont = if i < entries.len() {
                let prev = &entries[i - 1];
                let cur = &entries[i];
                let dot = prev.dir.0 * cur.dir.0 + prev.dir.1 * cur.dir.1;
                prev.ti != cur.ti
                    && dist(prev.src, cur.src) <= 1.00
                    && dot >= 0.70
                    && dist(prev.dst, cur.dst) <= 3.50
            } else {
                false
            };
            if !cont {
                if i - start >= 3 {
                    let run: Vec<DirectedPin> = entries[start..i].to_vec();
                    let uniq: HashSet<usize> = run.iter().map(|e| e.ti).collect();
                    if uniq.len() == run.len() {
                        cand_runs.push((lay, run));
                    }
                }
                start = i;
            }
        }
    }

    cand_runs.sort_by(|a, b| {
        b.1.len()
            .cmp(&a.1.len())
            .then_with(|| a.0.cmp(&b.0))
            .then_with(|| a.1[0].ti.cmp(&b.1[0].ti))
    });

    let mut claimed: HashSet<usize> = HashSet::new();
    let mut out: Vec<(usize, Vec<usize>)> = Vec::new();
    for (lay, mut run) in cand_runs {
        if run.iter().any(|e| claimed.contains(&e.ti)) {
            continue;
        }
        for e in &run {
            claimed.insert(e.ti);
        }
        // Order innermost -> outermost so each outer lane hugs the clean path of its inner neighbor
        let d_first = dist(run[0].src, run[0].dst);
        let d_last = dist(run[run.len() - 1].src, run[run.len() - 1].dst);
        if d_last + 1e-6 < d_first {
            run.reverse();
        }
        out.push((lay, run.into_iter().map(|e| e.ti).collect()));
    }
    out
}

fn count_short_via_hops(vias: &[(usize, usize)], max_mm: f64) -> usize {
    let max_d2 = max_mm * max_mm + 1e-9;
    let mut count = 0usize;
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let dx = (vias[i].0 as f64 - vias[j].0 as f64) * RES;
            let dy = (vias[i].1 as f64 - vias[j].1 as f64) * RES;
            if dx * dx + dy * dy <= max_d2 {
                count += 1;
            }
        }
    }
    count
}

fn route_wirelength_mm(route: &NetRoute) -> f64 {
    let mut tot = 0.0;
    for gp in &route.paths {
        for w in gp.cells.windows(2) {
            let dx = (w[0].0 as isize - w[1].0 as isize).abs();
            let dy = (w[0].1 as isize - w[1].1 as isize).abs();
            tot += if dx != 0 && dy != 0 {
                RES * std::f64::consts::SQRT_2
            } else {
                RES * (dx + dy) as f64
            };
        }
    }
    tot
}

fn is_signal_role(role: NetRole) -> bool {
    !matches!(
        role,
        NetRole::GroundPlane | NetRole::In2SupplyRail | NetRole::UnusedNc
    )
}

/// Summarize routing quality as `(signal_vias, signal_short_hops_3mm, total_vias, wirelength_x100)`.
fn count_route_metrics(
    board: &BoardModel,
    tasks: &[NetTask],
    routes: &[Option<NetRoute>],
) -> (usize, usize, usize, i64) {
    let mut sig_vias = 0usize;
    let mut short_hops = 0usize;
    let mut total_vias = 0usize;
    let mut wire_mm = 0.0f64;
    for (ti, ro) in routes.iter().enumerate() {
        let Some(r) = ro.as_ref() else {
            continue;
        };
        total_vias += r.vias.len();
        wire_mm += route_wirelength_mm(r);
        if is_signal_role(board.nets[tasks[ti].net_id].role) {
            sig_vias += r.vias.len();
            short_hops += count_short_via_hops(&r.vias, 3.0);
        }
    }
    (sig_vias, short_hops, total_vias, (wire_mm * 100.0).round() as i64)
}

fn restore_grid_from_routes(grid: &mut RoutingGrid, routes: &[Option<NetRoute>]) {
    grid.occ.fill(crate::grid::CellOcc::default());
    grid.extra_occ.clear();
    grid.hist.fill(0.0);
    for ro in routes {
        if let Some(r) = ro {
            stamp_route(grid, r);
        }
    }
}

fn mix_trial_tiebreak(net_id: usize, trial_idx: usize) -> u64 {
    let mut x = ((net_id as u64).wrapping_add(1))
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ ((trial_idx as u64).wrapping_add(1)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

fn bbox_area_cells(b: (usize, usize, usize, usize)) -> u64 {
    ((b.2.saturating_sub(b.0) + 1) as u64) * ((b.3.saturating_sub(b.1) + 1) as u64)
}

fn iter0_sort_key(
    ov_p: u8,
    net_id: usize,
    net_name: &str,
    box_cells: u64,
    trial_idx: usize,
) -> (u8, u64, String) {
    match trial_idx {
        0 | 1 | 2 => (ov_p, box_cells, net_name.to_string()),
        _ => (ov_p, mix_trial_tiebreak(net_id, trial_idx), net_name.to_string()),
    }
}

fn is_viaopt_eligible(
    board: &BoardModel,
    locked_diff_nets: &HashSet<usize>,
    net_id: usize,
) -> bool {
    !locked_diff_nets.contains(&net_id)
        && !matches!(
            board.nets[net_id].role,
            NetRole::GroundPlane
                | NetRole::In2SupplyRail
                | NetRole::HvInput
                | NetRole::Crystal
                | NetRole::UsbMcuPair
                | NetRole::AdcBus
                | NetRole::UnusedNc
        )
}

fn net_needs_f_to_b_via(board: &BoardModel, net_id: usize) -> bool {
    let mut has_f = false;
    let mut has_b = false;
    for &pid in &board.nets[net_id].pad_ids {
        let p = &board.pads[pid];
        if p.pth {
            return false;
        }
        if p.layer == LAYER_F {
            has_f = true;
        } else if p.layer == crate::model::LAYER_B {
            has_b = true;
        }
    }
    has_f && has_b
}

fn viaopt_single_sweep(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    tasks: &[NetTask],
    params: &[NetParams],
    routes: &mut [Option<NetRoute>],
    locked_diff_nets: &HashSet<usize>,
    diff_pair_partners: &HashMap<usize, usize>,
    static_fast: Option<&StaticFastTables>,
    via_cost_mult: f64,
    hop_window_mm: f64,
) -> usize {
    let mut order: Vec<(usize, usize, usize, i64)> = routes
        .iter()
        .enumerate()
        .filter_map(|(ti, ro)| {
            let r = ro.as_ref()?;
            let net_id = tasks[ti].net_id;
            if r.vias.is_empty() || !is_viaopt_eligible(board, locked_diff_nets, net_id) {
                return None;
            }
            if r.vias.len() == 1 && route_in2_mm(r) < 0.05 && net_needs_f_to_b_via(board, net_id) {
                return None;
            }
            let hops = count_short_via_hops(&r.vias, hop_window_mm);
            let wl = (route_wirelength_mm(r) * 100.0).round() as i64;
            Some((ti, hops, r.vias.len(), wl))
        })
        .collect();
    order.sort_by(|a, b| {
        b.1.cmp(&a.1)
            .then_with(|| b.2.cmp(&a.2))
            .then_with(|| b.3.cmp(&a.3))
            .then_with(|| a.0.cmp(&b.0))
    });

    let mut accepted = 0usize;
    for (ti, _, _, _) in order {
        let Some(old) = routes[ti].take() else {
            continue;
        };
        let old_vias = old.vias.len();
        let old_short = count_short_via_hops(&old.vias, hop_window_mm);
        let old_len = route_wirelength_mm(&old);
        let old_in2 = route_in2_mm(&old);
        rip_up_route(grid, &old);

        let eff_in2_mult = if old_vias >= 3 && old_in2 > 0.5 {
            let zero_in2_r = route_single_task_viaopt(
                board,
                grid,
                plan,
                scratch,
                &tasks[ti],
                1e6,
                params[ti].in2_cost_mult as f64,
                via_cost_mult,
                static_fast,
                80_000,
                true,
            );
            stamp_route(grid, &zero_in2_r);
            let zero_ok = zero_in2_r.complete
                && zero_in2_r
                    .stamped
                    .iter()
                    .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                && zero_in2_r.vias.len() < old_vias;
            if zero_ok {
                routes[ti] = Some(zero_in2_r);
                accepted += 1;
                continue;
            }
            rip_up_route(grid, &zero_in2_r);
            (params[ti].in2_cost_mult as f64) * 2.2
        } else {
            params[ti].in2_cost_mult as f64
        };
        let new_r = route_single_task_viaopt(
            board,
            grid,
            plan,
            scratch,
            &tasks[ti],
            1e6,
            eff_in2_mult,
            via_cost_mult,
            static_fast,
            450_000,
            false,
        );
        stamp_route(grid, &new_r);
        let conflict_free = new_r.complete
            && new_r
                .stamped
                .iter()
                .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners));
        let new_in2 = route_in2_mm(&new_r);
        let in2_ok = new_in2 <= old_in2 + 0.5;
        let new_vias = new_r.vias.len();
        let new_short = count_short_via_hops(&new_r.vias, hop_window_mm);
        let new_len = route_wirelength_mm(&new_r);
        let improved = new_vias < old_vias
            || (new_vias == old_vias && new_short < old_short)
            || (new_vias == old_vias && new_short == old_short && new_len + 0.35 < old_len)
            || (new_vias == old_vias && new_short <= old_short && new_in2 + 0.5 < old_in2);

        if conflict_free && in2_ok && improved {
            routes[ti] = Some(new_r);
            accepted += 1;
        } else {
            rip_up_route(grid, &new_r);
            stamp_route(grid, &old);
            routes[ti] = Some(old);
        }
    }
    accepted
}

fn find_top_via_blockers(
    board: &BoardModel,
    grid: &RoutingGrid,
    locked_diff_nets: &HashSet<usize>,
    ti_by_net: &HashMap<usize, usize>,
    net_a: usize,
    vias_a: &[(usize, usize)],
    max_blockers: usize,
) -> Vec<usize> {
    let max_pair_mm = if vias_a.len() >= 3 { 8.5f64 } else { 4.5f64 };
    let max_pair_d2 = max_pair_mm * max_pair_mm + 1e-9;
    let pad_pair = (0.5 / RES).ceil() as isize;
    let pad_single = (0.8 / RES).ceil() as isize;

    let mut boxes: Vec<(usize, usize, usize, usize)> = Vec::new();
    for i in 0..vias_a.len() {
        for j in (i + 1)..vias_a.len() {
            let dx = (vias_a[i].0 as f64 - vias_a[j].0 as f64) * RES;
            let dy = (vias_a[i].1 as f64 - vias_a[j].1 as f64) * RES;
            if dx * dx + dy * dy <= max_pair_d2 {
                let x0 = (vias_a[i].0.min(vias_a[j].0) as isize - pad_pair).clamp(0, (GW - 1) as isize) as usize;
                let x1 = (vias_a[i].0.max(vias_a[j].0) as isize + pad_pair).clamp(0, (GW - 1) as isize) as usize;
                let y0 = (vias_a[i].1.min(vias_a[j].1) as isize - pad_pair).clamp(0, (GH - 1) as isize) as usize;
                let y1 = (vias_a[i].1.max(vias_a[j].1) as isize + pad_pair).clamp(0, (GH - 1) as isize) as usize;
                boxes.push((x0, y0, x1, y1));
            }
        }
    }
    if boxes.is_empty() {
        for &(vx, vy) in vias_a {
            let x0 = (vx as isize - pad_single).clamp(0, (GW - 1) as isize) as usize;
            let x1 = (vx as isize + pad_single).clamp(0, (GW - 1) as isize) as usize;
            let y0 = (vy as isize - pad_single).clamp(0, (GH - 1) as isize) as usize;
            let y1 = (vy as isize + pad_single).clamp(0, (GH - 1) as isize) as usize;
            boxes.push((x0, y0, x1, y1));
        }
    }

    let mut blocker_hits: HashMap<usize, usize> = HashMap::new();
    let mut record_nid = |nid1: u16| {
        if nid1 != 0 {
            let nid = (nid1 - 1) as usize;
            if nid != net_a
                && is_viaopt_eligible(board, locked_diff_nets, nid)
                && ti_by_net.contains_key(&nid)
            {
                *blocker_hits.entry(nid).or_insert(0) += 1;
            }
        }
    };
    for (x0, y0, x1, y1) in boxes {
        for lay in [LAYER_F, LAYER_B] {
            for iy in y0..=y1 {
                let row = iy * GW;
                for ix in x0..=x1 {
                    let li = lidx(lay, row + ix);
                    let occ = &grid.occ[li];
                    for &nid1 in &occ.nets {
                        record_nid(nid1);
                    }
                    if occ.n_distinct > 4 {
                        if let Some(extra) = grid.extra_occ.get(&li) {
                            for &(nid1, _) in extra {
                                record_nid(nid1);
                            }
                        }
                    }
                }
            }
        }
    }
    let mut blockers: Vec<(usize, usize)> = blocker_hits
        .into_iter()
        .filter_map(|(nid, hits)| ti_by_net.get(&nid).map(|&ti| (hits, ti)))
        .collect();
    blockers.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
    blockers.truncate(max_blockers);
    blockers.into_iter().map(|(_, ti)| ti).collect()
}

/// Post-convergence via minimization and cooperative blocking-net jump-via elimination.
/// Runs with clean zeroed PathFinder congestion history so nets drop stale detour vias cleanly.
fn minimize_vias_post_converge(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    tasks: &[NetTask],
    params: &[NetParams],
    routes: &mut [Option<NetRoute>],
    locked_diff_nets: &HashSet<usize>,
    diff_pair_partners: &HashMap<usize, usize>,
    static_fast: Option<&StaticFastTables>,
) {
    let t0 = Instant::now();
    let count_totals = |rs: &[Option<NetRoute>]| -> (usize, usize) {
        let mut vias = 0usize;
        let mut hops = 0usize;
        for (ti, ro) in rs.iter().enumerate() {
            if let Some(r) = ro {
                vias += r.vias.len();
                if is_viaopt_eligible(board, locked_diff_nets, tasks[ti].net_id) {
                    hops += count_short_via_hops(&r.vias, 3.0);
                }
            }
        }
        (vias, hops)
    };
    let (before_vias, before_hops) = count_totals(routes);

    let saved_hist: Vec<(usize, f32)> = grid
        .hist
        .iter()
        .enumerate()
        .filter_map(|(i, &h)| if h != 0.0 { Some((i, h)) } else { None })
        .collect();
    grid.hist.fill(0.0);

    // Phase 1: Single-net high-via-cost rip-up & re-route
    let mut p1_acc = 0usize;
    for _ in 0..3 {
        let acc = viaopt_single_sweep(
            board,
            grid,
            plan,
            scratch,
            tasks,
            params,
            routes,
            locked_diff_nets,
            diff_pair_partners,
            static_fast,
            3.5,
            3.0,
        );
        p1_acc += acc;
        if acc == 0 {
            break;
        }
    }

    // Phase 2: Cooperative pairwise blocking-net rip-up
    let mut ti_by_net: HashMap<usize, usize> = HashMap::new();
    for (ti, task) in tasks.iter().enumerate() {
        ti_by_net.insert(task.net_id, ti);
    }

    let mut p2_acc = 0usize;
    for _ in 0..2 {
        let mut p2_sweep = 0usize;
        let mut cand_a: Vec<(usize, usize, usize)> = routes
            .iter()
            .enumerate()
            .filter_map(|(ti, ro)| {
                let r = ro.as_ref()?;
                if r.vias.len() >= 2 && is_viaopt_eligible(board, locked_diff_nets, tasks[ti].net_id) {
                    Some((ti, count_short_via_hops(&r.vias, 3.5), r.vias.len()))
                } else {
                    None
                }
            })
            .collect();
        cand_a.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| b.2.cmp(&a.2)).then_with(|| a.0.cmp(&b.0)));

        for (ti_a, _, _) in cand_a {
            let net_a = tasks[ti_a].net_id;
            let Some(vias_a) = routes[ti_a].as_ref().map(|r| r.vias.clone()) else {
                continue;
            };
            if vias_a.len() < 2 {
                continue;
            }
            let blockers = find_top_via_blockers(
                board,
                grid,
                locked_diff_nets,
                &ti_by_net,
                net_a,
                &vias_a,
                if vias_a.len() >= 3 { 4 } else { 3 },
            );
            if blockers.is_empty() {
                continue;
            }

            for ti_b in blockers {
                let (Some(old_a), Some(old_b)) = (routes[ti_a].take(), routes[ti_b].take()) else {
                    break;
                };
                let old_a_vias = old_a.vias.len();
                let old_sum_vias = old_a_vias + old_b.vias.len();
                let old_a_in2_raw = route_in2_mm(&old_a);
                let old_a_in2 = old_a_in2_raw + 0.5;
                let old_b_in2 = route_in2_mm(&old_b) + 0.5;
                let eff_a_in2 = if old_a_vias >= 3 && old_a_in2_raw > 0.5 {
                    (params[ti_a].in2_cost_mult as f64) * 2.2
                } else {
                    params[ti_a].in2_cost_mult as f64
                };
                rip_up_route(grid, &old_a);
                rip_up_route(grid, &old_b);

                let new_a = if old_a_vias >= 3 && old_a_in2_raw > 0.5 {
                    let cand0 = route_single_task_viaopt(
                        board,
                        grid,
                        plan,
                        scratch,
                        &tasks[ti_a],
                        1e6,
                        params[ti_a].in2_cost_mult as f64,
                        4.0,
                        static_fast,
                        80_000,
                        true,
                    );
                    stamp_route(grid, &cand0);
                    let cand0_ok = cand0.complete
                        && cand0
                            .stamped
                            .iter()
                            .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                        && cand0.vias.len() < old_a_vias;
                    if cand0_ok {
                        cand0
                    } else {
                        rip_up_route(grid, &cand0);
                        let cand1 = route_single_task_viaopt(
                            board,
                            grid,
                            plan,
                            scratch,
                            &tasks[ti_a],
                            1e6,
                            eff_a_in2,
                            4.0,
                            static_fast,
                            220_000,
                            false,
                        );
                        stamp_route(grid, &cand1);
                        cand1
                    }
                } else {
                    let cand1 = route_single_task_viaopt(
                        board,
                        grid,
                        plan,
                        scratch,
                        &tasks[ti_a],
                        1e6,
                        eff_a_in2,
                        4.0,
                        static_fast,
                        220_000,
                        false,
                    );
                    stamp_route(grid, &cand1);
                    cand1
                };
                let a_ok = new_a.complete
                    && new_a
                        .stamped
                        .iter()
                        .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                    && route_in2_mm(&new_a) <= old_a_in2
                    && new_a.vias.len() < old_a_vias;
                if !a_ok {
                    rip_up_route(grid, &new_a);
                    stamp_route(grid, &old_a);
                    stamp_route(grid, &old_b);
                    routes[ti_a] = Some(old_a);
                    routes[ti_b] = Some(old_b);
                    continue;
                }

                let new_b = route_single_task_viaopt(
                    board,
                    grid,
                    plan,
                    scratch,
                    &tasks[ti_b],
                    1e6,
                    params[ti_b].in2_cost_mult as f64,
                    3.0,
                    static_fast,
                    220_000,
                    false,
                );
                stamp_route(grid, &new_b);
                let b_ok = new_b.complete
                    && new_b
                        .stamped
                        .iter()
                        .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                    && route_in2_mm(&new_b) <= old_b_in2
                    && (new_a.vias.len() + new_b.vias.len()) < old_sum_vias;

                if b_ok {
                    routes[ti_a] = Some(new_a);
                    routes[ti_b] = Some(new_b);
                    p2_sweep += 1;
                    break;
                } else {
                    rip_up_route(grid, &new_b);
                    rip_up_route(grid, &new_a);
                    stamp_route(grid, &old_a);
                    stamp_route(grid, &old_b);
                    routes[ti_a] = Some(old_a);
                    routes[ti_b] = Some(old_b);
                }
            }
        }
        p2_acc += p2_sweep;
        if p2_sweep == 0 {
            break;
        }
    }

    // Phase 2B: Small neighborhood group rip-up (3-4 nets) for stubborn >=3-via nets
    let mut p2b_acc = 0usize;
    let mut cand_group: Vec<(usize, usize, usize)> = routes
        .iter()
        .enumerate()
        .filter_map(|(ti, ro)| {
            let r = ro.as_ref()?;
            if r.vias.len() >= 3 && is_viaopt_eligible(board, locked_diff_nets, tasks[ti].net_id) {
                Some((ti, r.vias.len(), count_short_via_hops(&r.vias, 3.5)))
            } else {
                None
            }
        })
        .collect();
    cand_group.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| b.2.cmp(&a.2)).then_with(|| a.0.cmp(&b.0)));

    for (ti_a, _, _) in cand_group {
        let Some(vias_a) = routes[ti_a].as_ref().map(|r| r.vias.clone()) else {
            continue;
        };
        if vias_a.len() < 3 {
            continue;
        }
        let blockers = find_top_via_blockers(
            board,
            grid,
            locked_diff_nets,
            &ti_by_net,
            tasks[ti_a].net_id,
            &vias_a,
            3,
        );
        if blockers.len() < 2 {
            continue;
        }
        let mut group = Vec::with_capacity(4);
        group.push(ti_a);
        for bti in blockers {
            if !group.contains(&bti) {
                group.push(bti);
            }
        }
        if group.len() < 3 {
            continue;
        }

        let mut old_routes: Vec<(usize, NetRoute)> = Vec::with_capacity(group.len());
        let mut old_sum_vias = 0usize;
        let mut old_sum_hops = 0usize;
        let mut old_sum_len = 0.0;
        let mut in2_limits: HashMap<usize, f64> = HashMap::with_capacity(group.len());
        let mut eff_in2_mults: HashMap<usize, f64> = HashMap::with_capacity(group.len());
        let mut all_present = true;
        for &gti in &group {
            if let Some(r) = routes[gti].take() {
                let r_in2 = route_in2_mm(&r);
                let mult = if r.vias.len() >= 3 && r_in2 > 0.5 {
                    (params[gti].in2_cost_mult as f64) * 2.2
                } else {
                    params[gti].in2_cost_mult as f64
                };
                old_sum_vias += r.vias.len();
                old_sum_hops += count_short_via_hops(&r.vias, 3.0);
                old_sum_len += route_wirelength_mm(&r);
                in2_limits.insert(gti, r_in2 + 0.5);
                eff_in2_mults.insert(gti, mult);
                old_routes.push((gti, r));
            } else {
                all_present = false;
                break;
            }
        }
        if !all_present {
            for (gti, r) in old_routes {
                routes[gti] = Some(r);
            }
            continue;
        }

        for &(_, ref r) in &old_routes {
            rip_up_route(grid, r);
        }

        let ord1 = group.clone();
        let mut ord2: Vec<usize> = group[1..].to_vec();
        ord2.push(group[0]);

        let mut best_trial: Option<(usize, usize, f64, Vec<(usize, NetRoute)>)> = None;
        for ord in [ord1, ord2] {
            let mut trial: Vec<(usize, NetRoute)> = Vec::with_capacity(ord.len());
            let mut ok = true;
            let mut sum_v = 0usize;
            let mut sum_h = 0usize;
            let mut sum_l = 0.0;
            for &gti in &ord {
                let g_via_mult = if gti == ti_a { 5.0 } else { 3.5 };
                let nr = route_single_task_viaopt(
                    board,
                    grid,
                    plan,
                    scratch,
                    &tasks[gti],
                    1e6,
                    eff_in2_mults[&gti],
                    g_via_mult,
                    static_fast,
                    180_000,
                    false,
                );
                stamp_route(grid, &nr);
                let lim = in2_limits[&gti];
                let member_ok = nr.complete
                    && nr
                        .stamped
                        .iter()
                        .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                    && route_in2_mm(&nr) <= lim;
                sum_v += nr.vias.len();
                sum_h += count_short_via_hops(&nr.vias, 3.0);
                sum_l += route_wirelength_mm(&nr);
                trial.push((gti, nr));
                if !member_ok {
                    ok = false;
                    break;
                }
            }
            for &(_, ref r) in &trial {
                rip_up_route(grid, r);
            }
            if ok {
                let key_better = best_trial.as_ref().map_or(true, |(bv, bh, bl, _)| {
                    (sum_v, sum_h, (sum_l * 100.0).round() as i64)
                        < (*bv, *bh, (*bl * 100.0).round() as i64)
                });
                if key_better {
                    best_trial = Some((sum_v, sum_h, sum_l, trial));
                }
            }
        }

        let accept = best_trial.as_ref().map_or(false, |&(bv, bh, bl, _)| {
            bv < old_sum_vias || (bv == old_sum_vias && bh < old_sum_hops && bl <= old_sum_len + 3.0)
        });
        if accept {
            let (_, _, _, winner) = best_trial.unwrap();
            for (gti, r) in winner {
                stamp_route(grid, &r);
                routes[gti] = Some(r);
            }
            p2b_acc += 1;
        } else {
            for (gti, r) in old_routes {
                stamp_route(grid, &r);
                routes[gti] = Some(r);
            }
        }
    }

    // Phase 3: Final 1-pass single-net polish
    let p3_acc = viaopt_single_sweep(
        board,
        grid,
        plan,
        scratch,
        tasks,
        params,
        routes,
        locked_diff_nets,
        diff_pair_partners,
        static_fast,
        3.5,
        3.0,
    );

    for (li, h) in saved_hist {
        grid.hist[li] = h;
    }

    let (after_vias, after_hops) = count_totals(routes);
    let delta = before_vias as isize - after_vias as isize;
    eprintln!(
        "[rroute-viaopt] vias {} -> {} ({:+}), short_hops(<=3mm) {} -> {} (p1={}, p2={}, p2b={}, p3={}) in {:.1} ms",
        before_vias,
        after_vias,
        -delta,
        before_hops,
        after_hops,
        p1_acc,
        p2_acc,
        p2b_acc,
        p3_acc,
        t0.elapsed().as_secs_f64() * 1000.0
    );
}

fn consolidate_supply_vias_post_converge(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    tasks: &[NetTask],
    params: &[NetParams],
    routes: &mut [Option<NetRoute>],
    locked_diff_nets: &HashSet<usize>,
    diff_pair_partners: &HashMap<usize, usize>,
    static_fast: Option<&StaticFastTables>,
    backend: &dyn RouterBackend,
) {
    let t0 = Instant::now();
    let mut supply_tis: Vec<(usize, usize)> = routes
        .iter()
        .enumerate()
        .filter_map(|(ti, ro)| {
            let r = ro.as_ref()?;
            let nid = tasks[ti].net_id;
            if board.nets[nid].role == NetRole::In2SupplyRail
                && board.net_name(nid) != "+5V_VBUS"
                && !r.vias.is_empty()
            {
                Some((ti, r.vias.len()))
            } else {
                None
            }
        })
        .collect();
    if supply_tis.is_empty() {
        return;
    }
    supply_tis.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));

    let before_vias: usize = supply_tis.iter().map(|&(_, v)| v).sum();
    let saved_hist: Vec<(usize, f32)> = grid
        .hist
        .iter()
        .enumerate()
        .filter_map(|(i, &h)| if h != 0.0 { Some((i, h)) } else { None })
        .collect();
    grid.hist.fill(0.0);

    let mut via_saved = 0usize;
    let supply_ids: Vec<usize> = supply_tis.iter().map(|&(ti, _)| ti).collect();
    for &supply_via_mult in &[4.0f64, 7.0f64] {
        let mut pass_tis: Vec<(usize, usize)> = supply_ids
            .iter()
            .filter_map(|&ti| {
                let v = routes[ti].as_ref()?.vias.len();
                if v > 1 { Some((ti, v)) } else { None }
            })
            .collect();
        pass_tis.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        for (ti, _) in pass_tis {
            let Some(old) = routes[ti].take() else {
                continue;
            };
            let old_vias = old.vias.len();
            rip_up_route(grid, &old);

            let new_r = route_single_task_viaopt(
                board,
                grid,
                plan,
                scratch,
                &tasks[ti],
                1e6,
                params[ti].in2_cost_mult as f64,
                supply_via_mult,
                static_fast,
                450_000,
                false,
            );
            stamp_route(grid, &new_r);
            let conflict_free = new_r.complete
                && new_r
                    .stamped
                    .iter()
                    .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners));
            let fewer_vias = new_r.vias.len() < old_vias;
            let pour_ok = fewer_vias && conflict_free && backend.check_pour_connectivity(board, grid).ok;

            if conflict_free && fewer_vias && pour_ok {
                via_saved += old_vias - new_r.vias.len();
                routes[ti] = Some(new_r);
            } else {
                rip_up_route(grid, &new_r);
                stamp_route(grid, &old);
                routes[ti] = Some(old);
            }
        }
    }

    let mut sig_acc = if via_saved > 0 {
        viaopt_single_sweep(
            board,
            grid,
            plan,
            scratch,
            tasks,
            params,
            routes,
            locked_diff_nets,
            diff_pair_partners,
            static_fast,
            3.5,
            3.0,
        )
    } else {
        0
    };

    if via_saved > 0 {
        let mut ti_by_net: HashMap<usize, usize> = HashMap::new();
        for (ti, task) in tasks.iter().enumerate() {
            ti_by_net.insert(task.net_id, ti);
        }
        let mut stubborn: Vec<(usize, usize, usize)> = routes
            .iter()
            .enumerate()
            .filter_map(|(ti, ro)| {
                let r = ro.as_ref()?;
                if is_viaopt_eligible(board, locked_diff_nets, tasks[ti].net_id)
                    && (r.vias.len() >= 3 || count_short_via_hops(&r.vias, 3.0) > 0)
                {
                    Some((ti, r.vias.len(), count_short_via_hops(&r.vias, 3.0)))
                } else {
                    None
                }
            })
            .collect();
        stubborn.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| b.2.cmp(&a.2)).then_with(|| a.0.cmp(&b.0)));

        for (ti_a, _, _) in stubborn {
            let Some(vias_a) = routes[ti_a].as_ref().map(|r| r.vias.clone()) else {
                continue;
            };
            let blockers = find_top_via_blockers(
                board,
                grid,
                locked_diff_nets,
                &ti_by_net,
                tasks[ti_a].net_id,
                &vias_a,
                3,
            );
            for ti_b in blockers {
                let (Some(old_a), Some(old_b)) = (routes[ti_a].take(), routes[ti_b].take()) else {
                    break;
                };
                let old_sum = old_a.vias.len() + old_b.vias.len();
                let lim_a = route_in2_mm(&old_a) + 0.5;
                let lim_b = route_in2_mm(&old_b) + 0.5;
                rip_up_route(grid, &old_a);
                rip_up_route(grid, &old_b);

                let new_a = route_single_task_viaopt(
                    board,
                    grid,
                    plan,
                    scratch,
                    &tasks[ti_a],
                    1e6,
                    params[ti_a].in2_cost_mult as f64,
                    4.5,
                    static_fast,
                    180_000,
                    false,
                );
                stamp_route(grid, &new_a);
                let a_ok = new_a.complete
                    && new_a
                        .stamped
                        .iter()
                        .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                    && route_in2_mm(&new_a) <= lim_a
                    && new_a.vias.len() < old_a.vias.len();
                if !a_ok {
                    rip_up_route(grid, &new_a);
                    stamp_route(grid, &old_a);
                    stamp_route(grid, &old_b);
                    routes[ti_a] = Some(old_a);
                    routes[ti_b] = Some(old_b);
                    continue;
                }

                let new_b = route_single_task_viaopt(
                    board,
                    grid,
                    plan,
                    scratch,
                    &tasks[ti_b],
                    1e6,
                    params[ti_b].in2_cost_mult as f64,
                    3.0,
                    static_fast,
                    180_000,
                    false,
                );
                stamp_route(grid, &new_b);
                let b_ok = new_b.complete
                    && new_b
                        .stamped
                        .iter()
                        .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners))
                    && route_in2_mm(&new_b) <= lim_b
                    && (new_a.vias.len() + new_b.vias.len()) < old_sum;
                if b_ok {
                    routes[ti_a] = Some(new_a);
                    routes[ti_b] = Some(new_b);
                    sig_acc += 1;
                    break;
                } else {
                    rip_up_route(grid, &new_b);
                    rip_up_route(grid, &new_a);
                    stamp_route(grid, &old_a);
                    stamp_route(grid, &old_b);
                    routes[ti_a] = Some(old_a);
                    routes[ti_b] = Some(old_b);
                }
            }
        }
    }

    for (li, h) in saved_hist {
        grid.hist[li] = h;
    }

    let after_vias = before_vias - via_saved;
    eprintln!(
        "[rroute-supplyopt] supply_vias {} -> {} (-{}), followup_sig_acc={} in {:.1} ms",
        before_vias,
        after_vias,
        via_saved,
        sig_acc,
        t0.elapsed().as_secs_f64() * 1000.0
    );
}

fn try_pack_bundle_order(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    tasks: &[NetTask],
    params: &[NetParams],
    routes: &mut [Option<NetRoute>],
    diff_pair_partners: &HashMap<usize, usize>,
    static_fast: Option<&StaticFastTables>,
    lay: usize,
    bundle_order: &[usize],
    saved_routes: &[(usize, NetRoute)],
    extra_clr_mm: f64,
) -> bool {
    let mut ok = true;
    let mut new_indices: Vec<usize> = Vec::with_capacity(bundle_order.len());
    for (idx, &ti) in bundle_order.iter().enumerate() {
        let task = &tasks[ti];
        let hug = if idx > 0 {
            let prev_ti = bundle_order[idx - 1];
            routes[prev_ti].as_ref().map(|prev_r| {
                let w_prev = board.nets[tasks[prev_ti].net_id].outer_width;
                let w_cur = board.nets[task.net_id].outer_width;
                let pitch = ((w_prev * 0.5 + w_cur * 0.5 + extra_clr_mm) / RES).ceil() * RES;
                parallel_hug_cells(prev_r, lay, pitch)
            })
        } else {
            None
        };
        let r = route_single_task_guided(
            board,
            grid,
            plan,
            scratch,
            task,
            1e6,
            params[ti].in2_cost_mult as f64,
            hug.as_deref(),
            None,
            None,
            static_fast,
        );
        let same_lay = r.complete
            && r.vias.is_empty()
            && !r.paths.is_empty()
            && r.paths.iter().all(|p| p.layer == lay);
        stamp_route(grid, &r);
        let conflict_free = same_lay
            && r.stamped
                .iter()
                .all(|&li| !cell_has_real_conflict(grid, li, diff_pair_partners));
        routes[ti] = Some(r);
        new_indices.push(ti);
        if !conflict_free {
            ok = false;
            break;
        }
    }
    if !ok {
        for ti in new_indices {
            if let Some(old) = routes[ti].take() {
                rip_up_route(grid, &old);
            }
        }
        for (ti, orig) in saved_routes {
            stamp_route(grid, orig);
            routes[*ti] = Some(orig.clone());
        }
    }
    ok
}

/// Re-route discovered parallel bundles sequentially in zero-history zero-overlap mode so each
/// outer trace tightly hugs its inner neighbor at uniform pitch instead of keeping PathFinder gaps.
fn pack_parallel_bundles(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    plan: &RoutingPlan,
    scratch: &mut AstarScratch,
    tasks: &[NetTask],
    params: &[NetParams],
    routes: &mut [Option<NetRoute>],
    locked_diff_nets: &HashSet<usize>,
    diff_pair_partners: &HashMap<usize, usize>,
    static_fast: Option<&StaticFastTables>,
) -> usize {
    let bundles = discover_parallel_bundles(board, tasks, routes, locked_diff_nets);
    let mut rolled_back = 0usize;
    for (lay, bundle_tis) in bundles {
        let mut saved_routes: Vec<(usize, NetRoute)> = Vec::with_capacity(bundle_tis.len());
        let mut x0 = GW;
        let mut x1 = 0usize;
        let mut y0 = GH;
        let mut y1 = 0usize;
        for &ti in &bundle_tis {
            let r = routes[ti].as_ref().unwrap().clone();
            for gp in &r.paths {
                for &(ix, iy) in &gp.cells {
                    x0 = x0.min(ix);
                    x1 = x1.max(ix);
                    y0 = y0.min(iy);
                    y1 = y1.max(iy);
                }
            }
            saved_routes.push((ti, r));
        }
        if x0 > x1 || y0 > y1 {
            continue;
        }
        let hx0 = x0.saturating_sub(30);
        let hx1 = (x1 + 30).min(GW - 1);
        let hy0 = y0.saturating_sub(30);
        let hy1 = (y1 + 30).min(GH - 1);
        let mut saved_hist: Vec<(usize, f32)> =
            Vec::with_capacity((hx1 - hx0 + 1) * (hy1 - hy0 + 1));
        for iy in hy0..=hy1 {
            for ix in hx0..=hx1 {
                let li = lidx(lay, cidx(ix, iy));
                let h = grid.hist[li];
                if h != 0.0 {
                    saved_hist.push((li, h));
                    grid.hist[li] = 0.0;
                }
            }
        }

        let names: Vec<&str> = bundle_tis
            .iter()
            .map(|&ti| board.net_name(tasks[ti].net_id))
            .collect();

        let rev_tis: Vec<usize> = bundle_tis.iter().copied().rev().collect();
        let attempts: [(&[usize], f64); 4] = [
            (&bundle_tis, 0.12),
            (&rev_tis, 0.12),
            (&bundle_tis, 0.17),
            (&rev_tis, 0.17),
        ];
        let mut packed_clr: Option<f64> = None;
        for &(ord, clr) in &attempts {
            for &(ti, _) in &saved_routes {
                if let Some(old) = routes[ti].take() {
                    rip_up_route(grid, &old);
                }
            }
            if try_pack_bundle_order(
                board,
                grid,
                plan,
                scratch,
                tasks,
                params,
                routes,
                diff_pair_partners,
                static_fast,
                lay,
                ord,
                &saved_routes,
                clr,
            ) {
                packed_clr = Some(clr);
                break;
            }
        }

        for (li, h) in saved_hist {
            grid.hist[li] = h;
        }

        if let Some(clr) = packed_clr {
            eprintln!(
                "[rroute-buspack] packed {} parallel lanes on {} (+{:.2}mm) ({:?})",
                bundle_tis.len(),
                LAYERS[lay],
                clr,
                names
            );
        } else {
            rolled_back += 1;
            eprintln!(
                "[rroute-buspack] rolled back {} lanes on {} ({:?})",
                bundle_tis.len(),
                LAYERS[lay],
                names
            );
        }
    }
    rolled_back
}

fn route_in2_mm(route: &NetRoute) -> f64 {
    let mut tot = 0.0;
    for gp in &route.paths {
        if gp.layer == LAYER_IN2 {
            for w in gp.cells.windows(2) {
                tot += dist(Pt::new(wx(w[0].0), wy(w[0].1)), Pt::new(wx(w[1].0), wy(w[1].1)));
            }
        }
    }
    tot
}

fn cell_has_real_conflict(
    grid: &RoutingGrid,
    li: usize,
    partners: &HashMap<usize, usize>,
) -> bool {
    let o = &grid.occ[li];
    if o.n_distinct <= 1 {
        return false;
    }
    if o.n_distinct == 2 && !partners.is_empty() {
        let mut pair = [0usize; 2];
        let mut k = 0usize;
        for &nid1 in &o.nets {
            if nid1 != 0 && k < 2 {
                pair[k] = (nid1 - 1) as usize;
                k += 1;
            }
        }
        if k == 2 && partners.get(&pair[0]).copied() == Some(pair[1]) {
            return false;
        }
    }
    true
}

fn phase0_key(net: &crate::model::NetInfo) -> (u8, i32, String) {
    let rp = role_priority(net.role);
    let sub = if net.role == NetRole::AdcBus {
        match net.name.as_str() {
            "ADC_ENCA" => 0,
            "ADC_ENCB" => 1,
            "ADC_CLK_MCU" => 2,
            "ADC_CLKB_MCU" => 3,
            n if n.starts_with("ADCA_D") => 10 + n[6..].parse::<i32>().unwrap_or(0),
            n if n.starts_with("ADCB_D") => 20 + n[6..].parse::<i32>().unwrap_or(0),
            _ => 30,
        }
    } else {
        0
    };
    (rp, sub, net.name.clone())
}

fn refresh_gpu_cong(
    gpu_sess: &mut Option<GpuSolverSession>,
    grid: &RoutingGrid,
    dirty_occ: &mut Vec<usize>,
    dirty_hist: &mut Vec<usize>,
    pres_factor: f64,
    need_host_download: bool,
    host_cong: &mut HostCongestion,
    gpu_sync_s: &mut f64,
) -> (bool, bool) {
    let Some(sess) = gpu_sess.as_mut() else {
        return (false, false);
    };
    let t = Instant::now();
    let sync_ok = sess.sync_occ_from_grid(grid, dirty_occ).is_ok()
        && sess.sync_hist_from_grid(grid, dirty_hist).is_ok()
        && sess.precompute_congestion(pres_factor as f32).is_ok();
    let dl_ok = sync_ok
        && need_host_download
        && sess
            .download_host_congestion(pres_factor as f32, host_cong)
            .is_ok();
    *gpu_sync_s += t.elapsed().as_secs_f64();
    (sync_ok, dl_ok)
}

pub fn solve_board(
    board: &BoardModel,
    grid: &mut RoutingGrid,
    tasks: &[NetTask],
    plan: &RoutingPlan,
    limits: &SolverLimits,
) -> (Vec<NetRoute>, Option<StuckReport>) {
    let t_solve_start = Instant::now();
    let backend = CpuRayonBackend::new();
    let mut scratch = AstarScratch::new();

    let mut params: Vec<NetParams> = tasks
        .iter()
        .map(|t| NetParams::from_net(board, t.net_id))
        .collect();

    let mut routes: Vec<Option<NetRoute>> = vec![None; tasks.len()];
    let mut task_idx_by_net: HashMap<usize, usize> = HashMap::new();
    for (ti, t) in tasks.iter().enumerate() {
        task_idx_by_net.insert(t.net_id, ti);
    }

    let dm_id = board.net_by_name.get("USB_DM").copied();
    let dp_id = board.net_by_name.get("USB_DP").copied();

    // Phase -1: Pre-route coupled 90 ohm F.Cu USB differential pairs (U1 -> R12/R13 -> D1 -> J1)
    let mut locked_diff_nets: HashSet<usize> = HashSet::new();
    let mut diff_pair_partners: HashMap<usize, usize> = HashMap::new();
    let diff_res = crate::diffpair::route_usb_diff_pairs(board, grid);
    if !diff_res.routes_by_net.is_empty() {
        eprintln!(
            "[rroute-diff] stackup JLC04161H-7628: w={:.2}mm s={:.2}mm pitch={:.2}mm er_eff={:.2} Z0={:.1}ohm Zdiff_bare={:.1}ohm Zdiff_sm={:.1}ohm ({} nets pre-routed)",
            diff_res.spec.w_mm,
            diff_res.spec.s_mm,
            diff_res.spec.pitch_mm,
            diff_res.spec.er_eff,
            diff_res.spec.z0_ohm,
            diff_res.spec.zdiff_bare_ohm,
            diff_res.spec.zdiff_ohm,
            diff_res.routes_by_net.len(),
        );
    }
    for (net_id, (pre_segs, pre_arcs)) in diff_res.routes_by_net {
        if let Some(&ti) = task_idx_by_net.get(&net_id) {
            let stamped = rasterize_pre_route_to_stamped(grid, &mut scratch, &pre_segs, &pre_arcs);
            let r = NetRoute {
                net_id,
                paths: Vec::new(),
                vias: Vec::new(),
                stamped,
                ground_subs: Vec::new(),
                complete: true,
                failed_starts: Vec::new(),
                failed_targets: Vec::new(),
                pre_segs,
                pre_arcs,
            };
            stamp_route(grid, &r);
            grid.block_vias_near_pre_route(&r.pre_segs, &r.pre_arcs);
            routes[ti] = Some(r);
            locked_diff_nets.insert(net_id);
        }
    }
    if let (Some(dp), Some(dm)) = (dp_id, dm_id) {
        if locked_diff_nets.contains(&dp) && locked_diff_nets.contains(&dm) {
            diff_pair_partners.insert(dp, dm);
            diff_pair_partners.insert(dm, dp);
        }
    }
    if let (Some(&cdp), Some(&cdm)) = (
        board.net_by_name.get("USB_CONN_DP"),
        board.net_by_name.get("USB_CONN_DM"),
    ) {
        if locked_diff_nets.contains(&cdp) && locked_diff_nets.contains(&cdm) {
            diff_pair_partners.insert(cdp, cdm);
            diff_pair_partners.insert(cdm, cdp);
        }
    }
    if let Some(ref em) = limits.live {
        em.emit_routes(
            board,
            &routes,
            crate::drc::LiveMeta {
                stage: "diffpair pre-route".into(),
                total_trials: limits.pf_trials.max(1),
                ..Default::default()
            },
            true,
        );
    }

    // Phase 0: sequential critical nose/crystal/USB_DM-DP/AdcBus seeds before parallel PathFinder
    let mut phase0: Vec<usize> = (0..tasks.len())
        .filter(|&i| {
            !locked_diff_nets.contains(&tasks[i].net_id)
                && (matches!(
                    board.nets[tasks[i].net_id].role,
                    NetRole::Crystal | NetRole::HvInput | NetRole::UsbMcuPair | NetRole::AdcBus
                ) || plan
                    .overrides
                    .get(&tasks[i].net_id)
                    .and_then(|o| o.priority)
                    .map_or(false, |p| p <= 2))
        })
        .collect();
    phase0.sort_by_key(|&i| {
        let n = &board.nets[tasks[i].net_id];
        let ov_p = plan
            .overrides
            .get(&n.id)
            .and_then(|o| o.priority)
            .unwrap_or_else(|| role_priority(n.role));
        let k = phase0_key(n);
        (ov_p, k.1, k.2)
    });

    let mut hv_segs = Vec::new();
    for &ti in &phase0 {
        let task = &tasks[ti];
        let hug = if Some(task.net_id) == dp_id {
            dm_id
                .and_then(|id| task_idx_by_net.get(&id).copied())
                .and_then(|dti| routes[dti].as_ref())
                .map(usb_hug_cells)
        } else {
            None
        };
        let r = route_single_task(
            board,
            grid,
            plan,
            &mut scratch,
            task,
            0.8,
            params[ti].in2_cost_mult as f64,
            hug.as_deref(),
        );
        stamp_route(grid, &r);
        if board.nets[r.net_id].is_hv {
            for gp in &r.paths {
                for w in gp.cells.windows(2) {
                    hv_segs.push((
                        gp.layer,
                        Pt::new(wx(w[0].0), wy(w[0].1)),
                        Pt::new(wx(w[1].0), wy(w[1].1)),
                        gp.width,
                    ));
                }
            }
        }
        routes[ti] = Some(r);
    }
    grid.add_hv_segments(&hv_segs);
    if let Some(ref em) = limits.live {
        em.emit_routes(
            board,
            &routes,
            crate::drc::LiveMeta {
                stage: "phase0 (crystal/hv/adc)".into(),
                total_trials: limits.pf_trials.max(1),
                ..Default::default()
            },
            true,
        );
    }

    let mut gpu_sess = crate::gpu::global()
        .and_then(|eng| GpuSolverSession::new(eng, board, grid, plan).ok());
    let static_fast = gpu_sess.as_mut().map(|s| std::mem::take(&mut s.static_fast));
    let static_fast_ref = static_fast.as_ref();
    let mut host_cong = HostCongestion::default();
    let mut dirty_occ_cells: Vec<usize> = Vec::new();
    let mut dirty_hist_cells: Vec<usize> = Vec::new();
    let mut gpu_sync_s = 0.0f64;
    let mut cpu_par_s = 0.0f64;
    let mut cpu_planar_s = 0.0f64;
    let mut cpu_ground_s = 0.0f64;
    let mut cpu_tail_s = 0.0f64;
    let mut bundle_pack_s = 0.0f64;
    let mut in_batch_coll = 0usize;
    let mut cpu_net_ms = vec![0.0f64; tasks.len()];

    struct ConvergedTrial {
        metrics: (usize, usize, usize, i64),
        conv_iter: usize,
        trial_idx: usize,
        routes: Vec<Option<NetRoute>>,
        params: Vec<NetParams>,
    }

    let num_trials = limits.pf_trials.max(1);
    let base_routes = routes.clone();
    let base_params = params.clone();
    let base_occ = if num_trials > 1 {
        Some(grid.occ.clone())
    } else {
        None
    };
    let base_extra_occ = if num_trials > 1 {
        Some(grid.extra_occ.clone())
    } else {
        None
    };

    let mut converged_trials: Vec<ConvergedTrial> = Vec::new();
    let mut best_conv_iters: Option<usize> = None;
    let mut best_partial: Option<((usize, usize), Vec<Option<NetRoute>>, String, usize)> = None;
    let color_pad = (1.8 / RES) as usize;
    let mut fallback_used = false;
    let mut pass = 0usize;
    let max_passes = if num_trials > 1 { num_trials + 1 } else { 1 };

    while pass < max_passes {
        let (trial_idx, full_budget) = if pass < num_trials {
            let elapsed = t_solve_start.elapsed().as_secs_f64();
            let enough_good = converged_trials.len() >= 2
                && converged_trials.iter().map(|c| c.metrics.0).min().unwrap_or(999) <= 90
                && elapsed > 95.0;
            if pass > 0 && !converged_trials.is_empty() && (elapsed > limits.max_secs * 0.72 || enough_good) {
                break;
            }
            (pass, num_trials == 1)
        } else if num_trials > 1 && converged_trials.is_empty() && !fallback_used {
            fallback_used = true;
            let ft = best_partial.as_ref().map(|p| p.3).unwrap_or(0);
            eprintln!(
                "[rroute-portfolio] no fast exploratory trial converged; running full-budget fallback on best partial trial {}",
                ft
            );
            (ft, true)
        } else {
            break;
        };
        let t_trial_start = Instant::now();

        if pass > 0 {
            if let Some(ref bo) = base_occ {
                grid.occ.clone_from(bo);
            }
            if let Some(ref be) = base_extra_occ {
                grid.extra_occ = be.clone();
            }
            grid.hist.fill(0.0);
            routes = base_routes.clone();
            params = base_params.clone();
            dirty_occ_cells.clear();
            dirty_hist_cells.clear();
            if let Some(sess) = gpu_sess.as_mut() {
                let _ = sess.reset_dynamic(grid);
            }
        }

        // Compute fast GPU PathFinder guide corridors (~0.5 s on RTX 5070 Ti)
        let (g_via, g_in2, jitter_seed) = match trial_idx {
            0 => (650u32, 180u32, 2u32),
            1 => (550u32, 220u32, 1u32),
            2 => (750u32, 200u32, 3u32),
            3 => (550u32, 240u32, 4u32),
            _ => (
                450u32 + 50u32 * ((trial_idx as u32) % 3),
                200u32,
                (trial_idx + 1) as u32,
            ),
        };
        let (gpu_guides, gpu_corridors): (
            HashMap<usize, Vec<usize>>,
            HashMap<usize, (usize, usize, usize, usize)>,
        ) = crate::gpu::global()
            .and_then(|eng| {
                eng.guide_corridors_gpu(board, grid, plan, tasks, g_via, g_in2, jitter_seed)
                    .ok()
            })
            .map(|(g, c, ms)| {
                if num_trials > 1 {
                    eprintln!(
                        "[rroute-gpu] trial {} guide corridors (via={}, in2={}, seed={}): {} nets ({} tight bboxes) in {:.1} ms",
                        trial_idx,
                        g_via,
                        g_in2,
                        jitter_seed,
                        g.len(),
                        c.len(),
                        ms
                    );
                } else {
                    eprintln!(
                        "[rroute-gpu] computed {} net guide corridors ({} tight bboxes) in {:.1} ms",
                        g.len(),
                        c.len(),
                        ms
                    );
                }
                (g, c)
            })
            .unwrap_or_default();

        // Precompute padded bounding box (in grid cells) per task as fallback for coarse 4-layer tile coloring
        let task_boxes: Vec<(usize, usize, usize, usize)> = tasks
            .iter()
            .map(|t| {
                if let Some(&cb) = gpu_corridors.get(&t.net_id) {
                    return cb;
                }
                let mut x0 = GW - 1;
                let mut y0 = GH - 1;
                let mut x1 = 0usize;
                let mut y1 = 0usize;
                for cl in &t.clusters {
                    for &pid in &cl.pad_ids {
                        let p = &board.pads[pid];
                        let cx = gx(p.center.x).clamp(0, (GW - 1) as isize) as usize;
                        let cy = gy(p.center.y).clamp(0, (GH - 1) as isize) as usize;
                        x0 = x0.min(cx);
                        y0 = y0.min(cy);
                        x1 = x1.max(cx);
                        y1 = y1.max(cy);
                    }
                    for &(_, pt) in &cl.anchors {
                        let cx = gx(pt.x).clamp(0, (GW - 1) as isize) as usize;
                        let cy = gy(pt.y).clamp(0, (GH - 1) as isize) as usize;
                        x0 = x0.min(cx);
                        y0 = y0.min(cy);
                        x1 = x1.max(cx);
                        y1 = y1.max(cy);
                    }
                }
                if x0 > x1 {
                    (0, 0, GW - 1, GH - 1)
                } else {
                    (
                        x0.saturating_sub(color_pad),
                        y0.saturating_sub(color_pad),
                        (x1 + color_pad).min(GW - 1),
                        (y1 + color_pad).min(GH - 1),
                    )
                }
            })
            .collect();

        // Phase 1: Parallel Batched PathFinder -> Gauss-Seidel tail with fast-fail triage
        let mut pres_factor: f64 = 0.8;
        let mut hist_step: f64 = 0.6;
        let max_iters = if full_budget {
            limits.max_iters
        } else {
            match best_conv_iters {
                Some(bci) => limits.max_iters.min(bci + 10).max(22).min(28),
                None => limits.max_iters.min(28),
            }
        };
        let trial_max_stagnant = if full_budget {
            limits.max_stagnant
        } else {
            limits.max_stagnant.min(10)
        };
        let trial_max_secs = if full_budget {
            (limits.max_secs - t_solve_start.elapsed().as_secs_f64()).max(60.0)
        } else {
            48.0f64.min(limits.max_secs)
        };
        let mut best_shared = usize::MAX;
        let mut stagnant = 0usize;
        let mut best_score = (usize::MAX, usize::MAX);
        let mut no_improve_iters = 0usize;
        let mut converged = false;
        let mut conv_iter = max_iters;
        let mut abort_reason: Option<String> = None;

        for iter in 0..max_iters {
            let mut deadlock_rip_nets: HashSet<usize> = HashSet::new();
            let to_route: Vec<usize> = if iter == 0 {
                let mut list: Vec<usize> = (0..tasks.len()).filter(|i| routes[*i].is_none()).collect();
                if trial_idx == 3 {
                    list.sort_by(|&a, &b| {
                        let na = &board.nets[tasks[a].net_id];
                        let nb = &board.nets[tasks[b].net_id];
                        let pa = plan
                            .overrides
                            .get(&na.id)
                            .and_then(|o| o.priority)
                            .unwrap_or_else(|| role_priority(na.role));
                        let pb = plan
                            .overrides
                            .get(&nb.id)
                            .and_then(|o| o.priority)
                            .unwrap_or_else(|| role_priority(nb.role));
                        pa.cmp(&pb).then_with(|| nb.name.cmp(&na.name))
                    });
                } else {
                    list.sort_by_key(|&i| {
                        let n = &board.nets[tasks[i].net_id];
                        let ov_p = plan
                            .overrides
                            .get(&n.id)
                            .and_then(|o| o.priority)
                            .unwrap_or_else(|| role_priority(n.role));
                        iter0_sort_key(ov_p, n.id, &n.name, bbox_area_cells(task_boxes[i]), trial_idx)
                    });
                }
                list
            } else {
            let mut dirty_nets = BTreeSet::new();
            let mut shared_cells = BTreeSet::new();
            let mut actually_shared_nets: HashSet<usize> = HashSet::new();
            let mut incomplete_cnt = 0usize;
            for (ti, r_opt) in routes.iter().enumerate() {
                if let Some(r) = r_opt {
                    let net = &board.nets[r.net_id];
                    if net.role != NetRole::In2SupplyRail && !net.is_supply_plane {
                        let in2_len = route_in2_mm(r);
                        if in2_len > 7.8 {
                            params[ti].in2_cost_mult *= 1.8;
                            dirty_nets.insert(r.net_id);
                        }
                    }
                    if !r.complete {
                        incomplete_cnt += 1;
                        dirty_nets.insert(r.net_id);
                        for &pid in &net.pad_ids {
                            let p = &board.pads[pid];
                            let cx = gx(p.center.x);
                            let cy = gy(p.center.y);
                            let rad = 24isize;
                            for dy in -rad..=rad {
                                for dx in -rad..=rad {
                                    let nx = cx + dx;
                                    let ny = cy + dy;
                                    if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                                        let li = lidx(p.layer, cidx(nx as usize, ny as usize));
                                        let o = &grid.occ[li];
                                        for k in 0..4 {
                                            if o.nets[k] != 0 {
                                                let bnid = (o.nets[k] - 1) as usize;
                                                if bnid != r.net_id && task_idx_by_net.contains_key(&bnid) {
                                                    dirty_nets.insert(bnid);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    for &li in &r.stamped {
                        if cell_has_real_conflict(grid, li, &diff_pair_partners) {
                            if !locked_diff_nets.contains(&r.net_id) {
                                dirty_nets.insert(r.net_id);
                                actually_shared_nets.insert(r.net_id);
                            }
                            shared_cells.insert(li);
                        }
                    }
                }
            }
            if dirty_nets.is_empty() {
                eprintln!("[rroute] converged cleanly at iteration {iter}");
                converged = true;
                conv_iter = iter;
                if let Some(ref em) = limits.live {
                    em.emit_routes(
                        board,
                        &routes,
                        crate::drc::LiveMeta {
                            stage: format!("trial {}/{} · converged", trial_idx + 1, num_trials),
                            trial: trial_idx + 1,
                            total_trials: num_trials,
                            iter,
                            shared_cells: 0,
                            pres: pres_factor,
                            ..Default::default()
                        },
                        true,
                    );
                }
                break;
            }

            let cur_score = (incomplete_cnt, shared_cells.len());
            if cur_score < best_score {
                best_score = cur_score;
                no_improve_iters = 0;
            } else {
                no_improve_iters += 1;
            }
            let elapsed_s = t_trial_start.elapsed().as_secs_f64();
            if (iter >= 6 && no_improve_iters >= trial_max_stagnant) || elapsed_s > trial_max_secs {
                let why = if elapsed_s > trial_max_secs {
                    format!("time_budget_{:.1}s", elapsed_s)
                } else {
                    format!("stagnant_{}_iters", no_improve_iters)
                };
                eprintln!(
                    "[rroute] fast-fail abort at iter {iter} ({why}): incomplete={incomplete_cnt}, shared={}",
                    shared_cells.len()
                );
                abort_reason = Some(why);
                break;
            }

            let h_mult = if shared_cells.len() <= 64 { 2.0 } else { 1.0 };
            for &li in &shared_cells {
                grid.hist[li] += (hist_step * h_mult) as f32;
                if gpu_sess.is_some() {
                    dirty_hist_cells.push(li);
                }
            }
            if shared_cells.len() < best_shared {
                best_shared = shared_cells.len();
                stagnant = 0;
            } else {
                stagnant += 1;
            }
            if iter >= 12 && stagnant >= 4 && shared_cells.len() <= 64 {
                // Break planar/topological deadlocks by ripping colliding nets simultaneously and decaying local stale history
                stagnant = 0;
                deadlock_rip_nets = actually_shared_nets.clone();
                let mut decayed = HashSet::new();
                for &li in &shared_cells {
                    let c = li % NCELLS;
                    let cx = (c % GW) as isize;
                    let cy = (c / GW) as isize;
                    for &dlay in &[LAYER_F, LAYER_B] {
                        for dy in -14isize..=14 {
                            for dx in -14isize..=14 {
                                let nx = cx + dx;
                                let ny = cy + dy;
                                if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                                    let nli = lidx(dlay, cidx(nx as usize, ny as usize));
                                    if decayed.insert(nli) {
                                        grid.hist[nli] *= 0.25;
                                        if gpu_sess.is_some() {
                                            dirty_hist_cells.push(nli);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                let dirty_roles: HashSet<NetRole> = dirty_nets
                    .iter()
                    .map(|&nid| board.nets[nid].role)
                    .collect();
                for (_ti, r_opt) in routes.iter().enumerate() {
                    if let Some(r) = r_opt {
                        let role = board.nets[r.net_id].role;
                        if role == NetRole::AdcBus && dirty_roles.contains(&role) {
                            dirty_nets.insert(r.net_id);
                        }
                    }
                }
                for &li in &shared_cells {
                    let lay = li / NCELLS;
                    let c = li % NCELLS;
                    let cx = (c % GW) as isize;
                    let cy = (c / GW) as isize;
                    for dy in -6isize..=6 {
                        for dx in -6isize..=6 {
                            let nx = cx + dx;
                            let ny = cy + dy;
                            if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                                let nli = lidx(lay, cidx(nx as usize, ny as usize));
                                let o = &grid.occ[nli];
                                for k in 0..4 {
                                    if o.nets[k] != 0 {
                                        let bnid = (o.nets[k] - 1) as usize;
                                        if task_idx_by_net.contains_key(&bnid) {
                                            dirty_nets.insert(bnid);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if iter >= 2 && dirty_nets.iter().any(|&nid| board.nets[nid].role == NetRole::AdcBus) {
                for t in tasks {
                    if board.nets[t.net_id].role == NetRole::AdcBus {
                        dirty_nets.insert(t.net_id);
                    }
                }
            }
            if iter == 1 || iter % 5 == 0 || shared_cells.len() < 40 {
                eprintln!(
                    "[rroute] iter {iter}: shared_cells={}, dirty_nets={}, pres={:.2}",
                    shared_cells.len(),
                    dirty_nets.len(),
                    pres_factor
                );
            }
            let mut list: Vec<usize> = dirty_nets
                .into_iter()
                .filter(|nid| !locked_diff_nets.contains(nid))
                .filter_map(|nid| task_idx_by_net.get(&nid).copied())
                .collect();
            if iter % 3 == 0 {
                list.sort_by_key(|&ti| phase0_key(&board.nets[tasks[ti].net_id]));
            } else if iter % 3 == 1 {
                list.sort_by_key(|&ti| {
                    let n = &board.nets[tasks[ti].net_id];
                    (std::cmp::Reverse(role_priority(n.role)), n.name.clone())
                });
            } else {
                list.sort_by_key(|&ti| {
                    let n = &board.nets[tasks[ti].net_id];
                    if n.role == NetRole::AdcBus {
                        phase0_key(n)
                    } else {
                        let k = phase0_key(n);
                        (k.0, -k.1, k.2)
                    }
                });
            }
            list
        };

        let mut parallel_list = Vec::with_capacity(to_route.len());
        let mut ground_list = Vec::new();
        let mut planar_seq_list = Vec::new();
        for ti in to_route {
            let role = board.nets[tasks[ti].net_id].role;
            if iter >= 1
                && role == NetRole::GroundPlane
                && routes[ti].as_ref().map_or(false, |r| !r.ground_subs.is_empty())
            {
                ground_list.push(ti);
            } else if matches!(
                role,
                NetRole::AdcBus | NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair
            ) {
                planar_seq_list.push(ti);
            } else {
                parallel_list.push(ti);
            }
        }

        if !planar_seq_list.is_empty() {
            let t_pl = Instant::now();
            planar_seq_list.sort_by_key(|&ti| {
                let n = &board.nets[tasks[ti].net_id];
                let k = phase0_key(n);
                if iter % 4 == 3 && deadlock_rip_nets.is_empty() && n.role != NetRole::AdcBus {
                    (k.0, -k.1, k.2)
                } else {
                    k
                }
            });
            if !deadlock_rip_nets.is_empty() {
                for &ti in &planar_seq_list {
                    if board.nets[tasks[ti].net_id].role == NetRole::AdcBus
                        || deadlock_rip_nets.contains(&tasks[ti].net_id)
                    {
                        if let Some(old) = routes[ti].take() {
                            if gpu_sess.is_some() {
                                dirty_occ_cells.extend_from_slice(&old.stamped);
                            }
                            rip_up_route(grid, &old);
                        }
                    }
                }
            }
            for ti in planar_seq_list {
                if let Some(old) = routes[ti].take() {
                    if gpu_sess.is_some() {
                        dirty_occ_cells.extend_from_slice(&old.stamped);
                    }
                    rip_up_route(grid, &old);
                }
                let task = &tasks[ti];
                let usb_hug = if Some(task.net_id) == dp_id {
                    dm_id
                        .and_then(|id| task_idx_by_net.get(&id).copied())
                        .and_then(|dti| routes[dti].as_ref())
                        .map(usb_hug_cells)
                } else {
                    None
                };
                let cb = if iter <= 1 { gpu_corridors.get(&task.net_id).copied() } else { None };
                let r = route_single_task_guided(
                    board,
                    grid,
                    plan,
                    &mut scratch,
                    task,
                    pres_factor,
                    params[ti].in2_cost_mult as f64,
                    usb_hug.as_deref(),
                    cb,
                    None,
                    static_fast_ref,
                );
                if gpu_sess.is_some() {
                    dirty_occ_cells.extend_from_slice(&r.stamped);
                }
                stamp_route(grid, &r);
                routes[ti] = Some(r);
            }
            cpu_planar_s += t_pl.elapsed().as_secs_f64();
        }

        if !ground_list.is_empty() {
            let t_gnd = Instant::now();
            for ti in ground_list {
                if let Some(prev) = routes[ti].take() {
                    let (_, dl_ok) = refresh_gpu_cong(
                        &mut gpu_sess,
                        grid,
                        &mut dirty_occ_cells,
                        &mut dirty_hist_cells,
                        pres_factor,
                        true,
                        &mut host_cong,
                        &mut gpu_sync_s,
                    );
                    if gpu_sess.is_some() {
                        dirty_occ_cells.extend_from_slice(&prev.stamped);
                    }
                    let r = reroute_dirty_ground_taps(
                        board,
                        grid,
                        plan,
                        &mut scratch,
                        &tasks[ti],
                        prev,
                        pres_factor,
                        params[ti].in2_cost_mult as f64,
                        if dl_ok { Some(&host_cong) } else { None },
                        static_fast_ref,
                    );
                    if gpu_sess.is_some() {
                        dirty_occ_cells.extend_from_slice(&r.stamped);
                    }
                    routes[ti] = Some(r);
                }
            }
            cpu_ground_s += t_gnd.elapsed().as_secs_f64();
        }

        if parallel_list.len() >= 4 && iter <= 11 {
            // Coarse 60x60 cells (3.0x3.0 mm) 4-layer tile bitmask coloring -> 4*45*6 = 1080 bits = [u64; 17]
            const TILE_W: usize = 60;
            const TX: usize = (GW + TILE_W - 1) / TILE_W;
            const TY: usize = (GH + TILE_W - 1) / TILE_W;
            const PLANE_TILES: usize = TX * TY;
            let set_tile = |mask: &mut [u64; 17], lay: usize, ix: usize, iy: usize| {
                let tx = (ix / TILE_W).min(TX - 1);
                let ty = (iy / TILE_W).min(TY - 1);
                let bit = lay * PLANE_TILES + ty * TX + tx;
                mask[bit >> 6] |= 1u64 << (bit & 63);
            };
            let task_tile_mask = |ti: usize| -> [u64; 17] {
                let mut m = [0u64; 17];
                let nid = tasks[ti].net_id;
                if let Some(ref r) = routes[ti] {
                    for &li in r.stamped.iter().step_by(4) {
                        let lay = li / NCELLS;
                        let c = li % NCELLS;
                        set_tile(&mut m, lay, c % GW, c / GW);
                    }
                    for &(vx, vy) in &r.vias {
                        for l in 0..4 {
                            set_tile(&mut m, l, vx, vy);
                        }
                    }
                    return m;
                }
                let net = &board.nets[nid];
                let l_ok = allowed_layers_for_net(plan, net.role, nid, &net.name);
                if let Some(cells) = gpu_guides.get(&nid) {
                    for &c in cells.iter().step_by(4) {
                        let ix = c % GW;
                        let iy = c / GW;
                        for l in 0..4 {
                            if l_ok[l] {
                                set_tile(&mut m, l, ix, iy);
                            }
                        }
                    }
                } else {
                    let b = task_boxes[ti];
                    let tx0 = b.0 / TILE_W;
                    let ty0 = b.1 / TILE_W;
                    let tx1 = b.2 / TILE_W;
                    let ty1 = b.3 / TILE_W;
                    for l in 0..4 {
                        if !l_ok[l] { continue; }
                        for ty in ty0..=ty1 {
                            for tx in tx0..=tx1 {
                                let bit = l * PLANE_TILES + ty * TX + tx;
                                m[bit >> 6] |= 1u64 << (bit & 63);
                            }
                        }
                    }
                }
                m
            };

            let mut color_batches: Vec<([u64; 17], Vec<usize>)> = Vec::new();
            for &ti in &parallel_list {
                let tm = task_tile_mask(ti);
                let is_dp = Some(tasks[ti].net_id) == dp_id;
                let mut placed = false;
                if !is_dp {
                    for (acc, idxs) in &mut color_batches {
                        if !(0..17).any(|w| (acc[w] & tm[w]) != 0) {
                            for w in 0..17 {
                                acc[w] |= tm[w];
                            }
                            idxs.push(ti);
                            placed = true;
                            break;
                        }
                    }
                }
                if !placed {
                    color_batches.push((tm, vec![ti]));
                }
            }

            if !deadlock_rip_nets.is_empty() {
                for &ti in &parallel_list {
                    if deadlock_rip_nets.contains(&tasks[ti].net_id) {
                        if let Some(old) = routes[ti].take() {
                            if gpu_sess.is_some() {
                                dirty_occ_cells.extend_from_slice(&old.stamped);
                            }
                            rip_up_route(grid, &old);
                        }
                    }
                }
                if (iter / 4) % 2 == 1 {
                    color_batches.reverse();
                }
            }

            for (_acc, batch) in color_batches {
                for &ti in &batch {
                    if let Some(old) = routes[ti].take() {
                        if gpu_sess.is_some() {
                            dirty_occ_cells.extend_from_slice(&old.stamped);
                        }
                        rip_up_route(grid, &old);
                    }
                }

                let (_sync_ok, dl_ok) = refresh_gpu_cong(
                    &mut gpu_sess,
                    grid,
                    &mut dirty_occ_cells,
                    &mut dirty_hist_cells,
                    pres_factor,
                    true,
                    &mut host_cong,
                    &mut gpu_sync_s,
                );

                let hc_ref = if dl_ok { Some(&host_cong) } else { None };
                let route_cpu_with_hc = |ti: usize, hc: Option<&HostCongestion>| -> (usize, NetRoute, f64) {
                    let t_net = Instant::now();
                    let r = TLS_SCRATCH.with(|cell| {
                        let mut loc_scratch = cell.borrow_mut();
                        let task = &tasks[ti];
                        let usb_hug = if Some(task.net_id) == dp_id {
                            dm_id
                                .and_then(|id| task_idx_by_net.get(&id).copied())
                                .and_then(|dti| routes[dti].as_ref())
                                .map(usb_hug_cells)
                        } else {
                            None
                        };
                        let hug_slice: Option<&[usize]> = if let Some(ref uh) = usb_hug {
                            Some(uh.as_slice())
                        } else if iter <= 2
                            && matches!(
                                board.nets[task.net_id].role,
                                NetRole::DigitalSlow | NetRole::PowerLocal | NetRole::DigitalFast
                            )
                        {
                            gpu_guides.get(&task.net_id).map(|v| v.as_slice())
                        } else {
                            None
                        };
                        let cb = if iter <= 1 { gpu_corridors.get(&task.net_id).copied() } else { None };
                        route_single_task_guided(
                            board,
                            grid,
                            plan,
                            &mut loc_scratch,
                            task,
                            pres_factor,
                            params[ti].in2_cost_mult as f64,
                            hug_slice,
                            cb,
                            hc,
                            static_fast_ref,
                        )
                    });
                    (ti, r, t_net.elapsed().as_secs_f64() * 1000.0)
                };

                let t_c = Instant::now();
                let cpu_res: Vec<(usize, NetRoute, f64)> = batch
                    .par_iter()
                    .map(|&ti| route_cpu_with_hc(ti, hc_ref))
                    .collect();
                cpu_par_s += t_c.elapsed().as_secs_f64();
                let mut batch_res: Vec<(usize, NetRoute)> = Vec::with_capacity(batch.len());
                for (ti, r, ms) in cpu_res {
                    cpu_net_ms[ti] += ms;
                    batch_res.push((ti, r));
                }

                // Stamp immediately; on rare parallel batch overlap, resolve sequentially right now (never defer unstamped)
                let mut batch_seen: HashSet<usize> = HashSet::new();
                for (ti, r) in batch_res {
                    let collides_in_batch = !batch_seen.is_empty()
                        && r.stamped.iter().any(|li| batch_seen.contains(li));
                    if collides_in_batch {
                        in_batch_coll += 1;
                        let t_c = Instant::now();
                        let task = &tasks[ti];
                        let hug_slice = if iter <= 2
                            && matches!(
                                board.nets[task.net_id].role,
                                NetRole::DigitalSlow | NetRole::PowerLocal | NetRole::DigitalFast
                            )
                        {
                            gpu_guides.get(&task.net_id).map(|v| v.as_slice())
                        } else {
                            None
                        };
                        let cb = if iter <= 1 { gpu_corridors.get(&task.net_id).copied() } else { None };
                        let r2 = route_single_task_guided(
                            board,
                            grid,
                            plan,
                            &mut scratch,
                            task,
                            pres_factor,
                            params[ti].in2_cost_mult as f64,
                            hug_slice,
                            cb,
                            None,
                            static_fast_ref,
                        );
                        cpu_par_s += t_c.elapsed().as_secs_f64();
                        batch_seen.extend(r2.stamped.iter().copied());
                        if gpu_sess.is_some() {
                            dirty_occ_cells.extend_from_slice(&r2.stamped);
                        }
                        stamp_route(grid, &r2);
                        routes[ti] = Some(r2);
                    } else {
                        batch_seen.extend(r.stamped.iter().copied());
                        if gpu_sess.is_some() {
                            dirty_occ_cells.extend_from_slice(&r.stamped);
                        }
                        stamp_route(grid, &r);
                        routes[ti] = Some(r);
                    }
                }
            }
        } else {
            let t_tl = Instant::now();
            if !deadlock_rip_nets.is_empty() {
                for &ti in &parallel_list {
                    if deadlock_rip_nets.contains(&tasks[ti].net_id) {
                        if let Some(old) = routes[ti].take() {
                            if gpu_sess.is_some() {
                                dirty_occ_cells.extend_from_slice(&old.stamped);
                            }
                            rip_up_route(grid, &old);
                        }
                    }
                }
                if (iter / 4) % 2 == 1 {
                    parallel_list.reverse();
                }
            }
            // Sequential Gauss-Seidel tail convergence
            for ti in parallel_list {
                if let Some(old) = routes[ti].take() {
                    if gpu_sess.is_some() {
                        dirty_occ_cells.extend_from_slice(&old.stamped);
                    }
                    rip_up_route(grid, &old);
                }
                let task = &tasks[ti];
                let usb_hug = if Some(task.net_id) == dp_id {
                    dm_id
                        .and_then(|id| task_idx_by_net.get(&id).copied())
                        .and_then(|dti| routes[dti].as_ref())
                        .map(usb_hug_cells)
                } else {
                    None
                };
                let hug_slice: Option<&[usize]> = if let Some(ref uh) = usb_hug {
                    Some(uh.as_slice())
                } else if iter <= 1
                    && matches!(
                        board.nets[task.net_id].role,
                        NetRole::DigitalSlow | NetRole::PowerLocal | NetRole::DigitalFast
                    )
                {
                    gpu_guides.get(&task.net_id).map(|v| v.as_slice())
                } else {
                    None
                };
                let (_, dl_ok) = refresh_gpu_cong(
                    &mut gpu_sess,
                    grid,
                    &mut dirty_occ_cells,
                    &mut dirty_hist_cells,
                    pres_factor,
                    true,
                    &mut host_cong,
                    &mut gpu_sync_s,
                );
                let cb = None;
                let r = route_single_task_guided(
                    board,
                    grid,
                    plan,
                    &mut scratch,
                    task,
                    pres_factor,
                    params[ti].in2_cost_mult as f64,
                    hug_slice,
                    cb,
                    if dl_ok { Some(&host_cong) } else { None },
                    static_fast_ref,
                );
                if gpu_sess.is_some() {
                    dirty_occ_cells.extend_from_slice(&r.stamped);
                }
                stamp_route(grid, &r);
                routes[ti] = Some(r);
            }
            cpu_tail_s += t_tl.elapsed().as_secs_f64();
        }

        if iter == 0 {
            let inc_idx: Vec<usize> = routes
                .iter()
                .enumerate()
                .filter_map(|(ti, ro)| ro.as_ref().filter(|r| !r.complete).map(|_| ti))
                .collect();
            let inc: Vec<&str> = inc_idx
                .iter()
                .map(|&ti| board.net_name(tasks[ti].net_id))
                .collect();
            let sh = routes
                .iter()
                .flatten()
                .flat_map(|r| r.stamped.iter())
                .filter(|&&li| grid.is_shared(li))
                .count();
            eprintln!("[rroute] iter 0 done: shared_occ_hits={sh}, incomplete={:?}", inc);
            if !inc_idx.is_empty() {
                let hard_trap = inc_idx.iter().any(|&ti| !route_single_task_alone(board, grid, plan, &tasks[ti]).complete);
                if hard_trap {
                    eprintln!("[rroute] fast-fail abort at iter 0: HARD_TRAP detected by Alone Test");
                    abort_reason = Some("iter0_hard_trap".to_string());
                    break;
                }
            }
        }

        if let Some(ref em) = limits.live {
            let shared_cnt = routes
                .iter()
                .flatten()
                .flat_map(|r| r.stamped.iter())
                .filter(|&&li| cell_has_real_conflict(grid, li, &diff_pair_partners))
                .count();
            em.emit_routes(
                board,
                &routes,
                crate::drc::LiveMeta {
                    stage: format!("trial {}/{} · iter {}", trial_idx + 1, num_trials, iter),
                    trial: trial_idx + 1,
                    total_trials: num_trials,
                    iter,
                    shared_cells: shared_cnt,
                    pres: pres_factor,
                    ..Default::default()
                },
                iter == 0,
            );
        }
        pres_factor = (pres_factor * 1.28).min(120.0);
        hist_step = (hist_step * 1.12).min(16.0);
        } // end for iter in 0..max_iters

        if converged {
            let raw_m = count_route_metrics(board, tasks, &routes);
            best_conv_iters = Some(best_conv_iters.map_or(conv_iter, |b| b.min(conv_iter)));
            if num_trials > 1 {
                eprintln!(
                    "[rroute-portfolio] trial {} converged at iter {}: raw sig_vias={}, hops(<=3mm)={}, total_vias={}",
                    trial_idx, conv_iter, raw_m.0, raw_m.1, raw_m.2
                );
            }
            converged_trials.push(ConvergedTrial {
                metrics: raw_m,
                conv_iter,
                trial_idx,
                routes: routes.clone(),
                params: params.clone(),
            });
        } else if converged_trials.is_empty() {
            let reason = abort_reason.unwrap_or_else(|| format!("max_iters_{max_iters}"));
            let replace = best_partial.as_ref().map_or(true, |(bs, _, _, _)| best_score < *bs);
            if replace {
                best_partial = Some((best_score, routes.clone(), reason, trial_idx));
            }
        }
        pass += 1;
    } // end while pass < max_passes

    let mut top_slow: Vec<(f64, &str)> = cpu_net_ms
        .iter()
        .enumerate()
        .filter(|(_, ms)| **ms > 1.0)
        .map(|(ti, &ms)| (ms, board.net_name(tasks[ti].net_id)))
        .collect();
    top_slow.sort_by(|a, b| b.0.total_cmp(&a.0));
    top_slow.truncate(5);
    let top_str: Vec<String> = top_slow
        .iter()
        .map(|(ms, nm)| format!("{nm}:{ms:.0}ms"))
        .collect();

    if !converged_trials.is_empty() {
        converged_trials.sort_by(|a, b| {
            a.metrics
                .cmp(&b.metrics)
                .then_with(|| a.conv_iter.cmp(&b.conv_iter))
                .then_with(|| a.trial_idx.cmp(&b.trial_idx))
        });
        let polish_k = if num_trials <= 1 {
            1
        } else {
            converged_trials.len().min(2)
        };
        let best_raw_sig = converged_trials[0].metrics.0;
        let mut best_polished: Option<((bool, usize, usize, usize, usize, i64), usize, Vec<Option<NetRoute>>, crate::backend::PourReport)> = None;
        let single_fast_path = num_trials == 1 && polish_k == 1;

        for (pi, cand) in converged_trials.into_iter().take(polish_k).enumerate() {
            if pi > 0 && cand.metrics.0 > best_raw_sig + 10 {
                eprintln!(
                    "[rroute-portfolio] skipping polish for rank #{} trial={} (raw sig_vias={} > best {}+10)",
                    pi + 1,
                    cand.trial_idx,
                    cand.metrics.0,
                    best_raw_sig
                );
                continue;
            }
            let mut cand_routes = cand.routes;
            if !single_fast_path {
                restore_grid_from_routes(grid, &cand_routes);
            }
            minimize_vias_post_converge(
                board,
                grid,
                plan,
                &mut scratch,
                tasks,
                &cand.params,
                &mut cand_routes,
                &locked_diff_nets,
                &diff_pair_partners,
                static_fast_ref,
            );
            let t_bp = Instant::now();
            let rolled_back = pack_parallel_bundles(
                board,
                grid,
                plan,
                &mut scratch,
                tasks,
                &cand.params,
                &mut cand_routes,
                &locked_diff_nets,
                &diff_pair_partners,
                static_fast_ref,
            );
            bundle_pack_s += t_bp.elapsed().as_secs_f64();
            consolidate_supply_vias_post_converge(
                board,
                grid,
                plan,
                &mut scratch,
                tasks,
                &cand.params,
                &mut cand_routes,
                &locked_diff_nets,
                &diff_pair_partners,
                static_fast_ref,
                &backend,
            );
            let pour_rep = backend.check_pour_connectivity(board, grid);
            let m = count_route_metrics(board, tasks, &cand_routes);
            if let Some(ref em) = limits.live {
                em.emit_routes(
                    board,
                    &cand_routes,
                    crate::drc::LiveMeta {
                        stage: format!("polish #{}/{} (trial {})", pi + 1, polish_k, cand.trial_idx + 1),
                        trial: cand.trial_idx + 1,
                        total_trials: num_trials,
                        sig_vias: m.0,
                        total_vias: m.2,
                        ..Default::default()
                    },
                    true,
                );
            }
            let rank_key = (!pour_rep.ok, m.0, m.1, m.2, rolled_back, m.3);
            if num_trials > 1 {
                eprintln!(
                    "[rroute-portfolio] polished rank #{} trial={}: sig_vias={}, hops(<=3mm)={}, total_vias={}, rolled_back={}, pour_ok={}",
                    pi + 1, cand.trial_idx, m.0, m.1, m.2, rolled_back, pour_rep.ok
                );
            }
            let take = best_polished.as_ref().map_or(true, |bp| rank_key < bp.0);
            if take {
                best_polished = Some((rank_key, cand.trial_idx, cand_routes, pour_rep));
            }
        }

        let (winner_key, winner_trial, winner_routes, pour_rep) = best_polished.unwrap();
        if !single_fast_path {
            restore_grid_from_routes(grid, &winner_routes);
        }
        routes = winner_routes;
        if num_trials > 1 {
            eprintln!(
                "[rroute-portfolio] winner trial={} of {} -> sig_vias={}, total_vias={}, short_hops(<=3mm)={}, rolled_back={}, pour_ok={}",
                winner_trial, num_trials, winner_key.1, winner_key.3, winner_key.2, winner_key.4, pour_rep.ok
            );
        }
        eprintln!(
            "[rroute] solver breakdown: gpu_sync={:.3}s, cpu_par={:.3}s (in_batch_coll={}), cpu_planar={:.3}s, cpu_ground={:.3}s, cpu_tail={:.3}s, bundle_pack={:.3}s, top_cpu=[{}]",
            gpu_sync_s, cpu_par_s, in_batch_coll, cpu_planar_s, cpu_ground_s, cpu_tail_s, bundle_pack_s, top_str.join(", ")
        );
        eprintln!(
            "[rroute] pour check: B_+3V3_DIG_components={}, F_+1V1_CORE_components={}, ok={}",
            pour_rep.b_3v3_components, pour_rep.f_1v1_components, pour_rep.ok
        );
        if let Some(sdir) = &limits.stuck_dir {
            let _ = std::fs::remove_file(sdir.join("stuck_report.json"));
        }
        (routes.into_iter().flatten().collect(), None)
    } else {
        let (_, partial_routes, reason, _) = best_partial.unwrap_or_else(|| {
            ((usize::MAX, usize::MAX), routes.clone(), format!("max_iters_{}", limits.max_iters), 0)
        });
        if num_trials > 1 {
            restore_grid_from_routes(grid, &partial_routes);
        }
        routes = partial_routes;
        let pour_rep = backend.check_pour_connectivity(board, grid);
        eprintln!(
            "[rroute] solver breakdown: gpu_sync={:.3}s, cpu_par={:.3}s (in_batch_coll={}), cpu_planar={:.3}s, cpu_ground={:.3}s, cpu_tail={:.3}s, bundle_pack={:.3}s, top_cpu=[{}]",
            gpu_sync_s, cpu_par_s, in_batch_coll, cpu_planar_s, cpu_ground_s, cpu_tail_s, bundle_pack_s, top_str.join(", ")
        );
        eprintln!(
            "[rroute] pour check: B_+3V3_DIG_components={}, F_+1V1_CORE_components={}, ok={}",
            pour_rep.b_3v3_components, pour_rep.f_1v1_components, pour_rep.ok
        );
        let stuck_report = Some(diagnose_stuck(
            board,
            grid,
            plan,
            tasks,
            &routes,
            pour_rep,
            &reason,
            t_solve_start.elapsed().as_secs_f64() * 1000.0,
            limits.stuck_dir.as_deref(),
        ));
        (routes.into_iter().flatten().collect(), stuck_report)
    }
}

#[cfg(test)]
mod tests {
    use super::{bbox_area_cells, count_short_via_hops, iter0_sort_key, mix_trial_tiebreak};

    #[test]
    fn test_count_short_via_hops() {
        // RES = 0.05 mm: 20 cells = 1.00 mm, 61 cells = 3.05 mm
        let vias = vec![(0, 0), (20, 0), (0, 61)];
        assert_eq!(count_short_via_hops(&vias, 3.0), 1);
        assert_eq!(count_short_via_hops(&vias, 1.0), 1);
        assert_eq!(count_short_via_hops(&vias, 0.99), 0);
        // 30-40-50 triangle: (0,0), (30,0)=1.5mm, (0,40)=2.0mm, hyp=2.5mm -> all 3 pairs <= 3.0mm
        let tri = vec![(0, 0), (30, 0), (0, 40)];
        assert_eq!(count_short_via_hops(&tri, 3.0), 3);
        assert_eq!(count_short_via_hops(&tri, 2.0), 2);
    }

    #[test]
    fn test_iter0_sort_key_deterministic_trials() {
        assert_eq!(bbox_area_cells((10, 20, 14, 29)), 50);
        // Trials 0, 1, 2 put compact bbox first within same priority
        for t in [0, 1, 2] {
            let ka = iter0_sort_key(5, 1, "NET_A", 50, t);
            let kb = iter0_sort_key(5, 2, "NET_B", 10, t);
            assert!(kb < ka);
        }
        // Trial 4+ mixes deterministically per net & trial
        assert_eq!(mix_trial_tiebreak(7, 4), mix_trial_tiebreak(7, 4));
        assert_ne!(mix_trial_tiebreak(7, 4), mix_trial_tiebreak(7, 5));
    }
}
