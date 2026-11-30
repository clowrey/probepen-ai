use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::geom::{dist, seg_seg_dist, BBox, Pt, SpatialGrid};
use crate::grid::{cidx, gx, gy, lidx, wx, wy, FLG_XTAL_F, GH, GW};
use crate::model::{usb_diff_pair_spec, ArcSeg, BoardModel, DiffPairSpec, Pad, Seg, LAYER_F};
use crate::tidy::ClearEnv;

#[derive(Debug, Clone)]
pub struct DiffPairResult {
    pub spec: DiffPairSpec,
    pub routes_by_net: HashMap<usize, (Vec<Seg>, Vec<ArcSeg>)>,
}

#[derive(Clone, Copy)]
struct HeapItem {
    f: f32,
    li: usize,
}

impl PartialEq for HeapItem {
    fn eq(&self, o: &Self) -> bool {
        self.f == o.f && self.li == o.li
    }
}
impl Eq for HeapItem {}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for HeapItem {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal)
    }
}

#[inline]
fn r4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

#[inline]
fn r4p(p: Pt) -> Pt {
    Pt::new(r4(p.x), r4(p.y))
}

/// Environment wrapper adding board-edge and XTAL-keepout checks on top of ClearEnv.
struct PairEnv<'a> {
    grid: &'a crate::grid::RoutingGrid,
    clear_env: ClearEnv<'a>,
    obs_segs: Vec<Option<Seg>>,
    obs_grid: [SpatialGrid; 4],
    obs_circles: Vec<(usize, Pt, f64)>,
}

impl<'a> PairEnv<'a> {
    fn new(board: &'a BoardModel, grid: &'a crate::grid::RoutingGrid) -> Self {
        let clear_env = ClearEnv::new(board, &board.fixed_vias);
        let mut obs_grid = [
            SpatialGrid::new(1.0),
            SpatialGrid::new(1.0),
            SpatialGrid::new(1.0),
            SpatialGrid::new(1.0),
        ];
        let mut obs_segs = Vec::with_capacity(board.fixed_segs.len() + 64);
        for s in &board.fixed_segs {
            let id = obs_segs.len();
            obs_grid[s.layer].insert(id, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5 + 0.05));
            obs_segs.push(Some(s.clone()));
        }
        Self {
            grid,
            clear_env,
            obs_segs,
            obs_grid,
            obs_circles: Vec::new(),
        }
    }

    fn add_obs_circle(&mut self, net_id: usize, center: Pt, min_edge_dist: f64) {
        self.obs_circles.push((net_id, center, min_edge_dist));
    }

    fn add_obs_seg(&mut self, s: &Seg) {
        let id = self.obs_segs.len();
        self.obs_grid[s.layer].insert(id, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5 + 0.05));
        self.obs_segs.push(Some(s.clone()));
    }

    fn add_obs_arc(&mut self, arc: &ArcSeg) {
        for cw in arc.to_chords(0.06).windows(2) {
            self.add_obs_seg(&Seg {
                net_id: arc.net_id,
                layer: arc.layer,
                width: arc.width,
                a: cw[0],
                b: cw[1],
                fixed: false,
            });
        }
    }

    fn seg_clear(&self, net_id: usize, a: Pt, b: Pt, w: f64) -> bool {
        let hw = w * 0.5;
        for &(cid_net, cpt, min_edge_dist) in &self.obs_circles {
            if cid_net != net_id && seg_seg_dist(a, b, cpt, cpt) < min_edge_dist + hw {
                return false;
            }
        }
        if !self
            .clear_env
            .seg_clear(net_id, LAYER_F, a, b, w, &self.obs_segs, &self.obs_grid)
        {
            return false;
        }
        let len = dist(a, b);
        let steps = (len / 0.04).ceil().max(1.0) as usize;
        for k in 0..=steps {
            let t = (k as f64) / (steps as f64);
            let x = a.x + (b.x - a.x) * t;
            let y = a.y + (b.y - a.y) * t;
            let ix = gx(x);
            let iy = gy(y);
            if ix < 0 || ix >= GW as isize || iy < 0 || iy >= GH as isize {
                return false;
            }
            let c = cidx(ix as usize, iy as usize);
            if (self.grid.edge_dist[c] as f64) < 0.315 + hw {
                return false;
            }
            let fl = self.grid.flags[lidx(LAYER_F, c)];
            // ClearEnv::seg_clear checks no_track_areas, reg_zones, mcu_core_polys, b3v3_spokes,
            // and nose using exact continuous distance; only apply FLG_XTAL_F here.
            if (fl & FLG_XTAL_F) != 0 {
                return false;
            }
        }
        true
    }

    fn arc_clear(&self, arc: &ArcSeg) -> bool {
        arc.to_chords(0.06)
            .windows(2)
            .all(|cw| self.seg_clear(arc.net_id, cw[0], cw[1], arc.width))
    }

    /// Check that a straight coupled centerline segment `a -> b` (with normal offset `hp` to DP/DM)
    /// keeps both traces clear of all foreign obstacles and the board edge/keepouts.
    fn coupled_seg_clear(&self, dp_net: usize, dm_net: usize, a: Pt, b: Pt, w: f64, hp: f64) -> bool {
        let l = dist(a, b);
        if l < 1e-6 {
            return true;
        }
        let tx = (b.x - a.x) / l;
        let ty = (b.y - a.y) / l;
        let nx = -ty;
        let ny = tx;
        let a_dp = Pt::new(a.x - nx * hp, a.y - ny * hp);
        let b_dp = Pt::new(b.x - nx * hp, b.y - ny * hp);
        let a_dm = Pt::new(a.x + nx * hp, a.y + ny * hp);
        let b_dm = Pt::new(b.x + nx * hp, b.y + ny * hp);
        self.seg_clear(dp_net, a_dp, b_dp, w) && self.seg_clear(dm_net, a_dm, b_dm, w)
    }
}

fn find_pad<'a>(board: &'a BoardModel, net_id: usize, ref_name: &str, pad_num: &str) -> Option<&'a Pad> {
    board.nets[net_id]
        .pad_ids
        .iter()
        .map(|&pid| &board.pads[pid])
        .find(|p| p.ref_name == ref_name && p.pad_num == pad_num)
}

fn route_has_intra_pair_clearance(
    dp_segs: &[Seg],
    dp_arcs: &[ArcSeg],
    dm_segs: &[Seg],
    dm_arcs: &[ArcSeg],
    min_center_dist: f64,
) -> bool {
    let to_edges = |segs: &[Seg], arcs: &[ArcSeg]| -> Vec<(Pt, Pt)> {
        let mut out = Vec::with_capacity(segs.len() + arcs.len() * 6);
        for s in segs {
            out.push((s.a, s.b));
        }
        for a in arcs {
            for cw in a.to_chords(0.06).windows(2) {
                out.push((cw[0], cw[1]));
            }
        }
        out
    };
    let ed_dp = to_edges(dp_segs, dp_arcs);
    let ed_dm = to_edges(dm_segs, dm_arcs);
    for &(a, b) in &ed_dp {
        for &(c, d) in &ed_dm {
            let sd = seg_seg_dist(a, b, c, d);
            if sd < min_center_dist {
                return false;
            }
        }
    }
    true
}

/// Centerline 8-connected A* on `LAYER_F` inside a generous USB corridor bbox,
/// requiring both offset tracks (`P - hp*n` for DP, `P + hp*n` for DM) to clear all obstacles.
fn astar_coupled_centerline(
    env: &PairEnv,
    dp_net: usize,
    dm_net: usize,
    start_w: Pt,
    start_dir: (f64, f64),
    goal_w: Pt,
    goal_dir: (f64, f64),
    w: f64,
    hp: f64,
) -> Option<Vec<Pt>> {
    const DIRS: [(isize, isize, f64, f64, f32); 8] = [
        (1, 0, 0.0, 1.0, 1.0),
        (1, 1, -std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, std::f32::consts::SQRT_2),
        (0, 1, -1.0, 0.0, 1.0),
        (-1, 1, -std::f64::consts::FRAC_1_SQRT_2, -std::f64::consts::FRAC_1_SQRT_2, std::f32::consts::SQRT_2),
        (-1, 0, 0.0, -1.0, 1.0),
        (-1, -1, std::f64::consts::FRAC_1_SQRT_2, -std::f64::consts::FRAC_1_SQRT_2, std::f32::consts::SQRT_2),
        (0, -1, 1.0, 0.0, 1.0),
        (1, -1, std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, std::f32::consts::SQRT_2),
    ];

    let x0 = (start_w.x.min(goal_w.x) - 3.5).max(90.0);
    let x1 = (start_w.x.max(goal_w.x) + 3.5).min(wx(GW - 1) - 3.5);
    let y0 = (start_w.y.min(goal_w.y) - 4.0).max(-8.6);
    let y1 = (start_w.y.max(goal_w.y) + 4.0).min(5.0);

    let bx0 = gx(x0).clamp(0, (GW - 1) as isize) as usize;
    let bx1 = gx(x1).clamp(0, (GW - 1) as isize) as usize;
    let by0 = gy(y0).clamp(0, (GH - 1) as isize) as usize;
    let by1 = gy(y1).clamp(0, (GH - 1) as isize) as usize;

    let sx = gx(start_w.x).clamp(bx0 as isize, bx1 as isize) as usize;
    let sy = gy(start_w.y).clamp(by0 as isize, by1 as isize) as usize;
    let tx = gx(goal_w.x).clamp(bx0 as isize, bx1 as isize) as usize;
    let ty = gy(goal_w.y).clamp(by0 as isize, by1 as isize) as usize;

    let bw = bx1 - bx0 + 1;
    let bh = by1 - by0 + 1;
    let n_nodes = bw * bh * 8;
    let mut g_score = vec![f32::INFINITY; n_nodes];
    let mut closed = vec![false; n_nodes];
    let mut parent = vec![u32::MAX; n_nodes];

    let n_cells = bw * bh;
    let mut pt_ok: Vec<i8> = vec![-1; n_cells * 8];
    let mut cell_clear = |ix: usize, iy: usize, d_idx: usize| -> bool {
        let lx = ix - bx0;
        let ly = iy - by0;
        let slot = (ly * bw + lx) * 8 + d_idx;
        let cached = pt_ok[slot];
        if cached >= 0 {
            return cached == 1;
        }
        let cx = wx(ix);
        let cy = wy(iy);
        let (_, _, nx, ny, _) = DIRS[d_idx];
        let p_dp = Pt::new(cx - nx * hp, cy - ny * hp);
        let p_dm = Pt::new(cx + nx * hp, cy + ny * hp);
        let ok = env.seg_clear(dp_net, p_dp, p_dp, w) && env.seg_clear(dm_net, p_dm, p_dm, w);
        pt_ok[slot] = if ok { 1 } else { 0 };
        ok
    };

    let idx_of = |ix: usize, iy: usize, d: usize| -> usize { ((iy - by0) * bw + (ix - bx0)) * 8 + d };
    let h_est = |ix: usize, iy: usize| -> f32 {
        let dx = (ix as f32 - tx as f32).abs();
        let dy = (iy as f32 - ty as f32).abs();
        let mn = dx.min(dy);
        let mx = dx.max(dy);
        (mx - mn + mn * std::f32::consts::SQRT_2) * 0.999
    };

    let dir_aligned = |d_idx: usize, dir: (f64, f64)| -> bool {
        let dl = dir.0.hypot(dir.1).max(1e-9);
        let (dx, dy, _, _, _) = DIRS[d_idx];
        let step_l = (dx as f64).hypot(dy as f64);
        ((dx as f64) * dir.0 + (dy as f64) * dir.1) >= 0.45 * dl * step_l
    };

    if !(0..8).any(|d| dir_aligned(d, goal_dir) && cell_clear(tx, ty, d)) {
        return None;
    }

    let mut heap = BinaryHeap::new();
    for d in 0..8 {
        if dir_aligned(d, start_dir) && cell_clear(sx, sy, d) {
            let li = idx_of(sx, sy, d);
            g_score[li] = 0.0;
            heap.push(HeapItem { f: h_est(sx, sy), li });
        }
    }

    let mut goal_li: Option<usize> = None;
    let mut exp = 0usize;
    while let Some(HeapItem { li, .. }) = heap.pop() {
        if closed[li] {
            continue;
        }
        closed[li] = true;
        let d_cur = li % 8;
        let cell_idx = li / 8;
        let ly = cell_idx / bw;
        let lx = cell_idx % bw;
        let ix = bx0 + lx;
        let iy = by0 + ly;
        if ix == tx && iy == ty && dir_aligned(d_cur, goal_dir) {
            goal_li = Some(li);
            break;
        }
        exp += 1;
        if exp > 60_000 {
            break;
        }

        let cur_g = g_score[li];
        let pc = Pt::new(wx(ix), wy(iy));
        for (nd, &(dx, dy, _, _, step_c)) in DIRS.iter().enumerate() {
            let diff = ((nd as isize - d_cur as isize).rem_euclid(8))
                .min((d_cur as isize - nd as isize).rem_euclid(8));
            if diff > 2 {
                continue;
            }
            let nix_i = ix as isize + dx;
            let niy_i = iy as isize + dy;
            if nix_i < bx0 as isize || nix_i > bx1 as isize || niy_i < by0 as isize || niy_i > by1 as isize {
                continue;
            }
            let nix = nix_i as usize;
            let niy = niy_i as usize;
            let nli = idx_of(nix, niy, nd);
            if closed[nli] {
                continue;
            }
            if !cell_clear(ix, iy, nd) || !cell_clear(nix, niy, nd) {
                continue;
            }
            let pn = Pt::new(wx(nix), wy(niy));
            if !env.coupled_seg_clear(dp_net, dm_net, pc, pn, w, hp) {
                continue;
            }
            let bend_pen = if nd == d_cur {
                0.0f32
            } else if diff == 1 {
                0.22f32
            } else {
                0.75f32
            };
            let ng = cur_g + step_c + bend_pen;
            if ng < g_score[nli] {
                g_score[nli] = ng;
                parent[nli] = li as u32;
                heap.push(HeapItem {
                    f: ng + h_est(nix, niy),
                    li: nli,
                });
            }
        }
    }

    let mut cur = goal_li?;
    let mut rev_pts = Vec::new();
    loop {
        let cell_idx = cur / 8;
        let ly = cell_idx / bw;
        let lx = cell_idx % bw;
        rev_pts.push(Pt::new(wx(bx0 + lx), wy(by0 + ly)));
        let p = parent[cur];
        if p == u32::MAX {
            break;
        }
        cur = p as usize;
    }
    rev_pts.reverse();
    if let Some(first) = rev_pts.first_mut() {
        *first = r4p(start_w);
    }
    if let Some(last) = rev_pts.last_mut() {
        *last = r4p(goal_w);
    }
    let mut merged: Vec<Pt> = Vec::with_capacity(rev_pts.len());
    for p in rev_pts {
        if merged.len() >= 2 {
            let a = merged[merged.len() - 2];
            let b = merged[merged.len() - 1];
            let cross = (b.x - a.x) * (p.y - b.y) - (b.y - a.y) * (p.x - b.x);
            let dot = (b.x - a.x) * (p.x - b.x) + (b.y - a.y) * (p.y - b.y);
            if cross.abs() < 1e-6 && dot >= 0.0 {
                *merged.last_mut().unwrap() = p;
                continue;
            }
        }
        merged.push(p);
    }
    Some(merged)
}

/// Sample densely along a polyline and run visibility DP where every shortcut keeps both offset traces clear.
fn tighten_coupled_centerline(
    env: &PairEnv,
    dp_net: usize,
    dm_net: usize,
    pts: &[Pt],
    w: f64,
    hp: f64,
) -> Vec<Pt> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut cand = Vec::new();
    for seg in pts.windows(2) {
        let l = dist(seg[0], seg[1]);
        let kmax = ((l / 0.35).floor() as usize).max(1);
        for k in 0..kmax {
            let t = (k as f64) / (kmax as f64);
            cand.push(Pt::new(
                seg[0].x + (seg[1].x - seg[0].x) * t,
                seg[0].y + (seg[1].y - seg[0].y) * t,
            ));
        }
    }
    cand.push(*pts.last().unwrap());

    let n = cand.len();
    let mut best = vec![f64::INFINITY; n];
    let mut prev = vec![0usize; n];
    best[0] = 0.0;
    for i in 0..(n - 1) {
        if !best[i].is_finite() {
            continue;
        }
        let l1 = dist(cand[i], cand[i + 1]);
        if best[i] + l1 + 0.02 < best[i + 1] {
            best[i + 1] = best[i] + l1 + 0.02;
            prev[i + 1] = i;
        }
        for j in (i + 2)..n {
            let lj = dist(cand[i], cand[j]);
            let cc = best[i] + lj + 0.05;
            if cc >= best[j] {
                continue;
            }
            if env.coupled_seg_clear(dp_net, dm_net, cand[i], cand[j], w, hp) {
                best[j] = cc;
                prev[j] = i;
            }
        }
    }
    let mut out = Vec::new();
    let mut cur = n - 1;
    out.push(r4p(cand[cur]));
    while cur > 0 {
        cur = prev[cur];
        out.push(r4p(cand[cur]));
    }
    out.reverse();
    out.dedup_by(|a, b| dist(*a, *b) < 1e-4);
    out
}

/// Given an interior corner `(a -> p -> b)` with centerline radius `r`, compute concentric
/// arc geometry for both DM (`+hp * n`) and DP (`-hp * n`).
#[allow(clippy::too_many_arguments)]
fn concentric_fillet_pair(
    a: Pt,
    p: Pt,
    b: Pt,
    r: f64,
    hp: f64,
    dp_net: usize,
    dm_net: usize,
    w: f64,
) -> Option<(Pt, Pt, (ArcSeg, ArcSeg))> {
    let l1 = dist(a, p);
    let l2 = dist(p, b);
    if l1 < 1e-5 || l2 < 1e-5 {
        return None;
    }
    let u1 = Pt::new((a.x - p.x) / l1, (a.y - p.y) / l1);
    let u2 = Pt::new((b.x - p.x) / l2, (b.y - p.y) / l2);
    let cos_phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0);
    let phi = cos_phi.acos();
    let turn = std::f64::consts::PI - phi;
    if turn < 5.0f64.to_radians() {
        return None;
    }
    let r_inner = r - hp;
    let sag_inner = r_inner * (1.0 - (turn * 0.5).cos());
    if r_inner < 0.125 || sag_inner < 0.004 {
        return None;
    }
    let tan_half = (phi * 0.5).tan();
    if tan_half < 1e-6 {
        return None;
    }
    let t_off = r / tan_half;
    if t_off > l1 * 0.99 || t_off > l2 * 0.99 {
        return None;
    }
    let t1 = Pt::new(p.x + u1.x * t_off, p.y + u1.y * t_off);
    let t2 = Pt::new(p.x + u2.x * t_off, p.y + u2.y * t_off);
    let bx = u1.x + u2.x;
    let by = u1.y + u2.y;
    let bl = bx.hypot(by);
    if bl < 1e-7 {
        return None;
    }
    let bux = bx / bl;
    let buy = by / bl;
    let sin_half = (phi * 0.5).sin().max(1e-6);
    let oc = r / sin_half;
    let center = Pt::new(p.x + bux * oc, p.y + buy * oc);
    let mid = Pt::new(center.x - bux * r, center.y - buy * r);

    let r1x = (t1.x - center.x) / r;
    let r1y = (t1.y - center.y) / r;
    let nin_x = u1.y;
    let nin_y = -u1.x;
    let radial_sign = if r1x * nin_x + r1y * nin_y >= 0.0 { 1.0 } else { -1.0 };

    let project_pt = |q: Pt, sign_net: f64| -> Pt {
        let r_off = r + sign_net * radial_sign * hp;
        let sc = r_off / r;
        r4p(Pt::new(center.x + (q.x - center.x) * sc, center.y + (q.y - center.y) * sc))
    };

    let dm_arc = ArcSeg {
        net_id: dm_net,
        layer: LAYER_F,
        width: w,
        start: project_pt(t1, 1.0),
        mid: project_pt(mid, 1.0),
        end: project_pt(t2, 1.0),
        fixed: false,
    };
    let dp_arc = ArcSeg {
        net_id: dp_net,
        layer: LAYER_F,
        width: w,
        start: project_pt(t1, -1.0),
        mid: project_pt(mid, -1.0),
        end: project_pt(t2, -1.0),
        fixed: false,
    };
    Some((r4p(t1), r4p(t2), (dp_arc, dm_arc)))
}

/// Offset unit left normal n = (-T.y, T.x) for segment p0 -> p1.
#[inline]
fn seg_normal(p0: Pt, p1: Pt) -> Pt {
    let l = dist(p0, p1).max(1e-9);
    Pt::new(-(p1.y - p0.y) / l, (p1.x - p0.x) / l)
}

/// Exact miter offset vertex at interior corner a -> p -> b for offset sign (`-1.0` DP, `+1.0` DM).
#[inline]
fn miter_offset(a: Pt, p: Pt, b: Pt, sign: f64, hp: f64) -> Pt {
    let n1 = seg_normal(a, p);
    let n2 = seg_normal(p, b);
    let denom = 1.0 + n1.x * n2.x + n1.y * n2.y;
    if denom > 0.15 {
        r4p(Pt::new(
            p.x + sign * hp * (n1.x + n2.x) / denom,
            p.y + sign * hp * (n1.y + n2.y) / denom,
        ))
    } else {
        r4p(Pt::new(p.x + sign * hp * n1.x, p.y + sign * hp * n1.y))
    }
}

/// Emit paired straight segments + concentric tangent `ArcSeg`s along a coupled centerline polyline,
/// fitting a concentric fillet on every corner (`prev_t_off` tracks consumed budget so consecutive bends arc smoothly).
fn emit_coupled_centerline(
    env: &PairEnv,
    dp_net: usize,
    dm_net: usize,
    pts: &[Pt],
    w: f64,
    hp: f64,
) -> (Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>, Pt, Pt, Pt, Pt) {
    let n = pts.len();
    let mut fillets: HashMap<usize, (Pt, Pt, (ArcSeg, ArcSeg))> = HashMap::new();
    let mut prev_t_off: f64 = 0.0;

    for i in 1..(n.saturating_sub(1)) {
        let a = pts[i - 1];
        let p = pts[i];
        let b = pts[i + 1];
        let l1 = dist(a, p);
        let l2 = dist(p, b);
        if l1 < 1e-6 || l2 < 1e-6 {
            prev_t_off = 0.0;
            continue;
        }
        let u1 = Pt::new((a.x - p.x) / l1, (a.y - p.y) / l1);
        let u2 = Pt::new((b.x - p.x) / l2, (b.y - p.y) / l2);
        let phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0).acos();
        let turn = std::f64::consts::PI - phi;
        if turn < 6.0f64.to_radians() {
            prev_t_off = 0.0;
            continue;
        }
        let miter_sb = hp * (turn * 0.5).tan() + 0.02;
        let rem_in = (l1 - prev_t_off - 0.01).max(0.0);
        let rem_out = if i + 1 == n - 1 {
            (l2 - 0.01).max(0.0)
        } else {
            l2 * 0.48
        };
        if rem_in < 0.14 || rem_out < 0.14 {
            prev_t_off = miter_sb;
            continue;
        }
        let tan_half = (phi * 0.5).tan();
        let r_max = (rem_in.min(rem_out) * tan_half).min(2.60);
        let r_min = 0.30;
        if r_max < r_min {
            prev_t_off = miter_sb;
            continue;
        }
        let mut lo = r_min;
        let mut hi = r_max;
        let mut best_fillet: Option<(f64, (Pt, Pt, (ArcSeg, ArcSeg)))> = None;
        for _ in 0..12 {
            let r = 0.5 * (lo + hi);
            if let Some(f) = concentric_fillet_pair(a, p, b, r, hp, dp_net, dm_net, w) {
                if env.arc_clear(&f.2 .0) && env.arc_clear(&f.2 .1) {
                    best_fillet = Some((r / tan_half, f));
                    lo = r;
                    continue;
                }
            }
            hi = r;
        }
        if let Some((t_used, f)) = best_fillet {
            fillets.insert(i, f);
            prev_t_off = t_used;
        } else {
            prev_t_off = miter_sb;
        }
    }

    let n0 = seg_normal(pts[0], pts[1]);
    let start_dp = r4p(Pt::new(pts[0].x - n0.x * hp, pts[0].y - n0.y * hp));
    let start_dm = r4p(Pt::new(pts[0].x + n0.x * hp, pts[0].y + n0.y * hp));
    let n_last = seg_normal(pts[n - 2], pts[n - 1]);
    let end_dp = r4p(Pt::new(pts[n - 1].x - n_last.x * hp, pts[n - 1].y - n_last.y * hp));
    let end_dm = r4p(Pt::new(pts[n - 1].x + n_last.x * hp, pts[n - 1].y + n_last.y * hp));

    let mut cur_dp = start_dp;
    let mut cur_dm = start_dm;
    let mut dp_segs = Vec::new();
    let mut dm_segs = Vec::new();
    let mut dp_arcs = Vec::new();
    let mut dm_arcs = Vec::new();

    for i in 1..n {
        if i == n - 1 {
            if dist(cur_dp, end_dp) > 1e-4 {
                dp_segs.push(Seg {
                    net_id: dp_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dp,
                    b: end_dp,
                    fixed: false,
                });
            }
            if dist(cur_dm, end_dm) > 1e-4 {
                dm_segs.push(Seg {
                    net_id: dm_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dm,
                    b: end_dm,
                    fixed: false,
                });
            }
            break;
        }

        if let Some((_t1, _t2, (dp_arc, dm_arc))) = fillets.remove(&i) {
            if dist(cur_dp, dp_arc.start) > 1e-4 {
                dp_segs.push(Seg {
                    net_id: dp_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dp,
                    b: dp_arc.start,
                    fixed: false,
                });
            }
            if dist(cur_dm, dm_arc.start) > 1e-4 {
                dm_segs.push(Seg {
                    net_id: dm_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dm,
                    b: dm_arc.start,
                    fixed: false,
                });
            }
            cur_dp = dp_arc.end;
            cur_dm = dm_arc.end;
            dp_arcs.push(dp_arc);
            dm_arcs.push(dm_arc);
        } else {
            let mdp = miter_offset(pts[i - 1], pts[i], pts[i + 1], -1.0, hp);
            let mdm = miter_offset(pts[i - 1], pts[i], pts[i + 1], 1.0, hp);
            if dist(cur_dp, mdp) > 1e-4 {
                dp_segs.push(Seg {
                    net_id: dp_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dp,
                    b: mdp,
                    fixed: false,
                });
                cur_dp = mdp;
            }
            if dist(cur_dm, mdm) > 1e-4 {
                dm_segs.push(Seg {
                    net_id: dm_net,
                    layer: LAYER_F,
                    width: w,
                    a: cur_dm,
                    b: mdm,
                    fixed: false,
                });
                cur_dm = mdm;
            }
        }
    }
    (dp_segs, dp_arcs, dm_segs, dm_arcs, start_dp, start_dm, end_dp, end_dm)
}

/// Fit an optional tangent fillet on a single-ended polyline `(p0 -> p1 -> ...)` using PairEnv.
fn emit_single_polyline_with_fillets(
    env: &PairEnv,
    net_id: usize,
    pts: &[Pt],
    w: f64,
    r_pref: f64,
) -> (Vec<Seg>, Vec<ArcSeg>) {
    let n = pts.len();
    let mut fillets: HashMap<usize, (Pt, Pt, ArcSeg)> = HashMap::new();
    for i in 1..(n.saturating_sub(1)) {
        let a = pts[i - 1];
        let p = pts[i];
        let b = pts[i + 1];
        let l1 = dist(a, p);
        let l2 = dist(p, b);
        if l1 < 0.12 || l2 < 0.12 {
            continue;
        }
        let u1 = Pt::new((a.x - p.x) / l1, (a.y - p.y) / l1);
        let u2 = Pt::new((b.x - p.x) / l2, (b.y - p.y) / l2);
        let phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0).acos();
        if std::f64::consts::PI - phi < 6.0f64.to_radians() {
            continue;
        }
        let r_max = (0.45 * l1.min(l2) * (phi * 0.5).tan()).min(r_pref);
        if r_max < 0.12 {
            continue;
        }
        let mut lo = 0.12;
        let mut hi = r_max;
        let mut best: Option<(Pt, Pt, ArcSeg)> = None;
        for _ in 0..10 {
            let r = 0.5 * (lo + hi);
            let tan_h = (phi * 0.5).tan().max(1e-6);
            let t_off = r / tan_h;
            let t1 = r4p(Pt::new(p.x + u1.x * t_off, p.y + u1.y * t_off));
            let t2 = r4p(Pt::new(p.x + u2.x * t_off, p.y + u2.y * t_off));
            let bx = u1.x + u2.x;
            let by = u1.y + u2.y;
            let bl = bx.hypot(by).max(1e-7);
            let bux = bx / bl;
            let buy = by / bl;
            let oc = r / (phi * 0.5).sin().max(1e-6);
            let center = Pt::new(p.x + bux * oc, p.y + buy * oc);
            let mid = r4p(Pt::new(center.x - bux * r, center.y - buy * r));
            let arc = ArcSeg {
                net_id,
                layer: LAYER_F,
                width: w,
                start: t1,
                mid,
                end: t2,
                fixed: false,
            };
            if env.arc_clear(&arc) {
                best = Some((t1, t2, arc));
                lo = r;
            } else {
                hi = r;
            }
        }
        if let Some(f) = best {
            fillets.insert(i, f);
        }
    }
    let mut segs = Vec::new();
    let mut arcs = Vec::new();
    let mut cur = r4p(pts[0]);
    for i in 1..n {
        if let Some((t1, t2, arc)) = fillets.remove(&i) {
            if dist(cur, t1) > 1e-4 {
                segs.push(Seg {
                    net_id,
                    layer: LAYER_F,
                    width: w,
                    a: cur,
                    b: t1,
                    fixed: false,
                });
            }
            arcs.push(arc);
            cur = t2;
        } else {
            let p = r4p(pts[i]);
            if dist(cur, p) > 1e-4 {
                segs.push(Seg {
                    net_id,
                    layer: LAYER_F,
                    width: w,
                    a: cur,
                    b: p,
                    fixed: false,
                });
            }
            cur = p;
        }
    }
    (segs, arcs)
}

/// Construct a single circular `ArcSeg` tangent to unit vector `ta` at `a` passing through `b`.
fn arc_from_tangent_and_chord(
    net_id: usize,
    a: Pt,
    ta: (f64, f64),
    b: Pt,
    w: f64,
) -> Option<ArcSeg> {
    let tl = ta.0.hypot(ta.1).max(1e-9);
    let tx = ta.0 / tl;
    let ty = ta.1 / tl;
    let vx = b.x - a.x;
    let vy = b.y - a.y;
    let v2 = vx * vx + vy * vy;
    if v2 < 1e-8 {
        return None;
    }
    let nx = -ty;
    let ny = tx;
    let v_dot_n = vx * nx + vy * ny;
    if v_dot_n.abs() < 1e-4 {
        return None;
    }
    let s = v2 / (2.0 * v_dot_n);
    let r = s.abs();
    if r > 80.0 || r < 0.04 {
        return None;
    }
    let ox = a.x + s * nx;
    let oy = a.y + s * ny;
    let rax = (a.x - ox) / r;
    let ray = (a.y - oy) / r;
    let rbx = (b.x - ox) / r;
    let rby = (b.y - oy) / r;
    let bx = rax + rbx;
    let by = ray + rby;
    let bl = bx.hypot(by);
    if bl < 1e-6 {
        return None;
    }
    let ux = bx / bl;
    let uy = by / bl;
    let m1 = Pt::new(ox + r * ux, oy + r * uy);
    let m2 = Pt::new(ox - r * ux, oy - r * uy);
    let mid = if (m1.x - a.x) * tx + (m1.y - a.y) * ty >= 0.0 {
        m1
    } else {
        m2
    };
    Some(ArcSeg {
        net_id,
        layer: LAYER_F,
        width: w,
        start: r4p(a),
        mid: r4p(mid),
        end: r4p(b),
        fixed: false,
    })
}

/// Emit G¹-continuous double circular arcs (bi-arc spline) from `(p0, t0)` to `(p1, t1)`,
/// falling back to straight segments where a half is nearly collinear.
fn biarc_chain(
    net_id: usize,
    p0: Pt,
    t0: (f64, f64),
    p1: Pt,
    t1: (f64, f64),
    w: f64,
) -> Option<(Vec<Seg>, Vec<ArcSeg>)> {
    let l0 = t0.0.hypot(t0.1).max(1e-9);
    let t0x = t0.0 / l0;
    let t0y = t0.1 / l0;
    let l1 = t1.0.hypot(t1.1).max(1e-9);
    let t1x = t1.0 / l1;
    let t1y = t1.1 / l1;

    let dx = p1.x - p0.x;
    let dy = p1.y - p0.y;
    let d2 = dx * dx + dy * dy;
    if d2 < 1e-8 {
        return Some((Vec::new(), Vec::new()));
    }

    let push_half = |a: Pt, ta: (f64, f64), b: Pt, segs: &mut Vec<Seg>, arcs: &mut Vec<ArcSeg>| {
        if let Some(arc) = arc_from_tangent_and_chord(net_id, a, ta, b, w) {
            arcs.push(arc);
        } else if dist(a, b) > 1e-4 {
            segs.push(Seg {
                net_id,
                layer: LAYER_F,
                width: w,
                a: r4p(a),
                b: r4p(b),
                fixed: false,
            });
        }
    };

    let dot = (t0x * t1x + t0y * t1y).clamp(-1.0, 1.0);
    let mut segs = Vec::new();
    let mut arcs = Vec::new();

    if 1.0 - dot < 1e-5 {
        // Parallel tangents -> equal-radius symmetric S-curve bi-arc
        let nx = -t0y;
        let ny = t0x;
        let forward = dx * t0x + dy * t0y;
        let lateral = dx * nx + dy * ny;
        if forward <= 1e-4 {
            return None;
        }
        if lateral.abs() < 1e-4 {
            segs.push(Seg {
                net_id,
                layer: LAYER_F,
                width: w,
                a: r4p(p0),
                b: r4p(p1),
                fixed: false,
            });
            return Some((segs, arcs));
        }
        let m = Pt::new(0.5 * (p0.x + p1.x), 0.5 * (p0.y + p1.y));
        let ulen = dist(p0, m).max(1e-9);
        let ux = (m.x - p0.x) / ulen;
        let uy = (m.y - p0.y) / ulen;
        let t_u = t0x * ux + t0y * uy;
        let tmx = 2.0 * t_u * ux - t0x;
        let tmy = 2.0 * t_u * uy - t0y;
        push_half(p0, (t0x, t0y), m, &mut segs, &mut arcs);
        push_half(m, (tmx, tmy), p1, &mut segs, &mut arcs);
        return Some((segs, arcs));
    }

    let tx = t0x + t1x;
    let ty = t0y + t1y;
    let a_coef = 2.0 * (1.0 - dot);
    let b_coef = 2.0 * (dx * tx + dy * ty);
    let c_coef = -d2;
    let disc = b_coef * b_coef - 4.0 * a_coef * c_coef;
    if disc < 0.0 || a_coef.abs() < 1e-9 {
        return None;
    }
    let alpha = (-b_coef + disc.sqrt()) / (2.0 * a_coef);
    if alpha <= 1e-4 {
        return None;
    }
    let q0 = Pt::new(p0.x + alpha * t0x, p0.y + alpha * t0y);
    let q1 = Pt::new(p1.x - alpha * t1x, p1.y - alpha * t1y);
    let ql = dist(q0, q1);
    if ql < 1e-5 {
        // Already single circular arc directly from (p0, t0) to (p1, t1)
        push_half(p0, (t0x, t0y), p1, &mut segs, &mut arcs);
        return Some((segs, arcs));
    }
    let m = Pt::new(0.5 * (q0.x + q1.x), 0.5 * (q0.y + q1.y));
    let tm = ((q1.x - q0.x) / ql, (q1.y - q0.y) / ql);
    push_half(p0, (t0x, t0y), m, &mut segs, &mut arcs);
    push_half(m, tm, p1, &mut segs, &mut arcs);
    Some((segs, arcs))
}

/// Connect `pad_c -> (optional lead_pt) -> biarc_chain -> port_pt` with exact PairEnv checks.
#[allow(clippy::too_many_arguments)]
fn emit_biarc_fan(
    env: &PairEnv,
    net_id: usize,
    p_start: Pt,
    lead_pt: Option<Pt>,
    t_start: (f64, f64),
    p_end: Pt,
    t_end: (f64, f64),
    w: f64,
    reverse_end_lead: bool,
) -> Option<(Vec<Seg>, Vec<ArcSeg>)> {
    let mut segs = Vec::new();
    let mut arcs = Vec::new();
    let (biarc_p0, biarc_p1) = if reverse_end_lead {
        if let Some(lp) = lead_pt {
            if dist(lp, p_end) > 1e-4 {
                if !env.seg_clear(net_id, lp, p_end, w) {
                    return None;
                }
                segs.push(Seg {
                    net_id,
                    layer: LAYER_F,
                    width: w,
                    a: r4p(lp),
                    b: r4p(p_end),
                    fixed: false,
                });
            }
            (p_start, lp)
        } else {
            (p_start, p_end)
        }
    } else if let Some(lp) = lead_pt {
        if dist(p_start, lp) > 1e-4 {
            if !env.seg_clear(net_id, p_start, lp, w) {
                return None;
            }
            segs.push(Seg {
                net_id,
                layer: LAYER_F,
                width: w,
                a: r4p(p_start),
                b: r4p(lp),
                fixed: false,
            });
        }
        (lp, p_end)
    } else {
        (p_start, p_end)
    };

    let (b_segs, b_arcs) = biarc_chain(net_id, biarc_p0, t_start, biarc_p1, t_end, w)?;
    for s in &b_segs {
        if !env.seg_clear(net_id, s.a, s.b, w) {
            return None;
        }
    }
    for a in &b_arcs {
        if !env.arc_clear(a) {
            return None;
        }
    }
    segs.extend(b_segs);
    arcs.extend(b_arcs);
    Some((segs, arcs))
}

/// Concentric offset S-curve bi-arc between two horizontal coupled centerline ports (`p0 -> p1`).
/// Maintains exact `2*hp` perpendicular spacing and zero skew by swapping `R ± hp` across inflection `M`.
fn coupled_s_curve_biarc_split(
    dp_net: usize,
    dm_net: usize,
    p0: Pt,
    p1: Pt,
    hp: f64,
    w: f64,
    split_frac: f64,
) -> Option<(Vec<ArcSeg>, Vec<ArcSeg>, Pt, Pt)> {
    let l = p1.x - p0.x;
    let h = p1.y - p0.y;
    if l <= 1e-4 || h >= -1e-4 {
        return None;
    }
    let ah = h.abs();
    let r_sum = (l * l + ah * ah) / (2.0 * ah);
    let r1 = r_sum * split_frac;
    let r2 = r_sum * (1.0 - split_frac);
    if r1 <= hp + 0.08 || r2 <= hp + 0.08 {
        return None;
    }
    let o1 = Pt::new(p0.x, p0.y - r1);
    let o2 = Pt::new(p1.x, p1.y + r2);
    let theta = 2.0 * ah.atan2(l);
    let a1s = std::f64::consts::FRAC_PI_2;
    let a1e = a1s - theta;
    let a1m = 0.5 * (a1s + a1e);
    let a2s = -std::f64::consts::FRAC_PI_2 - theta;
    let a2e = -std::f64::consts::FRAC_PI_2;
    let a2m = 0.5 * (a2s + a2e);
    let pt_on = |o: Pt, rad: f64, ang: f64| r4p(Pt::new(o.x + rad * ang.cos(), o.y + rad * ang.sin()));

    let dp_arcs = vec![
        ArcSeg {
            net_id: dp_net,
            layer: LAYER_F,
            width: w,
            start: pt_on(o1, r1 - hp, a1s),
            mid: pt_on(o1, r1 - hp, a1m),
            end: pt_on(o1, r1 - hp, a1e),
            fixed: false,
        },
        ArcSeg {
            net_id: dp_net,
            layer: LAYER_F,
            width: w,
            start: pt_on(o2, r2 + hp, a2s),
            mid: pt_on(o2, r2 + hp, a2m),
            end: pt_on(o2, r2 + hp, a2e),
            fixed: false,
        },
    ];
    let dm_arcs = vec![
        ArcSeg {
            net_id: dm_net,
            layer: LAYER_F,
            width: w,
            start: pt_on(o1, r1 + hp, a1s),
            mid: pt_on(o1, r1 + hp, a1m),
            end: pt_on(o1, r1 + hp, a1e),
            fixed: false,
        },
        ArcSeg {
            net_id: dm_net,
            layer: LAYER_F,
            width: w,
            start: pt_on(o2, r2 - hp, a2s),
            mid: pt_on(o2, r2 - hp, a2m),
            end: pt_on(o2, r2 - hp, a2e),
            fixed: false,
        },
    ];
    let end_dp = pt_on(o2, r2 + hp, a2e);
    let end_dm = pt_on(o2, r2 - hp, a2e);
    Some((dp_arcs, dm_arcs, end_dp, end_dm))
}

fn coupled_s_curve_biarc(
    dp_net: usize,
    dm_net: usize,
    p0: Pt,
    p1: Pt,
    hp: f64,
    w: f64,
) -> Option<(Vec<ArcSeg>, Vec<ArcSeg>, Pt, Pt)> {
    coupled_s_curve_biarc_split(dp_net, dm_net, p0, p1, hp, w, 0.5)
}

#[inline]
fn arc_length(arc: &ArcSeg) -> f64 {
    arc.to_chords(0.05).windows(2).map(|w| dist(w[0], w[1])).sum()
}

fn net_length(segs: &[Seg], arcs: &[ArcSeg]) -> f64 {
    let sl: f64 = segs.iter().map(|s| dist(s.a, s.b)).sum();
    let al: f64 = arcs.iter().map(arc_length).sum();
    sl + al
}

/// Route a coupled centerline directly from `g` to `sp` (guided by `gather_dir`/`split_dir`),
/// then connect both pad leads to exact trunk ports using G¹ double circular arcs (`biarc_chain`),
/// verifying foreign obstacle and intra-pair clearance.
#[allow(clippy::too_many_arguments)]
fn route_coupled_leg(
    env: &mut PairEnv,
    dp_net: usize,
    dm_net: usize,
    w: f64,
    hp: f64,
    start_dp: Pt,
    start_dm: Pt,
    start_stem_dp: Option<Pt>,
    start_stem_dm: Option<Pt>,
    start_pad_dir: (f64, f64),
    gather_cands: &[Pt],
    gather_dir: (f64, f64),
    split_cands: &[Pt],
    split_dir: (f64, f64),
    end_dp: Pt,
    end_dm: Pt,
    end_stem_dp: Option<Pt>,
    end_stem_dm: Option<Pt>,
    end_pad_dir: (f64, f64),
    sp_pin_len: f64,
    commit: bool,
) -> Option<(Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> {
    let unit_dir = |a: Pt, b: Pt| -> (f64, f64) {
        let l = dist(a, b).max(1e-9);
        ((b.x - a.x) / l, (b.y - a.y) / l)
    };

    let gl = gather_dir.0.hypot(gather_dir.1).max(1e-9);
    let gx_u = gather_dir.0 / gl;
    let gy_u = gather_dir.1 / gl;
    let sl = split_dir.0.hypot(split_dir.1).max(1e-9);
    let sx_u = split_dir.0 / sl;
    let sy_u = split_dir.1 / sl;

    for &g in gather_cands {
        let g_pin = r4p(Pt::new(g.x + gx_u * 0.22, g.y + gy_u * 0.22));
        if !env.coupled_seg_clear(dp_net, dm_net, g, g_pin, w, hp) {
            continue;
        }
        for &sp in split_cands {
            let sp_pin = r4p(Pt::new(sp.x - sx_u * sp_pin_len, sp.y - sy_u * sp_pin_len));
            if !env.coupled_seg_clear(dp_net, dm_net, sp_pin, sp, w, hp) {
                continue;
            }
            let Some(raw_cl) = astar_coupled_centerline(
                env, dp_net, dm_net, g_pin, gather_dir, sp_pin, split_dir, w, hp,
            ) else {
                continue;
            };
            let tight_interior = tighten_coupled_centerline(env, dp_net, dm_net, &raw_cl, w, hp);
            let mut full_cl = vec![r4p(g)];
            let first_next = tight_interior
                .iter()
                .find(|&&p| {
                    let fg = (p.x - g.x) * gx_u + (p.y - g.y) * gy_u;
                    let fs = (sp.x - p.x) * sx_u + (sp.y - p.y) * sy_u;
                    fg >= 0.36 && fs >= 0.16
                })
                .copied();
            let preserve_gather_tangent = if let Some(p1) = first_next {
                let (ux, uy) = unit_dir(g, p1);
                ux * gx_u + uy * gy_u < 0.965
            } else {
                false
            };
            if preserve_gather_tangent {
                full_cl.push(g_pin);
            }
            let min_fg = if preserve_gather_tangent { 0.36 } else { 0.16 };
            for &p in &tight_interior {
                // Keep points that advance strictly forward from g and stop strictly before sp
                let fg = (p.x - g.x) * gx_u + (p.y - g.y) * gy_u;
                let fs = (sp.x - p.x) * sx_u + (sp.y - p.y) * sy_u;
                if fg >= min_fg && fs >= 0.16 {
                    full_cl.push(r4p(p));
                }
            }
            full_cl.push(r4p(sp));
            full_cl.dedup_by(|a, b| dist(*a, *b) < 1e-4);
            if full_cl.len() < 2 {
                continue;
            }
            let (c_dp_segs, c_dp_arcs, c_dm_segs, c_dm_arcs, c_dp_s, c_dm_s, c_dp_e, c_dm_e) =
                emit_coupled_centerline(env, dp_net, dm_net, &full_cl, w, hp);

            let trunk_clear = c_dp_segs.iter().all(|s| env.seg_clear(dp_net, s.a, s.b, w))
                && c_dm_segs.iter().all(|s| env.seg_clear(dm_net, s.a, s.b, w))
                && c_dp_arcs.iter().all(|a| env.arc_clear(a))
                && c_dm_arcs.iter().all(|a| env.arc_clear(a));
            if !trunk_clear {
                continue;
            }

            let t_trunk_s = unit_dir(full_cl[0], full_cl[1]);
            let t_trunk_e = unit_dir(full_cl[full_cl.len() - 2], full_cl[full_cl.len() - 1]);

            let Some((mut in_dp_segs, mut in_dp_arcs)) = emit_biarc_fan(
                env,
                dp_net,
                start_dp,
                start_stem_dp,
                start_pad_dir,
                c_dp_s,
                t_trunk_s,
                w,
                false,
            ) else {
                continue;
            };
            let Some((mut in_dm_segs, mut in_dm_arcs)) = emit_biarc_fan(
                env,
                dm_net,
                start_dm,
                start_stem_dm,
                start_pad_dir,
                c_dm_s,
                t_trunk_s,
                w,
                false,
            ) else {
                continue;
            };
            let Some((out_dp_segs, out_dp_arcs)) = emit_biarc_fan(
                env,
                dp_net,
                c_dp_e,
                end_stem_dp,
                t_trunk_e,
                end_dp,
                end_pad_dir,
                w,
                true,
            ) else {
                continue;
            };
            let Some((out_dm_segs, out_dm_arcs)) = emit_biarc_fan(
                env,
                dm_net,
                c_dm_e,
                end_stem_dm,
                t_trunk_e,
                end_dm,
                end_pad_dir,
                w,
                true,
            ) else {
                continue;
            };

            in_dp_segs.extend(c_dp_segs);
            in_dp_segs.extend(out_dp_segs);
            in_dp_arcs.extend(c_dp_arcs);
            in_dp_arcs.extend(out_dp_arcs);

            in_dm_segs.extend(c_dm_segs);
            in_dm_segs.extend(out_dm_segs);
            in_dm_arcs.extend(c_dm_arcs);
            in_dm_arcs.extend(out_dm_arcs);

            let obs_ok = in_dp_segs.iter().all(|s| env.seg_clear(dp_net, s.a, s.b, w))
                && in_dm_segs.iter().all(|s| env.seg_clear(dm_net, s.a, s.b, w))
                && in_dp_arcs.iter().all(|a| env.arc_clear(a))
                && in_dm_arcs.iter().all(|a| env.arc_clear(a));
            if !obs_ok {
                continue;
            }
            if !route_has_intra_pair_clearance(
                &in_dp_segs,
                &in_dp_arcs,
                &in_dm_segs,
                &in_dm_arcs,
                w + 0.105,
            ) {
                continue;
            }

            if commit {
                for s in in_dp_segs.iter().chain(in_dm_segs.iter()) {
                    env.add_obs_seg(s);
                }
                for a in in_dp_arcs.iter().chain(in_dm_arcs.iter()) {
                    env.add_obs_arc(a);
                }
            }
            return Some((in_dp_segs, in_dp_arcs, in_dm_segs, in_dm_arcs));
        }
    }
    None
}

/// Build symmetric rounded reversible Type-C pad bridge loops (`B6<->A6` east, `A7<->B7` west) on `F.Cu`.
fn build_j1_bridges(
    env: &PairEnv,
    conn_dp: usize,
    conn_dm: usize,
    b6: Pt,
    a6: Pt,
    a7: Pt,
    b7: Pt,
    w: f64,
) -> Option<(Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> {
    let mut dp_res = None;
    for &dx_wrap in &[1.005f64, 1.045, 1.095] {
        let x_wrap = b6.x + dx_wrap;
        let pts = [b6, Pt::new(x_wrap, b6.y), Pt::new(x_wrap, a6.y), a6];
        let (bs, ba) = emit_single_polyline_with_fillets(env, conn_dp, &pts, w, 0.35);
        if bs.iter().all(|s| env.seg_clear(conn_dp, s.a, s.b, w))
            && ba.iter().all(|a| env.arc_clear(a))
        {
            dp_res = Some((bs, ba));
            break;
        }
    }

    // West U-loop A7 <-> B7: tangent teardrop from (a7.x - 0.755, A7.y) heading West, quarter-circle down
    // x_wrap clearing J1.A6, quarter-circle East into B7 so both J1 bridges are matching rounded loops.
    let mut dm_res = None;
    let x_tap = a7.x - 0.755;
    for &dx_wrap in &[1.035f64, 1.075, 1.135] {
        let x_wrap = a7.x - dx_wrap;
        let rad = (x_tap - x_wrap).min(0.32);
        let y_top = a7.y + rad;
        let y_bot = b7.y - rad;
        let Some((mut top_s, mut top_a)) = biarc_chain(
            conn_dm,
            Pt::new(x_tap, a7.y),
            (-1.0, 0.0),
            Pt::new(x_wrap, y_top),
            (0.0, 1.0),
            w,
        ) else {
            continue;
        };
        let Some((bot_s, bot_a)) = biarc_chain(
            conn_dm,
            Pt::new(x_wrap, y_bot),
            (0.0, 1.0),
            Pt::new(x_tap, b7.y),
            (1.0, 0.0),
            w,
        ) else {
            continue;
        };
        top_s.push(Seg {
            net_id: conn_dm,
            layer: LAYER_F,
            width: w,
            a: r4p(Pt::new(x_wrap, y_top)),
            b: r4p(Pt::new(x_wrap, y_bot)),
            fixed: false,
        });
        top_s.push(Seg {
            net_id: conn_dm,
            layer: LAYER_F,
            width: w,
            a: r4p(Pt::new(x_tap, b7.y)),
            b: r4p(b7),
            fixed: false,
        });
        top_s.extend(bot_s);
        top_a.extend(bot_a);
        if top_s.iter().all(|s| env.seg_clear(conn_dm, s.a, s.b, w))
            && top_a.iter().all(|a| env.arc_clear(a))
        {
            dm_res = Some((top_s, top_a));
            break;
        }
    }

    match (dp_res, dm_res) {
        (Some((dps, dpa)), Some((dms, dma))) => Some((dps, dpa, dms, dma)),
        _ => None,
    }
}

/// Pre-route both USB differential pairs (`USB_DP`/`USB_DM` and `USB_CONN_DP`/`USB_CONN_DM`)
/// strictly on `F.Cu` as coupled 90 ohm pairs (`w = 0.22 mm, s = 0.13 mm, pitch = 0.35 mm`)
/// with G¹ double circular arcs at all fan transitions, concentric `PCB_ARC` bends along trunks,
/// and compact length matching.
pub fn route_usb_diff_pairs(board: &BoardModel, grid: &crate::grid::RoutingGrid) -> DiffPairResult {
    let spec = usb_diff_pair_spec();
    let w = spec.w_mm;
    let hp = spec.pitch_mm * 0.5;
    let mut routes_by_net: HashMap<usize, (Vec<Seg>, Vec<ArcSeg>)> = HashMap::new();
    let mut env = PairEnv::new(board, grid);

    // -------------------------------------------------------------------------
    // Pair 1: USB_DP / USB_DM  (U1.67 / U1.66  ->  R12.2 / R13.2)
    // -------------------------------------------------------------------------
    if let (Some(&dp_id), Some(&dm_id)) = (
        board.net_by_name.get("USB_DP"),
        board.net_by_name.get("USB_DM"),
    ) {
        if let (Some(u1_dp), Some(u1_dm), Some(r12_2), Some(r13_2)) = (
            find_pad(board, dp_id, "U1", "67"),
            find_pad(board, dm_id, "U1", "66"),
            find_pad(board, dp_id, "R12", "2"),
            find_pad(board, dm_id, "R13", "2"),
        ) {
            let start_dp = u1_dp.center;
            let start_dm = u1_dm.center;
            let r_vert = (r12_2.center.x - r13_2.center.x).abs() > 0.5;
            let split_cands = [
                Pt::new(98.60, 0.575),
                Pt::new(98.75, 0.575),
                Pt::new(98.45, 0.575),
            ];
            let mut routed_pair1: Option<(Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> = None;
            let y1_cands: &[f64] = if r_vert {
                &[1.15, 1.10, 1.05, 1.20, 1.00, 0.95, 1.25]
            } else {
                &[0.575]
            };
            let sp_x_cands: &[f64] = if r_vert {
                &[98.40, 98.55, 98.25, 98.70, 98.05, 97.80]
            } else {
                &[98.60, 98.70, 98.50]
            };
            let goal_dir1 = if r_vert { (0.0, -1.0) } else { (1.0, 0.0) };
            'pair1_spline: for &x0 in &[94.55, 94.58, 94.62, 94.66] {
                let p0 = Pt::new(x0, 1.60);
                let stub_dp = Seg {
                    net_id: dp_id,
                    layer: LAYER_F,
                    width: w,
                    a: r4p(start_dp),
                    b: r4p(Pt::new(x0, p0.y - hp)),
                    fixed: false,
                };
                let stub_dm = Seg {
                    net_id: dm_id,
                    layer: LAYER_F,
                    width: w,
                    a: r4p(start_dm),
                    b: r4p(Pt::new(x0, p0.y + hp)),
                    fixed: false,
                };
                if !env.seg_clear(dp_id, stub_dp.a, stub_dp.b, w)
                    || !env.seg_clear(dm_id, stub_dm.a, stub_dm.b, w)
                {
                    continue;
                }
                for &y1 in y1_cands {
                    for &x1 in &[97.20, 96.80, 97.60, 98.00, 96.40] {
                        for &split_f in &[0.25, 0.22, 0.30, 0.18, 0.15, 0.12] {
                            let Some((s_dp_arcs, s_dm_arcs, g_dp, g_dm)) =
                                coupled_s_curve_biarc_split(dp_id, dm_id, p0, Pt::new(x1, y1), hp, w, split_f)
                            else {
                                continue;
                            };
                            if !s_dp_arcs.iter().all(|a| env.arc_clear(a))
                                || !s_dm_arcs.iter().all(|a| env.arc_clear(a))
                            {
                                continue;
                            }
                            for &sp_x in sp_x_cands {
                                let sp_dp = r4p(Pt::new(sp_x, y1 - hp));
                                let sp_dm = r4p(Pt::new(sp_x, y1 + hp));
                                let mut trunk_ok = true;
                                let mut t_dp = Vec::new();
                                let mut t_dm = Vec::new();
                                if sp_x > x1 + 1e-4 {
                                    if !env.seg_clear(dp_id, g_dp, sp_dp, w)
                                        || !env.seg_clear(dm_id, g_dm, sp_dm, w)
                                    {
                                        trunk_ok = false;
                                    } else {
                                        t_dp.push(Seg {
                                            net_id: dp_id,
                                            layer: LAYER_F,
                                            width: w,
                                            a: g_dp,
                                            b: sp_dp,
                                            fixed: false,
                                        });
                                        t_dm.push(Seg {
                                            net_id: dm_id,
                                            layer: LAYER_F,
                                            width: w,
                                            a: g_dm,
                                            b: sp_dm,
                                            fixed: false,
                                        });
                                    }
                                }
                                if !trunk_ok {
                                    continue;
                                }
                                let Some((out_dps, out_dpa)) = emit_biarc_fan(
                                    &env,
                                    dp_id,
                                    sp_dp,
                                    None,
                                    (1.0, 0.0),
                                    r12_2.center,
                                    goal_dir1,
                                    w,
                                    true,
                                ) else {
                                    continue;
                                };
                                let Some((out_dms, out_dma)) = emit_biarc_fan(
                                    &env,
                                    dm_id,
                                    sp_dm,
                                    None,
                                    (1.0, 0.0),
                                    r13_2.center,
                                    goal_dir1,
                                    w,
                                    true,
                                ) else {
                                    continue;
                                };
                                let mut s_dp = vec![stub_dp.clone()];
                                s_dp.extend(t_dp);
                                s_dp.extend(out_dps);
                                let mut a_dp = s_dp_arcs.clone();
                                a_dp.extend(out_dpa);
                                let mut s_dm = vec![stub_dm.clone()];
                                s_dm.extend(t_dm);
                                s_dm.extend(out_dms);
                                let mut a_dm = s_dm_arcs.clone();
                                a_dm.extend(out_dma);
                                if (net_length(&s_dp, &a_dp) - net_length(&s_dm, &a_dm)).abs() >= 1.40 {
                                    continue;
                                }
                                if !route_has_intra_pair_clearance(&s_dp, &a_dp, &s_dm, &a_dm, w + 0.105) {
                                    continue;
                                }
                                for s in s_dp.iter().chain(s_dm.iter()) {
                                    env.add_obs_seg(s);
                                }
                                for a in a_dp.iter().chain(a_dm.iter()) {
                                    env.add_obs_arc(a);
                                }
                                routed_pair1 = Some((s_dp, a_dp, s_dm, a_dm));
                                break 'pair1_spline;
                            }
                        }
                    }
                }
            }

            if routed_pair1.is_none() {
                'pair1_search: for &x0 in &[94.68, 94.72, 94.76] {
                    let p0 = Pt::new(x0, 1.60);
                    let stub_dp = Seg {
                        net_id: dp_id,
                        layer: LAYER_F,
                        width: w,
                        a: r4p(start_dp),
                        b: r4p(Pt::new(x0, p0.y - hp)),
                        fixed: false,
                    };
                    let stub_dm = Seg {
                        net_id: dm_id,
                        layer: LAYER_F,
                        width: w,
                        a: r4p(start_dm),
                        b: r4p(Pt::new(x0, p0.y + hp)),
                        fixed: false,
                    };
                    if !env.seg_clear(dp_id, stub_dp.a, stub_dp.b, w)
                        || !env.seg_clear(dm_id, stub_dm.a, stub_dm.b, w)
                    {
                        continue;
                    }
                    for &g in &[
                        Pt::new(95.22, 1.40),
                        Pt::new(95.24, 1.40),
                        Pt::new(95.20, 1.40),
                    ] {
                        let Some((s_dp_arcs, s_dm_arcs, g_dp, g_dm)) =
                            coupled_s_curve_biarc(dp_id, dm_id, p0, g, hp, w)
                        else {
                            continue;
                        };
                        if !s_dp_arcs.iter().all(|a| env.arc_clear(a))
                            || !s_dm_arcs.iter().all(|a| env.arc_clear(a))
                        {
                            continue;
                        }
                        if let Some((mut rest_dps, mut rest_dpa, mut rest_dms, mut rest_dma)) =
                            route_coupled_leg(
                                &mut env,
                                dp_id,
                                dm_id,
                                w,
                                hp,
                                g_dp,
                                g_dm,
                                None,
                                None,
                                (1.0, 0.0),
                                &[g],
                                (1.0, 0.0),
                                &split_cands,
                                (1.0, 0.0),
                                r12_2.center,
                                r13_2.center,
                                None,
                                None,
                                goal_dir1,
                                0.22,
                                false,
                            )
                        {
                            let mut s_dp = vec![stub_dp];
                            let mut a_dp = s_dp_arcs;
                            let mut s_dm = vec![stub_dm];
                            let mut a_dm = s_dm_arcs;
                            s_dp.append(&mut rest_dps);
                            a_dp.append(&mut rest_dpa);
                            s_dm.append(&mut rest_dms);
                            a_dm.append(&mut rest_dma);
                            for s in s_dp.iter().chain(s_dm.iter()) {
                                env.add_obs_seg(s);
                            }
                            for a in a_dp.iter().chain(a_dm.iter()) {
                                env.add_obs_arc(a);
                            }
                            routed_pair1 = Some((s_dp, a_dp, s_dm, a_dm));
                            break 'pair1_search;
                        }
                    }
                }
            }

            if let Some((s_dp, a_dp, s_dm, a_dm)) = routed_pair1 {
                let l_dp = net_length(&s_dp, &a_dp);
                let l_dm = net_length(&s_dm, &a_dm);
                eprintln!(
                    "[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP={:.2}mm L_DM={:.2}mm skew={:.2}mm ({} segs, {} arcs)",
                    l_dp,
                    l_dm,
                    (l_dp - l_dm).abs(),
                    s_dp.len() + s_dm.len(),
                    a_dp.len() + a_dm.len(),
                );
                routes_by_net.insert(dp_id, (s_dp, a_dp));
                routes_by_net.insert(dm_id, (s_dm, a_dm));
            } else {
                eprintln!("[rroute-diff] WARN: USB_DP/DM coupled leg fallback to standard solver");
            }
        }
    }

    // -------------------------------------------------------------------------
    // Pair 2: USB_CONN_DP / USB_CONN_DM (R12.1/R13.1 -> D1.1/D1.3 -> J1.B6/A7 + bridges)
    // -------------------------------------------------------------------------
    if let (Some(&cdp_id), Some(&cdm_id)) = (
        board.net_by_name.get("USB_CONN_DP"),
        board.net_by_name.get("USB_CONN_DM"),
    ) {
        if let (
            Some(r12_1),
            Some(r13_1),
            Some(d1_1),
            Some(d1_3),
            Some(j1_b6),
            Some(j1_a6),
            Some(j1_a7),
            Some(j1_b7),
        ) = (
            find_pad(board, cdp_id, "R12", "1"),
            find_pad(board, cdm_id, "R13", "1"),
            find_pad(board, cdp_id, "D1", "1"),
            find_pad(board, cdm_id, "D1", "3"),
            find_pad(board, cdp_id, "J1", "B6"),
            find_pad(board, cdp_id, "J1", "A6"),
            find_pad(board, cdm_id, "J1", "A7"),
            find_pad(board, cdm_id, "J1", "B7"),
        ) {
            // Leg 2A: bi-arc directly from R12.1/R13.1 East leads onto the NE coupled trunk,
            // sweeping through consecutive concentric arcs and symmetric bi-arcs into D1.1/D1.3.
            let r_vert2 = (r12_1.center.x - r13_1.center.x).abs() > 0.5;
            let mid2 = Pt::new(
                0.5 * (r12_1.center.x + r13_1.center.x),
                0.5 * (r12_1.center.y + r13_1.center.y),
            );
            let gather_2a: Vec<Pt> = if r_vert2 {
                vec![
                    Pt::new(mid2.x + 0.55, mid2.y - 1.50),
                    Pt::new(mid2.x + 0.45, mid2.y - 1.40),
                    Pt::new(mid2.x + 0.65, mid2.y - 1.60),
                    Pt::new(mid2.x + 0.35, mid2.y - 1.30),
                ]
            } else {
                vec![
                    Pt::new(r12_1.center.x + 1.05, -0.35),
                    Pt::new(r12_1.center.x + 0.90, -0.45),
                    Pt::new(r12_1.center.x + 1.25, -0.20),
                    Pt::new(r12_1.center.x + 1.55, 0.05),
                ]
            };
            let d1_y = 0.5 * (d1_1.center.y + d1_3.center.y);
            // Protect a GND via escape pocket directly left of D1.2 so USB_CONN_DP/DM
            // splits early enough for D1.2 to drop a GND via on F.Cu cleanly.
            if let Some(d1_2) = board.pads.iter().find(|p| p.ref_name == "D1" && p.pad_num == "2") {
                env.add_obs_circle(d1_2.net_id, Pt::new(d1_2.center.x - 1.05, d1_2.center.y), 0.41);
            }
            let split_2a_candidates = [-2.50f64, -2.75, -3.00, -2.25, -2.00, -1.75];
            let split_2a: Vec<Pt> = split_2a_candidates
                .iter()
                .map(|&dx| Pt::new(d1_1.center.x + dx, d1_y))
                .collect();
            let leg2a_pad_dir = if r_vert2 { (0.0, -1.0) } else { (1.0, 0.0) };
            let leg2a_stem_dp = if r_vert2 {
                Pt::new(r12_1.center.x, r12_1.center.y - 0.35)
            } else {
                Pt::new(r12_1.center.x + 0.42, r12_1.center.y)
            };
            let leg2a_stem_dm = if r_vert2 {
                Pt::new(r13_1.center.x, r13_1.center.y - 0.35)
            } else {
                Pt::new(r13_1.center.x + 0.42, r13_1.center.y)
            };
            let leg2a_gather_dir = if r_vert2 { (0.64, -0.768) } else { (1.0, -0.6) };
            let gather_dirs_2a: &[(f64, f64)] = if r_vert2 {
                &[(0.64, -0.768)]
            } else {
                &[(0.35, -0.94), (0.50, -0.866), (1.0, -0.6)]
            };
            let mut leg2a: Option<(Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> = None;
            'leg2a_direct: for &sp_len in &[0.35f64, 0.55, 0.75, 1.00] {
                for &gdir in gather_dirs_2a {
                    if let Some(res) = route_coupled_leg(
                        &mut env,
                        cdp_id,
                        cdm_id,
                        w,
                        hp,
                        r12_1.center,
                        r13_1.center,
                        Some(leg2a_stem_dp),
                        Some(leg2a_stem_dm),
                        leg2a_pad_dir,
                        &gather_2a,
                        gdir,
                        &split_2a,
                        (1.0, 0.0),
                        d1_1.center,
                        d1_3.center,
                        Some(Pt::new(d1_1.center.x - 0.50, d1_1.center.y)),
                        Some(Pt::new(d1_3.center.x - 0.50, d1_3.center.y)),
                        (1.0, 0.0),
                        sp_len,
                        true,
                    ) {
                        leg2a = Some(res);
                        break 'leg2a_direct;
                    }
                }
            }
            if leg2a.is_none() {
                'leg2a_outer: for &(dx_s, dx_e, split_f) in &[
                    (-2.61, -1.71, 0.55),
                    (-2.66, -1.71, 0.60),
                    (-2.61, -1.71, 0.60),
                    (-2.55, -1.71, 0.55),
                    (-2.61, -1.66, 0.55),
                ] {
                    let x_s = d1_1.center.x + dx_s;
                    let x_e = d1_1.center.x + dx_e;
                    let sp_y = d1_y + 0.70;
                    let sp_horiz = Pt::new(x_s, sp_y);
                    for &gdir in gather_dirs_2a {
                        let Some((mut t_dps, mut t_dpa, mut t_dms, mut t_dma)) = route_coupled_leg(
                            &mut env,
                            cdp_id,
                            cdm_id,
                            w,
                            hp,
                            r12_1.center,
                            r13_1.center,
                            Some(leg2a_stem_dp),
                            Some(leg2a_stem_dm),
                            leg2a_pad_dir,
                            &gather_2a,
                            gdir,
                            &[sp_horiz],
                            (1.0, 0.0),
                            Pt::new(x_s, sp_y - hp),
                            Pt::new(x_s, sp_y + hp),
                            None,
                            None,
                            (1.0, 0.0),
                            0.65,
                            false,
                        ) else {
                            continue;
                        };
                        let Some((sc_dpa, sc_dma, sc_dp_e, sc_dm_e)) =
                            coupled_s_curve_biarc_split(cdp_id, cdm_id, sp_horiz, Pt::new(x_e, d1_y), hp, w, split_f)
                        else {
                            continue;
                        };
                        if !sc_dpa.iter().all(|a| env.arc_clear(a))
                            || !sc_dma.iter().all(|a| env.arc_clear(a))
                        {
                            continue;
                        }
                        let Some((f_dps, f_dpa)) = emit_biarc_fan(
                            &env,
                            cdp_id,
                            sc_dp_e,
                            Some(Pt::new(d1_1.center.x - 0.50, d1_1.center.y)),
                            (1.0, 0.0),
                            d1_1.center,
                            (1.0, 0.0),
                            w,
                            true,
                        ) else {
                            continue;
                        };
                        let Some((f_dms, f_dma)) = emit_biarc_fan(
                            &env,
                            cdm_id,
                            sc_dm_e,
                            Some(Pt::new(d1_3.center.x - 0.50, d1_3.center.y)),
                            (1.0, 0.0),
                            d1_3.center,
                            (1.0, 0.0),
                            w,
                            true,
                        ) else {
                            continue;
                        };
                        t_dps.extend(f_dps);
                        t_dpa.extend(sc_dpa);
                        t_dpa.extend(f_dpa);
                        t_dms.extend(f_dms);
                        t_dma.extend(sc_dma);
                        t_dma.extend(f_dma);
                        if !route_has_intra_pair_clearance(&t_dps, &t_dpa, &t_dms, &t_dma, w + 0.105) {
                            continue;
                        }
                        for s in t_dps.iter().chain(t_dms.iter()) {
                            env.add_obs_seg(s);
                        }
                        for a in t_dpa.iter().chain(t_dma.iter()) {
                            env.add_obs_arc(a);
                        }
                        leg2a = Some((t_dps, t_dpa, t_dms, t_dma));
                        break 'leg2a_outer;
                    }
                }
            }
            if leg2a.is_none() {
                leg2a = route_coupled_leg(
                    &mut env,
                    cdp_id,
                    cdm_id,
                    w,
                    hp,
                    r12_1.center,
                    r13_1.center,
                    Some(leg2a_stem_dp),
                    Some(leg2a_stem_dm),
                    leg2a_pad_dir,
                    &gather_2a,
                    leg2a_gather_dir,
                    &split_2a,
                    (1.0, 0.0),
                    d1_1.center,
                    d1_3.center,
                    Some(Pt::new(d1_1.center.x - 0.50, d1_1.center.y)),
                    Some(Pt::new(d1_3.center.x - 0.50, d1_3.center.y)),
                    (1.0, 0.0),
                    0.55,
                    true,
                );
            }

            let bridges = build_j1_bridges(
                &env,
                cdp_id,
                cdm_id,
                j1_b6.center,
                j1_a6.center,
                j1_a7.center,
                j1_b7.center,
                w,
            );

            // Leg 2B: clean quarter-circle bi-arcs out of D1.1/D1.3 center gap,
            // eliminating any GND-via pocket, then coupled past H2 and G¹ S-curve bi-arcs into J1.B6/A7.
            let gx_2b = d1_1.center.x + 0.965;
            let gather_2b = [
                Pt::new(gx_2b, d1_y + 1.55),
                Pt::new(gx_2b, d1_y + 1.40),
                Pt::new(gx_2b, d1_y + 1.75),
                Pt::new(gx_2b, d1_y + 1.90),
                Pt::new(gx_2b, d1_y + 2.05),
                Pt::new(gx_2b, d1_y + 2.20),
            ];
            let split_2b = [
                Pt::new(j1_b6.center.x - 1.305, -0.50),
                Pt::new(j1_b6.center.x - 1.405, -0.50),
                Pt::new(j1_b6.center.x - 1.505, -0.50),
                Pt::new(j1_b6.center.x - 1.205, -0.50),
            ];
            let mut leg2b = None;
            'leg2b_search: for &gdir_2b in &[(0.0f64, 1.0), (0.6, 0.8), (0.707, 0.707)] {
                for &sp_len in &[0.75f64, 0.55, 0.22] {
                    if let Some(res) = route_coupled_leg(
                        &mut env,
                        cdp_id,
                        cdm_id,
                        w,
                        hp,
                        d1_1.center,
                        d1_3.center,
                        Some(Pt::new(d1_1.center.x + 0.49, d1_1.center.y)),
                        None,
                        (1.0, 0.0),
                        &gather_2b,
                        gdir_2b,
                        &split_2b,
                        (1.0, 0.0),
                        j1_b6.center,
                        j1_a7.center,
                        Some(Pt::new(j1_b6.center.x - 0.755, j1_b6.center.y)),
                        Some(Pt::new(j1_a7.center.x - 0.755, j1_a7.center.y)),
                        (1.0, 0.0),
                        sp_len,
                        true,
                    ) {
                        leg2b = Some(res);
                        break 'leg2b_search;
                    }
                }
            }

            let (ok_leg2a, ok_leg2b, ok_bridges) = (leg2a.is_some(), leg2b.is_some(), bridges.is_some());
            if let (
                Some((mut s_dp, mut a_dp, mut s_dm, mut a_dm)),
                Some((s2_dp, a2_dp, s2_dm, a2_dm)),
                Some((b_dps, b_dpa, b_dms, b_dma)),
            ) = (leg2a, leg2b, bridges)
            {
                for s in b_dps.iter().chain(b_dms.iter()) {
                    env.add_obs_seg(s);
                }
                for a in b_dpa.iter().chain(b_dma.iter()) {
                    env.add_obs_arc(a);
                }
                s_dp.extend(s2_dp);
                a_dp.extend(a2_dp);
                s_dp.extend(b_dps);
                a_dp.extend(b_dpa);
                s_dm.extend(s2_dm);
                a_dm.extend(a2_dm);
                s_dm.extend(b_dms);
                a_dm.extend(b_dma);

                let l_dp = net_length(&s_dp, &a_dp);
                let l_dm = net_length(&s_dm, &a_dm);
                eprintln!(
                    "[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP={:.2}mm L_DM={:.2}mm skew={:.2}mm ({} segs, {} arcs)",
                    l_dp,
                    l_dm,
                    (l_dp - l_dm).abs(),
                    s_dp.len() + s_dm.len(),
                    a_dp.len() + a_dm.len(),
                );
                routes_by_net.insert(cdp_id, (s_dp, a_dp));
                routes_by_net.insert(cdm_id, (s_dm, a_dm));
            } else {
                eprintln!(
                    "[rroute-diff] WARN: USB_CONN_DP/DM coupled legs failed (d1_y={:.2}, leg2a={}, leg2b={}, bridges={}), fallback to standard solver",
                    d1_y, ok_leg2a, ok_leg2b, ok_bridges
                );
            }
        }
    }

    DiffPairResult {
        spec,
        routes_by_net,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::RoutingGrid;
    use std::path::Path;

    #[test]
    fn test_usb_diff_pairs_both_pre_route() {
        let pcb_path = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../probepen_ai.kicad_pcb"));
        let board = BoardModel::load_auto(pcb_path).expect("load blank kicad_pcb");
        let grid = RoutingGrid::build(&board);
        let res = route_usb_diff_pairs(&board, &grid);
        assert_eq!(
            res.routes_by_net.len(),
            4,
            "expected all 4 USB nets pre-routed, got {:?}",
            res.routes_by_net
                .keys()
                .map(|&id| board.net_name(id))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn test_usb_diff_pairs_d1_positions_and_gnd_escape() {
        let pcb_path = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../probepen_ai.kicad_pcb"));
        let base = BoardModel::load_auto(pcb_path).expect("load kicad_pcb");
        let grid = RoutingGrid::build(&base);
        let base_d1_y = base
            .pads
            .iter()
            .find(|p| p.ref_name == "D1" && p.pad_num == "2")
            .expect("D1.2 pad")
            .center
            .y;
        let cdp_id = *base.net_by_name.get("USB_CONN_DP").expect("USB_CONN_DP");
        let cdm_id = *base.net_by_name.get("USB_CONN_DM").expect("USB_CONN_DM");

        for &dy in &[0.0f64, 0.15, 0.30] {
            let target_y = base_d1_y + dy;
            let mut board = base.clone();
            for p in &mut board.pads {
                if p.ref_name == "D1" {
                    p.center.y += dy;
                    p.bbox.y0 += dy;
                    p.bbox.y1 += dy;
                }
            }
            board.pad_grid = [
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
            ];
            for (idx, p) in board.pads.iter().enumerate() {
                if p.layer < 4 {
                    board.pad_grid[p.layer].insert(idx, p.bbox);
                }
            }
            let res = route_usb_diff_pairs(&board, &grid);
            assert_eq!(
                res.routes_by_net.len(),
                4,
                "failed pre-routing all 4 USB nets for D1 y={target_y}"
            );
            let d1_2 = board
                .pads
                .iter()
                .find(|p| p.ref_name == "D1" && p.pad_num == "2")
                .expect("D1.2");
            let pocket = Pt::new(d1_2.center.x - 1.05, d1_2.center.y);
            let mut min_d = f64::INFINITY;
            for &nid in &[cdp_id, cdm_id] {
                let (segs, arcs) = res.routes_by_net.get(&nid).expect("USB_CONN route");
                for s in segs {
                    min_d = min_d.min(seg_seg_dist(s.a, s.b, pocket, pocket));
                }
                for a in arcs {
                    for cw in a.to_chords(0.06).windows(2) {
                        min_d = min_d.min(seg_seg_dist(cw[0], cw[1], pocket, pocket));
                    }
                }
            }
            assert!(
                min_d >= 0.50,
                "D1 y={target_y}: GND escape pocket clearance min_d={min_d:.3}mm < 0.50mm"
            );
        }
    }
}
