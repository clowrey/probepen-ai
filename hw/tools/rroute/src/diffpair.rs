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
        }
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
        if !self
            .clear_env
            .seg_clear(net_id, LAYER_F, a, b, w, &self.obs_segs, &self.obs_grid)
        {
            return false;
        }
        let hw = w * 0.5;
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
            if seg_seg_dist(a, b, c, d) < min_center_dist {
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
    let x1 = (start_w.x.max(goal_w.x) + 3.5).min(128.0);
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
        if exp > 400_000 {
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
    let tan_half = (phi * 0.5).tan();
    if tan_half < 1e-6 {
        return None;
    }
    let t_off = r / tan_half;
    if t_off > l1 * 0.48 || t_off > l2 * 0.48 {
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
/// using exact miter corners where a turn is too short to fillet so traces never develop gaps or kinks.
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
    let mut min_next = 0usize;

    for i in 1..(n.saturating_sub(1)) {
        if i < min_next {
            continue;
        }
        let a = pts[i - 1];
        let p = pts[i];
        let b = pts[i + 1];
        let l1 = dist(a, p);
        let l2 = dist(p, b);
        if l1 < 0.14 || l2 < 0.14 {
            continue;
        }
        let u1 = Pt::new((a.x - p.x) / l1, (a.y - p.y) / l1);
        let u2 = Pt::new((b.x - p.x) / l2, (b.y - p.y) / l2);
        let phi = (u1.x * u2.x + u1.y * u2.y).clamp(-1.0, 1.0).acos();
        let turn = std::f64::consts::PI - phi;
        if turn < 6.0f64.to_radians() {
            continue;
        }
        let r_max = (0.45 * l1.min(l2) * (phi * 0.5).tan()).min(2.60);
        let r_min = 0.30;
        if r_max < r_min {
            continue;
        }
        let mut lo = r_min;
        let mut hi = r_max;
        let mut best_fillet = None;
        for _ in 0..12 {
            let r = 0.5 * (lo + hi);
            if let Some(f) = concentric_fillet_pair(a, p, b, r, hp, dp_net, dm_net, w) {
                if env.arc_clear(&f.2 .0) && env.arc_clear(&f.2 .1) {
                    best_fillet = Some(f);
                    lo = r;
                    continue;
                }
            }
            hi = r;
        }
        if let Some(f) = best_fillet {
            fillets.insert(i, f);
            min_next = i + 2;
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

#[inline]
fn arc_length(arc: &ArcSeg) -> f64 {
    arc.to_chords(0.05).windows(2).map(|w| dist(w[0], w[1])).sum()
}

fn net_length(segs: &[Seg], arcs: &[ArcSeg]) -> f64 {
    let sl: f64 = segs.iter().map(|s| dist(s.a, s.b)).sum();
    let al: f64 = arcs.iter().map(arc_length).sum();
    sl + al
}

/// Route a coupled centerline leg first with pinned entry/exit stubs along `gather_dir` and `split_dir`,
/// then connect exact trunk start/end terminals to pads, verifying obstacle & intra-pair clearance.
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
    gather_cands: &[Pt],
    gather_dir: (f64, f64),
    split_cands: &[Pt],
    split_dir: (f64, f64),
    end_dp: Pt,
    end_dm: Pt,
    end_stem_dp: Option<Pt>,
    end_stem_dm: Option<Pt>,
    commit: bool,
) -> Option<(Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> {
    let build_fan = |p0: Pt, mid: Option<Pt>, p1: Pt| -> Vec<Pt> {
        let mut pts = vec![r4p(p0)];
        if let Some(m) = mid {
            if dist(*pts.last().unwrap(), m) > 1e-4 {
                pts.push(r4p(m));
            }
        }
        if dist(*pts.last().unwrap(), p1) > 1e-4 {
            pts.push(r4p(p1));
        }
        pts
    };

    let gl = gather_dir.0.hypot(gather_dir.1).max(1e-9);
    let gx_u = gather_dir.0 / gl;
    let gy_u = gather_dir.1 / gl;
    let sl = split_dir.0.hypot(split_dir.1).max(1e-9);
    let sx_u = split_dir.0 / sl;
    let sy_u = split_dir.1 / sl;

    for &g in gather_cands {
        let g_in = r4p(Pt::new(g.x + gx_u * 0.15, g.y + gy_u * 0.15));
        if !env.coupled_seg_clear(dp_net, dm_net, g, g_in, w, hp) {
            continue;
        }
        for &sp in split_cands {
            let sp_in = r4p(Pt::new(sp.x - sx_u * 0.15, sp.y - sy_u * 0.15));
            if !env.coupled_seg_clear(dp_net, dm_net, sp_in, sp, w, hp) {
                continue;
            }
            let Some(raw_cl) = astar_coupled_centerline(
                env,
                dp_net,
                dm_net,
                g_in,
                (gx_u, gy_u),
                sp_in,
                (sx_u, sy_u),
                w,
                hp,
            ) else {
                continue;
            };
            let tight_interior = tighten_coupled_centerline(env, dp_net, dm_net, &raw_cl, w, hp);
            let mut full_cl = vec![r4p(g)];
            for &p in &tight_interior {
                if dist(p, g) > 0.05 && dist(p, sp) > 0.05 {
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

            let fan_in_dp_pts = build_fan(start_dp, start_stem_dp, c_dp_s);
            let fan_in_dm_pts = build_fan(start_dm, start_stem_dm, c_dm_s);
            let fan_out_dp_pts = build_fan(c_dp_e, end_stem_dp, end_dp);
            let fan_out_dm_pts = build_fan(c_dm_e, end_stem_dm, end_dm);

            let (mut in_dp_segs, mut in_dp_arcs) =
                emit_single_polyline_with_fillets(env, dp_net, &fan_in_dp_pts, w, 0.70);
            let (mut in_dm_segs, mut in_dm_arcs) =
                emit_single_polyline_with_fillets(env, dm_net, &fan_in_dm_pts, w, 0.70);
            let (out_dp_segs, out_dp_arcs) =
                emit_single_polyline_with_fillets(env, dp_net, &fan_out_dp_pts, w, 0.70);
            let (out_dm_segs, out_dm_arcs) =
                emit_single_polyline_with_fillets(env, dm_net, &fan_out_dm_pts, w, 0.70);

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

/// Build reversible Type-C pad bridge geometry (`B6<->A6` east wrap on DP, `A7<->B7` west wrap on DM) on `F.Cu`.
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
    for &x_wrap in &[126.26, 126.30, 126.35] {
        let pts = [b6, Pt::new(x_wrap, b6.y), Pt::new(x_wrap, a6.y), a6];
        let (bs, ba) = emit_single_polyline_with_fillets(env, conn_dp, &pts, w, 0.35);
        if bs.iter().all(|s| env.seg_clear(conn_dp, s.a, s.b, w))
            && ba.iter().all(|a| env.arc_clear(a))
        {
            dp_res = Some((bs, ba));
            break;
        }
    }

    let mut dm_res = None;
    for &x_wrap in &[124.22, 124.18, 124.12] {
        let pts = [Pt::new(x_wrap, a7.y), Pt::new(x_wrap, b7.y), b7];
        let (bs, ba) = emit_single_polyline_with_fillets(env, conn_dm, &pts, w, 0.35);
        if bs.iter().all(|s| env.seg_clear(conn_dm, s.a, s.b, w))
            && ba.iter().all(|a| env.arc_clear(a))
        {
            dm_res = Some((bs, ba));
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
/// with concentric `PCB_ARC` bends and close length matching.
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
            // Exit East clearing U1.68 (y<=1.11) and +1V1_CORE trace (94.842,2.20)->(95.066,1.977)
            let stem_dp = Some(Pt::new(94.76, start_dp.y));
            let stem_dm = Some(Pt::new(94.76, 1.76));
            let gather_cands = [
                Pt::new(95.20, 1.40),
                Pt::new(95.15, 1.40),
                Pt::new(95.25, 1.35),
                Pt::new(95.10, 1.45),
            ];
            let split_cands = [
                Pt::new(98.80, 0.55),
                Pt::new(98.65, 0.55),
                Pt::new(98.95, 0.55),
                Pt::new(98.50, 0.55),
            ];
            let end_stem_dp = None;
            let end_stem_dm = None;

            if let Some((s_dp, a_dp, s_dm, a_dm)) = route_coupled_leg(
                &mut env,
                dp_id,
                dm_id,
                w,
                hp,
                start_dp,
                start_dm,
                stem_dp,
                stem_dm,
                &gather_cands,
                (1.0, 0.0),
                &split_cands,
                (1.0, 0.0),
                r12_2.center,
                r13_2.center,
                end_stem_dp,
                end_stem_dm,
                true,
            ) {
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
            let gather_2a = [
                Pt::new(102.75, 0.35),
                Pt::new(102.75, 0.25),
                Pt::new(102.75, 0.45),
                Pt::new(102.70, 0.15),
                Pt::new(102.85, 0.55),
            ];
            let split_2a = [
                Pt::new(119.00, -6.90),
                Pt::new(118.80, -6.90),
                Pt::new(118.60, -6.90),
                Pt::new(119.15, -6.90),
            ];
            let leg2a = route_coupled_leg(
                &mut env,
                cdp_id,
                cdm_id,
                w,
                hp,
                r12_1.center,
                r13_1.center,
                Some(Pt::new(r12_1.center.x + 0.50, r12_1.center.y)),
                Some(Pt::new(r13_1.center.x + 0.50, r13_1.center.y)),
                &gather_2a,
                (1.0, 0.0),
                &split_2a,
                (1.0, 0.0),
                d1_1.center,
                d1_3.center,
                Some(Pt::new(d1_1.center.x - 0.85, d1_1.center.y)),
                Some(Pt::new(d1_3.center.x - 0.85, d1_3.center.y)),
                true,
            );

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

            if let (Some((mut s_dp, mut a_dp, mut s_dm, mut a_dm)), Some((b_dps, b_dpa, b_dms, b_dma))) =
                (leg2a, bridges)
            {
                let gather_2b = [
                    Pt::new(121.425, -4.55),
                    Pt::new(121.425, -4.40),
                    Pt::new(121.425, -4.70),
                ];
                let split_2b = [
                    Pt::new(123.75, -0.50),
                    Pt::new(123.65, -0.50),
                    Pt::new(123.85, -0.50),
                    Pt::new(123.50, -0.50),
                ];
                let l_dp_base = net_length(&s_dp, &a_dp) + net_length(&b_dps, &b_dpa);
                let l_dm_base = net_length(&s_dm, &a_dm) + net_length(&b_dms, &b_dma);

                let mut best_2b: Option<(f64, Vec<Seg>, Vec<ArcSeg>, Vec<Seg>, Vec<ArcSeg>)> = None;
                for &dx in &[0.0, 0.25, 0.50, 0.75, 1.00, 1.25, 1.50, 1.75] {
                    if let Some((s2_dp, a2_dp, s2_dm, a2_dm)) = route_coupled_leg(
                        &mut env,
                        cdp_id,
                        cdm_id,
                        w,
                        hp,
                        d1_1.center,
                        d1_3.center,
                        Some(Pt::new(121.60, d1_1.center.y)),
                        Some(Pt::new(d1_3.center.x - dx, -4.95)),
                        &gather_2b,
                        (0.0, 1.0),
                        &split_2b,
                        (1.0, 0.0),
                        j1_b6.center,
                        j1_a7.center,
                        None,
                        Some(Pt::new(124.22, j1_a7.center.y)),
                        false,
                    ) {
                        let skew = ((l_dp_base + net_length(&s2_dp, &a2_dp))
                            - (l_dm_base + net_length(&s2_dm, &a2_dm)))
                        .abs();
                        if best_2b.as_ref().map_or(true, |(bs, ..)| skew < *bs) {
                            best_2b = Some((skew, s2_dp, a2_dp, s2_dm, a2_dm));
                            if skew < 0.25 {
                                break;
                            }
                        }
                    }
                }

                if let Some((_skew, s2_dp, a2_dp, s2_dm, a2_dm)) = best_2b {
                    for s in s2_dp.iter().chain(s2_dm.iter()).chain(b_dps.iter()).chain(b_dms.iter()) {
                        env.add_obs_seg(s);
                    }
                    for a in a2_dp.iter().chain(a2_dm.iter()).chain(b_dpa.iter()).chain(b_dma.iter()) {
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
                    eprintln!("[rroute-diff] WARN: USB_CONN_DP/DM Leg 2B failed, fallback");
                }
            } else {
                eprintln!("[rroute-diff] WARN: USB_CONN_DP/DM coupled legs failed, fallback to standard solver");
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
}
