use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use crate::clusters;
use crate::diffpair;
use crate::drc;
use crate::geom::{dist, in_poly, pt_poly_signed_dist, pt_seg_dist, seg_cross, seg_seg_dist, BBox, Pt};
use crate::grid::RoutingGrid;
use crate::json::{parse_json, Json};
use crate::kicad_pcb::{apply_footprint_poses_to_board, parse_footprints_from_kicad_pcb, FootprintInfo};
use crate::model::{BoardModel, NetRole, Seg, LAYER_F};
use crate::plan::RoutingPlan;
use crate::polygons;
use crate::rubberband;
use crate::solver;
use crate::stitch;
use crate::tidy;
use crate::triage::SolverLimits;

#[derive(Debug, Clone)]
pub struct RailConstraint {
    pub ref_name: String,
    pub axis: String, // "x" or "y"
    pub min: f64,
    pub max: f64,
    pub fixed_coord: f64,
    pub allowed_rots: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct MaxDistConstraint {
    pub ref_name: String,
    pub anchor_ref: String,
    pub max_mm: f64,
    pub weight: f64,
}

#[derive(Debug, Clone)]
pub struct PlaceConfig {
    pub movable_region_x: Option<[f64; 2]>,
    pub movable_region_y: Option<[f64; 2]>,
    pub movable_refs: Vec<String>,
    pub locked_refs: Vec<String>,
    pub rail_constraints: Vec<RailConstraint>,
    pub max_dist_constraints: Vec<MaxDistConstraint>,
    pub courtyard_margin_mm: f64,
    pub edge_margin_mm: f64,
    pub hole_margin_mm: f64,
    pub diff_clearance_mm: f64,
    pub num_starts: usize,
    pub sa_steps: usize,
    pub route_top_k: usize,
    pub seed: u64,
}

impl Default for PlaceConfig {
    fn default() -> Self {
        Self {
            movable_region_x: None,
            movable_region_y: None,
            movable_refs: Vec::new(),
            locked_refs: Vec::new(),
            rail_constraints: Vec::new(),
            max_dist_constraints: Vec::new(),
            courtyard_margin_mm: 0.15,
            edge_margin_mm: 0.35,
            hole_margin_mm: 0.45,
            diff_clearance_mm: 0.30,
            num_starts: 32,
            sa_steps: 45_000,
            route_top_k: 4,
            seed: 42,
        }
    }
}

impl PlaceConfig {
    pub fn load_file(path: &Path) -> Result<Self, String> {
        let src = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let root = parse_json(&src)?;
        let mut cfg = Self::default();

        let parse_pair = |arr: &[Json]| -> Option<[f64; 2]> {
            if arr.len() >= 2 {
                Some([arr[0].as_f64()?, arr[1].as_f64()?])
            } else {
                None
            }
        };

        if let Some(a) = root.get("movable_region_x").and_then(|v| v.as_arr()) {
            cfg.movable_region_x = parse_pair(a);
        }
        if let Some(a) = root.get("movable_region_y").and_then(|v| v.as_arr()) {
            cfg.movable_region_y = parse_pair(a);
        }
        if let Some(a) = root.get("movable_refs").and_then(|v| v.as_arr()) {
            cfg.movable_refs = a.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect();
        }
        if let Some(a) = root.get("locked_refs").and_then(|v| v.as_arr()) {
            cfg.locked_refs = a.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect();
        }
        if let Some(a) = root.get("rail_constraints").and_then(|v| v.as_arr()) {
            for item in a {
                let Some(ref_name) = item.get("ref").and_then(|v| v.as_str()) else {
                    continue;
                };
                let axis = item
                    .get("axis")
                    .and_then(|v| v.as_str())
                    .unwrap_or("x")
                    .to_string();
                let min = item.get("min").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let max = item.get("max").and_then(|v| v.as_f64()).unwrap_or(200.0);
                let fixed_coord = item
                    .get("fixed_coord")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let allowed_rots: Vec<f64> = item
                    .get("allowed_rots")
                    .and_then(|v| v.as_arr())
                    .map(|r| r.iter().filter_map(|x| x.as_f64()).collect())
                    .unwrap_or_default();
                cfg.rail_constraints.push(RailConstraint {
                    ref_name: ref_name.to_string(),
                    axis,
                    min,
                    max,
                    fixed_coord,
                    allowed_rots,
                });
            }
        }
        if let Some(a) = root.get("max_dist_constraints").and_then(|v| v.as_arr()) {
            for item in a {
                let Some(ref_name) = item.get("ref").and_then(|v| v.as_str()) else {
                    continue;
                };
                let Some(anchor_ref) = item.get("anchor_ref").and_then(|v| v.as_str()) else {
                    continue;
                };
                let max_mm = item.get("max_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
                let weight = item.get("weight").and_then(|v| v.as_f64()).unwrap_or(25.0);
                cfg.max_dist_constraints.push(MaxDistConstraint {
                    ref_name: ref_name.to_string(),
                    anchor_ref: anchor_ref.to_string(),
                    max_mm,
                    weight,
                });
            }
        }
        if let Some(v) = root.get("courtyard_margin_mm").and_then(|x| x.as_f64()) {
            cfg.courtyard_margin_mm = v;
        }
        if let Some(v) = root.get("edge_margin_mm").and_then(|x| x.as_f64()) {
            cfg.edge_margin_mm = v;
        }
        if let Some(v) = root.get("hole_margin_mm").and_then(|x| x.as_f64()) {
            cfg.hole_margin_mm = v;
        }
        if let Some(v) = root.get("diff_clearance_mm").and_then(|x| x.as_f64()) {
            cfg.diff_clearance_mm = v;
        }
        if let Some(v) = root.get("num_starts").and_then(|x| x.as_f64()) {
            cfg.num_starts = (v.round() as usize).max(1);
        }
        if let Some(v) = root.get("sa_steps").and_then(|x| x.as_f64()) {
            cfg.sa_steps = (v.round() as usize).max(500);
        }
        if let Some(v) = root.get("route_top_k").and_then(|x| x.as_f64()) {
            cfg.route_top_k = v.round() as usize;
        }
        if let Some(v) = root.get("seed").and_then(|x| x.as_f64()) {
            cfg.seed = v.round() as u64;
        }
        Ok(cfg)
    }
}

#[inline]
fn snap05(v: f64) -> f64 {
    (v * 20.0).round() / 20.0
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[inline]
fn rot_mod360(r: f64) -> f64 {
    let mut x = r.rem_euclid(360.0);
    if (x - 360.0).abs() < 1e-6 {
        x = 0.0;
    }
    x
}

#[inline]
fn snap_rot90(r: f64) -> f64 {
    let q = (rot_mod360(r) / 90.0).round() as i32;
    ((q.rem_euclid(4)) * 90) as f64
}

#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1) ^ 0x9E37_79B9_7F4A_7C15)
    }
    #[inline]
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    #[inline]
    fn f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }
    #[inline]
    fn usize(&mut self, n: usize) -> usize {
        if n <= 1 {
            0
        } else {
            (self.next_u64() as usize) % n
        }
    }
    #[inline]
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f64()
    }
}

#[derive(Debug, Clone)]
struct ActivePin {
    fp_idx: usize,
    lx: f64,
    ly: f64,
    is_fcu: bool,
    has_inner_body: bool,
}

#[derive(Debug, Clone)]
struct ActiveNet {
    net_id: usize,
    #[allow(dead_code)]
    name: String,
    weight: f64,
    is_in2_rail: bool,
    pins: Vec<ActivePin>,
}

#[derive(Debug, Clone)]
struct StaticHoleObs {
    owner_fp: Option<usize>,
    a: Pt,
    b: Pt,
    r: f64,
}

#[derive(Debug, Clone)]
struct PreSegObs {
    a: Pt,
    b: Pt,
    half_w: f64,
    net_id: usize,
}

#[derive(Debug, Clone)]
pub struct ScoreBreakdown {
    pub total: f64,
    pub mst_mm: f64,
    pub crossings: usize,
    pub fixed_crossings: usize,
    pub orient_hits: usize,
    pub congestion: f64,
    pub max_dist_pen: f64,
    #[allow(dead_code)]
    pub align_bonus: f64,
}

pub struct PlacerContext {
    pub board: BoardModel,
    pub fps: Vec<FootprintInfo>,
    pub cfg: PlaceConfig,
    pub movable_indices: Vec<usize>,
    is_movable: Vec<bool>,
    allowed_rots: Vec<Vec<f64>>,
    rails: Vec<Option<RailConstraint>>,
    compat_group: Vec<String>,
    active_nets: Vec<ActiveNet>,
    fp_nets: Vec<Vec<usize>>, // for each fp_idx -> indices into active_nets
    holes: Vec<StaticHoleObs>,
    fcu_pre_segs: Vec<PreSegObs>,
    reg_bbox: BBox,
    cong_x0: f64,
    cong_y0: f64,
    cong_nx: usize,
    cong_ny: usize,
    cong_res: f64,
    cong_base_block: Vec<f64>,
    fp_inner_body_local: Vec<Option<BBox>>,
}

impl PlacerContext {
    pub fn new(
        board: BoardModel,
        fps: Vec<FootprintInfo>,
        cfg: PlaceConfig,
        extra_fcu_segs: &[Seg],
        extra_fcu_arcs: &[crate::model::ArcSeg],
    ) -> Self {
        let locked_set: HashSet<&str> = cfg.locked_refs.iter().map(|s| s.as_str()).collect();
        let explicit_mov: HashSet<&str> = cfg.movable_refs.iter().map(|s| s.as_str()).collect();
        let mut rail_map: HashMap<&str, &RailConstraint> = HashMap::new();
        for rc in &cfg.rail_constraints {
            rail_map.insert(rc.ref_name.as_str(), rc);
        }

        let n_fps = fps.len();
        let mut is_movable = vec![false; n_fps];
        let mut movable_indices = Vec::new();
        let mut allowed_rots = vec![vec![0.0, 90.0, 180.0, 270.0]; n_fps];
        let mut rails = vec![None; n_fps];
        let mut compat_group = vec![String::new(); n_fps];
        let mut fp_inner_body_local = vec![None; n_fps];

        for (i, fp) in fps.iter().enumerate() {
            compat_group[i] = format!("{}:{}", fp.side, fp.fp_id);
            if fp.pads.len() >= 2 {
                let c = fp.courtyard_local;
                let cx = 0.5 * (c.x0 + c.x1);
                let cy = 0.5 * (c.y0 + c.y1);
                let hw_core = ((c.x1 - c.x0) * 0.15).clamp(0.10, 0.45);
                let hh_core = ((c.y1 - c.y0) * 0.15).clamp(0.10, 0.45);
                fp_inner_body_local[i] = Some(BBox {
                    x0: cx - hw_core,
                    y0: cy - hh_core,
                    x1: cx + hw_core,
                    y1: cy + hh_core,
                });
            }

            if let Some(rc) = rail_map.get(fp.ref_name.as_str()) {
                rails[i] = Some((*rc).clone());
                if !rc.allowed_rots.is_empty() {
                    allowed_rots[i] = rc.allowed_rots.iter().map(|&r| snap_rot90(r)).collect();
                }
            } else if fp.side == 3 {
                // Mirrored B.Cu pads keep their existing rotation by default
                allowed_rots[i] = vec![rot_mod360(fp.rot_deg)];
            }

            if locked_set.contains(fp.ref_name.as_str()) {
                continue;
            }
            if fp.ref_name.is_empty() || fp.ref_name == "U1" {
                continue;
            }
            let in_explicit = if !explicit_mov.is_empty() {
                explicit_mov.contains(fp.ref_name.as_str())
            } else {
                let rx_ok = cfg
                    .movable_region_x
                    .map(|r| fp.pos.x >= r[0] && fp.pos.x <= r[1])
                    .unwrap_or(true);
                let ry_ok = cfg
                    .movable_region_y
                    .map(|r| fp.pos.y >= r[0] && fp.pos.y <= r[1])
                    .unwrap_or(true);
                rx_ok && ry_ok
            };
            if in_explicit {
                is_movable[i] = true;
                movable_indices.push(i);
            }
        }

        // Map ref_name -> fp_idx
        let ref_to_fp: HashMap<&str, usize> = fps
            .iter()
            .enumerate()
            .map(|(i, f)| (f.ref_name.as_str(), i))
            .collect();

        // Holes obstacle list (tagged with owner footprint if part of movable/locked footprint)
        let holes: Vec<StaticHoleObs> = board
            .holes
            .iter()
            .map(|h| StaticHoleObs {
                owner_fp: ref_to_fp.get(h.ref_name.as_str()).copied(),
                a: h.a,
                b: h.b,
                r: h.r,
            })
            .collect();

        // Fixed F.Cu obstacle segments (regulator_ck fixed segs + pre-routed diff pairs)
        let mut fcu_pre_segs = Vec::new();
        for s in board.fixed_segs.iter().chain(extra_fcu_segs.iter()) {
            if s.layer == LAYER_F && dist(s.a, s.b) > 1e-4 {
                fcu_pre_segs.push(PreSegObs {
                    a: s.a,
                    b: s.b,
                    half_w: s.width * 0.5,
                    net_id: s.net_id,
                });
            }
        }
        for a in extra_fcu_arcs {
            if a.layer == LAYER_F {
                let ch = a.to_chords(0.30);
                for w in ch.windows(2) {
                    if dist(w[0], w[1]) > 1e-4 {
                        fcu_pre_segs.push(PreSegObs {
                            a: w[0],
                            b: w[1],
                            half_w: a.width * 0.5,
                            net_id: a.net_id,
                        });
                    }
                }
            }
        }

        // Build active non-plane nets touching at least 1 movable footprint
        let mut net_pins_map: BTreeMap<usize, Vec<ActivePin>> = BTreeMap::new();
        for (fi, fp) in fps.iter().enumerate() {
            for lp in &fp.pads {
                if lp.is_npth || lp.net_name.is_empty() || lp.net_name.starts_with("unconnected-") {
                    continue;
                }
                let Some(&nid) = board.net_by_name.get(&lp.net_name) else {
                    continue;
                };
                let net = &board.nets[nid];
                if matches!(net.role, NetRole::GroundPlane | NetRole::UnusedNc) {
                    continue;
                }
                net_pins_map.entry(nid).or_default().push(ActivePin {
                    fp_idx: fi,
                    lx: lp.lx,
                    ly: lp.ly,
                    is_fcu: lp.layers.contains(&LAYER_F),
                    has_inner_body: fp_inner_body_local[fi].is_some(),
                });
            }
        }

        let mut active_nets = Vec::new();
        let mut fp_nets_set: Vec<HashSet<usize>> = vec![HashSet::new(); n_fps];
        for (nid, pins) in net_pins_map {
            if pins.len() < 2 {
                continue;
            }
            let touches_movable = pins.iter().any(|p| is_movable[p.fp_idx]);
            if !touches_movable {
                continue;
            }
            let net = &board.nets[nid];
            let is_in2_rail = net.role == NetRole::In2SupplyRail;
            let distinct_fps: HashSet<usize> = pins.iter().map(|p| p.fp_idx).collect();
            if distinct_fps.len() < 2 {
                continue;
            }
            let weight = if is_in2_rail {
                0.35
            } else if matches!(net.role, NetRole::UsbMcuPair | NetRole::UsbConnPair) {
                2.0
            } else if distinct_fps.len() == 2 {
                1.35
            } else {
                1.0
            };
            let an_idx = active_nets.len();
            for p in &pins {
                fp_nets_set[p.fp_idx].insert(an_idx);
            }
            active_nets.push(ActiveNet {
                net_id: nid,
                name: net.name.clone(),
                weight,
                is_in2_rail,
                pins,
            });
        }
        let fp_nets: Vec<Vec<usize>> = fp_nets_set
            .into_iter()
            .map(|s| {
                let mut v: Vec<usize> = s.into_iter().collect();
                v.sort_unstable();
                v
            })
            .collect();

        let rx = cfg.movable_region_x.unwrap_or([0.0, board.length]);
        let ry = cfg
            .movable_region_y
            .unwrap_or([-board.width * 0.5, board.width * 0.5]);
        let reg_bbox = BBox {
            x0: rx[0],
            y0: ry[0],
            x1: rx[1],
            y1: ry[1],
        };

        let cong_res = 0.50;
        let cong_x0 = (reg_bbox.x0 - 2.0).floor();
        let cong_y0 = (reg_bbox.y0 - 0.5).floor();
        let cong_nx = (((reg_bbox.x1 + 2.0) - cong_x0) / cong_res).ceil() as usize + 1;
        let cong_ny = (((reg_bbox.y1 + 0.5) - cong_y0) / cong_res).ceil() as usize + 1;
        let mut cong_base_block = vec![0.0; cong_nx * cong_ny];
        for h in &holes {
            let hbb = BBox::from_pts(&[h.a, h.b]).expanded(h.r + 0.40);
            if !hbb.overlaps(&BBox {
                x0: cong_x0,
                y0: cong_y0,
                x1: cong_x0 + (cong_nx as f64) * cong_res,
                y1: cong_y0 + (cong_ny as f64) * cong_res,
            }) {
                continue;
            }
            let gx0 = ((hbb.x0 - cong_x0) / cong_res).floor().max(0.0) as usize;
            let gx1 = (((hbb.x1 - cong_x0) / cong_res).floor() as usize).min(cong_nx - 1);
            let gy0 = ((hbb.y0 - cong_y0) / cong_res).floor().max(0.0) as usize;
            let gy1 = (((hbb.y1 - cong_y0) / cong_res).floor() as usize).min(cong_ny - 1);
            for iy in gy0..=gy1 {
                for ix in gx0..=gx1 {
                    cong_base_block[iy * cong_nx + ix] += 2.0;
                }
            }
        }

        Self {
            board,
            fps,
            cfg,
            movable_indices,
            is_movable,
            allowed_rots,
            rails,
            compat_group,
            active_nets,
            fp_nets,
            holes,
            fcu_pre_segs,
            reg_bbox,
            cong_x0,
            cong_y0,
            cong_nx,
            cong_ny,
            cong_res,
            cong_base_block,
            fp_inner_body_local,
        }
    }

    pub fn initial_poses(&self) -> Vec<(Pt, f64)> {
        self.fps.iter().map(|f| (f.pos, f.rot_deg)).collect()
    }

    #[inline]
    fn inside_board_with_margin(&self, pt: Pt, margin: f64) -> bool {
        self.board
            .edge
            .iter()
            .any(|ep| pt_poly_signed_dist(pt, ep) >= margin)
    }

    #[inline]
    fn rotated_inner_body(&self, fi: usize, pos: Pt, rot_deg: f64) -> Option<BBox> {
        let lb = self.fp_inner_body_local[fi]?;
        let fp = &self.fps[fi];
        let c0 = fp.transform_local_pt(pos, rot_deg, lb.x0, lb.y0);
        let c1 = fp.transform_local_pt(pos, rot_deg, lb.x1, lb.y0);
        let c2 = fp.transform_local_pt(pos, rot_deg, lb.x1, lb.y1);
        let c3 = fp.transform_local_pt(pos, rot_deg, lb.x0, lb.y1);
        Some(BBox::from_pts(&[c0, c1, c2, c3]))
    }

    /// Check legality for placing footprint `fi` at `(pos, rot_deg)` given all `poses`.
    pub fn is_legal_at(&self, poses: &[(Pt, f64)], fi: usize, pos: Pt, rot_deg: f64) -> bool {
        let fp = &self.fps[fi];

        // Rail constraint check
        if let Some(rc) = &self.rails[fi] {
            if rc.axis == "x" {
                if (pos.y - rc.fixed_coord).abs() > 0.02
                    || pos.x < rc.min - 1e-4
                    || pos.x > rc.max + 1e-4
                {
                    return false;
                }
            } else if (pos.x - rc.fixed_coord).abs() > 0.02
                || pos.y < rc.min - 1e-4
                || pos.y > rc.max + 1e-4
            {
                return false;
            }
        }

        let bb = fp.rotated_courtyard_bbox(pos, rot_deg);

        // Enforce movable region bounds if this footprint is movable (without rail override)
        if self.is_movable[fi] && self.rails[fi].is_none() {
            if let Some(rx) = self.cfg.movable_region_x {
                if bb.x0 < rx[0] || bb.x1 > rx[1] {
                    return false;
                }
            }
            if let Some(ry) = self.cfg.movable_region_y {
                if bb.y0 < ry[0] || bb.y1 > ry[1] {
                    return false;
                }
            }
        }

        // All 4 courtyard corners inside board outline by >= edge_margin_mm (skip for parts with rail overrides overhanging edge)
        let em = if self.rails[fi].is_some() {
            0.0
        } else {
            self.cfg.edge_margin_mm
        };
        if em > 0.0 {
            for pt in [
                Pt::new(bb.x0, bb.y0),
                Pt::new(bb.x1, bb.y0),
                Pt::new(bb.x1, bb.y1),
                Pt::new(bb.x0, bb.y1),
            ] {
                if !self.inside_board_with_margin(pt, em) {
                    return false;
                }
            }
        }

        // Rule areas (`no_tracks` / `no_pour`) on footprint side
        for area in &self.board.areas {
            if area.layers[fp.side] && (area.no_tracks || area.no_pour) {
                for poly in &area.polys {
                    let pbb = BBox::from_pts(poly);
                    if !pbb.overlaps(&bb) {
                        continue;
                    }
                    let corners = [
                        Pt::new(bb.x0, bb.y0),
                        Pt::new(bb.x1, bb.y0),
                        Pt::new(bb.x1, bb.y1),
                        Pt::new(bb.x0, bb.y1),
                    ];
                    if corners.iter().any(|&c| in_poly(c, poly))
                        || in_poly(pos, poly)
                        || (0..4).any(|k| {
                            let a = corners[k];
                            let b = corners[(k + 1) % 4];
                            crate::geom::seg_poly_dist(a, b, poly) < 0.05
                        })
                    {
                        return false;
                    }
                }
            }
        }

        // Same-side footprint courtyard-to-courtyard clearance
        let exp_bb = bb.expanded(self.cfg.courtyard_margin_mm * 0.5);
        for (oj, ofp) in self.fps.iter().enumerate() {
            if oj == fi {
                continue;
            }
            if ofp.side != fp.side {
                continue;
            }
            let (opos, orot) = poses[oj];
            let obb = ofp
                .rotated_courtyard_bbox(opos, orot)
                .expanded(self.cfg.courtyard_margin_mm * 0.5);
            if exp_bb.overlaps(&obb) {
                return false;
            }
        }

        // Holes (NPTH / PTH drills belonging to other parts)
        let hm = self.cfg.hole_margin_mm;
        for h in &self.holes {
            if h.owner_fp == Some(fi) {
                continue;
            }
            let r_tot = h.r + hm;
            let hbb = BBox::from_pts(&[h.a, h.b]).expanded(r_tot);
            if !hbb.overlaps(&bb) {
                continue;
            }
            // Exact capsule-to-courtyard-box check
            if h.a.x >= bb.x0 && h.a.x <= bb.x1 && h.a.y >= bb.y0 && h.a.y <= bb.y1 {
                return false;
            }
            let corners = [
                Pt::new(bb.x0, bb.y0),
                Pt::new(bb.x1, bb.y0),
                Pt::new(bb.x1, bb.y1),
                Pt::new(bb.x0, bb.y1),
            ];
            for k in 0..4 {
                if seg_seg_dist(h.a, h.b, corners[k], corners[(k + 1) % 4]) < r_tot {
                    return false;
                }
            }
        }

        // Pre-routed fixed / differential pair segments on F.Cu
        if fp.side == LAYER_F && !self.fcu_pre_segs.is_empty() {
            let rad = rot_deg.to_radians();
            let cos_r = rad.cos();
            let sin_r = rad.sin();
            for lp in &fp.pads {
                if lp.is_npth || !lp.layers.contains(&LAYER_F) {
                    continue;
                }
                let net_id = self.board.net_by_name.get(&lp.net_name).copied().unwrap_or(usize::MAX);
                let px = pos.x + lp.lx * cos_r + lp.ly * sin_r;
                let py = pos.y - lp.lx * sin_r + lp.ly * cos_r;
                let pc = Pt::new(px, py);
                let p_rad = 0.5 * lp.w.max(lp.h);
                for seg in &self.fcu_pre_segs {
                    if seg.net_id == net_id {
                        continue;
                    }
                    let req = p_rad + seg.half_w + self.cfg.diff_clearance_mm;
                    if pt_seg_dist(pc, seg.a, seg.b) < req {
                        return false;
                    }
                }
            }
        }

        true
    }

    pub fn all_legal(&self, poses: &[(Pt, f64)]) -> bool {
        self.movable_indices
            .iter()
            .all(|&fi| self.is_legal_at(poses, fi, poses[fi].0, poses[fi].1))
    }

    /// Snap any illegal movable parts onto the nearest legal `0.05 mm` grid cell across allowed rotations.
    pub fn legalize_poses(&self, poses: &mut [(Pt, f64)]) -> bool {
        for &fi in &self.movable_indices {
            if self.is_legal_at(poses, fi, poses[fi].0, poses[fi].1) {
                continue;
            }
            let base_p = poses[fi].0;
            let orig_r = poses[fi].1;
            let mut found = None;
            'search: for ring in 0..=80 {
                let rad = (ring as f64) * 0.25;
                let steps = if ring == 0 { 1 } else { (8 * ring).min(32) };
                for s in 0..steps {
                    let ang = 2.0 * std::f64::consts::PI * (s as f64) / (steps as f64);
                    let mut cand = Pt::new(snap05(base_p.x + rad * ang.cos()), snap05(base_p.y + rad * ang.sin()));
                    if let Some(rc) = &self.rails[fi] {
                        if rc.axis == "x" {
                            cand = Pt::new(cand.x.clamp(rc.min, rc.max), rc.fixed_coord);
                        } else {
                            cand = Pt::new(rc.fixed_coord, cand.y.clamp(rc.min, rc.max));
                        }
                    }
                    for &r in &self.allowed_rots[fi] {
                        let rr = if (r - orig_r).abs() < 1e-3 { r } else { r };
                        if self.is_legal_at(poses, fi, cand, rr) {
                            found = Some((cand, rr));
                            break 'search;
                        }
                    }
                }
            }
            if let Some(p) = found {
                poses[fi] = p;
            } else {
                return false;
            }
        }
        true
    }

    /// Evaluate the routability-oriented placement objective.
    pub fn eval_cost(&self, poses: &[(Pt, f64)]) -> ScoreBreakdown {
        let mut mst_mm = 0.0;
        let mut weighted_mst = 0.0;
        let mut fcu_edges: Vec<(usize, Pt, Pt, usize, usize, bool, bool)> = Vec::with_capacity(64);
        let mut cong_grid = self.cong_base_block.clone();

        // Reusable Prim buffers (small, ~2-8 pins per net)
        let mut pts_buf: Vec<(Pt, usize, bool, bool)> = Vec::with_capacity(16);
        let mut in_tree = [false; 64];
        let mut min_d = [0.0f64; 64];
        let mut parent = [0usize; 64];

        for net in &self.active_nets {
            pts_buf.clear();
            for p in &net.pins {
                let (pos, rot) = poses[p.fp_idx];
                let wp = self.fps[p.fp_idx].transform_local_pt(pos, rot, p.lx, p.ly);
                pts_buf.push((wp, p.fp_idx, p.is_fcu, p.has_inner_body));
            }
            let n = pts_buf.len();
            if n < 2 || n > 64 {
                continue;
            }
            for k in 0..n {
                in_tree[k] = false;
                min_d[k] = f64::INFINITY;
                parent[k] = 0;
            }
            in_tree[0] = true;
            for k in 1..n {
                min_d[k] = dist(pts_buf[0].0, pts_buf[k].0);
                parent[k] = 0;
            }
            let mut net_len = 0.0;
            for _ in 1..n {
                let mut best_u = usize::MAX;
                let mut best_d = f64::INFINITY;
                for k in 1..n {
                    if !in_tree[k] && min_d[k] < best_d {
                        best_d = min_d[k];
                        best_u = k;
                    }
                }
                if best_u == usize::MAX {
                    break;
                }
                in_tree[best_u] = true;
                let (pa, fa, fcu_a, body_a) = pts_buf[parent[best_u]];
                let (pb, fb, fcu_b, body_b) = pts_buf[best_u];
                if fa != fb {
                    net_len += best_d;
                    if fcu_a && fcu_b && !net.is_in2_rail && best_d > 0.05 {
                        fcu_edges.push((net.net_id, pa, pb, fa, fb, body_a, body_b));
                    }
                    if !net.is_in2_rail && best_d > 0.15 {
                        // Rasterize edge onto coarse 0.5 mm channel congestion map
                        let steps = ((best_d / (self.cong_res * 0.85)).ceil() as usize).clamp(1, 48);
                        for s in 0..=steps {
                            let t = (s as f64) / (steps as f64);
                            let x = pa.x + (pb.x - pa.x) * t;
                            let y = pa.y + (pb.y - pa.y) * t;
                            let ix = ((x - self.cong_x0) / self.cong_res).floor() as isize;
                            let iy = ((y - self.cong_y0) / self.cong_res).floor() as isize;
                            if ix >= 0
                                && ix < self.cong_nx as isize
                                && iy >= 0
                                && iy < self.cong_ny as isize
                            {
                                cong_grid[(iy as usize) * self.cong_nx + (ix as usize)] += 0.65;
                            }
                        }
                    }
                }
                for k in 1..n {
                    if !in_tree[k] {
                        let d = dist(pb, pts_buf[k].0);
                        if d < min_d[k] {
                            min_d[k] = d;
                            parent[k] = best_u;
                        }
                    }
                }
            }
            mst_mm += net_len;
            weighted_mst += net.weight * net_len;
        }

        // Exact planar F.Cu MST crossing count
        let mut crossings = 0usize;
        let ne = fcu_edges.len();
        for i in 0..ne {
            let (nid_a, a0, a1, _, _, _, _) = fcu_edges[i];
            for j in (i + 1)..ne {
                let (nid_b, b0, b1, _, _, _, _) = fcu_edges[j];
                if nid_a == nid_b {
                    continue;
                }
                if dist(a0, b0) < 0.03
                    || dist(a0, b1) < 0.03
                    || dist(a1, b0) < 0.03
                    || dist(a1, b1) < 0.03
                {
                    continue;
                }
                if seg_cross(a0, a1, b0, b1) {
                    crossings += 1;
                }
            }
        }

        // Crossings against pre-routed F.Cu tracks (differential pairs, fixed regulator tracks)
        let mut fixed_crossings = 0usize;
        if !self.fcu_pre_segs.is_empty() {
            for &(nid, a0, a1, _, _, _, _) in &fcu_edges {
                for fs in &self.fcu_pre_segs {
                    if fs.net_id == nid {
                        continue;
                    }
                    if seg_cross(a0, a1, fs.a, fs.b) {
                        fixed_crossings += 1;
                    }
                }
            }
        }

        // Orientation / own-body self-blocking check for movable components
        let mut orient_hits = 0usize;
        for &(_, pa, pb, fa, fb, body_a, body_b) in &fcu_edges {
            if self.is_movable[fa] && body_a {
                if let Some(ibb) = self.rotated_inner_body(fa, poses[fa].0, poses[fa].1) {
                    if !(pa.x >= ibb.x0 && pa.x <= ibb.x1 && pa.y >= ibb.y0 && pa.y <= ibb.y1) {
                        let c = [
                            Pt::new(ibb.x0, ibb.y0),
                            Pt::new(ibb.x1, ibb.y0),
                            Pt::new(ibb.x1, ibb.y1),
                            Pt::new(ibb.x0, ibb.y1),
                        ];
                        if (0..4).any(|k| seg_seg_dist(pa, pb, c[k], c[(k + 1) % 4]) < 1e-6) {
                            orient_hits += 1;
                        }
                    }
                }
            }
            if self.is_movable[fb] && body_b {
                if let Some(ibb) = self.rotated_inner_body(fb, poses[fb].0, poses[fb].1) {
                    if !(pb.x >= ibb.x0 && pb.x <= ibb.x1 && pb.y >= ibb.y0 && pb.y <= ibb.y1) {
                        let c = [
                            Pt::new(ibb.x0, ibb.y0),
                            Pt::new(ibb.x1, ibb.y0),
                            Pt::new(ibb.x1, ibb.y1),
                            Pt::new(ibb.x0, ibb.y1),
                        ];
                        if (0..4).any(|k| seg_seg_dist(pa, pb, c[k], c[(k + 1) % 4]) < 1e-6) {
                            orient_hits += 1;
                        }
                    }
                }
            }
        }

        // Add courtyard blockage to congestion map and score overloaded cells
        for &fi in &self.movable_indices {
            let bb = self.fps[fi].rotated_courtyard_bbox(poses[fi].0, poses[fi].1);
            let gx0 = ((bb.x0 - self.cong_x0) / self.cong_res).floor().max(0.0) as usize;
            let gx1 = (((bb.x1 - self.cong_x0) / self.cong_res).floor() as usize).min(self.cong_nx - 1);
            let gy0 = ((bb.y0 - self.cong_y0) / self.cong_res).floor().max(0.0) as usize;
            let gy1 = (((bb.y1 - self.cong_y0) / self.cong_res).floor() as usize).min(self.cong_ny - 1);
            for iy in gy0..=gy1 {
                for ix in gx0..=gx1 {
                    cong_grid[iy * self.cong_nx + ix] += 0.50;
                }
            }
        }
        let mut congestion = 0.0;
        for &val in &cong_grid {
            let excess = val - 2.6;
            if excess > 0.0 {
                congestion += excess * excess;
            }
        }

        // Max-distance constraints
        let mut max_dist_pen = 0.0;
        if !self.cfg.max_dist_constraints.is_empty() {
            for mdc in &self.cfg.max_dist_constraints {
                if let (Some(i), Some(j)) = (
                    self.fps.iter().position(|f| f.ref_name == mdc.ref_name),
                    self.fps.iter().position(|f| f.ref_name == mdc.anchor_ref),
                ) {
                    let d = dist(poses[i].0, poses[j].0);
                    if d > mdc.max_mm {
                        let ex = d - mdc.max_mm;
                        max_dist_pen += mdc.weight * ex * ex;
                    }
                }
            }
        }

        // Mild DFM row/column alignment reward for same-footprint movable neighbors
        let mut aligned = 0usize;
        let nm = self.movable_indices.len();
        for a in 0..nm {
            let ia = self.movable_indices[a];
            for b in (a + 1)..nm {
                let ib = self.movable_indices[b];
                if self.compat_group[ia] != self.compat_group[ib] {
                    continue;
                }
                let pa = poses[ia].0;
                let pb = poses[ib].0;
                if dist(pa, pb) < 6.0 && ((pa.x - pb.x).abs() < 0.051 || (pa.y - pb.y).abs() < 0.051) {
                    aligned += 1;
                }
            }
        }
        let align_bonus = -0.06 * (aligned as f64);

        let total = weighted_mst
            + 4.5 * (crossings as f64)
            + 3.5 * (fixed_crossings as f64)
            + 1.6 * (orient_hits as f64)
            + 0.35 * congestion
            + max_dist_pen
            + align_bonus;

        ScoreBreakdown {
            total,
            mst_mm,
            crossings,
            fixed_crossings,
            orient_hits,
            congestion,
            max_dist_pen,
            align_bonus,
        }
    }

    /// Stage 1: Pin-accurate force-directed seed + greedy 4-way rotation + legalization.
    pub fn force_directed_seed(&self, rng: &mut Rng) -> Vec<(Pt, f64)> {
        let mut poses = self.initial_poses();
        // Start movable parts from slightly jittered force targets
        for &fi in &self.movable_indices {
            if let Some(rc) = &self.rails[fi] {
                if rc.axis == "x" {
                    poses[fi].0.y = rc.fixed_coord;
                } else {
                    poses[fi].0.x = rc.fixed_coord;
                }
            } else {
                poses[fi].0.x = (poses[fi].0.x + rng.range(-1.0, 1.0))
                    .clamp(self.reg_bbox.x0 + 1.0, self.reg_bbox.x1 - 1.0);
                poses[fi].0.y = (poses[fi].0.y + rng.range(-1.0, 1.0))
                    .clamp(self.reg_bbox.y0 + 1.0, self.reg_bbox.y1 - 1.0);
            }
        }

        let n_fps = self.fps.len();
        let mut forces = vec![Pt::new(0.0, 0.0); n_fps];
        for iter in 0..140 {
            for f in &mut forces {
                *f = Pt::new(0.0, 0.0);
            }
            let step = 0.25 * (1.0 - (iter as f64) / 160.0);

            // Pin-to-pin spring attraction toward net centroid
            for net in &self.active_nets {
                let mut cx = 0.0;
                let mut cy = 0.0;
                let mut cnt = 0.0;
                for p in &net.pins {
                    let wp = self.fps[p.fp_idx].transform_local_pt(
                        poses[p.fp_idx].0,
                        poses[p.fp_idx].1,
                        p.lx,
                        p.ly,
                    );
                    cx += wp.x;
                    cy += wp.y;
                    cnt += 1.0;
                }
                if cnt < 2.0 {
                    continue;
                }
                cx /= cnt;
                cy /= cnt;
                for p in &net.pins {
                    if !self.is_movable[p.fp_idx] {
                        continue;
                    }
                    let wp = self.fps[p.fp_idx].transform_local_pt(
                        poses[p.fp_idx].0,
                        poses[p.fp_idx].1,
                        p.lx,
                        p.ly,
                    );
                    forces[p.fp_idx].x += net.weight * (cx - wp.x);
                    forces[p.fp_idx].y += net.weight * (cy - wp.y);
                }
            }

            // Soft courtyard overlap repulsion
            for &fi in &self.movable_indices {
                let bb_a = self.fps[fi]
                    .rotated_courtyard_bbox(poses[fi].0, poses[fi].1)
                    .expanded(self.cfg.courtyard_margin_mm);
                for (oj, ofp) in self.fps.iter().enumerate() {
                    if oj == fi || ofp.side != self.fps[fi].side {
                        continue;
                    }
                    let bb_b = ofp
                        .rotated_courtyard_bbox(poses[oj].0, poses[oj].1)
                        .expanded(self.cfg.courtyard_margin_mm);
                    if bb_a.overlaps(&bb_b) {
                        let ox = bb_a.x1.min(bb_b.x1) - bb_a.x0.max(bb_b.x0);
                        let oy = bb_a.y1.min(bb_b.y1) - bb_a.y0.max(bb_b.y0);
                        let ca = 0.5 * (bb_a.x0 + bb_a.x1);
                        let cb = 0.5 * (bb_b.x0 + bb_b.x1);
                        let ya = 0.5 * (bb_a.y0 + bb_a.y1);
                        let yb = 0.5 * (bb_b.y0 + bb_b.y1);
                        if ox < oy {
                            let sgn = if ca >= cb { 1.0 } else { -1.0 };
                            forces[fi].x += sgn * (ox + 0.3) * 6.0;
                        } else {
                            let sgn = if ya >= yb { 1.0 } else { -1.0 };
                            forces[fi].y += sgn * (oy + 0.3) * 6.0;
                        }
                    }
                }
            }

            for &fi in &self.movable_indices {
                let fx = forces[fi].x.clamp(-3.0, 3.0);
                let fy = forces[fi].y.clamp(-3.0, 3.0);
                if let Some(rc) = &self.rails[fi] {
                    if rc.axis == "x" {
                        poses[fi].0.x = (poses[fi].0.x + fx * step).clamp(rc.min, rc.max);
                        poses[fi].0.y = rc.fixed_coord;
                    } else {
                        poses[fi].0.x = rc.fixed_coord;
                        poses[fi].0.y = (poses[fi].0.y + fy * step).clamp(rc.min, rc.max);
                    }
                } else {
                    poses[fi].0.x = (poses[fi].0.x + fx * step)
                        .clamp(self.reg_bbox.x0 + 0.6, self.reg_bbox.x1 - 0.6);
                    poses[fi].0.y = (poses[fi].0.y + fy * step)
                        .clamp(self.reg_bbox.y0 + 0.6, self.reg_bbox.y1 - 0.6);
                }
            }
        }

        // Snap to 0.05 mm grid and legalize
        for &fi in &self.movable_indices {
            poses[fi].0.x = snap05(poses[fi].0.x);
            poses[fi].0.y = snap05(poses[fi].0.y);
            let ridx = rng.usize(self.allowed_rots[fi].len());
            poses[fi].1 = self.allowed_rots[fi][ridx];
        }
        if !self.legalize_poses(&mut poses) {
            poses = self.initial_poses();
        }
        // Greedy 4-way rotation polish
        for &fi in &self.movable_indices {
            let mut best_r = poses[fi].1;
            let mut best_c = self.eval_cost(&poses).total;
            for &r in &self.allowed_rots[fi] {
                if self.is_legal_at(&poses, fi, poses[fi].0, r) {
                    poses[fi].1 = r;
                    let c = self.eval_cost(&poses).total;
                    if c < best_c {
                        best_c = c;
                        best_r = r;
                    }
                }
            }
            poses[fi].1 = best_r;
        }
        poses
    }

    fn connected_centroid_for(&self, poses: &[(Pt, f64)], fi: usize) -> Pt {
        let mut sx = 0.0;
        let mut sy = 0.0;
        let mut sw = 0.0;
        for &ni in &self.fp_nets[fi] {
            let net = &self.active_nets[ni];
            for p in &net.pins {
                if p.fp_idx == fi {
                    continue;
                }
                let wp = self.fps[p.fp_idx].transform_local_pt(
                    poses[p.fp_idx].0,
                    poses[p.fp_idx].1,
                    p.lx,
                    p.ly,
                );
                sx += net.weight * wp.x;
                sy += net.weight * wp.y;
                sw += net.weight;
            }
        }
        if sw > 1e-6 {
            Pt::new(sx / sw, sy / sw)
        } else {
            poses[fi].0
        }
    }

    /// Stage 2: Single Simulated Annealing chain + deterministic local polish.
    pub fn run_sa_chain(&self, start_id: usize) -> (ScoreBreakdown, Vec<(Pt, f64)>) {
        let mut rng = Rng::new(self.cfg.seed.wrapping_add((start_id as u64) * 1_000_003));
        let mut poses = if start_id % 2 == 0 {
            let mut p = self.initial_poses();
            if start_id > 0 {
                // Lightly perturb some movable parts
                for _ in 0..8 {
                    let fi = self.movable_indices[rng.usize(self.movable_indices.len())];
                    let dx = snap05(rng.range(-1.5, 1.5));
                    let dy = snap05(rng.range(-1.5, 1.5));
                    let np = if let Some(rc) = &self.rails[fi] {
                        if rc.axis == "x" {
                            Pt::new((p[fi].0.x + dx).clamp(rc.min, rc.max), rc.fixed_coord)
                        } else {
                            Pt::new(rc.fixed_coord, (p[fi].0.y + dy).clamp(rc.min, rc.max))
                        }
                    } else {
                        Pt::new(p[fi].0.x + dx, p[fi].0.y + dy)
                    };
                    let nr = self.allowed_rots[fi][rng.usize(self.allowed_rots[fi].len())];
                    if self.is_legal_at(&p, fi, np, nr) {
                        p[fi] = (np, nr);
                    }
                }
            }
            p
        } else {
            self.force_directed_seed(&mut rng)
        };

        if self.movable_indices.is_empty() {
            return (self.eval_cost(&poses), poses);
        }

        let mut cur_score = self.eval_cost(&poses);
        let mut cur_cost = cur_score.total;
        let mut best_poses = poses.clone();
        let mut best_score = cur_score.clone();

        let nm = self.movable_indices.len();
        let t_start = 6.0f64;
        let t_end = 0.03f64;
        let steps = self.cfg.sa_steps.max(100);

        for step in 0..steps {
            let frac = (step as f64) / (steps as f64);
            let temp = t_start * (t_end / t_start).powf(frac);
            let move_r = 4.5 * (0.12 / 4.5_f64).powf(frac);
            let roll = rng.f64();

            if roll < 0.42 {
                // Move 1: shift (dx, dy) quantized to 0.05 mm
                let fi = self.movable_indices[rng.usize(nm)];
                let dx = snap05(rng.range(-move_r, move_r));
                let dy = snap05(rng.range(-move_r, move_r));
                if dx.abs() < 1e-4 && dy.abs() < 1e-4 {
                    continue;
                }
                let np = if let Some(rc) = &self.rails[fi] {
                    if rc.axis == "x" {
                        Pt::new((poses[fi].0.x + dx).clamp(rc.min, rc.max), rc.fixed_coord)
                    } else {
                        Pt::new(rc.fixed_coord, (poses[fi].0.y + dy).clamp(rc.min, rc.max))
                    }
                } else {
                    Pt::new(poses[fi].0.x + dx, poses[fi].0.y + dy)
                };
                if !self.is_legal_at(&poses, fi, np, poses[fi].1) {
                    continue;
                }
                let old = poses[fi];
                poses[fi].0 = np;
                let ns = self.eval_cost(&poses);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                    }
                } else {
                    poses[fi] = old;
                }
            } else if roll < 0.62 {
                // Move 2: centroid jump + best rotation
                let fi = self.movable_indices[rng.usize(nm)];
                let cen = self.connected_centroid_for(&poses, fi);
                let np = if let Some(rc) = &self.rails[fi] {
                    if rc.axis == "x" {
                        Pt::new(snap05(cen.x + rng.range(-1.5, 1.5)).clamp(rc.min, rc.max), rc.fixed_coord)
                    } else {
                        Pt::new(rc.fixed_coord, snap05(cen.y + rng.range(-1.5, 1.5)).clamp(rc.min, rc.max))
                    }
                } else {
                    Pt::new(
                        snap05(cen.x + rng.range(-1.5, 1.5)),
                        snap05(cen.y + rng.range(-1.5, 1.5)),
                    )
                };
                let nr = self.allowed_rots[fi][rng.usize(self.allowed_rots[fi].len())];
                if !self.is_legal_at(&poses, fi, np, nr) {
                    continue;
                }
                let old = poses[fi];
                poses[fi] = (np, nr);
                let ns = self.eval_cost(&poses);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                    }
                } else {
                    poses[fi] = old;
                }
            } else if roll < 0.80 {
                // Move 3: rotate (with tiny nudge)
                let fi = self.movable_indices[rng.usize(nm)];
                if self.allowed_rots[fi].len() <= 1 {
                    continue;
                }
                let nr = self.allowed_rots[fi][rng.usize(self.allowed_rots[fi].len())];
                let dx = if rng.f64() < 0.5 { 0.0 } else { snap05(rng.range(-0.45, 0.45)) };
                let dy = if rng.f64() < 0.5 { 0.0 } else { snap05(rng.range(-0.45, 0.45)) };
                let np = if let Some(rc) = &self.rails[fi] {
                    if rc.axis == "x" {
                        Pt::new((poses[fi].0.x + dx).clamp(rc.min, rc.max), rc.fixed_coord)
                    } else {
                        Pt::new(rc.fixed_coord, (poses[fi].0.y + dy).clamp(rc.min, rc.max))
                    }
                } else {
                    Pt::new(poses[fi].0.x + dx, poses[fi].0.y + dy)
                };
                if !self.is_legal_at(&poses, fi, np, nr) {
                    continue;
                }
                let old = poses[fi];
                poses[fi] = (np, nr);
                let ns = self.eval_cost(&poses);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                    }
                } else {
                    poses[fi] = old;
                }
            } else if roll < 0.92 {
                // Move 4: pairwise swap of two compatible movable parts
                if nm < 2 {
                    continue;
                }
                let ia = self.movable_indices[rng.usize(nm)];
                let mut cand_b = Vec::new();
                for &ib in &self.movable_indices {
                    if ib != ia && self.compat_group[ib] == self.compat_group[ia] {
                        cand_b.push(ib);
                    }
                }
                let ib = if !cand_b.is_empty() {
                    cand_b[rng.usize(cand_b.len())]
                } else {
                    let pick = self.movable_indices[rng.usize(nm)];
                    if pick == ia || self.rails[ia].is_some() || self.rails[pick].is_some() {
                        continue;
                    }
                    pick
                };
                let old_a = poses[ia];
                let old_b = poses[ib];
                let ra = self.allowed_rots[ia][rng.usize(self.allowed_rots[ia].len())];
                let rb = self.allowed_rots[ib][rng.usize(self.allowed_rots[ib].len())];
                poses[ia] = (old_b.0, ra);
                poses[ib] = (old_a.0, rb);
                if !self.is_legal_at(&poses, ia, poses[ia].0, poses[ia].1)
                    || !self.is_legal_at(&poses, ib, poses[ib].0, poses[ib].1)
                {
                    poses[ia] = old_a;
                    poses[ib] = old_b;
                    continue;
                }
                let ns = self.eval_cost(&poses);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                    }
                } else {
                    poses[ia] = old_a;
                    poses[ib] = old_b;
                }
            } else {
                // Move 5: 1-hop cluster shift or row/col snap
                let fi = self.movable_indices[rng.usize(nm)];
                if rng.f64() < 0.5 {
                    let dx = snap05(rng.range(-1.2, 1.2));
                    let dy = snap05(rng.range(-1.2, 1.2));
                    let mut grp = vec![fi];
                    for &ni in &self.fp_nets[fi] {
                        for p in &self.active_nets[ni].pins {
                            if self.is_movable[p.fp_idx]
                                && self.rails[p.fp_idx].is_none()
                                && !grp.contains(&p.fp_idx)
                                && grp.len() < 4
                            {
                                grp.push(p.fp_idx);
                            }
                        }
                    }
                    let saved: Vec<(usize, (Pt, f64))> = grp.iter().map(|&idx| (idx, poses[idx])).collect();
                    for &idx in &grp {
                        if self.rails[idx].is_none() {
                            poses[idx].0.x += dx;
                            poses[idx].0.y += dy;
                        }
                    }
                    let ok = grp
                        .iter()
                        .all(|&idx| self.is_legal_at(&poses, idx, poses[idx].0, poses[idx].1));
                    if !ok {
                        for (idx, p) in saved {
                            poses[idx] = p;
                        }
                        continue;
                    }
                    let ns = self.eval_cost(&poses);
                    let dc = ns.total - cur_cost;
                    if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                        cur_cost = ns.total;
                        cur_score = ns;
                        if cur_cost < best_score.total {
                            best_score = cur_score.clone();
                            best_poses = poses.clone();
                        }
                    } else {
                        for (idx, p) in saved {
                            poses[idx] = p;
                        }
                    }
                } else {
                    let partner = self.movable_indices[rng.usize(nm)];
                    if partner == fi || self.rails[fi].is_some() {
                        continue;
                    }
                    let old = poses[fi];
                    let np = if rng.f64() < 0.5 {
                        Pt::new(poses[partner].0.x, poses[fi].0.y)
                    } else {
                        Pt::new(poses[fi].0.x, poses[partner].0.y)
                    };
                    if !self.is_legal_at(&poses, fi, np, poses[fi].1) {
                        continue;
                    }
                    poses[fi].0 = np;
                    let ns = self.eval_cost(&poses);
                    let dc = ns.total - cur_cost;
                    if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                        cur_cost = ns.total;
                        cur_score = ns;
                        if cur_cost < best_score.total {
                            best_score = cur_score.clone();
                            best_poses = poses.clone();
                        }
                    } else {
                        poses[fi] = old;
                    }
                }
            }
        }

        // Final deterministic coordinate-descent + rotation polish on best_poses
        poses = best_poses;
        cur_score = best_score;
        let nudges = [
            Pt::new(0.0, 0.0),
            Pt::new(0.10, 0.0),
            Pt::new(-0.10, 0.0),
            Pt::new(0.0, 0.10),
            Pt::new(0.0, -0.10),
            Pt::new(0.25, 0.0),
            Pt::new(-0.25, 0.0),
            Pt::new(0.0, 0.25),
            Pt::new(0.0, -0.25),
            Pt::new(0.50, 0.0),
            Pt::new(-0.50, 0.0),
            Pt::new(0.0, 0.50),
            Pt::new(0.0, -0.50),
        ];
        for _pass in 0..2 {
            let mut improved = false;
            for &fi in &self.movable_indices {
                let mut best_local = poses[fi];
                let mut best_local_score = cur_score.clone();
                for &d in &nudges {
                    let np = if let Some(rc) = &self.rails[fi] {
                        if rc.axis == "x" {
                            Pt::new((best_local.0.x + d.x).clamp(rc.min, rc.max), rc.fixed_coord)
                        } else {
                            Pt::new(rc.fixed_coord, (best_local.0.y + d.y).clamp(rc.min, rc.max))
                        }
                    } else {
                        Pt::new(snap05(best_local.0.x + d.x), snap05(best_local.0.y + d.y))
                    };
                    for &r in &self.allowed_rots[fi] {
                        if self.is_legal_at(&poses, fi, np, r) {
                            poses[fi] = (np, r);
                            let sc = self.eval_cost(&poses);
                            if sc.total + 1e-6 < best_local_score.total {
                                best_local = (np, r);
                                best_local_score = sc;
                                improved = true;
                            }
                        }
                    }
                }
                poses[fi] = best_local;
                cur_score = best_local_score;
            }
            if !improved {
                break;
            }
        }
        (cur_score, poses)
    }

    pub fn poses_l1_diff(&self, a: &[(Pt, f64)], b: &[(Pt, f64)]) -> f64 {
        let mut s = 0.0;
        for &fi in &self.movable_indices {
            s += (a[fi].0.x - b[fi].0.x).abs() + (a[fi].0.y - b[fi].0.y).abs();
            if (rot_mod360(a[fi].1) - rot_mod360(b[fi].1)).abs() > 1.0 {
                s += 0.5;
            }
        }
        s
    }
}

pub struct RouteEvalResult {
    #[allow(dead_code)]
    pub cand_id: usize,
    pub label: String,
    pub sa_score: ScoreBreakdown,
    pub poses: Vec<(Pt, f64)>,
    pub converged: bool,
    pub total_vias: usize,
    pub region_vias: usize,
    pub region_sig_vias: usize,
    pub drc_viols: usize,
    pub unconn: usize,
}

fn eval_candidate_with_router(
    cand_id: usize,
    label: &str,
    ctx: &PlacerContext,
    poses: &[(Pt, f64)],
    sa_score: &ScoreBreakdown,
    plan: Option<&Path>,
    rules: Option<&drc::DruRules>,
) -> RouteEvalResult {
    let board_c = apply_footprint_poses_to_board(&ctx.board, &ctx.fps, poses);
    let rplan = match plan {
        Some(p) => RoutingPlan::load_file(p, &board_c).unwrap_or_else(|_| RoutingPlan::empty(board_c.nets.len())),
        None => RoutingPlan::empty(board_c.nets.len()),
    };
    let tasks = clusters::build_net_tasks(&board_c);
    let mut grid = RoutingGrid::build(&board_c);
    let mut limits = SolverLimits::default();
    limits.max_iters = 55;
    limits.max_stagnant = 14;
    limits.max_secs = 45.0;
    limits.stuck_dir = None;
    limits.fail_on_stall = false;

    let (routes, stuck) = solver::solve_board(&board_c, &mut grid, &tasks, &rplan, &limits);
    let incomplete = routes.iter().filter(|r| !r.complete).count();
    let converged = stuck.is_none() && incomplete == 0;

    let (raw_segs, pre_arcs, mut vias, locked_nets) = tidy::routes_to_segments(&board_c, &routes);
    let segs = tidy::tidy_segments(&board_c, raw_segs, &pre_arcs, &vias, &locked_nets);
    let (mut segs, mut arcs) =
        rubberband::rubberband_and_fit_arcs(&board_c, &grid, segs, &pre_arcs, &vias, &locked_nets);
    stitch::stitch_pour_islands(&board_c, &grid, &segs, &arcs, &mut vias, &[]);
    let power_polys = polygons::grow_power_polygons(&board_c, &grid, &mut segs, &mut arcs, &vias);
    stitch::stitch_pour_islands(&board_c, &grid, &segs, &arcs, &mut vias, &power_polys);
    tidy::tie_dangling_fixed_stubs(&board_c, &mut segs, &arcs, &vias);

    let (rep, _filled) = drc::run_full_drc_with_pour(&board_c, &segs, &arcs, &vias, &power_polys, rules);
    let x_cut = ctx.reg_bbox.x0 - 3.0;
    let region_vias = vias
        .iter()
        .filter(|v| v.xy.x >= x_cut && v.xy.x <= ctx.reg_bbox.x1 + 2.0)
        .count();
    let region_sig_vias = vias
        .iter()
        .filter(|v| {
            v.xy.x >= x_cut
                && v.xy.x <= ctx.reg_bbox.x1 + 2.0
                && !matches!(
                    board_c.nets[v.net_id].role,
                    crate::model::NetRole::GroundPlane | crate::model::NetRole::In2SupplyRail
                )
                && !matches!(
                    board_c.nets[v.net_id].name.as_str(),
                    "GND" | "AGND" | "+3V3_DIG" | "+3V3_ANA" | "+5V_VBUS" | "+1V1_CORE"
                )
        })
        .count();

    RouteEvalResult {
        cand_id,
        label: label.to_string(),
        sa_score: sa_score.clone(),
        poses: poses.to_vec(),
        converged,
        total_vias: vias.len(),
        region_vias,
        region_sig_vias,
        drc_viols: rep.violations.len(),
        unconn: rep.unconnected.len(),
    }
}

pub fn run_place_cli(args: &[String]) {
    if args.len() < 3 {
        eprintln!(
            "Usage: rroute --place <board.kicad_pcb> [--place-config <place.json>] [--plan <routing_plan.json>] [--dru <rules.kicad_dru>] [--out-place <out.json>] [--place-route-top <K>] [--no-gpu]"
        );
        std::process::exit(2);
    }
    let pcb_path = PathBuf::from(&args[2]);
    let mut cfg_path: Option<PathBuf> = None;
    let mut plan_path: Option<PathBuf> = None;
    let mut dru_path: Option<PathBuf> = None;
    let mut out_place: Option<PathBuf> = None;
    let mut override_top_k: Option<usize> = None;
    let mut i = 3;
    while i < args.len() {
        if args[i] == "--place-config" && i + 1 < args.len() {
            cfg_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--plan" && i + 1 < args.len() {
            plan_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--dru" && i + 1 < args.len() {
            dru_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--out-place" && i + 1 < args.len() {
            out_place = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--place-route-top" && i + 1 < args.len() {
            override_top_k = Some(args[i + 1].parse().expect("parse --place-route-top"));
            i += 2;
        } else if args[i] == "--no-gpu" {
            crate::gpu::set_enabled(false);
            i += 1;
        } else {
            eprintln!("Unknown arg: {}", args[i]);
            std::process::exit(2);
        }
    }

    let t0 = Instant::now();
    let _ = crate::gpu::global();
    let board = BoardModel::load_auto(&pcb_path).expect("load board");
    let fps = parse_footprints_from_kicad_pcb(&pcb_path).expect("parse footprints");
    let mut cfg = match &cfg_path {
        Some(p) => PlaceConfig::load_file(p).expect("load place config"),
        None => PlaceConfig::default(),
    };
    if let Some(k) = override_top_k {
        cfg.route_top_k = k;
    }

    // Compute pre-routed differential pairs once so movable components avoid blocking them
    let grid0 = RoutingGrid::build(&board);
    let dp_res = diffpair::route_usb_diff_pairs(&board, &grid0);
    let mut extra_segs = Vec::new();
    let mut extra_arcs = Vec::new();
    for (s, a) in dp_res.routes_by_net.values() {
        extra_segs.extend_from_slice(s);
        extra_arcs.extend_from_slice(a);
    }

    let ctx = PlacerContext::new(board, fps, cfg, &extra_segs, &extra_arcs);
    let base_poses = ctx.initial_poses();
    let base_score = ctx.eval_cost(&base_poses);
    eprintln!(
        "[rroute-place] {} total footprints, {} movable ({} active non-plane nets, {} F.Cu pre-seg obstacles)",
        ctx.fps.len(),
        ctx.movable_indices.len(),
        ctx.active_nets.len(),
        ctx.fcu_pre_segs.len()
    );
    eprintln!(
        "[rroute-place] baseline: total={:.2} mst={:.2}mm cross={} (fixed={}) orient={} cong={:.2} maxd={:.2} legal={}",
        base_score.total,
        base_score.mst_mm,
        base_score.crossings,
        base_score.fixed_crossings,
        base_score.orient_hits,
        base_score.congestion,
        base_score.max_dist_pen,
        ctx.all_legal(&base_poses)
    );

    let t_sa = Instant::now();
    let mut chains: Vec<(ScoreBreakdown, Vec<(Pt, f64)>)> = (0..ctx.cfg.num_starts)
        .into_par_iter()
        .map(|s| ctx.run_sa_chain(s))
        .collect();
    chains.sort_by(|a, b| a.0.total.total_cmp(&b.0.total));
    eprintln!(
        "[rroute-place] Stage 2 ({} parallel SA starts x {} steps) in {:.2}s; best SA: total={:.2} mst={:.2}mm cross={} (fixed={}) orient={}",
        ctx.cfg.num_starts,
        ctx.cfg.sa_steps,
        t_sa.elapsed().as_secs_f64(),
        chains[0].0.total,
        chains[0].0.mst_mm,
        chains[0].0.crossings,
        chains[0].0.fixed_crossings,
        chains[0].0.orient_hits,
    );

    // Pick diverse top-K SA candidates for Stage 3 router-in-the-loop verification
    let mut diverse: Vec<(ScoreBreakdown, Vec<(Pt, f64)>)> = Vec::new();
    for (sc, ps) in chains {
        if !ctx.all_legal(&ps) {
            continue;
        }
        let dup = diverse
            .iter()
            .any(|(_, ops)| ctx.poses_l1_diff(&ps, ops) < 2.0);
        if !dup {
            diverse.push((sc, ps));
            if diverse.len() >= ctx.cfg.route_top_k.max(1) {
                break;
            }
        }
    }

    let rules = dru_path
        .as_deref()
        .and_then(|p| drc::DruRules::from_file(p).ok());

    let (best_poses, best_label, best_eval_summary) = if ctx.cfg.route_top_k > 0 {
        let mut results = Vec::new();
        results.push(eval_candidate_with_router(
            0,
            "baseline",
            &ctx,
            &base_poses,
            &base_score,
            plan_path.as_deref(),
            rules.as_ref(),
        ));
        for (idx, (sc, ps)) in diverse.iter().enumerate() {
            results.push(eval_candidate_with_router(
                idx + 1,
                &format!("sa_cand_{}", idx + 1),
                &ctx,
                ps,
                sc,
                plan_path.as_deref(),
                rules.as_ref(),
            ));
        }
        eprintln!("[rroute-place] Stage 3 router-in-the-loop ranking:");
        for r in &results {
            eprintln!(
                "  {:10} sa={:6.2} mst={:6.2}mm cross={:2} orient={:2} | conv={} total_vias={:3} region_vias={:2} sig_vias={:2} drc={} unconn={}",
                r.label,
                r.sa_score.total,
                r.sa_score.mst_mm,
                r.sa_score.crossings + r.sa_score.fixed_crossings,
                r.sa_score.orient_hits,
                r.converged,
                r.total_vias,
                r.region_vias,
                r.region_sig_vias,
                r.drc_viols,
                r.unconn,
            );
        }
        let best = results
            .iter()
            .min_by(|a, b| {
                let a_clean = a.converged && a.drc_viols == 0 && a.unconn == 0;
                let b_clean = b.converged && b.drc_viols == 0 && b.unconn == 0;
                b_clean
                    .cmp(&a_clean)
                    .then_with(|| (a.drc_viols + a.unconn).cmp(&(b.drc_viols + b.unconn)))
                    .then_with(|| a.region_sig_vias.cmp(&b.region_sig_vias))
                    .then_with(|| a.region_vias.cmp(&b.region_vias))
                    .then_with(|| a.total_vias.cmp(&b.total_vias))
                    .then_with(|| a.sa_score.total.total_cmp(&b.sa_score.total))
            })
            .expect("at least baseline candidate");
        let summary = format!(
            "winner={} region_sig_vias={} region_vias={} total_vias={} mst_mm={:.2} cross={} orient={} drc={} unconn={}",
            best.label,
            best.region_sig_vias,
            best.region_vias,
            best.total_vias,
            best.sa_score.mst_mm,
            best.sa_score.crossings + best.sa_score.fixed_crossings,
            best.sa_score.orient_hits,
            best.drc_viols,
            best.unconn
        );
        (best.poses.clone(), best.label.clone(), summary)
    } else {
        let (sc, ps) = diverse.into_iter().next().unwrap_or((base_score, base_poses));
        let summary = format!(
            "winner=sa_only mst_mm={:.2} cross={} orient={} total={:.2}",
            sc.mst_mm,
            sc.crossings + sc.fixed_crossings,
            sc.orient_hits,
            sc.total
        );
        (ps, "sa_only".to_string(), summary)
    };

    eprintln!(
        "[rroute-place] done in {:.2}s -> {best_label}: {best_eval_summary}",
        t0.elapsed().as_secs_f64()
    );

    if let Some(out_p) = &out_place {
        let mut s = String::from("{\n  \"placements\": {\n");
        let mut lines = Vec::new();
        for &fi in &ctx.movable_indices {
            let fp = &ctx.fps[fi];
            let (p, r) = best_poses[fi];
            let side_str = if fp.side == 3 { "B" } else { "F" };
            let place_rot = if fp.side == 3 {
                rot_mod360(180.0 - r)
            } else {
                rot_mod360(r)
            };
            lines.push(format!(
                "    \"{}\": [{:.2}, {:.2}, {}, \"{}\"]",
                fp.ref_name,
                round2(p.x),
                round2(p.y),
                place_rot.round() as i32,
                side_str
            ));
        }
        s.push_str(&lines.join(",\n"));
        s.push_str("\n  },\n");
        s.push_str(&format!(
            "  \"summary\": \"{}\"\n}}\n",
            best_eval_summary.replace('"', "'")
        ));
        fs::write(out_p, s).expect("write out_place json");
        eprintln!("[rroute-place] wrote {}", out_p.display());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kicad_pcb::LocalPad;
    use crate::geom::SpatialGrid;
    use crate::model::{classify_net, infer_netclass, NetInfo};

    #[test]
    fn test_footprint_parser_pad_parity() {
        let pcb = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../probepen_ai.kicad_pcb"));
        if !pcb.is_file() {
            return;
        }
        let bm = BoardModel::load_auto(pcb).expect("load board");
        let fps = parse_footprints_from_kicad_pcb(pcb).expect("parse footprints");
        assert!(!fps.is_empty());

        let poses: Vec<(Pt, f64)> = fps.iter().map(|f| (f.pos, f.rot_deg)).collect();
        for (fi, fp) in fps.iter().enumerate() {
            for lp in &fp.pads {
                let c = fp.transform_local_pt(poses[fi].0, poses[fi].1, lp.lx, lp.ly);
                assert!(dist(c, lp.orig_center) < 0.002, "pad transform mismatch on {}", fp.ref_name);
                if !lp.is_npth {
                    for &lay in &lp.layers {
                        let found = bm.pads.iter().any(|p| {
                            p.ref_name == fp.ref_name
                                && p.pad_num == lp.pad_num
                                && p.layer == lay
                                && dist(p.center, c) < 0.005
                        });
                        assert!(found, "missing board pad {}.{} layer {}", fp.ref_name, lp.pad_num, lay);
                    }
                }
            }
        }
    }

    #[test]
    fn test_placer_untangles_crossed_synthetic_layout() {
        // Synthetic 30x20 mm board with 2 fixed anchors on West (x=4) and 2 fixed anchors on East (x=26),
        // and 2 movable 2-pin resistors initially placed crossed + backwards at x=15.
        let mut nets = Vec::new();
        let mut net_by_name = HashMap::new();
        for (idx, name) in ["SIG_TOP_A", "SIG_TOP_B", "SIG_BOT_A", "SIG_BOT_B"].iter().enumerate() {
            let nc = infer_netclass(name).to_string();
            let (role, ow, i2w) = classify_net(name, &nc);
            net_by_name.insert(name.to_string(), idx);
            nets.push(NetInfo {
                id: idx,
                name: name.to_string(),
                netclass: nc,
                role,
                is_analog: false,
                is_hv: false,
                is_nose_ok: true,
                is_supply_plane: false,
                outer_width: ow,
                in2_width: i2w,
                pad_ids: Vec::new(),
            });
        }

        let make_pad = |num: &str, lx: f64, ly: f64, pos: Pt, net: &str| LocalPad {
            pad_num: num.to_string(),
            lx,
            ly,
            orig_center: Pt::new(pos.x + lx, pos.y + ly),
            w: 0.5,
            h: 0.6,
            pad_rot_local: 0.0,
            shape: "rect".to_string(),
            rratio: 0.0,
            layers: vec![0],
            is_pth: false,
            is_npth: false,
            drill_dims: None,
            drill_offset: (0.0, 0.0),
            net_name: net.to_string(),
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.6, y0: -0.6, x1: 0.6, y1: 0.6 },
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_res = |ref_name: &str, x: f64, y: f64, net_l: &str, net_r: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "R_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 180.0, // deliberately backwards initially!
            side: 0,
            courtyard_local: BBox { x0: -0.95, y0: -0.48, x1: 0.95, y1: 0.48 },
            pads: vec![
                make_pad("1", -0.5, 0.0, Pt::new(x, y), net_l),
                make_pad("2", 0.5, 0.0, Pt::new(x, y), net_r),
            ],
        };

        // Top wires belong on y=-4, Bot wires on y=+4, but R_TOP starts at y=+4 backwards and R_BOT at y=-4 backwards
        let fps = vec![
            fp_anchor("A_NW", 4.0, -4.0, "SIG_TOP_A"),
            fp_anchor("A_NE", 26.0, -4.0, "SIG_TOP_B"),
            fp_anchor("A_SW", 4.0, 4.0, "SIG_BOT_A"),
            fp_anchor("A_SE", 26.0, 4.0, "SIG_BOT_B"),
            fp_res("R_TOP", 15.0, 4.0, "SIG_TOP_A", "SIG_TOP_B"),
            fp_res("R_BOT", 15.0, -4.0, "SIG_BOT_A", "SIG_BOT_B"),
        ];

        let board = BoardModel {
            length: 30.0,
            width: 20.0,
            ux: 0.0,
            uy: 0.0,
            ad9288_xy: Pt::new(0.0, 0.0),
            afe_cutout_x: (0.0, 0.0),
            afe_cutout_y: (0.0, 0.0),
            edge: vec![vec![
                Pt::new(0.0, -10.0),
                Pt::new(30.0, -10.0),
                Pt::new(30.0, 10.0),
                Pt::new(0.0, 10.0),
            ]],
            pads: Vec::new(),
            holes: Vec::new(),
            areas: Vec::new(),
            zones: Vec::new(),
            fixed_segs: Vec::new(),
            fixed_vias: Vec::new(),
            nets,
            net_by_name,
            pad_grid: [
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
            ],
            fixed_seg_grid: [
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
                SpatialGrid::new(1.0),
            ],
        };

        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["R_TOP".into(), "R_BOT".into()];
        cfg.locked_refs = vec!["A_NW".into(), "A_NE".into(), "A_SW".into(), "A_SE".into()];
        cfg.num_starts = 4;
        cfg.sa_steps = 4000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let base_sc = ctx.eval_cost(&ctx.initial_poses());
        assert!(base_sc.crossings > 0, "expected initial layout to have crossings");

        let mut best = None;
        for s in 0..ctx.cfg.num_starts {
            let res = ctx.run_sa_chain(s);
            if best.as_ref().map(|b: &(ScoreBreakdown, Vec<(Pt, f64)>)| res.0.total < b.0.total).unwrap_or(true) {
                best = Some(res);
            }
        }
        let (sc, ps) = best.unwrap();
        assert_eq!(sc.crossings, 0, "expected 0 crossings after placement");
        assert_eq!(sc.orient_hits, 0, "expected 0 backwards orientations after placement");
        assert!(ctx.all_legal(&ps), "expected legal non-overlapping placement");
        assert!(ps[4].0.y < 0.0, "expected R_TOP moved to top half, got y={}", ps[4].0.y);
        assert!(ps[5].0.y > 0.0, "expected R_BOT moved to bottom half, got y={}", ps[5].0.y);
    }
}
