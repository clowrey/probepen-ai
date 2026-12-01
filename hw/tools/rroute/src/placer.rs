use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use crate::clusters;
use crate::diffpair;
use crate::drc;
use crate::geom::{
    dist, in_poly, pt_poly_dist, pt_poly_signed_dist, pt_seg_dist, seg_cross, seg_poly_dist,
    seg_seg_dist, BBox, Pt,
};
use crate::gpu::{
    GpuEngine, GpuPlacerAxial, GpuPlacerBarrier, GpuPlacerCrtydPrim, GpuPlacerDomain,
    GpuPlacerDynCorridor, GpuPlacerFp, GpuPlacerHole, GpuPlacerInline, GpuPlacerInput,
    GpuPlacerMaxDist, GpuPlacerNet, GpuPlacerPad, GpuPlacerParams, GpuPlacerPin,
    GpuPlacerPreSeg, GpuPlacerSwapSlot, GpuPlacerSymPair, PT_MAX_FP, PT_MAX_NETS, PT_MAX_SWAPS,
};
use crate::grid::RoutingGrid;
use crate::json::{parse_json, Json};
use crate::kicad_pcb::{
    apply_footprint_poses_and_swaps_to_board, parse_footprints_from_kicad_pcb, CourtyardPrim,
    FootprintInfo,
};
use crate::model::{BoardModel, NetRole, Seg, LAYER_B, LAYER_F, LAYER_IN1};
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
    pub pin_a: Option<String>,
    pub anchor_ref: String,
    pub anchor_pin: Option<String>,
    pub max_mm: f64,
    pub weight: f64,
}

#[derive(Debug, Clone)]
pub struct PinSubsetRule {
    pub nets: Vec<String>,
    pub allowed_pins: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct PinSwapDomain {
    pub name: String,
    pub ref_name: String,
    pub pins: Vec<String>,
    pub net_subsets: Vec<PinSubsetRule>,
}

#[derive(Debug, Clone)]
pub struct RegionBoxConstraint {
    pub refs: Vec<String>,
    pub x_range: [f64; 2],
    pub y_range: [f64; 2],
    pub allowed_rots: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct SymmetryPair {
    pub ref_a: String,
    pub ref_b: String,
    pub axis_y: f64,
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
    pub pin_swap_domains: Vec<PinSwapDomain>,
    pub region_boxes: Vec<RegionBoxConstraint>,
    pub symmetry_pairs: Vec<SymmetryPair>,
    pub keepout_rects: Vec<[f64; 4]>,
    pub auto_ground_domain: bool,
    pub auto_symmetry_pairs: bool,
    pub auto_circuit_rules: bool,
    pub courtyard_margin_mm: f64,
    pub edge_margin_mm: f64,
    pub hole_margin_mm: f64,
    pub diff_clearance_mm: f64,
    pub edge_comfort_ic_mm: f64,
    pub edge_comfort_passive_mm: f64,
    pub edge_comfort_weight: f64,
    pub hole_comfort_mm: f64,
    pub hole_comfort_weight: f64,
    pub symmetry_weight: f64,
    pub axial_align_weight: f64,
    pub inline_weight: f64,
    pub feedback_rounds: usize,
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
            pin_swap_domains: Vec::new(),
            region_boxes: Vec::new(),
            symmetry_pairs: Vec::new(),
            keepout_rects: Vec::new(),
            auto_ground_domain: true,
            auto_symmetry_pairs: false,
            auto_circuit_rules: false,
            courtyard_margin_mm: 0.15,
            edge_margin_mm: 0.35,
            hole_margin_mm: 0.45,
            diff_clearance_mm: 0.30,
            edge_comfort_ic_mm: 0.0,
            edge_comfort_passive_mm: 0.0,
            edge_comfort_weight: 18.0,
            hole_comfort_mm: 0.0,
            hole_comfort_weight: 16.0,
            symmetry_weight: 10.0,
            axial_align_weight: 8.0,
            inline_weight: 6.0,
            feedback_rounds: 1,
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
                let pin_a = item.get("pin").and_then(|v| v.as_str()).map(|s| s.to_string());
                let anchor_pin = item
                    .get("anchor_pin")
                    .and_then(|v| v.as_str())
                    .map(|s| s.to_string());
                let max_mm = item.get("max_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
                let weight = item.get("weight").and_then(|v| v.as_f64()).unwrap_or(25.0);
                cfg.max_dist_constraints.push(MaxDistConstraint {
                    ref_name: ref_name.to_string(),
                    pin_a,
                    anchor_ref: anchor_ref.to_string(),
                    anchor_pin,
                    max_mm,
                    weight,
                });
            }
        }
        if let Some(a) = root.get("pin_swap_domains").and_then(|v| v.as_arr()) {
            for item in a {
                let Some(ref_name) = item.get("ref").and_then(|v| v.as_str()) else {
                    continue;
                };
                let name = item
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or(ref_name)
                    .to_string();
                let pins: Vec<String> = item
                    .get("pins")
                    .and_then(|v| v.as_arr())
                    .map(|p| p.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
                    .unwrap_or_default();
                let mut net_subsets = Vec::new();
                if let Some(subs) = item.get("net_subsets").and_then(|v| v.as_arr()) {
                    for sr in subs {
                        let nets: Vec<String> = sr
                            .get("nets")
                            .and_then(|v| v.as_arr())
                            .map(|v| v.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
                            .unwrap_or_default();
                        let allowed_pins: Vec<String> = sr
                            .get("allowed_pins")
                            .and_then(|v| v.as_arr())
                            .map(|v| v.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
                            .unwrap_or_default();
                        if !nets.is_empty() && !allowed_pins.is_empty() {
                            net_subsets.push(PinSubsetRule { nets, allowed_pins });
                        }
                    }
                }
                if !pins.is_empty() {
                    cfg.pin_swap_domains.push(PinSwapDomain {
                        name,
                        ref_name: ref_name.to_string(),
                        pins,
                        net_subsets,
                    });
                }
            }
        }
        if let Some(a) = root.get("region_boxes").and_then(|v| v.as_arr()) {
            for item in a {
                let refs: Vec<String> = item
                    .get("refs")
                    .and_then(|v| v.as_arr())
                    .map(|v| v.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
                    .unwrap_or_default();
                let xr = item
                    .get("x")
                    .and_then(|v| v.as_arr())
                    .and_then(|a| parse_pair(a))
                    .unwrap_or([0.0, 200.0]);
                let yr = item
                    .get("y")
                    .and_then(|v| v.as_arr())
                    .and_then(|a| parse_pair(a))
                    .unwrap_or([-20.0, 20.0]);
                let allowed_rots: Vec<f64> = item
                    .get("allowed_rots")
                    .and_then(|v| v.as_arr())
                    .map(|r| r.iter().filter_map(|x| x.as_f64()).collect())
                    .unwrap_or_default();
                if !refs.is_empty() {
                    cfg.region_boxes.push(RegionBoxConstraint {
                        refs,
                        x_range: xr,
                        y_range: yr,
                        allowed_rots,
                    });
                }
            }
        }
        if let Some(a) = root.get("symmetry_pairs").and_then(|v| v.as_arr()) {
            for item in a {
                let Some(ref_a) = item.get("ref_a").and_then(|v| v.as_str()) else {
                    continue;
                };
                let Some(ref_b) = item.get("ref_b").and_then(|v| v.as_str()) else {
                    continue;
                };
                let axis_y = item.get("axis_y").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let weight = item.get("weight").and_then(|v| v.as_f64()).unwrap_or(cfg.symmetry_weight);
                cfg.symmetry_pairs.push(SymmetryPair {
                    ref_a: ref_a.to_string(),
                    ref_b: ref_b.to_string(),
                    axis_y,
                    weight,
                });
            }
        }
        if let Some(a) = root.get("keepout_rects").and_then(|v| v.as_arr()) {
            for item in a {
                if let Some(vals) = item.as_arr() {
                    if vals.len() >= 4 {
                        let x0 = vals[0].as_f64().unwrap_or(0.0);
                        let y0 = vals[1].as_f64().unwrap_or(0.0);
                        let x1 = vals[2].as_f64().unwrap_or(0.0);
                        let y1 = vals[3].as_f64().unwrap_or(0.0);
                        cfg.keepout_rects.push([x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)]);
                    }
                }
            }
        }
        if let Some(v) = root.get("auto_ground_domain").and_then(|x| x.as_bool()) {
            cfg.auto_ground_domain = v;
        }
        if let Some(v) = root.get("auto_symmetry_pairs").and_then(|x| x.as_bool()) {
            cfg.auto_symmetry_pairs = v;
        }
        if let Some(v) = root.get("auto_circuit_rules").and_then(|x| x.as_bool()) {
            cfg.auto_circuit_rules = v;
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
        if let Some(v) = root.get("edge_comfort_ic_mm").and_then(|x| x.as_f64()) {
            cfg.edge_comfort_ic_mm = v;
        }
        if let Some(v) = root.get("edge_comfort_passive_mm").and_then(|x| x.as_f64()) {
            cfg.edge_comfort_passive_mm = v;
        }
        if let Some(v) = root.get("edge_comfort_weight").and_then(|x| x.as_f64()) {
            cfg.edge_comfort_weight = v;
        }
        if let Some(v) = root.get("hole_comfort_mm").and_then(|x| x.as_f64()) {
            cfg.hole_comfort_mm = v;
        }
        if let Some(v) = root.get("hole_comfort_weight").and_then(|x| x.as_f64()) {
            cfg.hole_comfort_weight = v;
        }
        if let Some(v) = root.get("symmetry_weight").and_then(|x| x.as_f64()) {
            cfg.symmetry_weight = v;
        }
        if let Some(v) = root.get("axial_align_weight").and_then(|x| x.as_f64()) {
            cfg.axial_align_weight = v;
        }
        if let Some(v) = root.get("inline_weight").and_then(|x| x.as_f64()) {
            cfg.inline_weight = v;
        }
        if let Some(v) = root.get("feedback_rounds").and_then(|x| x.as_f64()) {
            cfg.feedback_rounds = (v.round() as usize).max(1);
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GroundDomain {
    NeedsAgnd,
    NeedsGnd,
    Neutral,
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
struct SwapSlot {
    fp_idx: usize,
    pad_num: String,
    lx: f64,
    ly: f64,
    is_fcu: bool,
    has_inner_body: bool,
}

#[derive(Debug, Clone)]
struct SwapNetEntry {
    name: String,
    active_net_idx: Option<usize>,
    allowed_slots: Vec<bool>,
}

#[derive(Debug, Clone)]
struct CompiledSwapDomain {
    #[allow(dead_code)]
    name: String,
    #[allow(dead_code)]
    fp_idx: usize,
    ref_name: String,
    slots: Vec<SwapSlot>,
    swap_nets: Vec<SwapNetEntry>,
    init_state: Vec<Option<usize>>,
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
pub struct BarrierRect {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    pub penalty: f64,
    pub exempt_net_ids: Vec<usize>,
}

#[derive(Debug, Clone)]
pub struct ScoreBreakdown {
    pub total: f64,
    pub mst_mm: f64,
    pub crossings: usize,
    pub fixed_crossings: usize,
    pub barrier_crossings: usize,
    pub orient_hits: usize,
    pub congestion: f64,
    pub max_dist_pen: f64,
    pub sym_pen: f64,
    pub axial_pen: f64,
    pub inline_pen: f64,
    pub comfort_pen: f64,
    pub dyn_corridor_pen: f64,
    #[allow(dead_code)]
    pub align_bonus: f64,
}

#[derive(Debug, Clone)]
struct ResolvedMaxDist {
    fp_a: usize,
    lx_a: f64,
    ly_a: f64,
    fp_b: usize,
    lx_b: f64,
    ly_b: f64,
    max_mm: f64,
    weight: f64,
}

#[derive(Debug, Clone)]
struct ResolvedSymPair {
    fp_a: usize,
    fp_b: usize,
    axis_y: f64,
    weight: f64,
    is_2pin_a: bool,
}

#[derive(Debug, Clone)]
struct ResolvedAxialAlign {
    fp_passive: usize,
    fp_ic: usize,
    p_lx: f64,
    p_ly: f64,
    opp_lx: f64,
    opp_ly: f64,
    ic_lx: f64,
    ic_ly: f64,
    lnx: f64,
    lny: f64,
    max_range_mm: f64,
    weight: f64,
    max_along_mm: f64,
}

#[derive(Debug, Clone)]
struct ResolvedInline {
    fp_res: usize,
    fp_src: usize,
    fp_dst: usize,
    src_lx: f64,
    src_ly: f64,
    dst_lx: f64,
    dst_ly: f64,
    weight: f64,
}

#[derive(Debug, Clone)]
struct ResolvedDynCorridor {
    fp_mid: usize,
    net_a: usize,
    net_b: usize,
    sx: f64,
    sy: f64,
    tx: f64,
    ty: f64,
    half_clear: f64,
    weight: f64,
}

fn resolve_pin_local(fp: &FootprintInfo, pin: Option<&str>) -> (f64, f64) {
    let Some(pin_name) = pin else {
        return (0.0, 0.0);
    };
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut cnt = 0usize;
    for p in &fp.pads {
        if !p.is_npth && p.pad_num == pin_name {
            sx += p.lx;
            sy += p.ly;
            cnt += 1;
        }
    }
    if cnt > 0 {
        (sx / (cnt as f64), sy / (cnt as f64))
    } else {
        (0.0, 0.0)
    }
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
    fp_ground_domain: Vec<GroundDomain>,
    fp_region_box: Vec<Option<BBox>>,
    agnd_zones: Vec<(BBox, Vec<Pt>)>,
    keepout_bboxes: Vec<BBox>,
    barriers: Vec<BarrierRect>,
    domains: Vec<CompiledSwapDomain>,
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
    resolved_maxd: Vec<ResolvedMaxDist>,
    resolved_sym: Vec<ResolvedSymPair>,
    resolved_axial: Vec<ResolvedAxialAlign>,
    resolved_inline: Vec<ResolvedInline>,
    resolved_dyn_corridors: Vec<ResolvedDynCorridor>,
    sym_partner: Vec<Option<(usize, f64)>>,
    seed_poses: Option<Vec<(Pt, f64)>>,
    seed_swaps: Option<Vec<Vec<Option<usize>>>>,
}

#[inline]
fn prim_pair_overlaps(a: CourtyardPrim, b: CourtyardPrim, margin: f64) -> bool {
    match (a, b) {
        (
            CourtyardPrim::Rect { x0: ax0, y0: ay0, x1: ax1, y1: ay1 },
            CourtyardPrim::Rect { x0: bx0, y0: by0, x1: bx1, y1: by1 },
        ) => {
            let hm = 0.5 * margin;
            ax0 - hm <= bx1 + hm
                && ax1 + hm >= bx0 - hm
                && ay0 - hm <= by1 + hm
                && ay1 + hm >= by0 - hm
        }
        (
            CourtyardPrim::Circle { cx, cy, r },
            CourtyardPrim::Rect { x0, y0, x1, y1 },
        )
        | (
            CourtyardPrim::Rect { x0, y0, x1, y1 },
            CourtyardPrim::Circle { cx, cy, r },
        ) => {
            let qx = cx.clamp(x0, x1);
            let qy = cy.clamp(y0, y1);
            let dx = cx - qx;
            let dy = cy - qy;
            let req = (r + margin).max(0.0);
            dx * dx + dy * dy <= req * req
        }
        (
            CourtyardPrim::Circle { cx: ax, cy: ay, r: ar },
            CourtyardPrim::Circle { cx: bx, cy: by, r: br },
        ) => {
            let dx = ax - bx;
            let dy = ay - by;
            let req = (ar + br + margin).max(0.0);
            dx * dx + dy * dy <= req * req
        }
    }
}

/// Returns `(area_proxy, min_pen_depth, unit_push_dir_on_a_away_from_b)` if primitives overlap.
#[inline]
fn prim_pair_penetration(a: CourtyardPrim, b: CourtyardPrim, margin: f64) -> Option<(f64, f64, Pt)> {
    match (a, b) {
        (
            CourtyardPrim::Rect { x0: ax0, y0: ay0, x1: ax1, y1: ay1 },
            CourtyardPrim::Rect { x0: bx0, y0: by0, x1: bx1, y1: by1 },
        ) => {
            let hm = 0.5 * margin;
            let ox = (ax1 + hm).min(bx1 + hm) - (ax0 - hm).max(bx0 - hm);
            let oy = (ay1 + hm).min(by1 + hm) - (ay0 - hm).max(by0 - hm);
            if ox > 0.0 && oy > 0.0 {
                let dir = if ox < oy {
                    let ca = 0.5 * (ax0 + ax1);
                    let cb = 0.5 * (bx0 + bx1);
                    Pt::new(if ca >= cb { 1.0 } else { -1.0 }, 0.0)
                } else {
                    let ya = 0.5 * (ay0 + ay1);
                    let yb = 0.5 * (by0 + by1);
                    Pt::new(0.0, if ya >= yb { 1.0 } else { -1.0 })
                };
                Some((ox * oy, ox.min(oy), dir))
            } else {
                None
            }
        }
        (
            CourtyardPrim::Circle { cx, cy, r },
            CourtyardPrim::Rect { x0, y0, x1, y1 },
        ) => {
            let qx = cx.clamp(x0, x1);
            let qy = cy.clamp(y0, y1);
            let dx = cx - qx;
            let dy = cy - qy;
            let d2 = dx * dx + dy * dy;
            let req = (r + margin).max(0.0);
            if d2 >= req * req {
                return None;
            }
            let (pen, dir) = if d2 > 1e-12 {
                let d = d2.sqrt();
                (req - d, Pt::new(dx / d, dy / d))
            } else {
                let dl = cx - x0;
                let dr = x1 - cx;
                let dt = cy - y0;
                let db = y1 - cy;
                let min_in = dl.min(dr).min(dt).min(db);
                let dir = if min_in == dl {
                    Pt::new(-1.0, 0.0)
                } else if min_in == dr {
                    Pt::new(1.0, 0.0)
                } else if min_in == dt {
                    Pt::new(0.0, -1.0)
                } else {
                    Pt::new(0.0, 1.0)
                };
                (req + min_in, dir)
            };
            let span = (2.0 * r).min(0.5 * ((x1 - x0) + (y1 - y0))).max(0.4);
            Some((pen * span, pen, dir))
        }
        (
            CourtyardPrim::Rect { x0, y0, x1, y1 },
            CourtyardPrim::Circle { cx, cy, r },
        ) => {
            let qx = cx.clamp(x0, x1);
            let qy = cy.clamp(y0, y1);
            let dx = qx - cx;
            let dy = qy - cy;
            let d2 = dx * dx + dy * dy;
            let req = (r + margin).max(0.0);
            if d2 >= req * req {
                return None;
            }
            let (pen, dir) = if d2 > 1e-12 {
                let d = d2.sqrt();
                (req - d, Pt::new(dx / d, dy / d))
            } else {
                let dl = cx - x0;
                let dr = x1 - cx;
                let dt = cy - y0;
                let db = y1 - cy;
                let min_in = dl.min(dr).min(dt).min(db);
                let dir = if min_in == dl {
                    Pt::new(1.0, 0.0)
                } else if min_in == dr {
                    Pt::new(-1.0, 0.0)
                } else if min_in == dt {
                    Pt::new(0.0, 1.0)
                } else {
                    Pt::new(0.0, -1.0)
                };
                (req + min_in, dir)
            };
            let span = (2.0 * r).min(0.5 * ((x1 - x0) + (y1 - y0))).max(0.4);
            Some((pen * span, pen, dir))
        }
        (
            CourtyardPrim::Circle { cx: ax, cy: ay, r: ar },
            CourtyardPrim::Circle { cx: bx, cy: by, r: br },
        ) => {
            let dx = ax - bx;
            let dy = ay - by;
            let d2 = dx * dx + dy * dy;
            let req = (ar + br + margin).max(0.0);
            if d2 >= req * req {
                return None;
            }
            let (pen, dir) = if d2 > 1e-12 {
                let d = d2.sqrt();
                (req - d, Pt::new(dx / d, dy / d))
            } else {
                (req, Pt::new(1.0, 0.0))
            };
            let span = (2.0 * ar.min(br)).max(0.4);
            Some((pen * span, pen, dir))
        }
    }
}

#[inline]
fn fp_prims_overlap(
    a: &FootprintInfo,
    pa: Pt,
    ra: f64,
    b: &FootprintInfo,
    pb: Pt,
    rb: f64,
    margin: f64,
) -> bool {
    let mut hit = false;
    a.for_each_world_prim(pa, ra, |wa| {
        if hit {
            return;
        }
        b.for_each_world_prim(pb, rb, |wb| {
            if !hit && prim_pair_overlaps(wa, wb, margin) {
                hit = true;
            }
        });
    });
    hit
}

impl PlacerContext {
    pub fn new(
        board: BoardModel,
        fps: Vec<FootprintInfo>,
        mut cfg: PlaceConfig,
        extra_fcu_segs: &[Seg],
        extra_fcu_arcs: &[crate::model::ArcSeg],
    ) -> Self {
        let locked_set: HashSet<&str> = cfg.locked_refs.iter().map(|s| s.as_str()).collect();
        let explicit_mov: HashSet<&str> = cfg.movable_refs.iter().map(|s| s.as_str()).collect();
        let mut rail_map: HashMap<&str, &RailConstraint> = HashMap::new();
        for rc in &cfg.rail_constraints {
            rail_map.insert(rc.ref_name.as_str(), rc);
        }
        let mut reg_box_map: HashMap<&str, BBox> = HashMap::new();
        let mut reg_rot_map: HashMap<&str, Vec<f64>> = HashMap::new();
        for rb in &cfg.region_boxes {
            let bb = BBox {
                x0: rb.x_range[0].min(rb.x_range[1]),
                y0: rb.y_range[0].min(rb.y_range[1]),
                x1: rb.x_range[0].max(rb.x_range[1]),
                y1: rb.y_range[0].max(rb.y_range[1]),
            };
            for r in &rb.refs {
                reg_box_map.insert(r.as_str(), bb);
                if !rb.allowed_rots.is_empty() {
                    reg_rot_map.insert(
                        r.as_str(),
                        rb.allowed_rots.iter().map(|&ang| snap_rot90(ang)).collect(),
                    );
                }
            }
        }

        let n_fps = fps.len();
        let mut is_movable = vec![false; n_fps];
        let mut movable_indices = Vec::new();
        let mut allowed_rots = vec![vec![0.0, 90.0, 180.0, 270.0]; n_fps];
        let mut rails = vec![None; n_fps];
        let mut compat_group = vec![String::new(); n_fps];
        let mut fp_inner_body_local = vec![None; n_fps];
        let mut fp_ground_domain = vec![GroundDomain::Neutral; n_fps];
        let mut fp_region_box = vec![None; n_fps];

        let agnd_zones: Vec<(BBox, Vec<Pt>)> = board
            .zones
            .iter()
            .filter(|z| z.layers[LAYER_IN1] && z.priority > 0 && z.net_name == "AGND")
            .flat_map(|z| z.polys.iter().map(|poly| (BBox::from_pts(poly), poly.clone())))
            .collect();

        let keepout_bboxes: Vec<BBox> = cfg
            .keepout_rects
            .iter()
            .map(|r| BBox {
                x0: r[0].min(r[2]),
                y0: r[1].min(r[3]),
                x1: r[0].max(r[2]),
                y1: r[1].max(r[3]),
            })
            .collect();

        for (i, fp) in fps.iter().enumerate() {
            compat_group[i] = format!("{}:{}", fp.side, fp.fp_id);
            fp_region_box[i] = reg_box_map.get(fp.ref_name.as_str()).copied();

            let mut has_agnd = false;
            let mut has_gnd = false;
            for lp in &fp.pads {
                if lp.net_name == "AGND" {
                    has_agnd = true;
                } else if lp.net_name == "GND" {
                    has_gnd = true;
                }
            }
            fp_ground_domain[i] = match (has_agnd, has_gnd) {
                (true, false) => GroundDomain::NeedsAgnd,
                (false, true) => GroundDomain::NeedsGnd,
                _ => GroundDomain::Neutral,
            };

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
            } else if let Some(rots) = reg_rot_map.get(fp.ref_name.as_str()) {
                allowed_rots[i] = rots.clone();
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

        // Compile pin-swap domains and track which (fp_idx, pad_num) belong to domains
        let mut domains = Vec::new();
        let mut swapped_slot_set: HashSet<(usize, String)> = HashSet::new();
        let mut touched_by_domain_nids: HashSet<usize> = HashSet::new();
        let mut domain_pin_fps_by_nid: HashMap<usize, HashSet<usize>> = HashMap::new();

        for dcfg in &cfg.pin_swap_domains {
            let Some(&fi) = ref_to_fp.get(dcfg.ref_name.as_str()) else {
                eprintln!("[rroute-place] warning: swap domain {} ref '{}' not found", dcfg.name, dcfg.ref_name);
                continue;
            };
            let fp = &fps[fi];
            let mut slots = Vec::new();
            let mut init_names = Vec::new();
            let mut domain_pad_nums = Vec::new();
            for pin_num in &dcfg.pins {
                let Some(lp) = fp.pads.iter().find(|p| &p.pad_num == pin_num && !p.is_npth) else {
                    eprintln!("[rroute-place] warning: swap domain {} pad '{}.{}' not found", dcfg.name, dcfg.ref_name, pin_num);
                    continue;
                };
                swapped_slot_set.insert((fi, lp.pad_num.clone()));
                domain_pad_nums.push(lp.pad_num.clone());
                let net_clean = if lp.net_name.is_empty() || lp.net_name.starts_with("unconnected-") {
                    "NC".to_string()
                } else {
                    if let Some(&nid) = board.net_by_name.get(&lp.net_name) {
                        touched_by_domain_nids.insert(nid);
                        domain_pin_fps_by_nid.entry(nid).or_default().insert(fi);
                    }
                    lp.net_name.clone()
                };
                init_names.push(net_clean);
                slots.push(SwapSlot {
                    fp_idx: fi,
                    pad_num: lp.pad_num.clone(),
                    lx: lp.lx,
                    ly: lp.ly,
                    is_fcu: lp.layers.contains(&LAYER_F),
                    has_inner_body: fp_inner_body_local[fi].is_some(),
                });
            }
            if slots.len() < 2 {
                continue;
            }
            let n_slots = slots.len();
            let mut swap_nets: Vec<SwapNetEntry> = Vec::new();
            let mut sym_by_name: HashMap<String, usize> = HashMap::new();
            let mut init_state = Vec::with_capacity(n_slots);
            for (sidx, nname) in init_names.iter().enumerate() {
                if nname == "NC" {
                    init_state.push(None);
                    continue;
                }
                let sym = if let Some(&id) = sym_by_name.get(nname) {
                    id
                } else {
                    let mut allowed = vec![true; n_slots];
                    for sr in &dcfg.net_subsets {
                        if sr.nets.iter().any(|n| n == nname) {
                            for k in 0..n_slots {
                                allowed[k] = sr.allowed_pins.iter().any(|ap| ap == &domain_pad_nums[k]);
                            }
                        }
                    }
                    // Ensure initial slot is always marked legal even if config omitted it accidentally
                    allowed[sidx] = true;
                    let id = swap_nets.len();
                    sym_by_name.insert(nname.clone(), id);
                    swap_nets.push(SwapNetEntry {
                        name: nname.clone(),
                        active_net_idx: None,
                        allowed_slots: allowed,
                    });
                    id
                };
                init_state.push(Some(sym));
            }
            domains.push(CompiledSwapDomain {
                name: dcfg.name.clone(),
                fp_idx: fi,
                ref_name: dcfg.ref_name.clone(),
                slots,
                swap_nets,
                init_state,
            });
        }

        // Holes obstacle list (tagged with owner footprint if part of movable/locked footprint)
        let mut holes: Vec<StaticHoleObs> = board
            .holes
            .iter()
            .map(|h| StaticHoleObs {
                owner_fp: ref_to_fp.get(h.ref_name.as_str()).copied(),
                a: h.a,
                b: h.b,
                r: h.r,
            })
            .collect();
        for v in &board.fixed_vias {
            holes.push(StaticHoleObs {
                owner_fp: None,
                a: v.xy,
                b: v.xy,
                r: (v.drill * 0.5).max(0.05),
            });
        }

        // Fixed F.Cu obstacle segments (regulator_ck fixed segs + static pre-routed diff pairs).
        // Pre-routed extra segments on nets touched by movable parts (e.g., unlocked D1 on USB_CONN_DP/DM)
        // are excluded so they become dynamic corridor obstacles instead of freezing the part at its start pose.
        let mut movable_net_ids: HashSet<usize> = HashSet::new();
        for &fi in &movable_indices {
            for lp in &fps[fi].pads {
                if lp.is_npth || lp.net_name.is_empty() || lp.net_name.starts_with("unconnected-") {
                    continue;
                }
                if let Some(&nid) = board.net_by_name.get(&lp.net_name) {
                    movable_net_ids.insert(nid);
                }
            }
        }
        let mut fcu_pre_segs = Vec::new();
        for s in &board.fixed_segs {
            if s.layer == LAYER_F && dist(s.a, s.b) > 1e-4 {
                fcu_pre_segs.push(PreSegObs {
                    a: s.a,
                    b: s.b,
                    half_w: s.width * 0.5,
                    net_id: s.net_id,
                });
            }
        }
        for s in extra_fcu_segs {
            if s.layer == LAYER_F && !movable_net_ids.contains(&s.net_id) && dist(s.a, s.b) > 1e-4 {
                fcu_pre_segs.push(PreSegObs {
                    a: s.a,
                    b: s.b,
                    half_w: s.width * 0.5,
                    net_id: s.net_id,
                });
            }
        }
        for a in extra_fcu_arcs {
            if a.layer == LAYER_F && !movable_net_ids.contains(&a.net_id) {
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

        // Build active non-plane nets touching >=1 movable footprint OR >=1 pin-swap domain
        let mut net_static_pins: BTreeMap<usize, Vec<ActivePin>> = BTreeMap::new();
        let mut net_all_fps: HashMap<usize, HashSet<usize>> = HashMap::new();
        for (nid, fp_set) in &domain_pin_fps_by_nid {
            net_all_fps.entry(*nid).or_default().extend(fp_set.iter().copied());
        }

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
                if swapped_slot_set.contains(&(fi, lp.pad_num.clone())) {
                    continue;
                }
                net_all_fps.entry(nid).or_default().insert(fi);
                net_static_pins.entry(nid).or_default().push(ActivePin {
                    fp_idx: fi,
                    lx: lp.lx,
                    ly: lp.ly,
                    is_fcu: lp.layers.contains(&LAYER_F),
                    has_inner_body: fp_inner_body_local[fi].is_some(),
                });
            }
        }

        let mut all_candidate_nids: BTreeMap<usize, Vec<ActivePin>> = net_static_pins;
        for &nid in &touched_by_domain_nids {
            all_candidate_nids.entry(nid).or_default();
        }

        let mut active_nets = Vec::new();
        let mut active_net_idx_by_name: HashMap<String, usize> = HashMap::new();
        let mut fp_nets_set: Vec<HashSet<usize>> = vec![HashSet::new(); n_fps];
        for (nid, pins) in all_candidate_nids {
            let distinct_fps = net_all_fps.get(&nid).map(|s| s.len()).unwrap_or(0);
            if distinct_fps < 2 {
                continue;
            }
            let touches_domain = touched_by_domain_nids.contains(&nid);
            let touches_movable = net_all_fps
                .get(&nid)
                .map(|s| s.iter().any(|&fi| is_movable[fi]))
                .unwrap_or(false);
            if !touches_movable && !touches_domain {
                continue;
            }
            let net = &board.nets[nid];
            if matches!(
                net.name.as_str(),
                "GND" | "AGND" | "+3V3_DIG" | "+3V3_ANA" | "+5V_VBUS" | "+1V1_CORE" | "+3V0_REF"
            ) {
                continue;
            }
            let is_in2_rail = net.role == NetRole::In2SupplyRail;
            let weight = if is_in2_rail {
                0.35
            } else {
                match net.role {
                    NetRole::AfeSumming => 3.0,
                    NetRole::Crystal => 2.5,
                    NetRole::AfeSignal => 2.0,
                    NetRole::UsbMcuPair | NetRole::UsbConnPair => 2.0,
                    NetRole::PowerLocal => 1.4,
                    _ => {
                        if distinct_fps == 2 {
                            1.35
                        } else {
                            1.0
                        }
                    }
                }
            };
            let an_idx = active_nets.len();
            if let Some(fset) = net_all_fps.get(&nid) {
                for &fi in fset {
                    fp_nets_set[fi].insert(an_idx);
                }
            }
            active_net_idx_by_name.insert(net.name.clone(), an_idx);
            active_nets.push(ActiveNet {
                net_id: nid,
                name: net.name.clone(),
                weight,
                is_in2_rail,
                pins,
            });
        }

        // Bind swap_nets -> active_net_idx
        for dom in &mut domains {
            for sn in &mut dom.swap_nets {
                sn.active_net_idx = active_net_idx_by_name.get(&sn.name).copied();
            }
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
        let cong_x0 = 0.0;
        let cong_y0 = (-board.width * 0.5 - 0.5).floor();
        let cong_nx = (board.length / cong_res).ceil() as usize + 1;
        let cong_ny = ((board.width + 1.0) / cong_res).ceil() as usize + 1;
        let mut cong_base_block = vec![0.0; cong_nx * cong_ny];
        for h in &holes {
            let hbb = BBox::from_pts(&[h.a, h.b]).expanded(h.r + 0.40);
            let gx0 = ((hbb.x0 - cong_x0) / cong_res).floor().max(0.0) as usize;
            let gx1 = (((hbb.x1 - cong_x0) / cong_res).floor() as usize).min(cong_nx - 1);
            let gy0 = ((hbb.y0 - cong_y0) / cong_res).floor().max(0.0) as usize;
            let gy1 = (((hbb.y1 - cong_y0) / cong_res).floor() as usize).min(cong_ny - 1);
            if gx0 <= gx1 && gy0 <= gy1 {
                for iy in gy0..=gy1 {
                    for ix in gx0..=gx1 {
                        cong_base_block[iy * cong_nx + ix] += 2.0;
                    }
                }
            }
        }

        // Auto filter/decoupling capacitor pin-to-pin affinity + power-rail/test-pad fallback
        let existing_maxd_refs: HashSet<String> = cfg
            .max_dist_constraints
            .iter()
            .map(|m| m.ref_name.clone())
            .collect();
        let locked_indices: Vec<usize> = (0..n_fps).filter(|&fi| !is_movable[fi]).collect();
        let is_cap_ref = |r: &str| {
            let mut cs = r.chars();
            matches!(cs.next(), Some('C')) && cs.next().map_or(false, |c| c.is_ascii_digit())
        };
        let mut auto_maxd: Vec<MaxDistConstraint> = Vec::new();
        for &fi in &movable_indices {
            let fp = &fps[fi];
            if existing_maxd_refs.contains(&fp.ref_name) {
                continue;
            }
            if is_cap_ref(&fp.ref_name) && fp.pads.len() == 2 {
                let p0 = &fp.pads[0];
                let p1 = &fp.pads[1];
                let p0_gnd = matches!(p0.net_name.as_str(), "GND" | "AGND");
                let p1_gnd = matches!(p1.net_name.as_str(), "GND" | "AGND");
                let hot_pad = if p0_gnd && !p1_gnd {
                    Some(p1)
                } else if p1_gnd && !p0_gnd {
                    Some(p0)
                } else {
                    None
                };
                if let Some(cpad) = hot_pad {
                    let net_name = cpad.net_name.as_str();
                    if !net_name.is_empty() && !net_name.starts_with("unconnected-") {
                        let is_rail = net_name.starts_with('+')
                            || net_name.contains("VDD")
                            || net_name.contains("VBUS")
                            || net_name.contains("REF");
                        let mut best_ic: Option<(usize, String, f64)> = None;
                        let mut best_any: Option<(usize, String, f64)> = None;
                        for (oi, ofp) in fps.iter().enumerate() {
                            if oi == fi || is_cap_ref(&ofp.ref_name) || ofp.ref_name.starts_with("TP_") {
                                continue;
                            }
                            for opad in &ofp.pads {
                                if opad.is_npth || opad.net_name != net_name {
                                    continue;
                                }
                                let d = dist(cpad.orig_center, opad.orig_center);
                                if is_rail && ofp.pads.len() >= 3 {
                                    if best_ic.as_ref().map_or(true, |b| d < b.2) {
                                        best_ic = Some((oi, opad.pad_num.clone(), d));
                                    }
                                }
                                if best_any.as_ref().map_or(true, |b| d < b.2) {
                                    best_any = Some((oi, opad.pad_num.clone(), d));
                                }
                            }
                        }
                        if let Some((anchor_fi, anchor_pin, _)) = best_ic.or(best_any) {
                            auto_maxd.push(MaxDistConstraint {
                                ref_name: fp.ref_name.clone(),
                                pin_a: Some(cpad.pad_num.clone()),
                                anchor_ref: fps[anchor_fi].ref_name.clone(),
                                anchor_pin: Some(anchor_pin),
                                max_mm: if is_rail { 3.5 } else { 3.0 },
                                weight: 45.0,
                            });
                            continue;
                        }
                    }
                }
            }
            if !fp_nets[fi].is_empty() {
                continue;
            }
            let non_gnd_nets: Vec<&str> = fp
                .pads
                .iter()
                .filter(|p| {
                    !p.is_npth
                        && !p.net_name.is_empty()
                        && !p.net_name.starts_with("unconnected-")
                        && !matches!(p.net_name.as_str(), "GND" | "AGND")
                })
                .map(|p| p.net_name.as_str())
                .collect();
            let mut best_anchor: Option<(usize, f64)> = None;
            if !non_gnd_nets.is_empty() {
                for &li in &locked_indices {
                    let shares = fps[li]
                        .pads
                        .iter()
                        .any(|p| non_gnd_nets.contains(&p.net_name.as_str()));
                    if shares {
                        let d = dist(fp.pos, fps[li].pos);
                        if best_anchor.map_or(true, |(_, bd)| d < bd) {
                            best_anchor = Some((li, d));
                        }
                    }
                }
            }
            if best_anchor.is_none() {
                for &li in &locked_indices {
                    if fp_ground_domain[fi] != GroundDomain::Neutral
                        && fp_ground_domain[li] != fp_ground_domain[fi]
                    {
                        continue;
                    }
                    let d = dist(fp.pos, fps[li].pos);
                    if best_anchor.map_or(true, |(_, bd)| d < bd) {
                        best_anchor = Some((li, d));
                    }
                }
            }
            if let Some((li, _)) = best_anchor {
                auto_maxd.push(MaxDistConstraint {
                    ref_name: fp.ref_name.clone(),
                    pin_a: None,
                    anchor_ref: fps[li].ref_name.clone(),
                    anchor_pin: None,
                    max_mm: 7.0,
                    weight: 10.0,
                });
            }
        }

        // Auto-extract F.Cu barriers: no_tracks rule areas + locked large IC inner cores + dense B.Cu connectors
        let mut barriers = Vec::new();
        let mut area_exempt = Vec::new();
        for name in ["GND", "AGND", "+3V3_DIG", "+1V1_CORE"] {
            if let Some(&nid) = board.net_by_name.get(name) {
                area_exempt.push(nid);
            }
        }
        for area in &board.areas {
            if area.no_tracks {
                for poly in &area.polys {
                    let bb = BBox::from_pts(poly);
                    let w = bb.x1 - bb.x0;
                    let h = bb.y1 - bb.y0;
                    let shrink = 0.20f64.min(w * 0.2).min(h * 0.2);
                    if w - 2.0 * shrink > 0.2 && h - 2.0 * shrink > 0.2 {
                        barriers.push(BarrierRect {
                            x0: bb.x0 + shrink,
                            y0: bb.y0 + shrink,
                            x1: bb.x1 - shrink,
                            y1: bb.y1 - shrink,
                            penalty: 12.0,
                            exempt_net_ids: area_exempt.clone(),
                        });
                    }
                }
            }
        }
        for (fi, fp) in fps.iter().enumerate() {
            if !is_movable[fi] && fp.pads.len() >= 16 {
                let bb = fp.rotated_courtyard_bbox(fp.pos, fp.rot_deg);
                let sx = (bb.x1 - bb.x0) * 0.175;
                let sy = (bb.y1 - bb.y0) * 0.175;
                barriers.push(BarrierRect {
                    x0: bb.x0 + sx,
                    y0: bb.y0 + sy,
                    x1: bb.x1 - sx,
                    y1: bb.y1 - sy,
                    penalty: 22.0,
                    exempt_net_ids: Vec::new(),
                });
            }
            if !is_movable[fi] && fp.side == LAYER_B && fp.pads.len() >= 10 {
                let bb = fp.rotated_courtyard_bbox(fp.pos, fp.rot_deg);
                let sx = (bb.x1 - bb.x0) * 0.10;
                let sy = (bb.y1 - bb.y0) * 0.10;
                barriers.push(BarrierRect {
                    x0: bb.x0 + sx,
                    y0: bb.y0 + sy,
                    x1: bb.x1 - sx,
                    y1: bb.y1 - sy,
                    penalty: 10.0,
                    exempt_net_ids: Vec::new(),
                });
            }
        }

        drop((locked_set, explicit_mov, rail_map, reg_box_map, reg_rot_map));
        cfg.max_dist_constraints.extend(auto_maxd);

        let mut ref_to_idx: HashMap<&str, usize> = HashMap::with_capacity(fps.len());
        for (idx, f) in fps.iter().enumerate() {
            ref_to_idx.insert(f.ref_name.as_str(), idx);
        }
        let resolved_maxd: Vec<ResolvedMaxDist> = cfg
            .max_dist_constraints
            .iter()
            .filter_map(|mdc| {
                let fp_a = *ref_to_idx.get(mdc.ref_name.as_str())?;
                let fp_b = *ref_to_idx.get(mdc.anchor_ref.as_str())?;
                let (lx_a, ly_a) = resolve_pin_local(&fps[fp_a], mdc.pin_a.as_deref());
                let (lx_b, ly_b) = resolve_pin_local(&fps[fp_b], mdc.anchor_pin.as_deref());
                Some(ResolvedMaxDist {
                    fp_a,
                    lx_a,
                    ly_a,
                    fp_b,
                    lx_b,
                    ly_b,
                    max_mm: mdc.max_mm,
                    weight: mdc.weight,
                })
            })
            .collect();

        // Explicit + auto-discovered mirror symmetry pairs across y = 0.0
        let mut resolved_sym: Vec<ResolvedSymPair> = Vec::new();
        let mut paired_fp: HashSet<usize> = HashSet::new();
        for sp in &cfg.symmetry_pairs {
            if let (Some(&fa), Some(&fb)) = (
                ref_to_idx.get(sp.ref_a.as_str()),
                ref_to_idx.get(sp.ref_b.as_str()),
            ) {
                if fa != fb && !paired_fp.contains(&fa) && !paired_fp.contains(&fb) {
                    paired_fp.insert(fa);
                    paired_fp.insert(fb);
                    resolved_sym.push(ResolvedSymPair {
                        fp_a: fa,
                        fp_b: fb,
                        axis_y: sp.axis_y,
                        weight: sp.weight,
                        is_2pin_a: fps[fa].pads.len() == 2 && fps[fb].pads.len() == 2,
                    });
                }
            }
        }
        if cfg.auto_symmetry_pairs {
            let sym_name_match = |a: &str, b: &str| -> bool {
                if (a == "U8" && b == "U11") || (a == "U11" && b == "U8") {
                    return true;
                }
                if a.len() >= 2
                    && a.ends_with('A')
                    && b.len() == a.len()
                    && b.ends_with('B')
                    && a[..a.len() - 1] == b[..b.len() - 1]
                {
                    return true;
                }
                if b.len() >= 2 && b.ends_with('B') && &b[..b.len() - 1] == a {
                    return true;
                }
                false
            };
            let is_power_or_gnd_name = |n: &str| {
                n.is_empty()
                    || n.starts_with("unconnected-")
                    || matches!(n, "GND" | "AGND")
                    || n.starts_with('+')
                    || n.starts_with("VBUS")
            };
            let anchor_centroid = |fi: usize| -> Option<Pt> {
                let mut sx = 0.0;
                let mut sy = 0.0;
                let mut cnt = 0usize;
                for lp in &fps[fi].pads {
                    if is_power_or_gnd_name(&lp.net_name) {
                        continue;
                    }
                    if let Some(&nid) = board.net_by_name.get(&lp.net_name) {
                        for &pid in &board.nets[nid].pad_ids {
                            let op = &board.pads[pid];
                            if op.ref_name != fps[fi].ref_name {
                                sx += op.center.x;
                                sy += op.center.y;
                                cnt += 1;
                            }
                        }
                    }
                }
                if cnt > 0 {
                    Some(Pt::new(sx / (cnt as f64), sy / (cnt as f64)))
                } else {
                    None
                }
            };
            let eff_y = |fi: usize| -> f64 {
                if fps[fi].pos.y.abs() > 0.5 {
                    return fps[fi].pos.y;
                }
                anchor_centroid(fi).map(|p| p.y).unwrap_or(fps[fi].pos.y)
            };
            for ai in 0..movable_indices.len() {
                let fa = movable_indices[ai];
                if paired_fp.contains(&fa) {
                    continue;
                }
                for bi in 0..movable_indices.len() {
                    let fb = movable_indices[bi];
                    if fa == fb || paired_fp.contains(&fb) || compat_group[fa] != compat_group[fb] {
                        continue;
                    }
                    if !sym_name_match(&fps[fa].ref_name, &fps[fb].ref_name) {
                        continue;
                    }
                    let ya = eff_y(fa);
                    let yb = eff_y(fb);
                    if (ya < -0.5 && yb > 0.5) || (yb < -0.5 && ya > 0.5) {
                        let (pa, pb) = if ya <= yb { (fa, fb) } else { (fb, fa) };
                        let sym_w = if let (Some(ca), Some(cb)) = (anchor_centroid(pa), anchor_centroid(pb)) {
                            let anchor_asym = (ca.x - cb.x).abs() + (ca.y + cb.y).abs();
                            if anchor_asym <= 0.5 {
                                cfg.symmetry_weight * 1.5
                            } else if anchor_asym <= 1.5 {
                                cfg.symmetry_weight
                            } else if anchor_asym <= 3.5 {
                                cfg.symmetry_weight * 0.35
                            } else {
                                0.0
                            }
                        } else {
                            cfg.symmetry_weight
                        };
                        if sym_w <= 0.0 {
                            continue;
                        }
                        paired_fp.insert(pa);
                        paired_fp.insert(pb);
                        resolved_sym.push(ResolvedSymPair {
                            fp_a: pa,
                            fp_b: pb,
                            axis_y: 0.0,
                            weight: sym_w,
                            is_2pin_a: fps[pa].pads.len() == 2 && fps[pb].pads.len() == 2,
                        });
                        break;
                    }
                }
            }
        }
        let mut sym_partner = vec![None; n_fps];
        for sp in &resolved_sym {
            sym_partner[sp.fp_a] = Some((sp.fp_b, sp.axis_y));
            sym_partner[sp.fp_b] = Some((sp.fp_a, sp.axis_y));
        }

        // Auto circuit rules: pin-axial alignment onto multi-pin IC pins & inline series resistors
        let mut resolved_axial = Vec::new();
        let mut resolved_inline = Vec::new();
        if cfg.auto_circuit_rules {
            let is_passive_cr = |r: &str| {
                let mut cs = r.chars();
                matches!(cs.next(), Some('C' | 'R')) && cs.next().map_or(false, |c| c.is_ascii_digit())
            };
            let is_res_r = |r: &str| {
                let mut cs = r.chars();
                matches!(cs.next(), Some('R')) && cs.next().map_or(false, |c| c.is_ascii_digit())
            };
            let is_gnd_or_rail = |n: &str| {
                n.is_empty()
                    || n.starts_with("unconnected-")
                    || matches!(n, "GND" | "AGND")
                    || n.starts_with('+')
                    || n.starts_with("VBUS")
                    || n.contains("VDD")
            };

            let mut axial_used: HashSet<usize> = HashSet::new();
            // Prefer explicit pin-to-pin max_dist links targeting >=8-pin ICs first
            for md in &resolved_maxd {
                if is_movable[md.fp_a]
                    && fps[md.fp_a].pads.len() == 2
                    && is_passive_cr(&fps[md.fp_a].ref_name)
                    && fps[md.fp_b].pads.len() >= 8
                    && (md.lx_a != 0.0 || md.ly_a != 0.0)
                    && (md.lx_b != 0.0 || md.ly_b != 0.0)
                    && !axial_used.contains(&md.fp_a)
                {
                    let pas = &fps[md.fp_a];
                    let opp = if dist(Pt::new(pas.pads[0].lx, pas.pads[0].ly), Pt::new(md.lx_a, md.ly_a))
                        < dist(Pt::new(pas.pads[1].lx, pas.pads[1].ly), Pt::new(md.lx_a, md.ly_a))
                    {
                        &pas.pads[1]
                    } else {
                        &pas.pads[0]
                    };
                    let (lnx, lny) = if md.lx_b.abs() >= md.ly_b.abs() {
                        (md.lx_b.signum(), 0.0)
                    } else {
                        (0.0, md.ly_b.signum())
                    };
                    if lnx != 0.0 || lny != 0.0 {
                        axial_used.insert(md.fp_a);
                        resolved_axial.push(ResolvedAxialAlign {
                            fp_passive: md.fp_a,
                            fp_ic: md.fp_b,
                            p_lx: md.lx_a,
                            p_ly: md.ly_a,
                            opp_lx: opp.lx,
                            opp_ly: opp.ly,
                            ic_lx: md.lx_b,
                            ic_ly: md.ly_b,
                            lnx,
                            lny,
                            max_range_mm: 5.5,
                            weight: cfg.axial_align_weight,
                            max_along_mm: if fps[md.fp_a].ref_name.starts_with('C') { 1.45 } else { 0.0 },
                        });
                    }
                }
            }

            // Auto-discover remaining 2-pin passives directly tapping a >=16-pin IC signal pin
            for &fi in &movable_indices {
                let fp = &fps[fi];
                if fp.pads.len() != 2 || !is_passive_cr(&fp.ref_name) {
                    continue;
                }
                if !axial_used.contains(&fi) {
                    let mut best: Option<(f64, usize, usize, usize)> = None;
                    for (pi, lp) in fp.pads.iter().enumerate() {
                        if lp.is_npth || is_gnd_or_rail(&lp.net_name) {
                            continue;
                        }
                        for (oi, ofp) in fps.iter().enumerate() {
                            if oi == fi || ofp.pads.len() < 16 {
                                continue;
                            }
                            for (opi, opad) in ofp.pads.iter().enumerate() {
                                if !opad.is_npth && opad.net_name == lp.net_name {
                                    let d = dist(lp.orig_center, opad.orig_center);
                                    if d <= 8.0 && best.map_or(true, |(bd, ..)| d < bd) {
                                        best = Some((d, pi, oi, opi));
                                    }
                                }
                            }
                        }
                    }
                    if let Some((_, pi, oi, opi)) = best {
                        let p_pas = &fp.pads[pi];
                        let p_opp = &fp.pads[1 - pi];
                        let p_ic = &fps[oi].pads[opi];
                        let (lnx, lny) = if p_ic.lx.abs() >= p_ic.ly.abs() {
                            (p_ic.lx.signum(), 0.0)
                        } else {
                            (0.0, p_ic.ly.signum())
                        };
                        if lnx != 0.0 || lny != 0.0 {
                            axial_used.insert(fi);
                            resolved_axial.push(ResolvedAxialAlign {
                                fp_passive: fi,
                                fp_ic: oi,
                                p_lx: p_pas.lx,
                                p_ly: p_pas.ly,
                                opp_lx: p_opp.lx,
                                opp_ly: p_opp.ly,
                                ic_lx: p_ic.lx,
                                ic_ly: p_ic.ly,
                                lnx,
                                lny,
                                max_range_mm: 5.5,
                                weight: cfg.axial_align_weight,
                                max_along_mm: if fp.ref_name.starts_with('C') { 1.45 } else { 0.0 },
                            });
                        }
                    }
                }

                // Inline series resistor: 2 distinct non-power/non-gnd nets, each with 2..=3 pads on board
                if is_res_r(&fp.ref_name) {
                    let p0 = &fp.pads[0];
                    let p1 = &fp.pads[1];
                    if !p0.is_npth
                        && !p1.is_npth
                        && p0.net_name != p1.net_name
                        && !is_gnd_or_rail(&p0.net_name)
                        && !is_gnd_or_rail(&p1.net_name)
                    {
                        if let (Some(_), Some(_)) = (
                            board.net_by_name.get(&p0.net_name),
                            board.net_by_name.get(&p1.net_name),
                        ) {
                            let count_net_pads = |net_name: &str| -> usize {
                                fps.iter()
                                    .flat_map(|ofp| ofp.pads.iter())
                                    .filter(|op| !op.is_npth && op.net_name == net_name)
                                    .count()
                            };
                            let c0 = count_net_pads(&p0.net_name);
                            let c1 = count_net_pads(&p1.net_name);
                            if (2..=3).contains(&c0) && (2..=3).contains(&c1) {
                                let nearest_other = |net_name: &str, ref_pt: Pt| -> Option<(usize, f64, f64)> {
                                    let mut best: Option<(f64, usize, f64, f64)> = None;
                                    for (oi, ofp) in fps.iter().enumerate() {
                                        if oi == fi {
                                            continue;
                                        }
                                        for op in &ofp.pads {
                                            if !op.is_npth && op.net_name == net_name {
                                                let d = dist(ref_pt, op.orig_center);
                                                if best.map_or(true, |(bd, ..)| d < bd) {
                                                    best = Some((d, oi, op.lx, op.ly));
                                                }
                                            }
                                        }
                                    }
                                    best.map(|(_, oi, lx, ly)| (oi, lx, ly))
                                };
                                if let (Some((fp_src, slx, sly)), Some((fp_dst, dlx, dly))) = (
                                    nearest_other(&p0.net_name, p0.orig_center),
                                    nearest_other(&p1.net_name, p1.orig_center),
                                ) {
                                    if fp_src != fp_dst {
                                        resolved_inline.push(ResolvedInline {
                                            fp_res: fi,
                                            fp_src,
                                            fp_dst,
                                            src_lx: slx,
                                            src_ly: sly,
                                            dst_lx: dlx,
                                            dst_ly: dly,
                                            weight: cfg.inline_weight,
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Auto-detect movable inline diff-pair component (e.g., D1 on USB_CONN_DP/DM)
        let mut resolved_dyn_corridors = Vec::new();
        if let (Some(&cdp_id), Some(&cdm_id)) = (
            board.net_by_name.get("USB_CONN_DP"),
            board.net_by_name.get("USB_CONN_DM"),
        ) {
            for &fi in &movable_indices {
                let touches_dp = fps[fi].pads.iter().any(|p| p.net_name == "USB_CONN_DP");
                let touches_dm = fps[fi].pads.iter().any(|p| p.net_name == "USB_CONN_DM");
                if !(touches_dp && touches_dm) {
                    continue;
                }
                let mid_x = fps[fi].pos.x;
                let mut sx = 0.0;
                let mut sy = 0.0;
                let mut sc = 0usize;
                let mut tx = 0.0;
                let mut ty = 0.0;
                let mut tc = 0usize;
                for (oi, ofp) in fps.iter().enumerate() {
                    if oi == fi || is_movable[oi] {
                        continue;
                    }
                    for lp in &ofp.pads {
                        if lp.is_npth || (lp.net_name != "USB_CONN_DP" && lp.net_name != "USB_CONN_DM") {
                            continue;
                        }
                        if lp.orig_center.x < mid_x - 2.0 {
                            sx += lp.orig_center.x;
                            sy += lp.orig_center.y;
                            sc += 1;
                        } else if lp.orig_center.x > mid_x + 2.0 {
                            tx += lp.orig_center.x;
                            ty += lp.orig_center.y;
                            tc += 1;
                        }
                    }
                }
                if sc > 0 && tc > 0 {
                    resolved_dyn_corridors.push(ResolvedDynCorridor {
                        fp_mid: fi,
                        net_a: cdp_id,
                        net_b: cdm_id,
                        sx: sx / (sc as f64),
                        sy: sy / (sc as f64),
                        tx: tx / (tc as f64),
                        ty: ty / (tc as f64),
                        half_clear: cfg.diff_clearance_mm + 0.42,
                        weight: 22.0,
                    });
                }
            }
        }
        drop(ref_to_idx);

        Self {
            board,
            fps,
            cfg,
            movable_indices,
            is_movable,
            allowed_rots,
            rails,
            compat_group,
            fp_ground_domain,
            fp_region_box,
            agnd_zones,
            keepout_bboxes,
            barriers,
            domains,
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
            resolved_maxd,
            resolved_sym,
            resolved_axial,
            resolved_inline,
            resolved_dyn_corridors,
            sym_partner,
            seed_poses: None,
            seed_swaps: None,
        }
    }

    pub fn with_corridor_barriers(mut self, corridor_barriers: Vec<BarrierRect>) -> Self {
        self.barriers.extend(corridor_barriers);
        self
    }

    pub fn with_seed_state(
        mut self,
        poses: Option<Vec<(Pt, f64)>>,
        swaps: Option<Vec<Vec<Option<usize>>>>,
    ) -> Self {
        self.seed_poses = poses;
        self.seed_swaps = swaps;
        self
    }

    pub fn with_net_weight_mult(mut self, mults: &HashMap<usize, f64>) -> Self {
        for net in &mut self.active_nets {
            if let Some(&m) = mults.get(&net.net_id) {
                net.weight *= m;
            }
        }
        self
    }

    pub fn initial_poses(&self) -> Vec<(Pt, f64)> {
        self.seed_poses
            .clone()
            .unwrap_or_else(|| self.fps.iter().map(|f| (f.pos, f.rot_deg)).collect())
    }

    pub fn initial_swap_state(&self) -> Vec<Vec<Option<usize>>> {
        self.seed_swaps
            .clone()
            .unwrap_or_else(|| self.domains.iter().map(|d| d.init_state.clone()).collect())
    }

    #[inline]
    fn mirror_rot_for(&self, src_fi: usize, src_rot: f64, dst_fj: usize) -> f64 {
        let r = rot_mod360(src_rot);
        let target = if self.fps[src_fi].pads.len() == 2 && ((r - 0.0).abs() < 1.0 || (r - 180.0).abs() < 1.0) {
            r
        } else {
            rot_mod360(360.0 - r)
        };
        let mut best_r = self.allowed_rots[dst_fj][0];
        let mut best_d = f64::INFINITY;
        for &cand in &self.allowed_rots[dst_fj] {
            let diff = rot_mod360(cand - target).min(360.0 - rot_mod360(cand - target));
            if diff < best_d {
                best_d = diff;
                best_r = cand;
            }
        }
        best_r
    }

    pub fn swap_state_to_map(&self, swap_state: &[Vec<Option<usize>>]) -> HashMap<(String, String), String> {
        let mut out = HashMap::new();
        for (di, dom) in self.domains.iter().enumerate() {
            for (slot_idx, slot) in dom.slots.iter().enumerate() {
                let net_name = match swap_state[di][slot_idx] {
                    Some(sym) => dom.swap_nets[sym].name.clone(),
                    None => "NC".to_string(),
                };
                out.insert((dom.ref_name.clone(), slot.pad_num.clone()), net_name);
            }
        }
        out
    }

    #[inline]
    fn fp_edge_dist(&self, fi: usize, pos: Pt, rot_deg: f64) -> f64 {
        if self.board.edge.is_empty() {
            return f64::INFINITY;
        }
        let mut min_ed = f64::INFINITY;
        self.fps[fi].for_each_world_prim(pos, rot_deg, |prim| match prim {
            CourtyardPrim::Rect { x0, y0, x1, y1 } => {
                for pt in [
                    Pt::new(x0, y0),
                    Pt::new(x1, y0),
                    Pt::new(x1, y1),
                    Pt::new(x0, y1),
                ] {
                    let ed = self
                        .board
                        .edge
                        .iter()
                        .map(|ep| pt_poly_signed_dist(pt, ep))
                        .fold(-100.0f64, f64::max);
                    min_ed = min_ed.min(ed);
                }
            }
            CourtyardPrim::Circle { cx, cy, r } => {
                let ed = self
                    .board
                    .edge
                    .iter()
                    .map(|ep| pt_poly_signed_dist(Pt::new(cx, cy), ep))
                    .fold(-100.0f64, f64::max)
                    - r;
                min_ed = min_ed.min(ed);
            }
        });
        min_ed
    }

    #[inline]
    fn fp_hole_dist(&self, fi: usize, pos: Pt, rot_deg: f64, h: &StaticHoleObs) -> f64 {
        let mut min_d = f64::INFINITY;
        self.fps[fi].for_each_world_prim(pos, rot_deg, |prim| {
            let d = match prim {
                CourtyardPrim::Rect { x0, y0, x1, y1 } => {
                    if (h.a.x >= x0 && h.a.x <= x1 && h.a.y >= y0 && h.a.y <= y1)
                        || (h.b.x >= x0 && h.b.x <= x1 && h.b.y >= y0 && h.b.y <= y1)
                    {
                        0.0
                    } else {
                        let corners = [
                            Pt::new(x0, y0),
                            Pt::new(x1, y0),
                            Pt::new(x1, y1),
                            Pt::new(x0, y1),
                        ];
                        (0..4)
                            .map(|k| seg_seg_dist(h.a, h.b, corners[k], corners[(k + 1) % 4]))
                            .fold(f64::INFINITY, f64::min)
                    }
                }
                CourtyardPrim::Circle { cx, cy, r } => {
                    (pt_seg_dist(Pt::new(cx, cy), h.a, h.b) - r).max(0.0)
                }
            };
            min_d = min_d.min(d);
        });
        min_d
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

        // Enforce per-part region box or global movable region bounds
        if self.is_movable[fi] && self.rails[fi].is_none() {
            if let Some(rbb) = self.fp_region_box[fi] {
                if pos.x < rbb.x0 || pos.x > rbb.x1 || pos.y < rbb.y0 || pos.y > rbb.y1 {
                    return false;
                }
                if bb.x0 < rbb.x0 - 0.6 || bb.x1 > rbb.x1 + 0.6 || bb.y0 < rbb.y0 - 0.6 || bb.y1 > rbb.y1 + 0.6 {
                    return false;
                }
            } else {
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
            for kb in &self.keepout_bboxes {
                if bb.overlaps(kb) {
                    let kp = CourtyardPrim::from_bbox(*kb);
                    let mut hit = false;
                    fp.for_each_world_prim(pos, rot_deg, |wp| {
                        if !hit && prim_pair_overlaps(wp, kp, 0.0) {
                            hit = true;
                        }
                    });
                    if hit {
                        return false;
                    }
                }
            }
        }

        // Real courtyard primitives inside board outline by >= edge_margin_mm
        let em = if self.rails[fi].is_some() {
            0.0
        } else {
            self.cfg.edge_margin_mm
        };
        if em > 0.0 && !self.board.edge.is_empty() && self.fp_edge_dist(fi, pos, rot_deg) < em {
            return false;
        }

        // Split AGND / GND ground-domain legality (pad centers must sit over matching In1.Cu copper pour)
        if self.is_movable[fi] && self.cfg.auto_ground_domain && !self.agnd_zones.is_empty() {
            let rad = rot_deg.to_radians();
            let cos_r = rad.cos();
            let sin_r = rad.sin();
            match self.fp_ground_domain[fi] {
                GroundDomain::NeedsAgnd => {
                    for lp in &fp.pads {
                        if lp.is_npth {
                            continue;
                        }
                        let pc = Pt::new(
                            pos.x + lp.lx * cos_r + lp.ly * sin_r,
                            pos.y - lp.lx * sin_r + lp.ly * cos_r,
                        );
                        let in_agnd = self.agnd_zones.iter().any(|(zbb, poly)| {
                            pc.x >= zbb.x0
                                && pc.x <= zbb.x1
                                && pc.y >= zbb.y0
                                && pc.y <= zbb.y1
                                && pt_poly_signed_dist(pc, poly) >= 0.25
                        });
                        if !in_agnd {
                            return false;
                        }
                    }
                }
                GroundDomain::NeedsGnd => {
                    for lp in &fp.pads {
                        if lp.is_npth {
                            continue;
                        }
                        let pc = Pt::new(
                            pos.x + lp.lx * cos_r + lp.ly * sin_r,
                            pos.y - lp.lx * sin_r + lp.ly * cos_r,
                        );
                        let too_close_agnd = self.agnd_zones.iter().any(|(zbb, poly)| {
                            let eb = zbb.expanded(0.25);
                            pc.x >= eb.x0
                                && pc.x <= eb.x1
                                && pc.y >= eb.y0
                                && pc.y <= eb.y1
                                && pt_poly_signed_dist(pc, poly) > -0.20
                        });
                        if too_close_agnd {
                            return false;
                        }
                    }
                }
                GroundDomain::Neutral => {}
            }
        }

        // Rule areas (`no_tracks` / `no_pour` / `no_footprints`) on footprint side
        for area in &self.board.areas {
            if area.layers[fp.side] && (area.no_tracks || area.no_pour || area.no_footprints) {
                for poly in &area.polys {
                    let pbb = BBox::from_pts(poly);
                    if !pbb.overlaps(&bb) {
                        continue;
                    }
                    let mut hit = false;
                    fp.for_each_world_prim(pos, rot_deg, |wp| {
                        if hit {
                            return;
                        }
                        match wp {
                            CourtyardPrim::Rect { x0, y0, x1, y1 } => {
                                let corners = [
                                    Pt::new(x0, y0),
                                    Pt::new(x1, y0),
                                    Pt::new(x1, y1),
                                    Pt::new(x0, y1),
                                ];
                                let center = Pt::new(0.5 * (x0 + x1), 0.5 * (y0 + y1));
                                if corners.iter().any(|&c| in_poly(c, poly))
                                    || in_poly(center, poly)
                                    || (0..4).any(|k| {
                                        seg_poly_dist(corners[k], corners[(k + 1) % 4], poly) < 0.05
                                    })
                                {
                                    hit = true;
                                }
                            }
                            CourtyardPrim::Circle { cx, cy, r } => {
                                let center = Pt::new(cx, cy);
                                if in_poly(center, poly) || pt_poly_dist(center, poly) < r + 0.05 {
                                    hit = true;
                                }
                            }
                        }
                    });
                    if hit {
                        return false;
                    }
                }
            }
        }

        // Same-side footprint courtyard-to-courtyard clearance (exact primitives after AABB broad-phase)
        let exp_bb = bb.expanded(self.cfg.courtyard_margin_mm * 0.5);
        for (oj, ofp) in self.fps.iter().enumerate() {
            if oj == fi || ofp.side != fp.side {
                continue;
            }
            let (opos, orot) = poses[oj];
            let obb = ofp
                .rotated_courtyard_bbox(opos, orot)
                .expanded(self.cfg.courtyard_margin_mm * 0.5);
            if exp_bb.overlaps(&obb)
                && fp_prims_overlap(fp, pos, rot_deg, ofp, opos, orot, self.cfg.courtyard_margin_mm)
            {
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
            if self.fp_hole_dist(fi, pos, rot_deg, h) < r_tot {
                return false;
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

    /// Macro-first area-weighted force-push legalizer + exact 0.05 mm spiral snap fallback.
    pub fn legalize_poses(&self, poses: &mut [(Pt, f64)]) -> bool {
        if self.all_legal(poses) {
            return true;
        }
        let areas: Vec<f64> = self
            .fps
            .iter()
            .map(|fp| {
                let bb = &fp.courtyard_local;
                (bb.x1 - bb.x0).max(0.2) * (bb.y1 - bb.y0).max(0.2)
            })
            .collect();

        // Phase A: Area-weighted iterative force-push so small passives yield to larger ICs
        let cm = self.cfg.courtyard_margin_mm * 0.5 + 0.02;
        let pair_margin = self.cfg.courtyard_margin_mm + 0.04;
        for _round in 0..25 {
            let mut pushes = vec![Pt::new(0.0, 0.0); self.fps.len()];
            for &fi in &self.movable_indices {
                let fp = &self.fps[fi];
                let (pos, rot) = poses[fi];
                let bb_a = fp.rotated_courtyard_bbox(pos, rot).expanded(cm);
                for (oj, ofp) in self.fps.iter().enumerate() {
                    if oj == fi || ofp.side != fp.side {
                        continue;
                    }
                    let (opos, orot) = poses[oj];
                    let bb_b = ofp.rotated_courtyard_bbox(opos, orot).expanded(cm);
                    if bb_a.overlaps(&bb_b) {
                        let w = if self.is_movable[oj] {
                            areas[oj] / (areas[fi] + areas[oj])
                        } else {
                            1.0
                        };
                        let mut best_pen = 0.0f64;
                        let mut best_dir = Pt::new(0.0, 0.0);
                        fp.for_each_world_prim(pos, rot, |wa| {
                            ofp.for_each_world_prim(opos, orot, |wb| {
                                if let Some((_, pen, dir)) = prim_pair_penetration(wa, wb, pair_margin) {
                                    if pen > best_pen {
                                        best_pen = pen;
                                        best_dir = dir;
                                    }
                                }
                            });
                        });
                        if best_pen > 0.0 {
                            pushes[fi].x += best_dir.x * (best_pen + 0.05) * w;
                            pushes[fi].y += best_dir.y * (best_pen + 0.05) * w;
                        }
                    }
                }
                if fp.side == LAYER_F && !self.fcu_pre_segs.is_empty() {
                    let rad = rot.to_radians();
                    let cos_r = rad.cos();
                    let sin_r = rad.sin();
                    for lp in &fp.pads {
                        if lp.is_npth || !lp.layers.contains(&LAYER_F) {
                            continue;
                        }
                        let net_id = self.board.net_by_name.get(&lp.net_name).copied().unwrap_or(usize::MAX);
                        let pc = Pt::new(
                            pos.x + lp.lx * cos_r + lp.ly * sin_r,
                            pos.y - lp.lx * sin_r + lp.ly * cos_r,
                        );
                        let p_rad = 0.5 * lp.w.max(lp.h);
                        for seg in &self.fcu_pre_segs {
                            if seg.net_id == net_id {
                                continue;
                            }
                            let req = p_rad + seg.half_w + self.cfg.diff_clearance_mm;
                            let vx = seg.b.x - seg.a.x;
                            let vy = seg.b.y - seg.a.y;
                            let l2 = vx * vx + vy * vy;
                            let t = if l2 < 1e-12 {
                                0.0
                            } else {
                                (((pc.x - seg.a.x) * vx + (pc.y - seg.a.y) * vy) / l2).clamp(0.0, 1.0)
                            };
                            let cp = Pt::new(seg.a.x + t * vx, seg.a.y + t * vy);
                            let dx = pc.x - cp.x;
                            let dy = pc.y - cp.y;
                            let d = (dx * dx + dy * dy).sqrt();
                            if d < req {
                                let push = req - d + 0.08;
                                if d > 1e-6 {
                                    pushes[fi].x += (dx / d) * push;
                                    pushes[fi].y += (dy / d) * push;
                                } else {
                                    pushes[fi].y += if pc.y >= 0.0 { push } else { -push };
                                }
                            }
                        }
                    }
                }
            }
            for &fi in &self.movable_indices {
                let p = poses[fi].0;
                let fx = pushes[fi].x;
                let fy = pushes[fi].y;
                if fx.abs() < 1e-6 && fy.abs() < 1e-6 {
                    continue;
                }
                let nx = snap05(p.x + (fx * 0.65).clamp(-1.5, 1.5));
                let ny = snap05(p.y + (fy * 0.65).clamp(-1.5, 1.5));
                poses[fi].0 = if let Some(rc) = &self.rails[fi] {
                    if rc.axis == "x" {
                        Pt::new(nx.clamp(rc.min, rc.max), rc.fixed_coord)
                    } else {
                        Pt::new(rc.fixed_coord, ny.clamp(rc.min, rc.max))
                    }
                } else {
                    self.clamp_to_region(fi, Pt::new(nx, ny), 0.20)
                };
            }
            if self.all_legal(poses) {
                return true;
            }
        }

        // Phase B: Macro-first exact 0.05 mm spiral snap fallback
        let mut order = self.movable_indices.clone();
        order.sort_by(|&a, &b| areas[b].total_cmp(&areas[a]).then_with(|| a.cmp(&b)));
        for fi in order {
            if self.is_legal_at(poses, fi, poses[fi].0, poses[fi].1) {
                continue;
            }
            let base_p = poses[fi].0;
            let cur_r = poses[fi].1;
            let mut rots = vec![cur_r];
            for &r in &self.allowed_rots[fi] {
                if (rot_mod360(r) - rot_mod360(cur_r)).abs() > 1.0 {
                    rots.push(r);
                }
            }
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
                    for &r in &rots {
                        if self.is_legal_at(poses, fi, cand, r) {
                            found = Some((cand, r));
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

    #[inline]
    fn can_place_net_on_slot(&self, di: usize, sym_opt: Option<usize>, slot: usize) -> bool {
        match sym_opt {
            None => true,
            Some(sym) => self.domains[di].swap_nets[sym].allowed_slots[slot],
        }
    }

    #[allow(dead_code)]
    pub fn eval_cost(&self, poses: &[(Pt, f64)]) -> ScoreBreakdown {
        let init_swaps = self.initial_swap_state();
        self.eval_cost_joint(poses, &init_swaps)
    }

    /// Evaluate the joint placement + pin-swap routability objective.
    pub fn eval_cost_joint(
        &self,
        poses: &[(Pt, f64)],
        swap_state: &[Vec<Option<usize>>],
    ) -> ScoreBreakdown {
        let mut cong_grid = vec![0.0; self.cong_nx * self.cong_ny];
        let mut domain_pins: Vec<Vec<(Pt, usize, bool, bool)>> = vec![Vec::new(); self.active_nets.len()];
        self.eval_cost_joint_scratch(poses, swap_state, &mut cong_grid, &mut domain_pins)
    }

    fn eval_cost_joint_scratch(
        &self,
        poses: &[(Pt, f64)],
        swap_state: &[Vec<Option<usize>>],
        cong_grid: &mut [f64],
        domain_pins: &mut [Vec<(Pt, usize, bool, bool)>],
    ) -> ScoreBreakdown {
        let mut mst_mm = 0.0;
        let mut weighted_mst = 0.0;
        let mut fcu_edges: Vec<(usize, Pt, Pt, usize, usize, bool, bool)> = Vec::with_capacity(96);
        let mut bcu_edges: Vec<(usize, Pt, Pt)> = Vec::with_capacity(32);
        cong_grid.copy_from_slice(&self.cong_base_block);
        for v in domain_pins.iter_mut() {
            v.clear();
        }
        for (di, dom) in self.domains.iter().enumerate() {
            for (slot_idx, slot) in dom.slots.iter().enumerate() {
                if let Some(sym) = swap_state[di][slot_idx] {
                    if let Some(an_idx) = dom.swap_nets[sym].active_net_idx {
                        let (pos, rot) = poses[slot.fp_idx];
                        let wp = self.fps[slot.fp_idx].transform_local_pt(pos, rot, slot.lx, slot.ly);
                        domain_pins[an_idx].push((wp, slot.fp_idx, slot.is_fcu, slot.has_inner_body));
                    }
                }
            }
        }

        // Reusable Prim buffers
        let mut pts_buf: Vec<(Pt, usize, bool, bool)> = Vec::with_capacity(24);
        let mut in_tree = [false; 64];
        let mut min_d = [0.0f64; 64];
        let mut parent = [0usize; 64];

        for (an_idx, net) in self.active_nets.iter().enumerate() {
            pts_buf.clear();
            for p in &net.pins {
                let (pos, rot) = poses[p.fp_idx];
                let wp = self.fps[p.fp_idx].transform_local_pt(pos, rot, p.lx, p.ly);
                pts_buf.push((wp, p.fp_idx, p.is_fcu, p.has_inner_body));
            }
            for &dp in &domain_pins[an_idx] {
                pts_buf.push(dp);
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
                    if !net.is_in2_rail && best_d > 0.05 {
                        if fcu_a && fcu_b {
                            fcu_edges.push((net.net_id, pa, pb, fa, fb, body_a, body_b));
                        } else if !fcu_a && !fcu_b {
                            bcu_edges.push((net.net_id, pa, pb));
                        }
                    }
                    if !net.is_in2_rail && best_d > 0.15 {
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

        // Exact planar F.Cu + B.Cu same-layer MST crossing counts
        let count_crossings = |edges: &[(usize, Pt, Pt)]| -> usize {
            let mut cnt = 0usize;
            for i in 0..edges.len() {
                let (nid_a, a0, a1) = edges[i];
                for j in (i + 1)..edges.len() {
                    let (nid_b, b0, b1) = edges[j];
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
                        cnt += 1;
                    }
                }
            }
            cnt
        };
        let fcu_pairs: Vec<(usize, Pt, Pt)> = fcu_edges.iter().map(|&(id, a, b, ..)| (id, a, b)).collect();
        let crossings = count_crossings(&fcu_pairs);
        let bcu_crossings = count_crossings(&bcu_edges);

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

        // Barrier / corridor & IC-core crossing check
        let mut barrier_crossings = 0usize;
        let mut barrier_pen = 0.0;
        if !self.barriers.is_empty() {
            for &(nid, a0, a1, _, _, _, _) in &fcu_edges {
                for b in &self.barriers {
                    if b.exempt_net_ids.contains(&nid) {
                        continue;
                    }
                    let min_x = a0.x.min(a1.x);
                    let max_x = a0.x.max(a1.x);
                    let min_y = a0.y.min(a1.y);
                    let max_y = a0.y.max(a1.y);
                    if max_x < b.x0 || min_x > b.x1 || max_y < b.y0 || min_y > b.y1 {
                        continue;
                    }
                    let hits = (a0.x >= b.x0 && a0.x <= b.x1 && a0.y >= b.y0 && a0.y <= b.y1)
                        || (a1.x >= b.x0 && a1.x <= b.x1 && a1.y >= b.y0 && a1.y <= b.y1)
                        || {
                            let c0 = Pt::new(b.x0, b.y0);
                            let c1 = Pt::new(b.x1, b.y0);
                            let c2 = Pt::new(b.x1, b.y1);
                            let c3 = Pt::new(b.x0, b.y1);
                            seg_cross(a0, a1, c0, c1)
                                || seg_cross(a0, a1, c1, c2)
                                || seg_cross(a0, a1, c2, c3)
                                || seg_cross(a0, a1, c3, c0)
                        };
                    if hits {
                        barrier_crossings += 1;
                        barrier_pen += b.penalty;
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

        // Add courtyard blockage (pad-weighted) to congestion map and score overloaded cells
        for &fi in &self.movable_indices {
            let bb = self.fps[fi].rotated_courtyard_bbox(poses[fi].0, poses[fi].1);
            let pad_w = 0.35 + 0.08 * (self.fps[fi].pads.len().min(8) as f64);
            let gx0 = ((bb.x0 - self.cong_x0) / self.cong_res).floor().max(0.0) as usize;
            let gx1 = (((bb.x1 - self.cong_x0) / self.cong_res).floor() as usize).min(self.cong_nx - 1);
            let gy0 = ((bb.y0 - self.cong_y0) / self.cong_res).floor().max(0.0) as usize;
            let gy1 = (((bb.y1 - self.cong_y0) / self.cong_res).floor() as usize).min(self.cong_ny - 1);
            if gx0 <= gx1 && gy0 <= gy1 {
                for iy in gy0..=gy1 {
                    for ix in gx0..=gx1 {
                        cong_grid[iy * self.cong_nx + ix] += pad_w;
                    }
                }
            }
        }
        let mut congestion = 0.0;
        for &val in cong_grid.iter() {
            let excess = val - 2.6;
            if excess > 0.0 {
                congestion += excess * excess;
            }
        }

        // Max-distance constraints (pin-to-pin or center-to-center in rotated world frame)
        let mut max_dist_pen = 0.0;
        for md in &self.resolved_maxd {
            let (pa, ra) = poses[md.fp_a];
            let (ax, ay) = if md.lx_a != 0.0 || md.ly_a != 0.0 {
                let rad = ra.to_radians();
                let (sn, cs) = rad.sin_cos();
                (pa.x + md.lx_a * cs + md.ly_a * sn, pa.y - md.lx_a * sn + md.ly_a * cs)
            } else {
                (pa.x, pa.y)
            };
            let (pb, rb) = poses[md.fp_b];
            let (bx, by) = if md.lx_b != 0.0 || md.ly_b != 0.0 {
                let rad = rb.to_radians();
                let (sn, cs) = rad.sin_cos();
                (pb.x + md.lx_b * cs + md.ly_b * sn, pb.y - md.lx_b * sn + md.ly_b * cs)
            } else {
                (pb.x, pb.y)
            };
            let d = dist(Pt::new(ax, ay), Pt::new(bx, by));
            if d > md.max_mm {
                let ex = d - md.max_mm;
                max_dist_pen += md.weight * (ex * ex + 0.35 * ex);
            }
        }

        // Mild DFM alignment reward + soft macro routing halo (0.42 mm breathing room around >=4-pin ICs)
        let mut aligned = 0usize;
        let nm = self.movable_indices.len();
        let hm_ov = self.cfg.courtyard_margin_mm * 0.5;
        let m_bbs: Vec<BBox> = self
            .movable_indices
            .iter()
            .map(|&fi| {
                self.fps[fi]
                    .rotated_courtyard_bbox(poses[fi].0, poses[fi].1)
                    .expanded(hm_ov)
            })
            .collect();
        let mut halo_pen = 0.0;
        let halo_margin = self.cfg.courtyard_margin_mm + 0.42;
        for a in 0..nm {
            let ia = self.movable_indices[a];
            let sa = self.fps[ia].side;
            let ma = self.fps[ia].pads.len() >= 4;
            let ba = &m_bbs[a];
            let (pa_pos, pa_rot) = poses[ia];
            for b in (a + 1)..nm {
                let ib = self.movable_indices[b];
                if (ma || self.fps[ib].pads.len() >= 4) && self.fps[ib].side == sa {
                    let bb = &m_bbs[b];
                    let hox = (ba.x1 + 0.42).min(bb.x1) - (ba.x0 - 0.42).max(bb.x0);
                    let hoy = (ba.y1 + 0.42).min(bb.y1) - (ba.y0 - 0.42).max(bb.y0);
                    if hox > 0.0 && hoy > 0.0 {
                        let (pb_pos, pb_rot) = poses[ib];
                        let mut pair_area = 0.0;
                        self.fps[ia].for_each_world_prim(pa_pos, pa_rot, |wa| {
                            self.fps[ib].for_each_world_prim(pb_pos, pb_rot, |wb| {
                                if let Some((area, _, _)) = prim_pair_penetration(wa, wb, halo_margin) {
                                    pair_area += area;
                                }
                            });
                        });
                        if pair_area > 0.0 {
                            halo_pen += 2.2 * pair_area;
                        }
                    }
                }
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

        // Mirror symmetry penalties
        let mut sym_pen = 0.0;
        for sp in &self.resolved_sym {
            let (pa, ra) = poses[sp.fp_a];
            let (pb, rb) = poses[sp.fp_b];
            let dx = (pa.x - pb.x).abs();
            let dy_asym = ((pa.y - sp.axis_y) + (pb.y - sp.axis_y)).abs();
            let dx_c = dx.min(1.5);
            let dy_c = dy_asym.min(1.5);
            let rot_bad = if sp.is_2pin_a {
                ((ra.round() as i32).rem_euclid(180)) != ((rb.round() as i32).rem_euclid(180))
            } else {
                ((ra + rb).round() as i32).rem_euclid(360) != 0
            };
            sym_pen += sp.weight * (dx_c * dx_c + dy_c * dy_c + 0.45 * (dx + dy_asym) + if rot_bad { 0.35 } else { 0.0 });
        }

        // Pin-axial alignment onto >=16-pin / explicit IC pins
        let mut axial_pen = 0.0;
        for ax in &self.resolved_axial {
            let (pp, rp) = poses[ax.fp_passive];
            let (p_sn, p_cs) = rp.to_radians().sin_cos();
            let wp = Pt::new(pp.x + ax.p_lx * p_cs + ax.p_ly * p_sn, pp.y - ax.p_lx * p_sn + ax.p_ly * p_cs);
            let wopp = Pt::new(
                pp.x + ax.opp_lx * p_cs + ax.opp_ly * p_sn,
                pp.y - ax.opp_lx * p_sn + ax.opp_ly * p_cs,
            );
            let (pq, rq) = poses[ax.fp_ic];
            let (q_sn, q_cs) = rq.to_radians().sin_cos();
            let wq = Pt::new(pq.x + ax.ic_lx * q_cs + ax.ic_ly * q_sn, pq.y - ax.ic_lx * q_sn + ax.ic_ly * q_cs);
            let vx = wp.x - wq.x;
            let vy = wp.y - wq.y;
            let d = (vx * vx + vy * vy).sqrt();
            if d <= ax.max_range_mm {
                let wnx = ax.lnx * q_cs + ax.lny * q_sn;
                let wny = -ax.lnx * q_sn + ax.lny * q_cs;
                let along = vx * wnx + vy * wny;
                let perp = (-vx * wny + vy * wnx).abs();
                let pc = perp.min(1.5);
                axial_pen += ax.weight * (pc * pc + 0.30 * perp);
                if along < 0.3 {
                    let b = (0.3 - along).min(1.5);
                    axial_pen += ax.weight * b * b;
                }
                if ax.max_along_mm > 0.0 && along > ax.max_along_mm {
                    let ov = (along - ax.max_along_mm).min(2.5);
                    axial_pen += ax.weight * (1.25 * ov * ov + 1.80 * ov);
                }
                let d_opp = dist(wopp, wq);
                if d_opp + 0.05 < d && perp >= 0.35 {
                    axial_pen += 0.6 * ax.weight;
                }
            }
        }

        // Series-resistor inline penalty
        let mut inline_pen = 0.0;
        for inl in &self.resolved_inline {
            let (ps, rs) = poses[inl.fp_src];
            let (s_sn, s_cs) = rs.to_radians().sin_cos();
            let ws = Pt::new(
                ps.x + inl.src_lx * s_cs + inl.src_ly * s_sn,
                ps.y - inl.src_lx * s_sn + inl.src_ly * s_cs,
            );
            let (pd, rd) = poses[inl.fp_dst];
            let (d_sn, d_cs) = rd.to_radians().sin_cos();
            let wd = Pt::new(
                pd.x + inl.dst_lx * d_cs + inl.dst_ly * d_sn,
                pd.y - inl.dst_lx * d_sn + inl.dst_ly * d_cs,
            );
            let pr = poses[inl.fp_res].0;
            let detour = (dist(pr, ws) + dist(pr, wd) - dist(ws, wd)).max(0.0);
            let dc = detour.min(2.0);
            inline_pen += inl.weight * (0.65 * detour + 0.10 * dc * dc);
        }

        // Dynamic diff-pair corridor keepout & straightness
        let mut dyn_corridor_pen = 0.0;
        for dc in &self.resolved_dyn_corridors {
            let s_pt = Pt::new(dc.sx, dc.sy);
            let t_pt = Pt::new(dc.tx, dc.ty);
            let pm = poses[dc.fp_mid].0;
            let detour = (dist(s_pt, pm) + dist(pm, t_pt) - dist(s_pt, t_pt)).max(0.0);
            dyn_corridor_pen += 3.5 * detour;
            for &fi in &self.movable_indices {
                if fi == dc.fp_mid || self.fps[fi].side != LAYER_F {
                    continue;
                }
                let (pos, rot) = poses[fi];
                let (sn, cs) = rot.to_radians().sin_cos();
                for lp in &self.fps[fi].pads {
                    if lp.is_npth || !lp.layers.contains(&LAYER_F) {
                        continue;
                    }
                    let nid = self.board.net_by_name.get(&lp.net_name).copied().unwrap_or(usize::MAX);
                    if nid == dc.net_a || nid == dc.net_b {
                        continue;
                    }
                    let pw = Pt::new(pos.x + lp.lx * cs + lp.ly * sn, pos.y - lp.lx * sn + lp.ly * cs);
                    let d = pt_seg_dist(pw, s_pt, pm).min(pt_seg_dist(pw, pm, t_pt));
                    let req = 0.5 * lp.w.max(lp.h) + dc.half_clear;
                    if d < req {
                        let ex = req - d;
                        dyn_corridor_pen += dc.weight * (ex + 0.2) * (ex + 0.2);
                    }
                }
            }
        }

        // Soft board-edge & mounting-hole comfort penalties
        let mut comfort_pen = 0.0;
        if self.cfg.edge_comfort_ic_mm > 0.0
            || self.cfg.edge_comfort_passive_mm > 0.0
            || self.cfg.hole_comfort_mm > 0.0
        {
            for (idx_m, &fi) in self.movable_indices.iter().enumerate() {
                if self.rails[fi].is_some() {
                    continue;
                }
                let cbb = BBox {
                    x0: m_bbs[idx_m].x0 + hm_ov,
                    y0: m_bbs[idx_m].y0 + hm_ov,
                    x1: m_bbs[idx_m].x1 - hm_ov,
                    y1: m_bbs[idx_m].y1 - hm_ov,
                };
                let req_edge = if self.fps[fi].pads.len() >= 3 {
                    self.cfg.edge_comfort_ic_mm
                } else {
                    self.cfg.edge_comfort_passive_mm
                };
                if req_edge > 0.0 && !self.board.edge.is_empty() {
                    let min_ed = self.fp_edge_dist(fi, poses[fi].0, poses[fi].1);
                    if min_ed < req_edge {
                        let ex = req_edge - min_ed;
                        comfort_pen += self.cfg.edge_comfort_weight * (ex * ex + 0.35 * ex);
                    }
                }
                if self.cfg.hole_comfort_mm > 0.0 {
                    for h in &self.holes {
                        if h.owner_fp == Some(fi) || h.r < 0.75 {
                            continue;
                        }
                        let req_h = h.r + self.cfg.hole_comfort_mm;
                        let hbb = BBox::from_pts(&[h.a, h.b]).expanded(req_h);
                        if !hbb.overlaps(&cbb) {
                            continue;
                        }
                        let dh = self.fp_hole_dist(fi, poses[fi].0, poses[fi].1, h);
                        if dh < req_h {
                            let ex = req_h - dh;
                            comfort_pen += self.cfg.hole_comfort_weight * (ex * ex + 0.35 * ex);
                        }
                    }
                }
            }
        }

        let total = weighted_mst
            + 8.5 * (crossings as f64)
            + 4.5 * (bcu_crossings as f64)
            + 18.0 * (fixed_crossings as f64)
            + barrier_pen
            + 3.0 * (orient_hits as f64)
            + 0.35 * congestion
            + halo_pen
            + max_dist_pen
            + sym_pen
            + axial_pen
            + inline_pen
            + comfort_pen
            + dyn_corridor_pen
            + align_bonus;

        ScoreBreakdown {
            total,
            mst_mm,
            crossings,
            fixed_crossings,
            barrier_crossings,
            orient_hits,
            congestion,
            max_dist_pen,
            sym_pen,
            axial_pen,
            inline_pen,
            comfort_pen,
            dyn_corridor_pen,
            align_bonus,
        }
    }

    fn clamp_to_region(&self, fi: usize, p: Pt, pad: f64) -> Pt {
        let bb = self.fp_region_box[fi].unwrap_or(self.reg_bbox);
        let x0 = (bb.x0 + pad).min(0.5 * (bb.x0 + bb.x1));
        let x1 = (bb.x1 - pad).max(0.5 * (bb.x0 + bb.x1));
        let y0 = (bb.y0 + pad).min(0.5 * (bb.y0 + bb.y1));
        let y1 = (bb.y1 - pad).max(0.5 * (bb.y0 + bb.y1));
        Pt::new(p.x.clamp(x0, x1), p.y.clamp(y0, y1))
    }

    /// Stage 1: Pin-accurate force-directed seed + greedy 4-way rotation + legalization.
    pub fn force_directed_seed(&self, rng: &mut Rng, swap_state: &[Vec<Option<usize>>]) -> Vec<(Pt, f64)> {
        let mut poses = self.initial_poses();
        if self.movable_indices.is_empty() {
            return poses;
        }
        for &fi in &self.movable_indices {
            if let Some(rc) = &self.rails[fi] {
                if rc.axis == "x" {
                    poses[fi].0.y = rc.fixed_coord;
                } else {
                    poses[fi].0.x = rc.fixed_coord;
                }
            } else {
                let p = Pt::new(
                    poses[fi].0.x + rng.range(-1.2, 1.2),
                    poses[fi].0.y + rng.range(-1.2, 1.2),
                );
                poses[fi].0 = self.clamp_to_region(fi, p, 0.5);
            }
        }

        let n_fps = self.fps.len();
        let mut forces = vec![Pt::new(0.0, 0.0); n_fps];
        let mut net_dyn_pts: Vec<Vec<(usize, Pt)>> = vec![Vec::new(); self.active_nets.len()];

        for iter in 0..140 {
            for f in &mut forces {
                *f = Pt::new(0.0, 0.0);
            }
            for v in &mut net_dyn_pts {
                v.clear();
            }
            for (di, dom) in self.domains.iter().enumerate() {
                for (slot_idx, slot) in dom.slots.iter().enumerate() {
                    if let Some(sym) = swap_state[di][slot_idx] {
                        if let Some(an_idx) = dom.swap_nets[sym].active_net_idx {
                            let wp = self.fps[slot.fp_idx].transform_local_pt(
                                poses[slot.fp_idx].0,
                                poses[slot.fp_idx].1,
                                slot.lx,
                                slot.ly,
                            );
                            net_dyn_pts[an_idx].push((slot.fp_idx, wp));
                        }
                    }
                }
            }
            let step = 0.25 * (1.0 - (iter as f64) / 160.0);

            for (an_idx, net) in self.active_nets.iter().enumerate() {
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
                for &(_dfi, wp) in &net_dyn_pts[an_idx] {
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

            // Soft courtyard overlap repulsion (exact primitives after AABB broad-phase)
            let force_margin = self.cfg.courtyard_margin_mm * 2.0;
            for &fi in &self.movable_indices {
                let (pa, ra) = poses[fi];
                let bb_a = self.fps[fi]
                    .rotated_courtyard_bbox(pa, ra)
                    .expanded(self.cfg.courtyard_margin_mm);
                for (oj, ofp) in self.fps.iter().enumerate() {
                    if oj == fi || ofp.side != self.fps[fi].side {
                        continue;
                    }
                    let (pb, rb) = poses[oj];
                    let bb_b = ofp
                        .rotated_courtyard_bbox(pb, rb)
                        .expanded(self.cfg.courtyard_margin_mm);
                    if bb_a.overlaps(&bb_b) {
                        let mut best_pen = 0.0f64;
                        let mut best_dir = Pt::new(0.0, 0.0);
                        self.fps[fi].for_each_world_prim(pa, ra, |wa| {
                            ofp.for_each_world_prim(pb, rb, |wb| {
                                if let Some((_, pen, dir)) = prim_pair_penetration(wa, wb, force_margin) {
                                    if pen > best_pen {
                                        best_pen = pen;
                                        best_dir = dir;
                                    }
                                }
                            });
                        });
                        if best_pen > 0.0 {
                            forces[fi].x += best_dir.x * (best_pen + 0.3) * 6.0;
                            forces[fi].y += best_dir.y * (best_pen + 0.3) * 6.0;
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
                    let next_p = Pt::new(poses[fi].0.x + fx * step, poses[fi].0.y + fy * step);
                    poses[fi].0 = self.clamp_to_region(fi, next_p, 0.35);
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
        let mut cong_grid = vec![0.0; self.cong_nx * self.cong_ny];
        let mut domain_pins = vec![Vec::new(); self.active_nets.len()];
        for &fi in &self.movable_indices {
            let mut best_r = poses[fi].1;
            let mut best_c = self.eval_cost_joint_scratch(&poses, swap_state, &mut cong_grid, &mut domain_pins).total;
            for &r in &self.allowed_rots[fi] {
                if self.is_legal_at(&poses, fi, poses[fi].0, r) {
                    poses[fi].1 = r;
                    let c = self.eval_cost_joint_scratch(&poses, swap_state, &mut cong_grid, &mut domain_pins).total;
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

    fn connected_centroid_for(
        &self,
        poses: &[(Pt, f64)],
        swap_state: &[Vec<Option<usize>>],
        fi: usize,
    ) -> Pt {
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
            for (di, dom) in self.domains.iter().enumerate() {
                for (slot_idx, slot) in dom.slots.iter().enumerate() {
                    if slot.fp_idx == fi {
                        continue;
                    }
                    if let Some(sym) = swap_state[di][slot_idx] {
                        if dom.swap_nets[sym].active_net_idx == Some(ni) {
                            let wp = self.fps[slot.fp_idx].transform_local_pt(
                                poses[slot.fp_idx].0,
                                poses[slot.fp_idx].1,
                                slot.lx,
                                slot.ly,
                            );
                            sx += net.weight * wp.x;
                            sy += net.weight * wp.y;
                            sw += net.weight;
                        }
                    }
                }
            }
        }
        if sw > 1e-6 {
            Pt::new(sx / sw, sy / sw)
        } else {
            poses[fi].0
        }
    }

    /// Stage 2: Joint Simulated Annealing chain (placement + pin-swap co-optimization) + 2-opt & local polish.
    pub fn run_sa_chain(&self, start_id: usize) -> (ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>) {
        let mut rng = Rng::new(self.cfg.seed.wrapping_add((start_id as u64) * 1_000_003));
        let mut swap_state = self.initial_swap_state();
        if !self.domains.is_empty() && start_id > 0 {
            let n_rand = (start_id % 3) * 4 + 2;
            for _ in 0..n_rand {
                let di = rng.usize(self.domains.len());
                let ns = self.domains[di].slots.len();
                let a = rng.usize(ns);
                let b = rng.usize(ns);
                if a != b
                    && self.can_place_net_on_slot(di, swap_state[di][a], b)
                    && self.can_place_net_on_slot(di, swap_state[di][b], a)
                {
                    swap_state[di].swap(a, b);
                }
            }
        }

        let mut poses = if start_id % 2 == 0 || self.movable_indices.is_empty() {
            let mut p = self.initial_poses();
            if start_id > 0 && !self.movable_indices.is_empty() {
                for _ in 0..10 {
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
            if !self.all_legal(&p) {
                let _ = self.legalize_poses(&mut p);
            }
            p
        } else {
            self.force_directed_seed(&mut rng, &swap_state)
        };

        let mut cong_grid = vec![0.0; self.cong_nx * self.cong_ny];
        let mut domain_pins = vec![Vec::new(); self.active_nets.len()];
        let mut cur_score = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);

        if self.movable_indices.is_empty() && self.domains.is_empty() {
            return (cur_score, poses, swap_state);
        }

        let mut cur_cost = cur_score.total;
        let mut best_poses = poses.clone();
        let mut best_swaps = swap_state.clone();
        let mut best_score = cur_score.clone();

        let nm = self.movable_indices.len();
        let nd = self.domains.len();
        let t_start = 6.5f64;
        let t_end = 0.025f64;
        let steps = self.cfg.sa_steps.max(100);

        for step in 0..steps {
            let frac = (step as f64) / (steps as f64);
            let temp = t_start * (t_end / t_start).powf(frac);
            let move_r = 4.5 * (0.12 / 4.5_f64).powf(frac);
            let roll = rng.f64();

            let do_pin_swap = if nm == 0 {
                true
            } else if nd > 0 {
                roll >= 0.40 && roll < 0.60
            } else {
                false
            };

            if do_pin_swap {
                let di = rng.usize(nd);
                let ns = self.domains[di].slots.len();
                let a = rng.usize(ns);
                let b = rng.usize(ns);
                if a == b {
                    continue;
                }
                if !self.can_place_net_on_slot(di, swap_state[di][a], b)
                    || !self.can_place_net_on_slot(di, swap_state[di][b], a)
                {
                    continue;
                }
                swap_state[di].swap(a, b);
                let ns_sc = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                let dc = ns_sc.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns_sc.total;
                    cur_score = ns_sc;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                        best_swaps = swap_state.clone();
                    }
                } else {
                    swap_state[di].swap(a, b);
                }
            } else if roll < 0.40 {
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
                let mirror_info = self
                    .sym_partner[fi]
                    .filter(|&(fj, _)| fj != fi && self.is_movable[fj] && self.rails[fj].is_none() && rng.f64() < 0.50);
                let mut old_m = None;
                if let Some((fj, axis_y)) = mirror_info {
                    let m_pos = Pt::new(np.x, snap05(2.0 * axis_y - np.y));
                    let m_rot = self.mirror_rot_for(fi, poses[fi].1, fj);
                    if self.is_legal_at(&poses, fj, m_pos, m_rot) {
                        old_m = Some((fj, poses[fj]));
                        poses[fj] = (m_pos, m_rot);
                    }
                }
                let ns = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                        best_swaps = swap_state.clone();
                    }
                } else {
                    poses[fi] = old;
                    if let Some((fj, om)) = old_m {
                        poses[fj] = om;
                    }
                }
            } else if roll < 0.72 {
                // Move 2: centroid jump or rotate
                let fi = self.movable_indices[rng.usize(nm)];
                let (np, nr) = if rng.f64() < 0.55 {
                    let cen = self.connected_centroid_for(&poses, &swap_state, fi);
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
                    (np, nr)
                } else {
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
                    (np, nr)
                };
                if !self.is_legal_at(&poses, fi, np, nr) {
                    continue;
                }
                let old = poses[fi];
                poses[fi] = (np, nr);
                let mirror_info = self
                    .sym_partner[fi]
                    .filter(|&(fj, _)| fj != fi && self.is_movable[fj] && self.rails[fj].is_none() && rng.f64() < 0.50);
                let mut old_m = None;
                if let Some((fj, axis_y)) = mirror_info {
                    let m_pos = Pt::new(np.x, snap05(2.0 * axis_y - np.y));
                    let m_rot = self.mirror_rot_for(fi, nr, fj);
                    if self.is_legal_at(&poses, fj, m_pos, m_rot) {
                        old_m = Some((fj, poses[fj]));
                        poses[fj] = (m_pos, m_rot);
                    }
                }
                let ns = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                        best_swaps = swap_state.clone();
                    }
                } else {
                    poses[fi] = old;
                    if let Some((fj, om)) = old_m {
                        poses[fj] = om;
                    }
                }
            } else if roll < 0.86 {
                // Move 3: pairwise swap of two compatible movable parts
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
                let ns = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                let dc = ns.total - cur_cost;
                if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                    cur_cost = ns.total;
                    cur_score = ns;
                    if cur_cost < best_score.total {
                        best_score = cur_score.clone();
                        best_poses = poses.clone();
                        best_swaps = swap_state.clone();
                    }
                } else {
                    poses[ia] = old_a;
                    poses[ib] = old_b;
                }
            } else {
                // Move 4: 1-hop cluster shift or row/col snap
                let fi = self.movable_indices[rng.usize(nm)];
                if rng.f64() < 0.65 {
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
                    let ns = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                    let dc = ns.total - cur_cost;
                    if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                        cur_cost = ns.total;
                        cur_score = ns;
                        if cur_cost < best_score.total {
                            best_score = cur_score.clone();
                            best_poses = poses.clone();
                            best_swaps = swap_state.clone();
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
                    let ns = self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
                    let dc = ns.total - cur_cost;
                    if dc <= 0.0 || rng.f64() < (-dc / temp).exp() {
                        cur_cost = ns.total;
                        cur_score = ns;
                        if cur_cost < best_score.total {
                            best_score = cur_score.clone();
                            best_poses = poses.clone();
                            best_swaps = swap_state.clone();
                        }
                    } else {
                        poses[fi] = old;
                    }
                }
            }
        }

        // Interleaved 2-opt deterministic pin-swap polish + coordinate-descent placement polish
        self.polish_solution(best_poses, best_swaps)
    }

    pub fn polish_solution(
        &self,
        mut poses: Vec<(Pt, f64)>,
        mut swap_state: Vec<Vec<Option<usize>>>,
    ) -> (ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>) {
        if !self.all_legal(&poses) {
            let _ = self.legalize_poses(&mut poses);
        }
        let mut cong_grid = vec![0.0; self.cong_nx * self.cong_ny];
        let mut domain_pins = vec![Vec::new(); self.active_nets.len()];
        let mut cur_score =
            self.eval_cost_joint_scratch(&poses, &swap_state, &mut cong_grid, &mut domain_pins);
        let nd = self.domains.len();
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

        for _outer in 0..2 {
            // Exact 2-opt pin-swap polish
            for _sw_pass in 0..4 {
                let mut sw_improved = false;
                for di in 0..nd {
                    let ns_len = self.domains[di].slots.len();
                    for a in 0..ns_len {
                        for b in (a + 1)..ns_len {
                            if swap_state[di][a] == swap_state[di][b] {
                                continue;
                            }
                            if !self.can_place_net_on_slot(di, swap_state[di][a], b)
                                || !self.can_place_net_on_slot(di, swap_state[di][b], a)
                            {
                                continue;
                            }
                            swap_state[di].swap(a, b);
                            let sc = self.eval_cost_joint_scratch(
                                &poses,
                                &swap_state,
                                &mut cong_grid,
                                &mut domain_pins,
                            );
                            if sc.total + 1e-6 < cur_score.total {
                                cur_score = sc;
                                sw_improved = true;
                            } else {
                                swap_state[di].swap(a, b);
                            }
                        }
                    }
                }
                if !sw_improved {
                    break;
                }
            }

            // Coordinate-descent + rotation polish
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
                            let sc = self.eval_cost_joint_scratch(
                                &poses,
                                &swap_state,
                                &mut cong_grid,
                                &mut domain_pins,
                            );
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
        (cur_score, poses, swap_state)
    }

    pub fn can_use_gpu_placer(&self) -> bool {
        let total_slots: usize = self.domains.iter().map(|d| d.slots.len()).sum();
        self.fps.len() <= PT_MAX_FP
            && self.active_nets.len() <= PT_MAX_NETS
            && total_slots <= PT_MAX_SWAPS
            && self.domains.iter().all(|d| d.slots.len() <= 64)
            && self.barriers.iter().all(|b| b.exempt_net_ids.len() <= 10)
    }

    pub fn run_pt_sa_gpu(
        &self,
        eng: &GpuEngine,
        n_replicas: usize,
        total_steps: usize,
        live_info: Option<(&Path, usize, usize)>,
    ) -> Result<(Vec<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)>, usize, usize), String> {
        if !self.can_use_gpu_placer() {
            return Err("board exceeds GPU PT-SA static limits".to_string());
        }
        let n_fps = self.fps.len();
        let n_mov = self.movable_indices.len();
        let n_rep = n_replicas.max(16);

        // Precompute 0.20 mm SDF & keepout grids across board
        let grid_res = 0.20f64;
        let grid_x0 = -1.0f64;
        let grid_y0 = -(self.board.width * 0.5 + 1.0);
        let grid_w = ((self.board.length + 2.0) / grid_res).ceil() as usize + 1;
        let grid_h = ((self.board.width + 2.0) / grid_res).ceil() as usize + 1;
        let has_agnd = self.cfg.auto_ground_domain && !self.agnd_zones.is_empty();

        let rows: Vec<(Vec<f32>, Vec<f32>, Vec<u8>)> = (0..grid_h)
            .into_par_iter()
            .map(|iy| {
                let y = grid_y0 + (iy as f64 + 0.5) * grid_res;
                let mut er = Vec::with_capacity(grid_w);
                let mut ar = Vec::with_capacity(grid_w);
                let mut kr = Vec::with_capacity(grid_w);
                for ix in 0..grid_w {
                    let x = grid_x0 + (ix as f64 + 0.5) * grid_res;
                    let p = Pt::new(x, y);
                    let ed = self
                        .board
                        .edge
                        .iter()
                        .map(|ep| pt_poly_signed_dist(p, ep))
                        .fold(-100.0f64, f64::max);
                    er.push(ed as f32);

                    let ad = if has_agnd {
                        self.agnd_zones
                            .iter()
                            .map(|(_, poly)| pt_poly_signed_dist(p, poly))
                            .fold(-100.0f64, f64::max)
                    } else {
                        0.0
                    };
                    ar.push(ad as f32);

                    let mut mask = 0u8;
                    for kb in &self.keepout_bboxes {
                        let e = kb.expanded(0.08);
                        if x >= e.x0 && x <= e.x1 && y >= e.y0 && y <= e.y1 {
                            mask |= 3u8;
                        }
                    }
                    for area in &self.board.areas {
                        if area.no_tracks || area.no_pour || area.no_footprints {
                            let sbit = if area.layers[0] { 1u8 } else { 0u8 }
                                | if area.layers[3] { 2u8 } else { 0u8 };
                            if sbit != 0 {
                                for poly in &area.polys {
                                    let pbb = BBox::from_pts(poly).expanded(0.10);
                                    if x >= pbb.x0
                                        && x <= pbb.x1
                                        && y >= pbb.y0
                                        && y <= pbb.y1
                                        && pt_poly_signed_dist(p, poly) > -0.08
                                    {
                                        mask |= sbit;
                                    }
                                }
                            }
                        }
                    }
                    kr.push(mask);
                }
                (er, ar, kr)
            })
            .collect();

        let mut edge_sdf = Vec::with_capacity(grid_w * grid_h);
        let mut agnd_sdf = Vec::with_capacity(grid_w * grid_h);
        let mut keepout_mask = Vec::with_capacity(grid_w * grid_h);
        for (er, ar, kr) in rows {
            edge_sdf.extend(er);
            agnd_sdf.extend(ar);
            keepout_mask.extend(kr);
        }

        // Encode footprints & local pads
        let mut compat_id_map: HashMap<&str, u32> = HashMap::new();
        let mut gpu_fps = Vec::with_capacity(n_fps);
        let mut fp_rots: Vec<[f64; 4]> = Vec::with_capacity(n_fps);
        let mut gpu_pads = Vec::new();
        let mut gpu_crtyd_prims = Vec::new();
        for (fi, fp) in self.fps.iter().enumerate() {
            let next_cid = compat_id_map.len() as u32;
            let cid = *compat_id_map.entry(self.compat_group[fi].as_str()).or_insert(next_cid);
            let crtyd_start = gpu_crtyd_prims.len() as u32;
            fp.for_each_local_prim(|p| match p {
                CourtyardPrim::Rect { x0, y0, x1, y1 } => {
                    gpu_crtyd_prims.push(GpuPlacerCrtydPrim {
                        a: x0 as f32,
                        b: y0 as f32,
                        c: x1 as f32,
                        d: y1 as f32,
                        kind: 0,
                    });
                }
                CourtyardPrim::Circle { cx, cy, r } => {
                    gpu_crtyd_prims.push(GpuPlacerCrtydPrim {
                        a: cx as f32,
                        b: cy as f32,
                        c: r as f32,
                        d: 0.0,
                        kind: 1,
                    });
                }
            });
            let crtyd_count = gpu_crtyd_prims.len() as u32 - crtyd_start;
            let pad_start = gpu_pads.len() as u32;
            for lp in &fp.pads {
                let net_id = self
                    .board
                    .net_by_name
                    .get(&lp.net_name)
                    .copied()
                    .map(|id| id as i32)
                    .unwrap_or(-1);
                gpu_pads.push(GpuPlacerPad {
                    lx: lp.lx as f32,
                    ly: lp.ly as f32,
                    radius: (0.5 * lp.w.max(lp.h)) as f32,
                    net_id,
                    is_npth: if lp.is_npth { 1 } else { 0 },
                    is_fcu: if lp.layers.contains(&LAYER_F) { 1 } else { 0 },
                    _p0: 0,
                    _p1: 0,
                });
            }
            let pad_count = gpu_pads.len() as u32 - pad_start;
            let mut rots = [rot_mod360(fp.rot_deg); 4];
            let mut rot_mask = 0u8;
            for (k, &r) in self.allowed_rots[fi].iter().take(4).enumerate() {
                rots[k] = rot_mod360(r);
                rot_mask |= 1u8 << k;
            }
            if rot_mask == 0 {
                rot_mask = 1;
            }
            let mut cos_r = [1.0f32; 4];
            let mut sin_r = [0.0f32; 4];
            for k in 0..4 {
                let rad = rots[k].to_radians();
                cos_r[k] = rad.cos() as f32;
                sin_r[k] = rad.sin() as f32;
            }
            fp_rots.push(rots);

            let (ib_x0, ib_y0, ib_x1, ib_y1, has_ib) = match self.fp_inner_body_local[fi] {
                Some(b) => (b.x0 as f32, b.y0 as f32, b.x1 as f32, b.y1 as f32, 1u8),
                None => (0.0, 0.0, 0.0, 0.0, 0u8),
            };
            let (reg_x0, reg_y0, reg_x1, reg_y1, has_rb) = match self.fp_region_box[fi] {
                Some(rb) => (rb.x0 as f32, rb.y0 as f32, rb.x1 as f32, rb.y1 as f32, 1u8),
                None => (
                    self.reg_bbox.x0 as f32,
                    self.reg_bbox.y0 as f32,
                    self.reg_bbox.x1 as f32,
                    self.reg_bbox.y1 as f32,
                    0u8,
                ),
            };
            let (rail_min, rail_max, rail_fixed, rail_axis) = match &self.rails[fi] {
                Some(rc) => (
                    rc.min as f32,
                    rc.max as f32,
                    rc.fixed_coord as f32,
                    if rc.axis == "x" { 0 } else { 1 },
                ),
                None => (0.0, 0.0, 0.0, -1),
            };
            let gdom = match self.fp_ground_domain[fi] {
                GroundDomain::Neutral => 0u8,
                GroundDomain::NeedsAgnd => 1u8,
                GroundDomain::NeedsGnd => 2u8,
            };
            // Rank up to 4 movable same-side small-package neighbors sharing active nets
            let mut adj_counts: HashMap<usize, usize> = HashMap::new();
            if self.is_movable[fi] && self.rails[fi].is_none() {
                for &ni in &self.fp_nets[fi] {
                    for p in &self.active_nets[ni].pins {
                        let fj = p.fp_idx;
                        if fj != fi
                            && self.is_movable[fj]
                            && self.rails[fj].is_none()
                            && self.fps[fj].side == fp.side
                            && self.fps[fj].pads.len() <= 5
                        {
                            *adj_counts.entry(fj).or_insert(0) += 1;
                        }
                    }
                }
            }
            let mut adj_ranked: Vec<(usize, f64, usize)> = adj_counts
                .into_iter()
                .map(|(fj, cnt)| (cnt, dist(fp.pos, self.fps[fj].pos), fj))
                .collect();
            adj_ranked.sort_by(|a, b| {
                b.0.cmp(&a.0)
                    .then_with(|| a.1.total_cmp(&b.1))
                    .then_with(|| a.2.cmp(&b.2))
            });
            let mut adj_fp = [-1i16; 4];
            for (k, &(_, _, fj)) in adj_ranked.iter().take(4).enumerate() {
                adj_fp[k] = fj as i16;
            }

            let (sym_axis_y, sym_partner_id) = match self.sym_partner[fi] {
                Some((fj, ay)) => (ay as f32, fj as i32),
                None => (0.0f32, -1i32),
            };
            gpu_fps.push(GpuPlacerFp {
                cr_x0: fp.courtyard_local.x0 as f32,
                cr_y0: fp.courtyard_local.y0 as f32,
                cr_x1: fp.courtyard_local.x1 as f32,
                cr_y1: fp.courtyard_local.y1 as f32,
                ib_x0,
                ib_y0,
                ib_x1,
                ib_y1,
                reg_x0,
                reg_y0,
                reg_x1,
                reg_y1,
                cos_r,
                sin_r,
                rail_min,
                rail_max,
                rail_fixed,
                rail_axis,
                pad_start,
                pad_count,
                compat_id: cid,
                side: fp.side as u8,
                is_movable: if self.is_movable[fi] { 1 } else { 0 },
                ground_dom: gdom,
                allowed_rot_mask: rot_mask,
                has_inner_body: has_ib,
                has_region_box: has_rb,
                _p0: 0,
                _p1: 0,
                adj_fp,
                sym_axis_y,
                sym_partner: sym_partner_id,
                sym_rot_map: [0; 4],
                crtyd_start,
                crtyd_count,
            });
        }

        // Fill mirror rotation index mapping per footprint rotation slot once all fp_rots exist
        for (fi, gfp) in gpu_fps.iter_mut().enumerate() {
            if let Some((fj, _)) = self.sym_partner[fi] {
                for rk in 0..4 {
                    let target_deg = self.mirror_rot_for(fi, fp_rots[fi][rk], fj);
                    let ri_dst = fp_rots[fj]
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, &cand)| {
                            ((rot_mod360(cand - target_deg)).min(360.0 - rot_mod360(cand - target_deg)) * 100.0) as i32
                        })
                        .map(|(idx, _)| idx as u8)
                        .unwrap_or(0);
                    gfp.sym_rot_map[rk] = ri_dst;
                }
            }
        }

        let mov_indices: Vec<u32> = self.movable_indices.iter().map(|&i| i as u32).collect();
        let mut mov_cluster_nb = vec![-1i32; n_mov.max(1) * 4];
        let mut mov_cluster_cnt = vec![0u8; n_mov.max(1)];
        for (mi, &fi) in self.movable_indices.iter().enumerate() {
            let mut nbs = Vec::new();
            for &ni in &self.fp_nets[fi] {
                for p in &self.active_nets[ni].pins {
                    if p.fp_idx != fi
                        && self.is_movable[p.fp_idx]
                        && self.rails[p.fp_idx].is_none()
                        && !nbs.contains(&p.fp_idx)
                    {
                        nbs.push(p.fp_idx);
                    }
                }
            }
            let c = nbs.len().min(3);
            mov_cluster_cnt[mi] = c as u8;
            for k in 0..c {
                mov_cluster_nb[mi * 4 + k] = nbs[k] as i32;
            }
        }

        // Pin-swap domains
        let init_poses = self.initial_poses();
        let mut gpu_doms = Vec::with_capacity(self.domains.len());
        let mut gpu_smeta = Vec::new();
        let mut gpu_smask = Vec::new();
        let mut swap_net_mov_fp = Vec::new();
        let mut net_to_dom_sym: HashMap<usize, (i32, i32)> = HashMap::new();
        for (di, dom) in self.domains.iter().enumerate() {
            let dom_fps: HashSet<usize> = dom.slots.iter().map(|s| s.fp_idx).collect();
            let dom_ref_pos = dom
                .slots
                .first()
                .map(|s| init_poses[s.fp_idx].0)
                .unwrap_or(Pt::new(0.0, 0.0));
            let slot_start = gpu_smeta.len() as u32;
            for sl in &dom.slots {
                gpu_smeta.push(GpuPlacerSwapSlot {
                    lx: sl.lx as f32,
                    ly: sl.ly as f32,
                    fp_idx: sl.fp_idx as u32,
                    is_fcu: if sl.is_fcu { 1 } else { 0 },
                    has_inner_body: if sl.has_inner_body { 1 } else { 0 },
                    _p0: 0,
                    _p1: 0,
                });
            }
            let net_start = gpu_smask.len() as u32;
            for (sym, sn) in dom.swap_nets.iter().enumerate() {
                let mut mask = 0u64;
                for (k, &ok) in sn.allowed_slots.iter().take(64).enumerate() {
                    if ok {
                        mask |= 1u64 << k;
                    }
                }
                gpu_smask.push(mask);
                let attach_fp = sn
                    .active_net_idx
                    .and_then(|an_idx| {
                        self.active_nets[an_idx]
                            .pins
                            .iter()
                            .filter(|p| {
                                !dom_fps.contains(&p.fp_idx)
                                    && self.is_movable[p.fp_idx]
                                    && self.rails[p.fp_idx].is_none()
                            })
                            .min_by(|a, b| {
                                dist(init_poses[a.fp_idx].0, dom_ref_pos)
                                    .total_cmp(&dist(init_poses[b.fp_idx].0, dom_ref_pos))
                            })
                            .map(|p| p.fp_idx as i32)
                    })
                    .unwrap_or(-1);
                swap_net_mov_fp.push(attach_fp);
                if let Some(an_idx) = sn.active_net_idx {
                    net_to_dom_sym.insert(an_idx, (di as i32, sym as i32));
                }
            }
            gpu_doms.push(GpuPlacerDomain {
                slot_start,
                slot_count: dom.slots.len() as u32,
                net_start,
                net_count: dom.swap_nets.len() as u32,
            });
        }
        let n_swaps_total = gpu_smeta.len();

        let mut gpu_nets = Vec::with_capacity(self.active_nets.len());
        let mut gpu_spins = Vec::new();
        for (an_idx, net) in self.active_nets.iter().enumerate() {
            let s0 = gpu_spins.len() as u32;
            for p in &net.pins {
                gpu_spins.push(GpuPlacerPin {
                    lx: p.lx as f32,
                    ly: p.ly as f32,
                    fp_idx: p.fp_idx as u32,
                    is_fcu: if p.is_fcu { 1 } else { 0 },
                    has_inner_body: if p.has_inner_body { 1 } else { 0 },
                    _p0: 0,
                    _p1: 0,
                });
            }
            let slen = gpu_spins.len() as u32 - s0;
            let (dom_id, swap_sym) = net_to_dom_sym.get(&an_idx).copied().unwrap_or((-1, -1));
            gpu_nets.push(GpuPlacerNet {
                weight: net.weight as f32,
                net_id: net.net_id as i32,
                static_start: s0,
                static_len: slen,
                dom_id,
                swap_sym,
                is_in2_rail: if net.is_in2_rail { 1 } else { 0 },
                _p0: 0,
                _p1: 0,
                _p2: 0,
            });
        }

        let mut gpu_holes: Vec<GpuPlacerHole> = self
            .holes
            .iter()
            .map(|h| GpuPlacerHole {
                ax: h.a.x as f32,
                ay: h.a.y as f32,
                bx: h.b.x as f32,
                by: h.b.y as f32,
                r: h.r as f32,
                owner_fp: h.owner_fp.map(|i| i as i32).unwrap_or(-1),
            })
            .collect();
        gpu_holes.sort_by(|a, b| b.r.total_cmp(&a.r));

        let gpu_psegs: Vec<GpuPlacerPreSeg> = self
            .fcu_pre_segs
            .iter()
            .map(|s| GpuPlacerPreSeg {
                ax: s.a.x as f32,
                ay: s.a.y as f32,
                bx: s.b.x as f32,
                by: s.b.y as f32,
                half_w: s.half_w as f32,
                net_id: s.net_id as i32,
            })
            .collect();

        let gpu_barriers: Vec<GpuPlacerBarrier> = self
            .barriers
            .iter()
            .map(|b| {
                let mut ex = [-1i32; 10];
                let n_ex = b.exempt_net_ids.len().min(10);
                for k in 0..n_ex {
                    ex[k] = b.exempt_net_ids[k] as i32;
                }
                GpuPlacerBarrier {
                    x0: b.x0 as f32,
                    y0: b.y0 as f32,
                    x1: b.x1 as f32,
                    y1: b.y1 as f32,
                    penalty: b.penalty as f32,
                    n_exempt: n_ex as u32,
                    exempt: ex,
                }
            })
            .collect();

        let gpu_maxd: Vec<GpuPlacerMaxDist> = self
            .resolved_maxd
            .iter()
            .map(|md| GpuPlacerMaxDist {
                fp_a: md.fp_a as u32,
                fp_b: md.fp_b as u32,
                lx_a: md.lx_a as f32,
                ly_a: md.ly_a as f32,
                lx_b: md.lx_b as f32,
                ly_b: md.ly_b as f32,
                max_mm: md.max_mm as f32,
                weight: md.weight as f32,
            })
            .collect();

        let gpu_sym: Vec<GpuPlacerSymPair> = self
            .resolved_sym
            .iter()
            .map(|sp| GpuPlacerSymPair {
                fp_a: sp.fp_a as u32,
                fp_b: sp.fp_b as u32,
                axis_y: sp.axis_y as f32,
                weight: sp.weight as f32,
                is_2pin_a: if sp.is_2pin_a { 1 } else { 0 },
            })
            .collect();

        let gpu_axial: Vec<GpuPlacerAxial> = self
            .resolved_axial
            .iter()
            .map(|ax| GpuPlacerAxial {
                fp_passive: ax.fp_passive as u32,
                fp_ic: ax.fp_ic as u32,
                p_lx: ax.p_lx as f32,
                p_ly: ax.p_ly as f32,
                opp_lx: ax.opp_lx as f32,
                opp_ly: ax.opp_ly as f32,
                ic_lx: ax.ic_lx as f32,
                ic_ly: ax.ic_ly as f32,
                lnx: ax.lnx as f32,
                lny: ax.lny as f32,
                max_range_mm: ax.max_range_mm as f32,
                weight: ax.weight as f32,
                max_along_mm: ax.max_along_mm as f32,
            })
            .collect();

        let gpu_inline: Vec<GpuPlacerInline> = self
            .resolved_inline
            .iter()
            .map(|inl| GpuPlacerInline {
                fp_res: inl.fp_res as u32,
                fp_src: inl.fp_src as u32,
                fp_dst: inl.fp_dst as u32,
                weight: inl.weight as f32,
                src_lx: inl.src_lx as f32,
                src_ly: inl.src_ly as f32,
                dst_lx: inl.dst_lx as f32,
                dst_ly: inl.dst_ly as f32,
            })
            .collect();

        let gpu_dyn: Vec<GpuPlacerDynCorridor> = self
            .resolved_dyn_corridors
            .iter()
            .map(|dc| GpuPlacerDynCorridor {
                fp_mid: dc.fp_mid as u32,
                net_a: dc.net_a as i32,
                net_b: dc.net_b as i32,
                sx: dc.sx as f32,
                sy: dc.sy as f32,
                tx: dc.tx as f32,
                ty: dc.ty as f32,
                half_clear: dc.half_clear as f32,
                weight: dc.weight as f32,
            })
            .collect();

        // Build diverse legalized replica initializations in parallel
        let base_swaps = self.initial_swap_state();
        let seeds: Vec<(Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>, u64)> = (0..n_rep)
            .into_par_iter()
            .map(|rid| {
                let mut rng = Rng::new(self.cfg.seed.wrapping_add((rid as u64) * 1_000_003));
                let mut sw = base_swaps.clone();
                if rid > 0 && !self.domains.is_empty() {
                    let n_rand = (rid % 4) * 3 + 2;
                    for _ in 0..n_rand {
                        let di = rng.usize(self.domains.len());
                        let ns = self.domains[di].slots.len();
                        let a = rng.usize(ns);
                        let b = rng.usize(ns);
                        if a != b
                            && self.can_place_net_on_slot(di, sw[di][a], b)
                            && self.can_place_net_on_slot(di, sw[di][b], a)
                        {
                            sw[di].swap(a, b);
                        }
                    }
                }
                let mut ps = if rid % 2 == 0 || self.movable_indices.is_empty() {
                    let mut p = self.initial_poses();
                    if rid > 0 && !self.movable_indices.is_empty() {
                        for _ in 0..12 {
                            let fi = self.movable_indices[rng.usize(self.movable_indices.len())];
                            let dx = snap05(rng.range(-2.0, 2.0));
                            let dy = snap05(rng.range(-2.0, 2.0));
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
                    self.force_directed_seed(&mut rng, &sw)
                };
                if !self.all_legal(&ps) {
                    let _ = self.legalize_poses(&mut ps);
                }
                (ps, sw, rng.next_u64() | 1u64)
            })
            .collect();

        let mut init_px = vec![0.0f32; n_rep * PT_MAX_FP];
        let mut init_py = vec![0.0f32; n_rep * PT_MAX_FP];
        let mut init_prot = vec![0u8; n_rep * PT_MAX_FP];
        let mut init_swaps = vec![-1i16; n_rep * PT_MAX_SWAPS];
        let mut init_rng = Vec::with_capacity(n_rep);

        for (rid, (ps, sw, rseed)) in seeds.iter().enumerate() {
            let f0 = rid * PT_MAX_FP;
            for (fi, &(pt, rot)) in ps.iter().enumerate() {
                init_px[f0 + fi] = pt.x as f32;
                init_py[f0 + fi] = pt.y as f32;
                let r_mod = rot_mod360(rot);
                let ri = fp_rots[fi]
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, &cand)| ((rot_mod360(cand - r_mod)).min(360.0 - rot_mod360(cand - r_mod)) * 100.0) as i32)
                    .map(|(idx, _)| idx as u8)
                    .unwrap_or(0);
                init_prot[f0 + fi] = ri;
            }
            let s0 = rid * PT_MAX_SWAPS;
            let mut slot_g = 0usize;
            for dom_sw in sw {
                for &sym_opt in dom_sw {
                    init_swaps[s0 + slot_g] = sym_opt.map(|x| x as i16).unwrap_or(-1);
                    slot_g += 1;
                }
            }
            init_rng.push(*rseed);
        }

        let (pseg_x0, pseg_y0, pseg_x1, pseg_y1) = if gpu_psegs.is_empty() {
            (1e9f32, 1e9f32, -1e9f32, -1e9f32)
        } else {
            let mut x0 = f32::INFINITY;
            let mut y0 = f32::INFINITY;
            let mut x1 = f32::NEG_INFINITY;
            let mut y1 = f32::NEG_INFINITY;
            for sg in &gpu_psegs {
                x0 = x0.min(sg.ax.min(sg.bx) - sg.half_w);
                y0 = y0.min(sg.ay.min(sg.by) - sg.half_w);
                x1 = x1.max(sg.ax.max(sg.bx) + sg.half_w);
                y1 = y1.max(sg.ay.max(sg.by) + sg.half_w);
            }
            (x0 - 2.5, y0 - 2.5, x1 + 2.5, y1 + 2.5)
        };
        let max_steps_per_epoch = (96_000u32 / (n_rep as u32).max(1)).clamp(150, 600);
        let min_epochs = if total_steps >= 2000 { 24u32 } else { 12u32 };
        let total_epochs = (((total_steps as u32) + max_steps_per_epoch - 1) / max_steps_per_epoch).max(min_epochs);
        let soft_epochs = ((total_epochs * 45) / 100).max(6).min(total_epochs);
        let steps_per_epoch = ((total_steps as u32) / total_epochs).max(100);
        let params = GpuPlacerParams {
            n_fps: n_fps as u32,
            n_mov: n_mov as u32,
            n_nets: gpu_nets.len() as u32,
            n_static_pins: gpu_spins.len() as u32,
            n_doms: gpu_doms.len() as u32,
            n_swaps: n_swaps_total as u32,
            n_holes: gpu_holes.len() as u32,
            n_pre_segs: gpu_psegs.len() as u32,
            n_barriers: gpu_barriers.len() as u32,
            n_max_dist: gpu_maxd.len() as u32,
            n_pads: gpu_pads.len() as u32,
            n_replicas: n_rep as u32,
            steps_per_epoch,
            epoch_id: 0,
            total_epochs,
            grid_w: grid_w as u32,
            grid_h: grid_h as u32,
            grid_x0: grid_x0 as f32,
            grid_y0: grid_y0 as f32,
            grid_res: grid_res as f32,
            courtyard_margin: self.cfg.courtyard_margin_mm as f32,
            edge_margin: self.cfg.edge_margin_mm as f32,
            hole_margin: self.cfg.hole_margin_mm as f32,
            diff_clearance: self.cfg.diff_clearance_mm as f32,
            auto_ground_domain: if self.cfg.auto_ground_domain { 1 } else { 0 },
            has_agnd_sdf: if has_agnd { 1 } else { 0 },
            seed_lo: self.cfg.seed as u32,
            seed_hi: (self.cfg.seed >> 32) as u32,
            cong_x0: self.reg_bbox.x0 as f32,
            cong_y0: self.reg_bbox.y0 as f32,
            cong_inv_dx: (32.0 / (self.reg_bbox.x1 - self.reg_bbox.x0).max(1.0)) as f32,
            cong_inv_dy: (8.0 / (self.reg_bbox.y1 - self.reg_bbox.y0).max(1.0)) as f32,
            soft_epochs,
            ov_weight: 0.0,
            pseg_weight: 0.0,
            pseg_x0,
            pseg_y0,
            pseg_x1,
            pseg_y1,
            n_sym_pairs: gpu_sym.len() as u32,
            n_axial: gpu_axial.len() as u32,
            n_inline: gpu_inline.len() as u32,
            n_dyn_corridors: gpu_dyn.len() as u32,
            edge_comfort_ic: self.cfg.edge_comfort_ic_mm as f32,
            edge_comfort_passive: self.cfg.edge_comfort_passive_mm as f32,
            edge_comfort_weight: self.cfg.edge_comfort_weight as f32,
            hole_comfort: self.cfg.hole_comfort_mm as f32,
            hole_comfort_weight: self.cfg.hole_comfort_weight as f32,
            n_crtyd_prims: gpu_crtyd_prims.len() as u32,
        };

        let gpu_inp = GpuPlacerInput {
            params,
            fps: gpu_fps,
            mov_indices,
            mov_cluster_nb,
            mov_cluster_cnt,
            pads: gpu_pads,
            crtyd_prims: gpu_crtyd_prims,
            nets: gpu_nets,
            static_pins: gpu_spins,
            doms: gpu_doms,
            swap_slots_meta: gpu_smeta,
            swap_allowed_masks: gpu_smask,
            swap_net_mov_fp,
            holes: gpu_holes,
            pre_segs: gpu_psegs,
            barriers: gpu_barriers,
            max_dists: gpu_maxd,
            sym_pairs: gpu_sym,
            axial_rules: gpu_axial,
            inline_rules: gpu_inline,
            dyn_corridors: gpu_dyn,
            edge_sdf,
            agnd_sdf,
            keepout_mask,
            init_px,
            init_py,
            init_prot,
            init_swaps,
            init_rng,
        };

        let empty_swaps_snap: HashMap<(String, String), String> = HashMap::new();
        let live_sa = live_info.map(|(lj, _, _)| drc::LiveEmitter::new(&self.board, lj.to_path_buf()));
        let (gpu_outs, sw_acc, sw_att) = if let (Some(live), Some((_, r_idx, r_tot))) = (&live_sa, live_info) {
            let mut snap_cb = |ep: u32, n_ep: u32, spx: &[f32], spy: &[f32], sprot: &[u8], cost: f32| {
                let mut poses = Vec::with_capacity(n_fps);
                for fi in 0..n_fps {
                    let ri = (sprot[fi] as usize) & 3usize;
                    poses.push((Pt::new(snap05(spx[fi] as f64), snap05(spy[fi] as f64)), fp_rots[fi][ri]));
                }
                let board_snap = apply_footprint_poses_and_swaps_to_board(&self.board, &self.fps, &poses, &empty_swaps_snap);
                live.emit_board_snapshot(
                    &board_snap,
                    format!("place R{r_idx}/{r_tot} GPU PT-SA ep {ep}/{n_ep} | cost {cost:.1}"),
                    false,
                );
            };
            let res = eng.run_placer_pt_sa(&gpu_inp, Some(&mut snap_cb))?;
            live.finish();
            res
        } else {
            eng.run_placer_pt_sa(&gpu_inp, None)?
        };

        // Per-island diverse selection: preserve best and distinct pin-swap replicas from every PT island
        let n_islands = (n_rep / 64).max(1);
        let island_sz = n_rep / n_islands;
        let mut selected_indices: Vec<usize> = Vec::new();
        for isl in 0..n_islands {
            let i0 = isl * island_sz;
            let i1 = if isl + 1 == n_islands { n_rep } else { i0 + island_sz };
            let mut loc: Vec<usize> = (i0..i1).collect();
            loc.sort_by(|&a, &b| gpu_outs[a].best_cost.total_cmp(&gpu_outs[b].best_cost));

            let mut isl_swaps: Vec<&[i16]> = Vec::new();
            let mut isl_picked = 0usize;
            for &idx in loc.iter().take(6) {
                selected_indices.push(idx);
                let sw_slice = gpu_outs[idx].swaps.as_slice();
                if !isl_swaps.contains(&sw_slice) {
                    isl_swaps.push(sw_slice);
                }
                isl_picked += 1;
            }
            let mut extra_unique = 0usize;
            for &idx in loc.iter().skip(isl_picked) {
                let sw_slice = gpu_outs[idx].swaps.as_slice();
                if !isl_swaps.contains(&sw_slice) {
                    selected_indices.push(idx);
                    isl_swaps.push(sw_slice);
                    extra_unique += 1;
                    if extra_unique >= 6 {
                        break;
                    }
                }
            }
        }

        // Decode selected replicas, legalize exact CPU polygons, and Rayon polish
        let mut decoded: Vec<(Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> =
            Vec::with_capacity(selected_indices.len());
        for idx in selected_indices {
            let out = &gpu_outs[idx];
            let mut ps = Vec::with_capacity(n_fps);
            for fi in 0..n_fps {
                let ri = (out.prot[fi] as usize) & 3usize;
                ps.push((Pt::new(snap05(out.px[fi] as f64), snap05(out.py[fi] as f64)), fp_rots[fi][ri]));
            }
            let mut sw = Vec::with_capacity(self.domains.len());
            let mut slot_g = 0usize;
            for dom in &self.domains {
                let mut dvec = Vec::with_capacity(dom.slots.len());
                for _ in 0..dom.slots.len() {
                    let v = out.swaps[slot_g];
                    dvec.push(if v < 0 { None } else { Some(v as usize) });
                    slot_g += 1;
                }
                sw.push(dvec);
            }
            decoded.push((ps, sw));
        }

        let n_pre_legal = decoded.iter().filter(|(ps, _)| self.all_legal(ps)).count();
        eprintln!(
            "[rroute-place] decoded {} GPU replicas across {} islands ({}/{} already CPU-legal before polish)",
            decoded.len(),
            n_islands,
            n_pre_legal,
            decoded.len()
        );

        let mut polished: Vec<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = decoded
            .into_par_iter()
            .map(|(ps, sw)| self.polish_solution(ps, sw))
            .collect();
        polished.sort_by(|a, b| a.0.total.total_cmp(&b.0.total));
        Ok((polished, sw_acc, sw_att))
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

    pub fn swaps_l1_diff(&self, a: &[Vec<Option<usize>>], b: &[Vec<Option<usize>>]) -> f64 {
        let mut s = 0.0;
        for di in 0..a.len() {
            for k in 0..a[di].len() {
                if a[di][k] != b[di][k] {
                    s += 1.0;
                }
            }
        }
        s
    }
}

#[derive(Debug, Clone)]
pub struct AuditFilterCap {
    pub ref_name: String,
    pub anchor_ref: String,
    pub dist_mm: f64,
    pub max_mm: f64,
    pub ok: bool,
}

#[derive(Debug, Clone)]
pub struct AuditAxial {
    pub ref_name: String,
    pub ic_ref: String,
    pub perp_mm: f64,
    pub along_mm: f64,
    pub in_range: bool,
    pub flipped_back: bool,
}

#[derive(Debug, Clone)]
pub struct AuditInline {
    pub ref_name: String,
    pub detour_mm: f64,
}

#[derive(Debug, Clone)]
pub struct AuditSymPair {
    pub ref_a: String,
    pub ref_b: String,
    pub dx_mm: f64,
    pub dy_asym_mm: f64,
    pub rot_ok: bool,
}

#[derive(Debug, Clone)]
pub struct PlacementAudit {
    pub filter_caps: Vec<AuditFilterCap>,
    pub worst_cap_excess_mm: f64,
    pub worst_cap_desc: String,
    pub axial_alignments: Vec<AuditAxial>,
    pub inline_resistors: Vec<AuditInline>,
    pub symmetry_pairs: Vec<AuditSymPair>,
    pub mean_sym_err_mm: f64,
    pub min_ic_edge_mm: f64,
    pub min_passive_edge_mm: f64,
    pub min_hole_mm: f64,
    pub close_edge_ics: Vec<(String, f64)>,
    pub circuit_pen: f64,
}

impl PlacerContext {
    pub fn audit_placement(&self, poses: &[(Pt, f64)]) -> PlacementAudit {
        let sc = self.eval_cost_joint(poses, &self.initial_swap_state());

        let mut filter_caps = Vec::with_capacity(self.resolved_maxd.len());
        let mut worst_cap_excess_mm = 0.0f64;
        let mut worst_cap_desc = String::new();
        for md in &self.resolved_maxd {
            let (pa, ra) = poses[md.fp_a];
            let (sa, ca) = ra.to_radians().sin_cos();
            let wa = Pt::new(pa.x + md.lx_a * ca + md.ly_a * sa, pa.y - md.lx_a * sa + md.ly_a * ca);
            let (pb, rb) = poses[md.fp_b];
            let (sb, cb) = rb.to_radians().sin_cos();
            let wb = Pt::new(pb.x + md.lx_b * cb + md.ly_b * sb, pb.y - md.lx_b * sb + md.ly_b * cb);
            let d = dist(wa, wb);
            let ex = (d - md.max_mm).max(0.0);
            if ex > worst_cap_excess_mm {
                worst_cap_excess_mm = ex;
                worst_cap_desc = format!(
                    "{}->{} ({:.2}mm > {:.2}mm)",
                    self.fps[md.fp_a].ref_name, self.fps[md.fp_b].ref_name, d, md.max_mm
                );
            }
            filter_caps.push(AuditFilterCap {
                ref_name: self.fps[md.fp_a].ref_name.clone(),
                anchor_ref: self.fps[md.fp_b].ref_name.clone(),
                dist_mm: round2(d),
                max_mm: round2(md.max_mm),
                ok: d <= md.max_mm + 0.05,
            });
        }

        let mut axial_alignments = Vec::with_capacity(self.resolved_axial.len());
        for ax in &self.resolved_axial {
            let (pp, rp) = poses[ax.fp_passive];
            let (p_sn, p_cs) = rp.to_radians().sin_cos();
            let wp = Pt::new(pp.x + ax.p_lx * p_cs + ax.p_ly * p_sn, pp.y - ax.p_lx * p_sn + ax.p_ly * p_cs);
            let wopp = Pt::new(
                pp.x + ax.opp_lx * p_cs + ax.opp_ly * p_sn,
                pp.y - ax.opp_lx * p_sn + ax.opp_ly * p_cs,
            );
            let (pq, rq) = poses[ax.fp_ic];
            let (q_sn, q_cs) = rq.to_radians().sin_cos();
            let wq = Pt::new(pq.x + ax.ic_lx * q_cs + ax.ic_ly * q_sn, pq.y - ax.ic_lx * q_sn + ax.ic_ly * q_cs);
            let vx = wp.x - wq.x;
            let vy = wp.y - wq.y;
            let d = (vx * vx + vy * vy).sqrt();
            let wnx = ax.lnx * q_cs + ax.lny * q_sn;
            let wny = -ax.lnx * q_sn + ax.lny * q_cs;
            let along = vx * wnx + vy * wny;
            let perp = (-vx * wny + vy * wnx).abs();
            let flipped_back = d <= ax.max_range_mm && dist(wopp, wq) + 0.05 < d && perp >= 0.35;
            axial_alignments.push(AuditAxial {
                ref_name: self.fps[ax.fp_passive].ref_name.clone(),
                ic_ref: self.fps[ax.fp_ic].ref_name.clone(),
                perp_mm: round2(perp),
                along_mm: round2(along),
                in_range: d <= ax.max_range_mm,
                flipped_back,
            });
        }

        let mut inline_resistors = Vec::with_capacity(self.resolved_inline.len());
        for inl in &self.resolved_inline {
            let (ps, rs) = poses[inl.fp_src];
            let (s_sn, s_cs) = rs.to_radians().sin_cos();
            let ws = Pt::new(
                ps.x + inl.src_lx * s_cs + inl.src_ly * s_sn,
                ps.y - inl.src_lx * s_sn + inl.src_ly * s_cs,
            );
            let (pd, rd) = poses[inl.fp_dst];
            let (d_sn, d_cs) = rd.to_radians().sin_cos();
            let wd = Pt::new(
                pd.x + inl.dst_lx * d_cs + inl.dst_ly * d_sn,
                pd.y - inl.dst_lx * d_sn + inl.dst_ly * d_cs,
            );
            let pr = poses[inl.fp_res].0;
            let detour = (dist(pr, ws) + dist(pr, wd) - dist(ws, wd)).max(0.0);
            inline_resistors.push(AuditInline {
                ref_name: self.fps[inl.fp_res].ref_name.clone(),
                detour_mm: round2(detour),
            });
        }

        let mut symmetry_pairs = Vec::with_capacity(self.resolved_sym.len());
        let mut sym_sum = 0.0;
        for sp in &self.resolved_sym {
            let (pa, ra) = poses[sp.fp_a];
            let (pb, rb) = poses[sp.fp_b];
            let dx = (pa.x - pb.x).abs();
            let dy_asym = ((pa.y - sp.axis_y) + (pb.y - sp.axis_y)).abs();
            let rot_ok = if sp.is_2pin_a {
                ((ra.round() as i32).rem_euclid(180)) == ((rb.round() as i32).rem_euclid(180))
            } else {
                ((ra + rb).round() as i32).rem_euclid(360) == 0
            };
            sym_sum += dx + dy_asym;
            symmetry_pairs.push(AuditSymPair {
                ref_a: self.fps[sp.fp_a].ref_name.clone(),
                ref_b: self.fps[sp.fp_b].ref_name.clone(),
                dx_mm: round2(dx),
                dy_asym_mm: round2(dy_asym),
                rot_ok,
            });
        }
        let mean_sym_err_mm = if symmetry_pairs.is_empty() {
            0.0
        } else {
            round2(sym_sum / (symmetry_pairs.len() as f64))
        };

        let mut min_ic_edge_mm = f64::INFINITY;
        let mut min_passive_edge_mm = f64::INFINITY;
        let mut min_hole_mm = f64::INFINITY;
        let mut close_edge_ics = Vec::new();
        for &fi in &self.movable_indices {
            if self.rails[fi].is_some() {
                continue;
            }
            let cbb = self.fps[fi].rotated_courtyard_bbox(poses[fi].0, poses[fi].1);
            if !self.board.edge.is_empty() {
                let med = self.fp_edge_dist(fi, poses[fi].0, poses[fi].1);
                if self.fps[fi].pads.len() >= 3 {
                    min_ic_edge_mm = min_ic_edge_mm.min(med);
                    if self.cfg.edge_comfort_ic_mm > 0.0 && med < self.cfg.edge_comfort_ic_mm - 0.05 {
                        close_edge_ics.push((self.fps[fi].ref_name.clone(), round2(med)));
                    }
                } else {
                    min_passive_edge_mm = min_passive_edge_mm.min(med);
                }
            }
            for h in &self.holes {
                if h.owner_fp == Some(fi) || h.r < 0.75 {
                    continue;
                }
                let hbb = BBox::from_pts(&[h.a, h.b]).expanded(h.r + 5.0);
                if !hbb.overlaps(&cbb) {
                    continue;
                }
                let dh = self.fp_hole_dist(fi, poses[fi].0, poses[fi].1, h);
                min_hole_mm = min_hole_mm.min((dh - h.r).max(0.0));
            }
        }

        let circuit_pen = sc.max_dist_pen + sc.sym_pen + sc.axial_pen + sc.inline_pen + sc.comfort_pen;
        PlacementAudit {
            filter_caps,
            worst_cap_excess_mm: round2(worst_cap_excess_mm),
            worst_cap_desc,
            axial_alignments,
            inline_resistors,
            symmetry_pairs,
            mean_sym_err_mm,
            min_ic_edge_mm: if min_ic_edge_mm.is_finite() { round2(min_ic_edge_mm) } else { 0.0 },
            min_passive_edge_mm: if min_passive_edge_mm.is_finite() { round2(min_passive_edge_mm) } else { 0.0 },
            min_hole_mm: if min_hole_mm.is_finite() { round2(min_hole_mm) } else { 0.0 },
            close_edge_ics,
            circuit_pen: round2(circuit_pen),
        }
    }

    pub fn format_audit_json(&self, audit: &PlacementAudit) -> String {
        let caps_json: Vec<String> = audit
            .filter_caps
            .iter()
            .map(|c| {
                format!(
                    "    {{\"ref\": \"{}\", \"anchor\": \"{}\", \"dist_mm\": {:.2}, \"max_mm\": {:.2}, \"ok\": {}}}",
                    c.ref_name, c.anchor_ref, c.dist_mm, c.max_mm, c.ok
                )
            })
            .collect();
        let axial_json: Vec<String> = audit
            .axial_alignments
            .iter()
            .map(|a| {
                format!(
                    "    {{\"ref\": \"{}\", \"ic\": \"{}\", \"perp_mm\": {:.2}, \"along_mm\": {:.2}, \"in_range\": {}, \"flipped_back\": {}}}",
                    a.ref_name, a.ic_ref, a.perp_mm, a.along_mm, a.in_range, a.flipped_back
                )
            })
            .collect();
        let inl_json: Vec<String> = audit
            .inline_resistors
            .iter()
            .map(|r| format!("    {{\"ref\": \"{}\", \"detour_mm\": {:.2}}}", r.ref_name, r.detour_mm))
            .collect();
        let sym_json: Vec<String> = audit
            .symmetry_pairs
            .iter()
            .map(|s| {
                format!(
                    "    {{\"ref_a\": \"{}\", \"ref_b\": \"{}\", \"dx_mm\": {:.2}, \"dy_asym_mm\": {:.2}, \"rot_ok\": {}}}",
                    s.ref_a, s.ref_b, s.dx_mm, s.dy_asym_mm, s.rot_ok
                )
            })
            .collect();
        let close_json: Vec<String> = audit
            .close_edge_ics
            .iter()
            .map(|(r, d)| format!("    {{\"ref\": \"{}\", \"edge_mm\": {:.2}}}", r, d))
            .collect();
        format!(
            "{{\n  \"circuit_pen\": {:.2},\n  \"mean_sym_err_mm\": {:.2},\n  \"worst_cap_excess_mm\": {:.2},\n  \"worst_cap_desc\": \"{}\",\n  \"min_ic_edge_mm\": {:.2},\n  \"min_passive_edge_mm\": {:.2},\n  \"min_hole_mm\": {:.2},\n  \"close_edge_ics\": [\n{}\n  ],\n  \"filter_caps\": [\n{}\n  ],\n  \"axial_alignments\": [\n{}\n  ],\n  \"inline_resistors\": [\n{}\n  ],\n  \"symmetry_pairs\": [\n{}\n  ]\n}}\n",
            audit.circuit_pen,
            audit.mean_sym_err_mm,
            audit.worst_cap_excess_mm,
            audit.worst_cap_desc.replace('"', "'"),
            audit.min_ic_edge_mm,
            audit.min_passive_edge_mm,
            audit.min_hole_mm,
            close_json.join(",\n"),
            caps_json.join(",\n"),
            axial_json.join(",\n"),
            inl_json.join(",\n"),
            sym_json.join(",\n"),
        )
    }
}

pub struct RouteEvalResult {
    #[allow(dead_code)]
    pub cand_id: usize,
    pub label: String,
    pub sa_score: ScoreBreakdown,
    pub poses: Vec<(Pt, f64)>,
    pub swap_state: Vec<Vec<Option<usize>>>,
    pub converged: bool,
    pub diff_ok: bool,
    pub total_vias: usize,
    pub total_sig_vias: usize,
    pub region_vias: usize,
    pub region_sig_vias: usize,
    pub short_3mm: usize,
    pub short_2mm: usize,
    pub short_1_5mm: usize,
    pub sig_vias_by_net: HashMap<usize, usize>,
    pub short_hop_nets: HashSet<usize>,
    pub drc_viols: usize,
    pub unconn: usize,
}

#[inline]
fn is_signal_via(board: &BoardModel, v: &crate::model::Via) -> bool {
    !matches!(
        board.nets[v.net_id].role,
        NetRole::GroundPlane | NetRole::In2SupplyRail
    ) && !matches!(
        board.nets[v.net_id].name.as_str(),
        "GND" | "AGND" | "+3V3_DIG" | "+3V3_ANA" | "+5V_VBUS" | "+1V1_CORE" | "+3V0_REF"
    )
}

fn eval_candidate_with_router(
    cand_id: usize,
    label: &str,
    ctx: &PlacerContext,
    poses: &[(Pt, f64)],
    swap_state: &[Vec<Option<usize>>],
    sa_score: &ScoreBreakdown,
    plan: Option<&Path>,
    rules: Option<&drc::DruRules>,
    live_json: Option<&Path>,
    stage_prefix: &str,
) -> RouteEvalResult {
    let pin_swaps = ctx.swap_state_to_map(swap_state);
    let board_c = apply_footprint_poses_and_swaps_to_board(&ctx.board, &ctx.fps, poses, &pin_swaps);
    let live_emitter = live_json
        .map(|lj| std::sync::Arc::new(drc::LiveEmitter::new(&board_c, lj.to_path_buf()).with_stage_prefix(stage_prefix)));
    let rplan = match plan {
        Some(p) => RoutingPlan::load_file(p, &board_c).unwrap_or_else(|_| RoutingPlan::empty(board_c.nets.len())),
        None => RoutingPlan::empty(board_c.nets.len()),
    };
    let tasks = clusters::build_net_tasks(&board_c);
    let mut grid = RoutingGrid::build(&board_c);
    let mut limits = SolverLimits::default();
    limits.max_iters = 55;
    limits.max_stagnant = 14;
    limits.max_secs = 48.0;
    limits.stuck_dir = None;
    limits.fail_on_stall = false;
    limits.live = live_emitter.clone();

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
    if let Some(live) = &live_emitter {
        let total_sig_vias_live = vias.iter().filter(|v| is_signal_via(&board_c, v)).count();
        let drc_msgs: Vec<String> = rep.violations.iter().take(20).map(|v| v.format_line()).collect();
        live.emit_geometry(
            &board_c,
            &segs,
            &arcs,
            &vias,
            &power_polys,
            &routes,
            &drc_msgs,
            drc::LiveMeta {
                stage: format!("done (drc={} unconn={})", rep.violations.len(), rep.unconnected.len()),
                trial: cand_id + 1,
                total_trials: 1,
                iter: 0,
                shared_cells: 0,
                pres: 0.0,
                sig_vias: total_sig_vias_live,
                total_vias: vias.len(),
                elapsed_ms: live.elapsed_ms(),
                done: false,
            },
            false,
        );
        live.finish();
    }
    if !rep.violations.is_empty() || !rep.unconnected.is_empty() {
        eprintln!(
            "[rroute-place]   {} diagnostics: drc={} unconn={}",
            label,
            rep.violations.len(),
            rep.unconnected.len()
        );
        for v in rep.violations.iter().take(3) {
            eprintln!("[rroute-place]     DRC: {}", v.format_line());
        }
        for u in rep.unconnected.iter().take(3) {
            eprintln!("[rroute-place]     UNCONN: {}", u.format_line());
        }
    }
    let x_cut = ctx.reg_bbox.x0 - 3.0;
    let total_sig_vias = vias.iter().filter(|v| is_signal_via(&board_c, v)).count();
    let region_vias = vias
        .iter()
        .filter(|v| v.xy.x >= x_cut && v.xy.x <= ctx.reg_bbox.x1 + 2.0)
        .count();
    let region_sig_vias = vias
        .iter()
        .filter(|v| v.xy.x >= x_cut && v.xy.x <= ctx.reg_bbox.x1 + 2.0 && is_signal_via(&board_c, v))
        .count();

    let diff_ok = diffpair::route_usb_diff_pairs(&board_c, &grid).routes_by_net.len() == 4;
    let mut sig_vias_by_net_map: HashMap<usize, Vec<Pt>> = HashMap::new();
    for v in &vias {
        if is_signal_via(&board_c, v) {
            sig_vias_by_net_map.entry(v.net_id).or_default().push(v.xy);
        }
    }
    let mut sig_vias_by_net: HashMap<usize, usize> = HashMap::new();
    let mut short_hop_nets: HashSet<usize> = HashSet::new();
    let mut short_3mm = 0usize;
    let mut short_2mm = 0usize;
    let mut short_1_5mm = 0usize;
    for (nid, pts) in sig_vias_by_net_map {
        sig_vias_by_net.insert(nid, pts.len());
        for a in 0..pts.len() {
            for b in (a + 1)..pts.len() {
                let d = dist(pts[a], pts[b]);
                if d <= 3.0 + 1e-9 {
                    short_3mm += 1;
                    short_hop_nets.insert(nid);
                }
                if d <= 2.0 + 1e-9 {
                    short_2mm += 1;
                }
                if d <= 1.5 + 1e-9 {
                    short_1_5mm += 1;
                }
            }
        }
    }

    RouteEvalResult {
        cand_id,
        label: label.to_string(),
        sa_score: sa_score.clone(),
        poses: poses.to_vec(),
        swap_state: swap_state.to_vec(),
        converged,
        diff_ok,
        total_vias: vias.len(),
        total_sig_vias,
        region_vias,
        region_sig_vias,
        short_3mm,
        short_2mm,
        short_1_5mm,
        sig_vias_by_net,
        short_hop_nets,
        drc_viols: rep.violations.len(),
        unconn: rep.unconnected.len(),
    }
}

pub fn parse_corridor_barriers(plan_path: &Path, board: &BoardModel) -> Vec<BarrierRect> {
    let mut out = Vec::new();
    let Ok(src) = fs::read_to_string(plan_path) else {
        return out;
    };
    let Ok(root) = parse_json(&src) else {
        return out;
    };
    let Some(arr) = root.get("corridors").and_then(|v| v.as_arr()) else {
        return out;
    };
    for c in arr {
        let has_f = c
            .get("preferred_layers")
            .and_then(|v| v.as_arr())
            .map(|ls| ls.iter().any(|x| x.as_str() == Some("F")))
            .unwrap_or(false);
        if !has_f {
            continue;
        }
        let Some(ra) = c.get("rect_mm").and_then(|v| v.as_arr()) else {
            continue;
        };
        if ra.len() < 4 {
            continue;
        }
        let x0 = ra[0].as_f64().unwrap_or(0.0);
        let y0 = ra[1].as_f64().unwrap_or(0.0);
        let x1 = ra[2].as_f64().unwrap_or(0.0);
        let y1 = ra[3].as_f64().unwrap_or(0.0);
        let mut exempt = Vec::new();
        if let Some(nets_arr) = c.get("nets").and_then(|v| v.as_arr()) {
            for nj in nets_arr {
                if let Some(nname) = nj.as_str() {
                    if let Some(&nid) = board.net_by_name.get(nname) {
                        exempt.push(nid);
                    }
                }
            }
        }
        out.push(BarrierRect {
            x0: x0.min(x1),
            y0: y0.min(y1),
            x1: x0.max(x1),
            y1: y0.max(y1),
            penalty: 14.0,
            exempt_net_ids: exempt,
        });
    }
    out
}

pub fn run_place_cli(args: &[String]) {
    if args.len() < 3 {
        eprintln!(
            "Usage: rroute --place <board.kicad_pcb> [--place-config <place.json>] [--plan <routing_plan.json>] [--dru <rules.kicad_dru>] [--out-place <out.json>] [--audit-out <audit.json>] [--live-json <live.json>] [--place-route-top <K>] [--feedback-rounds <N>] [--focus-box x0,y0,x1,y1] [--focus-keep-swaps] [--no-gpu]"
        );
        std::process::exit(2);
    }
    let pcb_path = PathBuf::from(&args[2]);
    let mut cfg_path: Option<PathBuf> = None;
    let mut plan_path: Option<PathBuf> = None;
    let mut dru_path: Option<PathBuf> = None;
    let mut out_place: Option<PathBuf> = None;
    let mut audit_out: Option<PathBuf> = None;
    let mut live_json: Option<PathBuf> = None;
    let mut override_top_k: Option<usize> = None;
    let mut override_feedback_rounds: Option<usize> = None;
    let mut focus_box: Option<(f64, f64, f64, f64)> = None;
    let mut focus_keep_swaps = false;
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
        } else if args[i] == "--audit-out" && i + 1 < args.len() {
            audit_out = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--live-json" && i + 1 < args.len() {
            live_json = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--place-route-top" && i + 1 < args.len() {
            override_top_k = Some(args[i + 1].parse().expect("parse --place-route-top"));
            i += 2;
        } else if args[i] == "--feedback-rounds" && i + 1 < args.len() {
            override_feedback_rounds = Some(args[i + 1].parse::<usize>().expect("parse --feedback-rounds").max(1));
            i += 2;
        } else if args[i] == "--focus-box" && i + 1 < args.len() {
            let parts: Vec<f64> = args[i + 1]
                .split(',')
                .map(|s| s.trim().parse::<f64>().expect("parse --focus-box float"))
                .collect();
            if parts.len() != 4 {
                eprintln!("--focus-box requires 4 comma-separated floats: x0,y0,x1,y1");
                std::process::exit(2);
            }
            focus_box = Some((
                parts[0].min(parts[2]),
                parts[1].min(parts[3]),
                parts[0].max(parts[2]),
                parts[1].max(parts[3]),
            ));
            i += 2;
        } else if args[i] == "--focus-keep-swaps" {
            focus_keep_swaps = true;
            i += 1;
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
    if let Some(fr) = override_feedback_rounds {
        cfg.feedback_rounds = fr;
    }

    if let Some((fx0, fy0, fx1, fy1)) = focus_box {
        let pos_by_ref: HashMap<&str, Pt> = fps.iter().map(|fp| (fp.ref_name.as_str(), fp.pos)).collect();
        let in_focus = |p: Pt| p.x >= fx0 && p.x <= fx1 && p.y >= fy0 && p.y <= fy1;

        let mut locked_set: HashSet<String> = cfg.locked_refs.iter().cloned().collect();
        let mut kept_movable = Vec::new();
        let mut moved_to_locked = 0usize;
        for r in cfg.movable_refs.drain(..) {
            if pos_by_ref.get(r.as_str()).map_or(false, |&p| in_focus(p)) {
                kept_movable.push(r);
            } else {
                if locked_set.insert(r.clone()) {
                    cfg.locked_refs.push(r);
                    moved_to_locked += 1;
                }
            }
        }
        cfg.movable_refs = kept_movable;

        let kept_mov_set: HashSet<String> = cfg.movable_refs.iter().cloned().collect();
        cfg.max_dist_constraints.retain(|m| kept_mov_set.contains(&m.ref_name));

        if !focus_keep_swaps {
            let mut focus_nets: HashSet<String> = HashSet::new();
            for fp in &fps {
                if in_focus(fp.pos) {
                    for p in &fp.pads {
                        if !p.net_name.is_empty() && !p.net_name.starts_with("unconnected-") {
                            focus_nets.insert(p.net_name.clone());
                        }
                    }
                }
            }
            for dom in &mut cfg.pin_swap_domains {
                if !pos_by_ref.get(dom.ref_name.as_str()).map_or(false, |&p| in_focus(p)) {
                    if let Some(dom_fp) = fps.iter().find(|f| f.ref_name == dom.ref_name) {
                        dom.pins.retain(|pnum| {
                            dom_fp
                                .pads
                                .iter()
                                .find(|p| &p.pad_num == pnum)
                                .map_or(false, |p| {
                                    p.net_name.is_empty()
                                        || p.net_name.starts_with("unconnected-")
                                        || focus_nets.contains(&p.net_name)
                                })
                        });
                        let kept_pins: HashSet<String> = dom.pins.iter().cloned().collect();
                        let active_nets: HashSet<String> = dom_fp
                            .pads
                            .iter()
                            .filter(|p| {
                                kept_pins.contains(&p.pad_num)
                                    && !p.net_name.is_empty()
                                    && !p.net_name.starts_with("unconnected-")
                            })
                            .map(|p| p.net_name.clone())
                            .collect();
                        for sub in &mut dom.net_subsets {
                            sub.allowed_pins.retain(|pin| kept_pins.contains(pin));
                            sub.nets.retain(|net| active_nets.contains(net));
                        }
                        dom.net_subsets
                            .retain(|sub| !sub.nets.is_empty() && !sub.allowed_pins.is_empty());
                    }
                }
            }
            cfg.pin_swap_domains.retain(|dom| dom.pins.len() >= 2);
        }

        eprintln!(
            "[rroute-place] --focus-box [{:.1}..{:.1}]x[{:.1}..{:.1}] (keep_swaps={}): {} movable refs ({} locked outside), {} swap domains ({} pins)",
            fx0,
            fx1,
            fy0,
            fy1,
            focus_keep_swaps,
            cfg.movable_refs.len(),
            moved_to_locked,
            cfg.pin_swap_domains.len(),
            cfg.pin_swap_domains.iter().map(|d| d.pins.len()).sum::<usize>()
        );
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

    let corridor_barriers = plan_path
        .as_deref()
        .map(|p| parse_corridor_barriers(p, &board))
        .unwrap_or_default();
    let rules = dru_path
        .as_deref()
        .and_then(|p| drc::DruRules::from_file(p).ok());

    let n_rounds = if cfg.route_top_k > 0 { cfg.feedback_rounds.max(1) } else { 1 };
    let base_seed = cfg.seed;
    let mut net_weight_mult: HashMap<usize, f64> = HashMap::new();
    let mut seed_poses: Option<Vec<(Pt, f64)>> = None;
    let mut seed_swaps: Option<Vec<Vec<Option<usize>>>> = None;
    let mut all_round_results: Vec<RouteEvalResult> = Vec::new();
    let mut sa_only_fallback: Option<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = None;

    for fb_round in 0..n_rounds {
        let mut r_cfg = cfg.clone();
        r_cfg.seed = base_seed.wrapping_add((fb_round as u64) * 1000);
        let ctx = PlacerContext::new(board.clone(), fps.clone(), r_cfg, &extra_segs, &extra_arcs)
            .with_corridor_barriers(corridor_barriers.clone())
            .with_seed_state(seed_poses.clone(), seed_swaps.clone())
            .with_net_weight_mult(&net_weight_mult);
        let base_poses = ctx.initial_poses();
        let base_swaps = ctx.initial_swap_state();
        let base_score = ctx.eval_cost_joint(&base_poses, &base_swaps);
        let swappable_pins: usize = ctx.domains.iter().map(|d| d.slots.len()).sum();
        let illegal_refs: Vec<String> = ctx
            .movable_indices
            .iter()
            .filter(|&&fi| !ctx.is_legal_at(&base_poses, fi, base_poses[fi].0, base_poses[fi].1))
            .map(|&fi| ctx.fps[fi].ref_name.clone())
            .collect();
        eprintln!(
            "[rroute-place] [round {}/{}] {} total fps, {} movable, {} swap domains ({} pins), {} active nets, {} F.Cu pre-segs (sym={}, ax={}, inl={}, dyn={})",
            fb_round + 1,
            n_rounds,
            ctx.fps.len(),
            ctx.movable_indices.len(),
            ctx.domains.len(),
            swappable_pins,
            ctx.active_nets.len(),
            ctx.fcu_pre_segs.len(),
            ctx.resolved_sym.len(),
            ctx.resolved_axial.len(),
            ctx.resolved_inline.len(),
            ctx.resolved_dyn_corridors.len(),
        );
        eprintln!(
            "[rroute-place] baseline: total={:.2} mst={:.2}mm cross={} (fixed={}, barrier={}) orient={} cong={:.2} maxd={:.2} sym={:.2} ax={:.2} inl={:.2} cmf={:.2} dyn={:.2} legal={} (illegal={:?})",
            base_score.total,
            base_score.mst_mm,
            base_score.crossings,
            base_score.fixed_crossings,
            base_score.barrier_crossings,
            base_score.orient_hits,
            base_score.congestion,
            base_score.max_dist_pen,
            base_score.sym_pen,
            base_score.axial_pen,
            base_score.inline_pen,
            base_score.comfort_pen,
            base_score.dyn_corridor_pen,
            illegal_refs.is_empty(),
            illegal_refs
        );

        let t_sa = Instant::now();
        let mut used_gpu = false;
        let mut pt_swaps = (0usize, 0usize);
        let mut chains: Vec<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> =
            if ctx.can_use_gpu_placer() {
                if let Some(eng) = crate::gpu::global() {
                    let n_rep = ctx.cfg.num_starts.max(32);
                    let live_info = live_json.as_deref().map(|p| (p, fb_round + 1, n_rounds));
                    match ctx.run_pt_sa_gpu(&eng, n_rep, ctx.cfg.sa_steps, live_info) {
                        Ok((res, sa_acc, sa_att)) => {
                            used_gpu = true;
                            pt_swaps = (sa_acc, sa_att);
                            res
                        }
                        Err(e) => {
                            eprintln!("[rroute-place] FATAL: GPU PT-SA failed: {e}");
                            eprintln!("[rroute-place] Aborting instead of silently falling back to CPU (pass --no-gpu to run on CPU).");
                            std::process::exit(1);
                        }
                    }
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };
        if !used_gpu {
            chains = (0..ctx.cfg.num_starts)
                .into_par_iter()
                .map(|s| ctx.run_sa_chain(s))
                .collect();
            chains.sort_by(|a, b| a.0.total.total_cmp(&b.0.total));
        }
        eprintln!(
            "[rroute-place] Stage 2 ({} {} starts x {} steps{}) in {:.2}s; best SA: total={:.2} mst={:.2}mm cross={} (fixed={}, barrier={}) orient={} sym={:.2} ax={:.2} inl={:.2} cmf={:.2}",
            ctx.cfg.num_starts.max(if used_gpu { 32 } else { 1 }),
            if used_gpu { "GPU PT-SA" } else { "CPU parallel SA" },
            ctx.cfg.sa_steps,
            if used_gpu {
                format!(", PT exchanges {}/{}", pt_swaps.0, pt_swaps.1)
            } else {
                String::new()
            },
            t_sa.elapsed().as_secs_f64(),
            chains[0].0.total,
            chains[0].0.mst_mm,
            chains[0].0.crossings,
            chains[0].0.fixed_crossings,
            chains[0].0.barrier_crossings,
            chains[0].0.orient_hits,
            chains[0].0.sym_pen,
            chains[0].0.axial_pen,
            chains[0].0.inline_pen,
            chains[0].0.comfort_pen,
        );

    // Pick Pareto-diverse top-K SA candidates for Stage 3 router-in-the-loop verification
    let target_k = ctx.cfg.route_top_k.max(1);
    let n_mov_f = ctx.movable_indices.len().max(1) as f64;
    let legal_chains: Vec<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = chains
        .into_iter()
        .filter(|(_, ps, _)| ctx.all_legal(ps))
        .collect();
    let mut diverse: Vec<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = Vec::new();
    let mut picked = vec![false; legal_chains.len()];

    let is_basin_dup = |diverse: &[(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)],
                        ps: &[(Pt, f64)],
                        sw: &[Vec<Option<usize>>]|
     -> bool {
        diverse.iter().any(|(_, ops, osw)| {
            ctx.swaps_l1_diff(sw, osw) < 2.0 && (ctx.poses_l1_diff(ps, ops) / n_mov_f) < 0.40
        })
    };

    let k_total = ((target_k + 1) / 2).max(1);
    let k_no_maxd = (target_k.saturating_sub(k_total) + 1) / 2;
    let mut n_b_total = 0usize;
    let mut n_b_nomaxd = 0usize;
    let mut n_b_planar = 0usize;

    // Bucket A: lowest total SA score (basin-diverse)
    for (ci, (sc, ps, sw)) in legal_chains.iter().enumerate() {
        if diverse.len() >= target_k || n_b_total >= k_total {
            break;
        }
        if !is_basin_dup(&diverse, ps, sw) {
            diverse.push((sc.clone(), ps.clone(), sw.clone()));
            picked[ci] = true;
            n_b_total += 1;
        }
    }

    // Bucket B: lowest total score among proximity-clean chains (max_dist_pen <= 40.0)
    if diverse.len() < target_k && k_no_maxd > 0 {
        let mut by_prox: Vec<usize> = (0..legal_chains.len()).collect();
        by_prox.sort_by(|&a, &b| {
            let clean_a = legal_chains[a].0.max_dist_pen <= 40.0;
            let clean_b = legal_chains[b].0.max_dist_pen <= 40.0;
            match (clean_a, clean_b) {
                (true, false) => std::cmp::Ordering::Less,
                (false, true) => std::cmp::Ordering::Greater,
                (true, true) => legal_chains[a].0.total.total_cmp(&legal_chains[b].0.total),
                (false, false) => legal_chains[a]
                    .0
                    .max_dist_pen
                    .total_cmp(&legal_chains[b].0.max_dist_pen)
                    .then_with(|| legal_chains[a].0.total.total_cmp(&legal_chains[b].0.total)),
            }
        });
        for ci in by_prox {
            if diverse.len() >= target_k || n_b_nomaxd >= k_no_maxd {
                break;
            }
            if picked[ci] {
                continue;
            }
            let (sc, ps, sw) = &legal_chains[ci];
            if !is_basin_dup(&diverse, ps, sw) {
                diverse.push((sc.clone(), ps.clone(), sw.clone()));
                picked[ci] = true;
                n_b_nomaxd += 1;
            }
        }
    }

    // Bucket C: lowest planar-crossing + wirelength score (including cap max_dist_pen hygiene)
    if diverse.len() < target_k {
        let mut by_planar: Vec<usize> = (0..legal_chains.len()).collect();
        let planar_key = |sc: &ScoreBreakdown| -> f64 {
            8.5 * (sc.crossings as f64)
                + 18.0 * (sc.fixed_crossings as f64)
                + 8.0 * (sc.barrier_crossings as f64)
                + 3.0 * (sc.orient_hits as f64)
                + 0.25 * sc.mst_mm
                + 1.0 * sc.max_dist_pen
        };
        by_planar.sort_by(|&a, &b| planar_key(&legal_chains[a].0).total_cmp(&planar_key(&legal_chains[b].0)));

        for &ci in &by_planar {
            if diverse.len() >= target_k {
                break;
            }
            if picked[ci] {
                continue;
            }
            let (sc, ps, sw) = &legal_chains[ci];
            let unseen_swaps = diverse.iter().all(|(_, _, osw)| ctx.swaps_l1_diff(sw, osw) > 0.0);
            if unseen_swaps && !is_basin_dup(&diverse, ps, sw) {
                diverse.push((sc.clone(), ps.clone(), sw.clone()));
                picked[ci] = true;
                n_b_planar += 1;
            }
        }
        for ci in by_planar {
            if diverse.len() >= target_k {
                break;
            }
            if picked[ci] {
                continue;
            }
            let (sc, ps, sw) = &legal_chains[ci];
            if !is_basin_dup(&diverse, ps, sw) {
                diverse.push((sc.clone(), ps.clone(), sw.clone()));
                picked[ci] = true;
                n_b_planar += 1;
            }
        }
    }

    // Pass 2: scaled fallback if strict passes yielded fewer than target_k
    if diverse.len() < target_k {
        for (ci, (sc, ps, sw)) in legal_chains.iter().enumerate() {
            if picked[ci] {
                continue;
            }
            let distinct = diverse.iter().all(|(_, ops, osw)| {
                let sw_d = ctx.swaps_l1_diff(sw, osw);
                let pos_d = ctx.poses_l1_diff(ps, ops) / n_mov_f;
                (sw_d > 0.0 || pos_d > 1e-4) && (sw_d >= 1.0 || pos_d >= 0.15)
            });
            if distinct {
                diverse.push((sc.clone(), ps.clone(), sw.clone()));
                picked[ci] = true;
                if diverse.len() >= target_k {
                    break;
                }
            }
        }
    }
    let mut distinct_swaps: Vec<&Vec<Vec<Option<usize>>>> = Vec::new();
    for (_, _, sw) in &diverse {
        if !distinct_swaps.iter().any(|o| ctx.swaps_l1_diff(sw, o) == 0.0) {
            distinct_swaps.push(sw);
        }
    }
    eprintln!(
        "[rroute-place] Stage 2 selected {} diverse candidates ({} distinct pin-swap configs; buckets: total={}, no_maxd={}, planar={}) for Stage 3",
        diverse.len(),
        distinct_swaps.len(),
        n_b_total,
        n_b_nomaxd,
        n_b_planar
    );

        if ctx.cfg.route_top_k > 0 {
            let mut round_results = Vec::new();
            if fb_round == 0 {
                let sp = format!("place R{}/{} baseline", fb_round + 1, n_rounds);
                round_results.push(eval_candidate_with_router(
                    0,
                    "baseline",
                    &ctx,
                    &base_poses,
                    &base_swaps,
                    &base_score,
                    plan_path.as_deref(),
                    rules.as_ref(),
                    live_json.as_deref(),
                    &sp,
                ));
            }
            let total_cands = diverse.len();
            for (idx, (sc, ps, sw)) in diverse.iter().enumerate() {
                let lbl = if fb_round == 0 {
                    format!("sa_cand_{}", idx + 1)
                } else {
                    format!("r{}_cand_{}", fb_round + 1, idx + 1)
                };
                let sp = format!("place R{}/{} cand {}/{}", fb_round + 1, n_rounds, idx + 1, total_cands);
                round_results.push(eval_candidate_with_router(
                    all_round_results.len() + round_results.len(),
                    &lbl,
                    &ctx,
                    ps,
                    sw,
                    sc,
                    plan_path.as_deref(),
                    rules.as_ref(),
                    live_json.as_deref(),
                    &sp,
                ));
            }
            eprintln!("[rroute-place] Stage 3 router-in-the-loop ranking (round {}):", fb_round + 1);
            for r in &round_results {
                let via_score = 3 * r.total_sig_vias + r.total_vias;
                eprintln!(
                    "  {:12} sa={:6.2} mst={:6.2}mm cross={:2} diff={} | conv={} total_vias={:3} sig_vias={:3} score={:3} sh(3/2/1.5)={}/{}/{} drc={} unconn={}",
                    r.label,
                    r.sa_score.total,
                    r.sa_score.mst_mm,
                    r.sa_score.crossings + r.sa_score.fixed_crossings,
                    r.diff_ok,
                    r.converged,
                    r.total_vias,
                    r.total_sig_vias,
                    via_score,
                    r.short_3mm,
                    r.short_2mm,
                    r.short_1_5mm,
                    r.drc_viols,
                    r.unconn,
                );
            }
            all_round_results.extend(round_results);

            let cmp_res = |a: &RouteEvalResult, b: &RouteEvalResult| {
                let a_clean = a.converged && a.drc_viols == 0 && a.unconn == 0;
                let b_clean = b.converged && b.drc_viols == 0 && b.unconn == 0;
                let a_comp = 3 * a.total_sig_vias + a.total_vias + 12 * a.short_1_5mm + 4 * a.short_2mm;
                let b_comp = 3 * b.total_sig_vias + b.total_vias + 12 * b.short_1_5mm + 4 * b.short_2mm;
                let a_cpen = a.sa_score.max_dist_pen + a.sa_score.sym_pen + a.sa_score.axial_pen + a.sa_score.inline_pen + a.sa_score.comfort_pen;
                let b_cpen = b.sa_score.max_dist_pen + b.sa_score.sym_pen + b.sa_score.axial_pen + b.sa_score.inline_pen + b.sa_score.comfort_pen;
                b_clean
                    .cmp(&a_clean)
                    .then_with(|| (a.drc_viols + a.unconn).cmp(&(b.drc_viols + b.unconn)))
                    .then_with(|| b.diff_ok.cmp(&a.diff_ok))
                    .then_with(|| a_comp.cmp(&b_comp))
                    .then_with(|| a.total_sig_vias.cmp(&b.total_sig_vias))
                    .then_with(|| a.total_vias.cmp(&b.total_vias))
                    .then_with(|| a_cpen.total_cmp(&b_cpen))
                    .then_with(|| a.sa_score.total.total_cmp(&b.sa_score.total))
            };
            let mut ranked_idx: Vec<usize> = (0..all_round_results.len()).collect();
            ranked_idx.sort_by(|&i, &j| cmp_res(&all_round_results[i], &all_round_results[j]));
            let best_so_far = &all_round_results[ranked_idx[0]];

            if fb_round + 1 < n_rounds {
                seed_poses = Some(best_so_far.poses.clone());
                seed_swaps = Some(best_so_far.swap_state.clone());
                net_weight_mult.clear();
                let mut hotspots: Vec<(f64, String, usize)> = Vec::new();
                for (&nid, &vc) in &best_so_far.sig_vias_by_net {
                    let is_short = best_so_far.short_hop_nets.contains(&nid);
                    if vc >= 2 || is_short {
                        let base_m = if vc >= 2 {
                            (1.0 + 0.45 * ((vc - 1) as f64)).min(3.5)
                        } else {
                            1.0
                        };
                        let mult = (if is_short { base_m * 1.5 } else { base_m }).min(4.0);
                        net_weight_mult.insert(nid, mult);
                        hotspots.push((mult, board.nets[nid].name.clone(), vc));
                    }
                }
                hotspots.sort_by(|a, b| b.0.total_cmp(&a.0).then_with(|| b.2.cmp(&a.2)));
                let desc: Vec<String> = hotspots
                    .iter()
                    .take(8)
                    .map(|(m, n, v)| format!("{n}({v}v*{m:.2})"))
                    .collect();
                eprintln!(
                    "[rroute-place] feedback round {} -> boosting {} hotspot nets from winner '{}': [{}]",
                    fb_round + 1,
                    net_weight_mult.len(),
                    best_so_far.label,
                    desc.join(", ")
                );
            }
        } else {
            sa_only_fallback = Some(
                diverse
                    .into_iter()
                    .next()
                    .unwrap_or((base_score, base_poses, base_swaps.clone())),
            );
        }
    }

    let ctx = PlacerContext::new(board, fps, cfg, &extra_segs, &extra_arcs)
        .with_corridor_barriers(corridor_barriers);
    let (best_poses, best_swaps, best_label, best_eval_summary, ranked_top_cands): (
        Vec<(Pt, f64)>,
        Vec<Vec<Option<usize>>>,
        String,
        String,
        Vec<(String, usize, usize, usize, usize, usize, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)>,
    ) = if !all_round_results.is_empty() {
        let cmp_res = |a: &RouteEvalResult, b: &RouteEvalResult| {
            let a_clean = a.converged && a.drc_viols == 0 && a.unconn == 0;
            let b_clean = b.converged && b.drc_viols == 0 && b.unconn == 0;
            let a_comp = 3 * a.total_sig_vias + a.total_vias + 12 * a.short_1_5mm + 4 * a.short_2mm;
            let b_comp = 3 * b.total_sig_vias + b.total_vias + 12 * b.short_1_5mm + 4 * b.short_2mm;
            let a_cpen = a.sa_score.max_dist_pen + a.sa_score.sym_pen + a.sa_score.axial_pen + a.sa_score.inline_pen + a.sa_score.comfort_pen;
            let b_cpen = b.sa_score.max_dist_pen + b.sa_score.sym_pen + b.sa_score.axial_pen + b.sa_score.inline_pen + b.sa_score.comfort_pen;
            b_clean
                .cmp(&a_clean)
                .then_with(|| (a.drc_viols + a.unconn).cmp(&(b.drc_viols + b.unconn)))
                .then_with(|| b.diff_ok.cmp(&a.diff_ok))
                .then_with(|| a_comp.cmp(&b_comp))
                .then_with(|| a.total_sig_vias.cmp(&b.total_sig_vias))
                .then_with(|| a.total_vias.cmp(&b.total_vias))
                .then_with(|| a_cpen.total_cmp(&b_cpen))
                .then_with(|| a.sa_score.total.total_cmp(&b.sa_score.total))
        };
        let mut ranked_idx: Vec<usize> = (0..all_round_results.len()).collect();
        ranked_idx.sort_by(|&i, &j| cmp_res(&all_round_results[i], &all_round_results[j]));
        let best = &all_round_results[ranked_idx[0]];
        let best_score = 3 * best.total_sig_vias + best.total_vias;
        let summary = format!(
            "winner={} total_sig_vias={} total_vias={} via_score={} short_hops(3/2/1.5)={}/{}/{} diff_ok={} region_sig_vias={} region_vias={} mst_mm={:.2} cross={} orient={} drc={} unconn={}",
            best.label,
            best.total_sig_vias,
            best.total_vias,
            best_score,
            best.short_3mm,
            best.short_2mm,
            best.short_1_5mm,
            best.diff_ok,
            best.region_sig_vias,
            best.region_vias,
            best.sa_score.mst_mm,
            best.sa_score.crossings + best.sa_score.fixed_crossings,
            best.sa_score.orient_hits,
            best.drc_viols,
            best.unconn
        );
        let top_cands = ranked_idx
            .iter()
            .take(3)
            .map(|&ri| {
                let r = &all_round_results[ri];
                (
                    r.label.clone(),
                    r.total_sig_vias,
                    r.total_vias,
                    3 * r.total_sig_vias + r.total_vias,
                    r.drc_viols,
                    r.unconn,
                    r.poses.clone(),
                    r.swap_state.clone(),
                )
            })
            .collect();
        (best.poses.clone(), best.swap_state.clone(), best.label.clone(), summary, top_cands)
    } else {
        let (sc, ps, sw) = sa_only_fallback.expect("sa_only fallback");
        let summary = format!(
            "winner=sa_only mst_mm={:.2} cross={} orient={} total={:.2}",
            sc.mst_mm,
            sc.crossings + sc.fixed_crossings,
            sc.orient_hits,
            sc.total
        );
        (ps, sw, "sa_only".to_string(), summary, Vec::new())
    };

    let audit = ctx.audit_placement(&best_poses);
    eprintln!(
        "[rroute-audit] circuit_pen={:.2} mean_sym_err={:.2}mm worst_cap_excess={:.2}mm ({}) min_ic_edge={:.2}mm min_hole={:.2}mm close_edge_ics={:?}",
        audit.circuit_pen,
        audit.mean_sym_err_mm,
        audit.worst_cap_excess_mm,
        if audit.worst_cap_desc.is_empty() { "none" } else { audit.worst_cap_desc.as_str() },
        audit.min_ic_edge_mm,
        audit.min_hole_mm,
        audit.close_edge_ics,
    );
    if let Some(ap) = &audit_out {
        fs::write(ap, ctx.format_audit_json(&audit)).expect("write audit json");
        eprintln!("[rroute-audit] wrote {}", ap.display());
    }

    eprintln!(
        "[rroute-place] done in {:.2}s -> {best_label}: {best_eval_summary}",
        t0.elapsed().as_secs_f64()
    );
    if let Some(lj) = &live_json {
        let pin_swaps = ctx.swap_state_to_map(&best_swaps);
        let board_done = apply_footprint_poses_and_swaps_to_board(&ctx.board, &ctx.fps, &best_poses, &pin_swaps);
        let live_done = drc::LiveEmitter::new(&board_done, lj.clone());
        live_done.emit_board_snapshot(&board_done, format!("place done -> {best_eval_summary}"), true);
    }

    if let Some(out_p) = &out_place {
        let format_placements = |poses: &[(Pt, f64)], indent: &str| -> String {
            let mut lines = Vec::new();
            for &fi in &ctx.movable_indices {
                let fp = &ctx.fps[fi];
                let (p, r) = poses[fi];
                let side_str = if fp.side == 3 { "B" } else { "F" };
                let place_rot = if fp.side == 3 {
                    rot_mod360(180.0 - r)
                } else {
                    rot_mod360(r)
                };
                lines.push(format!(
                    "{indent}\"{}\": [{:.2}, {:.2}, {}, \"{}\"]",
                    fp.ref_name,
                    round2(p.x),
                    round2(p.y),
                    place_rot.round() as i32,
                    side_str
                ));
            }
            lines.join(",\n")
        };
        let format_pin_swaps = |swaps: &[Vec<Option<usize>>], indent: &str| -> String {
            let mut dom_blocks = Vec::new();
            for (di, dom) in ctx.domains.iter().enumerate() {
                let mut pin_lines = Vec::new();
                for (slot_idx, slot) in dom.slots.iter().enumerate() {
                    let net_name = match swaps[di][slot_idx] {
                        Some(sym) => dom.swap_nets[sym].name.as_str(),
                        None => "NC",
                    };
                    pin_lines.push(format!("{indent}  \"{}\": \"{}\"", slot.pad_num, net_name));
                }
                dom_blocks.push(format!(
                    "{indent}\"{}\": {{\n{}\n{indent}}}",
                    dom.ref_name,
                    pin_lines.join(",\n")
                ));
            }
            dom_blocks.join(",\n")
        };

        let mut s = String::from("{\n  \"placements\": {\n");
        s.push_str(&format_placements(&best_poses, "    "));
        s.push_str("\n  },\n  \"pin_swaps\": {\n");
        s.push_str(&format_pin_swaps(&best_swaps, "    "));
        s.push_str("\n  },\n  \"top_candidates\": [\n");
        let mut cand_blocks = Vec::new();
        for (lbl, sig_v, tot_v, vscore, drc_v, unconn_v, c_poses, c_swaps) in &ranked_top_cands {
            let mut c = String::from("    {\n");
            c.push_str(&format!(
                "      \"label\": \"{}\",\n      \"total_sig_vias\": {},\n      \"total_vias\": {},\n      \"via_score\": {},\n      \"drc_viols\": {},\n      \"unconn\": {},\n      \"placements\": {{\n",
                lbl, sig_v, tot_v, vscore, drc_v, unconn_v
            ));
            c.push_str(&format_placements(c_poses, "        "));
            c.push_str("\n      },\n      \"pin_swaps\": {\n");
            c.push_str(&format_pin_swaps(c_swaps, "        "));
            c.push_str("\n      }\n    }");
            cand_blocks.push(c);
        }
        s.push_str(&cand_blocks.join(",\n"));
        s.push_str("\n  ],\n");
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

    fn make_synth_net(id: usize, name: &str) -> NetInfo {
        let nc = infer_netclass(name).to_string();
        let (role, ow, i2w) = classify_net(name, &nc);
        NetInfo {
            id,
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
        }
    }

    fn make_synth_board(nets: Vec<NetInfo>) -> BoardModel {
        let mut net_by_name = HashMap::new();
        for (i, n) in nets.iter().enumerate() {
            net_by_name.insert(n.name.clone(), i);
        }
        BoardModel {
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
        }
    }

    #[test]
    fn test_placer_untangles_crossed_synthetic_layout() {
        let nets = ["SIG_TOP_A", "SIG_TOP_B", "SIG_BOT_A", "SIG_BOT_B"]
            .iter()
            .enumerate()
            .map(|(i, n)| make_synth_net(i, n))
            .collect();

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
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_res = |ref_name: &str, x: f64, y: f64, net_l: &str, net_r: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "R_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 180.0,
            side: 0,
            courtyard_local: BBox { x0: -0.95, y0: -0.48, x1: 0.95, y1: 0.48 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, Pt::new(x, y), net_l),
                make_pad("2", 0.5, 0.0, Pt::new(x, y), net_r),
            ],
        };

        let fps = vec![
            fp_anchor("A_NW", 4.0, -4.0, "SIG_TOP_A"),
            fp_anchor("A_NE", 26.0, -4.0, "SIG_TOP_B"),
            fp_anchor("A_SW", 4.0, 4.0, "SIG_BOT_A"),
            fp_anchor("A_SE", 26.0, 4.0, "SIG_BOT_B"),
            fp_res("R_TOP", 15.0, 4.0, "SIG_TOP_A", "SIG_TOP_B"),
            fp_res("R_BOT", 15.0, -4.0, "SIG_BOT_A", "SIG_BOT_B"),
        ];

        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["R_TOP".into(), "R_BOT".into()];
        cfg.locked_refs = vec!["A_NW".into(), "A_NE".into(), "A_SW".into(), "A_SE".into()];
        cfg.num_starts = 4;
        cfg.sa_steps = 4000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let base_sc = ctx.eval_cost(&ctx.initial_poses());
        assert!(base_sc.crossings > 0, "expected initial layout to have crossings");

        let mut best: Option<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = None;
        for s in 0..ctx.cfg.num_starts {
            let res = ctx.run_sa_chain(s);
            if best.as_ref().map(|b| res.0.total < b.0.total).unwrap_or(true) {
                best = Some(res);
            }
        }
        let (sc, ps, _sw) = best.unwrap();
        assert_eq!(sc.crossings, 0, "expected 0 crossings after placement");
        assert_eq!(sc.orient_hits, 0, "expected 0 backwards orientations after placement");
        assert!(ctx.all_legal(&ps), "expected legal non-overlapping placement");
        assert!(ps[4].0.y < 0.0, "expected R_TOP moved to top half, got y={}", ps[4].0.y);
        assert!(ps[5].0.y > 0.0, "expected R_BOT moved to bottom half, got y={}", ps[5].0.y);
    }

    #[test]
    fn test_placer_joint_pin_swap_and_placement() {
        let nets = [
            "S0", "S1", "S2", "S3",
            "T0", "T1", "T2", "T3",
        ]
        .iter()
        .enumerate()
        .map(|(i, n)| make_synth_net(i, n))
        .collect();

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
        let ic_pos = Pt::new(6.0, 0.0);
        let fp_ic = FootprintInfo {
            ref_name: "U_LOCKED".to_string(),
            fp_id: "IC_4P".to_string(),
            pos: ic_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -1.5, y0: -5.0, x1: 1.5, y1: 5.0 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", 1.0, -4.5, ic_pos, "S3"),
                make_pad("2", 1.0, -1.5, ic_pos, "S2"),
                make_pad("3", 1.0, 1.5, ic_pos, "S1"),
                make_pad("4", 1.0, 4.5, ic_pos, "S0"),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.5, y0: -0.5, x1: 0.5, y1: 0.5 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_res = |ref_name: &str, x: f64, y: f64, net_l: &str, net_r: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "R_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 180.0,
            side: 0,
            courtyard_local: BBox { x0: -0.95, y0: -0.48, x1: 0.95, y1: 0.48 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, Pt::new(x, y), net_l),
                make_pad("2", 0.5, 0.0, Pt::new(x, y), net_r),
            ],
        };

        let fps = vec![
            fp_ic,
            fp_anchor("E0", 25.0, -4.5, "T0"),
            fp_anchor("E1", 25.0, -1.5, "T1"),
            fp_anchor("E2", 25.0, 1.5, "T2"),
            fp_anchor("E3", 25.0, 4.5, "T3"),
            fp_res("R0", 15.0, 4.5, "S0", "T0"),
            fp_res("R1", 15.0, 1.5, "S1", "T1"),
            fp_res("R2", 15.0, -1.5, "S2", "T2"),
            fp_res("R3", 15.0, -4.5, "S3", "T3"),
        ];

        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["R0".into(), "R1".into(), "R2".into(), "R3".into()];
        cfg.locked_refs = vec!["U_LOCKED".into(), "E0".into(), "E1".into(), "E2".into(), "E3".into()];
        cfg.pin_swap_domains = vec![PinSwapDomain {
            name: "u_swap".into(),
            ref_name: "U_LOCKED".into(),
            pins: vec!["1".into(), "2".into(), "3".into(), "4".into()],
            net_subsets: Vec::new(),
        }];
        cfg.num_starts = 6;
        cfg.sa_steps = 8000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let base_sc = ctx.eval_cost(&ctx.initial_poses());
        assert!(base_sc.crossings >= 4, "expected heavily crossed baseline");

        let mut best: Option<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = None;
        for s in 0..ctx.cfg.num_starts {
            let res = ctx.run_sa_chain(s);
            if best.as_ref().map(|b| res.0.total < b.0.total).unwrap_or(true) {
                best = Some(res);
            }
        }
        let (sc, ps, sw) = best.unwrap();
        assert_eq!(sc.crossings, 0, "expected 0 crossings with joint pin-swap + placement");
        assert_eq!(sc.orient_hits, 0, "expected 0 backwards orientations");
        assert!(ctx.all_legal(&ps));
        let swap_map = ctx.swap_state_to_map(&sw);
        assert_eq!(swap_map[&("U_LOCKED".into(), "1".into())], "S0");
        assert_eq!(swap_map[&("U_LOCKED".into(), "2".into())], "S1");
        assert_eq!(swap_map[&("U_LOCKED".into(), "3".into())], "S2");
        assert_eq!(swap_map[&("U_LOCKED".into(), "4".into())], "S3");
    }

    #[test]
    fn test_placer_agnd_domain_legality() {
        let pcb = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../probepen_ai.kicad_pcb"));
        if !pcb.is_file() {
            return;
        }
        let bm = BoardModel::load_auto(pcb).expect("load board");
        let fps = parse_footprints_from_kicad_pcb(pcb).expect("parse footprints");
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["U7".into(), "U8".into(), "C38".into(), "U9".into(), "C2".into()];
        cfg.courtyard_margin_mm = 0.0;
        cfg.auto_ground_domain = true;
        let ctx = PlacerContext::new(bm, fps, cfg, &[], &[]);
        let poses = ctx.initial_poses();

        let idx_of = |r: &str| ctx.fps.iter().position(|f| f.ref_name == r).unwrap();
        let u7 = idx_of("U7");
        let c38 = idx_of("C38");
        let u9 = idx_of("U9");
        let c2 = idx_of("C2");

        // Baseline positions are legal inside their own ground domains
        assert!(ctx.is_legal_at(&poses, u7, poses[u7].0, poses[u7].1));
        assert!(ctx.is_legal_at(&poses, c38, poses[c38].0, poses[c38].1));
        assert!(ctx.is_legal_at(&poses, u9, poses[u9].0, poses[u9].1));
        assert!(ctx.is_legal_at(&poses, c2, poses[c2].0, poses[c2].1));

        // AGND parts rejected in digital GND region (x=105, y=0)
        assert!(!ctx.is_legal_at(&poses, u7, Pt::new(105.0, 0.0), 0.0));
        assert!(!ctx.is_legal_at(&poses, c38, Pt::new(105.0, 0.0), 0.0));

        // GND parts rejected inside AGND island (x=45, y=0)
        assert!(!ctx.is_legal_at(&poses, u9, Pt::new(45.0, 0.0), 0.0));
        assert!(!ctx.is_legal_at(&poses, c2, Pt::new(45.0, 0.0), 0.0));
    }

    #[test]
    fn test_gpu_placer_untangles_joint_problem() {
        let Some(eng) = crate::gpu::global() else {
            return;
        };
        let nets = ["S0", "S1", "S2", "S3", "T0", "T1", "T2", "T3"]
            .iter()
            .enumerate()
            .map(|(i, n)| make_synth_net(i, n))
            .collect();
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
        let ic_pos = Pt::new(6.0, 0.0);
        let fp_ic = FootprintInfo {
            ref_name: "U_LOCKED".to_string(),
            fp_id: "IC_4P".to_string(),
            pos: ic_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -1.5, y0: -5.0, x1: 1.5, y1: 5.0 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", 1.0, -4.5, ic_pos, "S3"),
                make_pad("2", 1.0, -1.5, ic_pos, "S2"),
                make_pad("3", 1.0, 1.5, ic_pos, "S1"),
                make_pad("4", 1.0, 4.5, ic_pos, "S0"),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.5, y0: -0.5, x1: 0.5, y1: 0.5 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_res = |ref_name: &str, x: f64, y: f64, net_l: &str, net_r: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "R_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 180.0,
            side: 0,
            courtyard_local: BBox { x0: -0.95, y0: -0.48, x1: 0.95, y1: 0.48 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, Pt::new(x, y), net_l),
                make_pad("2", 0.5, 0.0, Pt::new(x, y), net_r),
            ],
        };
        let fps = vec![
            fp_ic,
            fp_anchor("E0", 25.0, -4.5, "T0"),
            fp_anchor("E1", 25.0, -1.5, "T1"),
            fp_anchor("E2", 25.0, 1.5, "T2"),
            fp_anchor("E3", 25.0, 4.5, "T3"),
            fp_res("R0", 15.0, 4.5, "S0", "T0"),
            fp_res("R1", 15.0, 1.5, "S1", "T1"),
            fp_res("R2", 15.0, -1.5, "S2", "T2"),
            fp_res("R3", 15.0, -4.5, "S3", "T3"),
        ];
        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["R0".into(), "R1".into(), "R2".into(), "R3".into()];
        cfg.locked_refs = vec!["U_LOCKED".into(), "E0".into(), "E1".into(), "E2".into(), "E3".into()];
        cfg.pin_swap_domains = vec![PinSwapDomain {
            name: "u_swap".into(),
            ref_name: "U_LOCKED".into(),
            pins: vec!["1".into(), "2".into(), "3".into(), "4".into()],
            net_subsets: Vec::new(),
        }];
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let (res, _acc, _att) = ctx.run_pt_sa_gpu(&eng, 64, 15_000, None).expect("gpu pt-sa");
        let (sc, ps, sw) = &res[0];
        assert_eq!(sc.crossings, 0, "expected 0 crossings after GPU PT-SA");
        assert_eq!(sc.orient_hits, 0, "expected 0 orient hits after GPU PT-SA");
        assert!(ctx.all_legal(ps), "expected all legal after GPU PT-SA");
        let swap_map = ctx.swap_state_to_map(sw);
        assert_eq!(swap_map[&("U_LOCKED".into(), "1".into())], "S0");
        assert_eq!(swap_map[&("U_LOCKED".into(), "2".into())], "S1");
        assert_eq!(swap_map[&("U_LOCKED".into(), "3".into())], "S2");
        assert_eq!(swap_map[&("U_LOCKED".into(), "4".into())], "S3");
    }

    #[test]
    fn test_gpu_soft_overlap_rotates_trapped_macro() {
        let Some(eng) = crate::gpu::global() else {
            return;
        };
        let nets = ["W0", "W1", "W2", "W3", "E0", "E1", "E2", "E3"]
            .iter()
            .enumerate()
            .map(|(i, n)| make_synth_net(i, n))
            .collect();
        let make_pad = |num: &str, lx: f64, ly: f64, pos: Pt, net: &str| LocalPad {
            pad_num: num.to_string(),
            lx,
            ly,
            orig_center: Pt::new(pos.x + lx, pos.y + ly),
            w: 0.45,
            h: 0.45,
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
        // Locked 8-pin macro (rotated 180 deg wrong: W0..W3 pins face east, E0..E3 pins face west),
        // tightly boxed in on all 4 sides by 6 small 0402 passives (~0.22 mm gap) so hard-overlap SA cannot rotate it.
        let m_pos = Pt::new(15.0, 0.0);
        let fp_macro = FootprintInfo {
            ref_name: "U_MACRO".to_string(),
            fp_id: "IC_8P".to_string(),
            pos: m_pos,
            rot_deg: 180.0,
            side: 0,
            courtyard_local: BBox { x0: -1.8, y0: -1.6, x1: 1.8, y1: 1.6 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -1.5, -1.2, m_pos, "W0"),
                make_pad("2", -1.5, -0.4, m_pos, "W1"),
                make_pad("3", -1.5, 0.4, m_pos, "W2"),
                make_pad("4", -1.5, 1.2, m_pos, "W3"),
                make_pad("5", 1.5, 1.2, m_pos, "E3"),
                make_pad("6", 1.5, 0.4, m_pos, "E2"),
                make_pad("7", 1.5, -0.4, m_pos, "E1"),
                make_pad("8", 1.5, -1.2, m_pos, "E0"),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_box = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "C_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.8, y0: -0.4, x1: 0.8, y1: 0.4 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fps = vec![
            fp_macro,
            fp_box("C_W", 12.15, 0.0, "W0"),
            fp_box("C_E", 17.85, 0.0, "E0"),
            fp_box("C_N1", 13.9, -2.25, "W1"),
            fp_box("C_N2", 16.1, -2.25, "E1"),
            fp_box("C_S1", 13.9, 2.25, "W2"),
            fp_box("C_S2", 16.1, 2.25, "E2"),
            fp_anchor("AW0", 4.0, -3.0, "W0"),
            fp_anchor("AW1", 4.0, -1.0, "W1"),
            fp_anchor("AW2", 4.0, 1.0, "W2"),
            fp_anchor("AW3", 4.0, 3.0, "W3"),
            fp_anchor("AE0", 26.0, -3.0, "E0"),
            fp_anchor("AE1", 26.0, -1.0, "E1"),
            fp_anchor("AE2", 26.0, 1.0, "E2"),
            fp_anchor("AE3", 26.0, 3.0, "E3"),
        ];
        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec![
            "U_MACRO".into(),
            "C_W".into(),
            "C_E".into(),
            "C_N1".into(),
            "C_N2".into(),
            "C_S1".into(),
            "C_S2".into(),
        ];
        cfg.locked_refs = vec![
            "AW0".into(), "AW1".into(), "AW2".into(), "AW3".into(),
            "AE0".into(), "AE1".into(), "AE2".into(), "AE3".into(),
        ];
        cfg.movable_region_x = Some([6.0, 24.0]);
        cfg.movable_region_y = Some([-6.0, 6.0]);
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let base_sc = ctx.eval_cost_joint(&ctx.initial_poses(), &ctx.initial_swap_state());
        let (res, _acc, _att) = ctx.run_pt_sa_gpu(&eng, 64, 24_000, None).expect("gpu soft pt-sa");
        let (sc, ps, _sw) = &res[0];
        assert!(ctx.all_legal(ps), "expected legal placement after soft-overlap GPU PT-SA");
        let macro_rot = rot_mod360(ps[0].1);
        assert!(
            (macro_rot - 0.0).abs() < 1.0 || (macro_rot - 360.0).abs() < 1.0,
            "expected U_MACRO to escape passive cage and rotate from 180 deg to 0 deg, got {macro_rot} (score {:.2} -> {:.2}, orient={})",
            base_sc.total,
            sc.total,
            sc.orient_hits
        );
        assert_eq!(sc.orient_hits, 0, "expected 0 orient hits after macro rotation");
        assert!(sc.total < base_sc.total - 20.0, "expected large score drop: {:.2} -> {:.2}", base_sc.total, sc.total);
    }

    #[test]
    fn test_placer_pin_to_pin_filter_cap_proximity() {
        let nets = vec![
            make_synth_net(0, "GND"),
            make_synth_net(1, "SIG_FILT"),
        ];
        let make_pad = |num: &str, lx: f64, ly: f64, pos: Pt, net: &str| LocalPad {
            pad_num: num.to_string(),
            lx,
            ly,
            orig_center: Pt::new(pos.x + lx, pos.y + ly),
            w: 0.45,
            h: 0.45,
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
        let r_pos = Pt::new(10.0, 0.0);
        let c_pos = Pt::new(22.0, 0.0); // 12 mm away from R1
        let fp_res = FootprintInfo {
            ref_name: "R1".to_string(),
            fp_id: "R_0402".to_string(),
            pos: r_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.9, y0: -0.5, x1: 0.9, y1: 0.5 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, r_pos, "GND"),
                make_pad("2", 0.5, 0.0, r_pos, "SIG_FILT"),
            ],
        };
        // C99 is a 2-pin shunt cap (pin 1 on SIG_FILT, pin 2 on GND), placed 12mm away with pin 1 facing away (+0.5)
        let fp_cap = FootprintInfo {
            ref_name: "C99".to_string(),
            fp_id: "C_0402".to_string(),
            pos: c_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.9, y0: -0.5, x1: 0.9, y1: 0.5 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", 0.5, 0.0, c_pos, "SIG_FILT"),
                make_pad("2", -0.5, 0.0, c_pos, "GND"),
            ],
        };
        let fps = vec![fp_res, fp_cap];
        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["C99".into()];
        cfg.locked_refs = vec!["R1".into()];
        cfg.movable_region_x = Some([6.0, 26.0]);
        cfg.movable_region_y = Some([-4.0, 4.0]);
        cfg.sa_steps = 15_000;
        cfg.seed = 77;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        // Verify auto-inferred pin-to-pin constraint exists on C99.1 -> R1.2
        assert!(
            ctx.cfg.max_dist_constraints.iter().any(|m| {
                m.ref_name == "C99"
                    && m.pin_a.as_deref() == Some("1")
                    && m.anchor_ref == "R1"
                    && m.anchor_pin.as_deref() == Some("2")
            }),
            "expected auto-inferred pin-to-pin filter cap constraint for C99.1 -> R1.2"
        );
        let base_sc = ctx.eval_cost_joint(&ctx.initial_poses(), &ctx.initial_swap_state());
        assert!(base_sc.max_dist_pen > 100.0, "expected strong penalty at 12 mm distance");

        let (sc, ps, _sw) = ctx.run_sa_chain(0);
        assert!(ctx.all_legal(&ps));
        let (cp, crot) = ps[1];
        let rad = crot.to_radians();
        let (sn, cs) = rad.sin_cos();
        let c_hot = Pt::new(cp.x + 0.5 * cs, cp.y - 0.5 * sn);
        let r_pin = Pt::new(r_pos.x + 0.5, r_pos.y);
        let pin_gap = dist(c_hot, r_pin);
        assert!(
            pin_gap <= 3.0 && sc.max_dist_pen == 0.0,
            "expected C99.1 within 3.0mm of R1.2 and 0 penalty, got gap={pin_gap:.2}mm, pen={:.2}",
            sc.max_dist_pen
        );
    }

    #[test]
    fn test_v5_auto_symmetry_and_axial_alignment() {
        let nets = [
            "GND", "VA", "VB", "CLKA_IN", "CLKA_OUT", "CLKB_IN", "CLKB_OUT",
        ]
        .iter()
        .enumerate()
        .map(|(i, n)| make_synth_net(i, n))
        .collect();
        let make_pad = |num: &str, lx: f64, ly: f64, pos: Pt, net: &str| LocalPad {
            pad_num: num.to_string(),
            lx,
            ly,
            orig_center: Pt::new(pos.x + lx, pos.y + ly),
            w: 0.45,
            h: 0.45,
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
        let ic_pos = Pt::new(15.0, 0.0);
        let fp_ic = FootprintInfo {
            ref_name: "U2".to_string(),
            fp_id: "QFN8_SYN".to_string(),
            pos: ic_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -2.2, y0: -3.2, x1: 2.2, y1: 3.2 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -1.5, -3.0, ic_pos, "CLKA_IN"),
                make_pad("2", -0.5, -3.0, ic_pos, "VA"),
                make_pad("3", 0.5, -3.0, ic_pos, "GND"),
                make_pad("4", 1.5, -3.0, ic_pos, "GND"),
                make_pad("5", -1.5, 3.0, ic_pos, "CLKB_IN"),
                make_pad("6", -0.5, 3.0, ic_pos, "VB"),
                make_pad("7", 0.5, 3.0, ic_pos, "GND"),
                make_pad("8", 1.5, 3.0, ic_pos, "GND"),
                make_pad("9", -2.0, -2.0, ic_pos, "GND"),
                make_pad("10", -2.0, -1.0, ic_pos, "GND"),
                make_pad("11", -2.0, 1.0, ic_pos, "GND"),
                make_pad("12", -2.0, 2.0, ic_pos, "GND"),
                make_pad("13", 2.0, -2.0, ic_pos, "GND"),
                make_pad("14", 2.0, -1.0, ic_pos, "GND"),
                make_pad("15", 2.0, 1.0, ic_pos, "GND"),
                make_pad("16", 2.0, 2.0, ic_pos, "GND"),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fp_cap = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "C_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.9, y0: -0.45, x1: 0.9, y1: 0.45 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.48, 0.0, Pt::new(x, y), net),
                make_pad("2", 0.48, 0.0, Pt::new(x, y), "GND"),
            ],
        };
        let fp_res = |ref_name: &str, x: f64, y: f64, n1: &str, n2: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "R_0402".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 180.0,
            side: 0,
            courtyard_local: BBox { x0: -0.9, y0: -0.45, x1: 0.9, y1: 0.45 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, Pt::new(x, y), n1),
                make_pad("2", 0.5, 0.0, Pt::new(x, y), n2),
            ],
        };
        let fps = vec![
            fp_ic,
            fp_anchor("ANC_A", 13.5, -8.5, "CLKA_OUT"),
            fp_anchor("ANC_B", 13.5, 8.5, "CLKB_OUT"),
            // Intentionally staggered & asymmetric start poses
            fp_cap("C52A", 16.5, -4.8, "VA"),
            fp_cap("C52B", 12.2, 6.2, "VB"),
            fp_res("R36A", 11.5, -6.5, "CLKA_IN", "CLKA_OUT"),
            fp_res("R36B", 17.5, 5.4, "CLKB_IN", "CLKB_OUT"),
        ];
        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["C52A".into(), "C52B".into(), "R36A".into(), "R36B".into()];
        cfg.locked_refs = vec!["U2".into(), "ANC_A".into(), "ANC_B".into()];
        cfg.movable_region_x = Some([8.0, 22.0]);
        cfg.movable_region_y = Some([-9.0, 9.0]);
        cfg.auto_symmetry_pairs = true;
        cfg.auto_circuit_rules = true;
        cfg.symmetry_weight = 12.0;
        cfg.axial_align_weight = 8.0;
        cfg.num_starts = 8;
        cfg.sa_steps = 20_000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        assert_eq!(ctx.resolved_sym.len(), 2, "expected C52A/B and R36A/B auto-paired");
        assert!(ctx.resolved_axial.len() >= 4, "expected all 4 passives axially bound to U2");

        let mut best: Option<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = None;
        for s in 0..ctx.cfg.num_starts {
            let res = ctx.run_sa_chain(s);
            if best.as_ref().map(|b| res.0.total < b.0.total).unwrap_or(true) {
                best = Some(res);
            }
        }
        let (_sc, ps, _sw) = best.unwrap();
        assert!(ctx.all_legal(&ps));
        let audit = ctx.audit_placement(&ps);
        assert!(
            audit.mean_sym_err_mm < 0.45,
            "expected symmetric convergence (mean_sym_err={:.2}mm, pairs={:?})",
            audit.mean_sym_err_mm,
            audit.symmetry_pairs
        );
        for (i, j, name) in [(3usize, 4usize, "C52"), (5usize, 6usize, "R36")] {
            let dx = (ps[i].0.x - ps[j].0.x).abs();
            let dy_sum = (ps[i].0.y + ps[j].0.y).abs();
            assert!(
                dx < 0.35 && dy_sum < 0.35,
                "{name}A/B not symmetric: {:?} vs {:?}",
                ps[i],
                ps[j]
            );
        }
        if let Some(eng) = crate::gpu::global() {
            let (gres, _, _) = ctx.run_pt_sa_gpu(&eng, 64, 15_000, None).expect("gpu v5 sym");
            let gaudit = ctx.audit_placement(&gres[0].1);
            assert!(
                gaudit.mean_sym_err_mm < 0.45,
                "GPU mean_sym_err={:.2}mm >= 0.45",
                gaudit.mean_sym_err_mm
            );
        }
    }

    #[test]
    fn test_v5_edge_comfort_moves_ic_off_edge() {
        let nets = ["N1", "N2"].iter().enumerate().map(|(i, n)| make_synth_net(i, n)).collect();
        let make_pad = |num: &str, lx: f64, ly: f64, pos: Pt, net: &str| LocalPad {
            pad_num: num.to_string(),
            lx,
            ly,
            orig_center: Pt::new(pos.x + lx, pos.y + ly),
            w: 1.2,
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
        let d_pos = Pt::new(15.0, -7.0); // top courtyard = -7.0 - 1.3 = -8.3 on -8.8 edge -> 0.5mm
        let fp_ic = FootprintInfo {
            ref_name: "D1".to_string(),
            fp_id: "SOT23_6".to_string(),
            pos: d_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -2.0, y0: -1.3, x1: 2.0, y1: 1.3 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -1.1, -0.95, d_pos, "N1"),
                make_pad("2", -1.1, 0.0, d_pos, ""),
                make_pad("3", -1.1, 0.95, d_pos, "N2"),
                make_pad("4", 1.1, 0.95, d_pos, ""),
                make_pad("5", 1.1, 0.0, d_pos, ""),
                make_pad("6", 1.1, -0.95, d_pos, ""),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fps = vec![
            fp_ic,
            fp_anchor("SRC", 5.0, -4.5, "N1"),
            fp_anchor("DST", 25.0, -4.5, "N2"),
        ];
        let mut board = make_synth_board(nets);
        board.width = 17.6;
        board.edge = vec![vec![
            Pt::new(0.0, -8.8),
            Pt::new(30.0, -8.8),
            Pt::new(30.0, 8.8),
            Pt::new(0.0, 8.8),
        ]];
        board.holes.push(crate::model::Hole {
            net_id: None,
            net_name: String::new(),
            xy: Pt::new(15.0, 0.0),
            a: Pt::new(15.0, 0.0),
            b: Pt::new(15.0, 0.0),
            r: 1.1,
            npth: true,
            ref_name: "H2".to_string(),
        });
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["D1".into()];
        cfg.locked_refs = vec!["SRC".into(), "DST".into()];
        cfg.movable_region_x = Some([10.0, 20.0]);
        cfg.movable_region_y = Some([-8.3, -2.0]);
        cfg.edge_comfort_ic_mm = 1.35;
        cfg.edge_comfort_weight = 18.0;
        cfg.hole_comfort_mm = 1.20;
        cfg.hole_comfort_weight = 16.0;
        cfg.num_starts = 6;
        cfg.sa_steps = 8000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        let mut best: Option<(ScoreBreakdown, Vec<(Pt, f64)>, Vec<Vec<Option<usize>>>)> = None;
        for s in 0..ctx.cfg.num_starts {
            let res = ctx.run_sa_chain(s);
            if best.as_ref().map(|b| res.0.total < b.0.total).unwrap_or(true) {
                best = Some(res);
            }
        }
        let (_sc, ps, _sw) = best.unwrap();
        assert!(ctx.all_legal(&ps));
        let audit = ctx.audit_placement(&ps);
        assert!(
            audit.min_ic_edge_mm >= 1.10 && ps[0].0.y > -6.3,
            "expected D1 moved off top edge (y={:.2}, min_ic_edge={:.2}mm)",
            ps[0].0.y,
            audit.min_ic_edge_mm
        );
    }

    #[test]
    fn test_v5_inline_series_resistor_reduces_detour() {
        let nets = ["SIG_SRC", "SIG_DST"]
            .iter()
            .enumerate()
            .map(|(i, n)| make_synth_net(i, n))
            .collect();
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
        let r_pos = Pt::new(15.0, 6.5); // far off the direct (6,0)->(24,0) axis
        let fp_res = FootprintInfo {
            ref_name: "R99".to_string(),
            fp_id: "R_0402".to_string(),
            pos: r_pos,
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.9, y0: -0.45, x1: 0.9, y1: 0.45 },
            courtyard_prims: Vec::new(),
            pads: vec![
                make_pad("1", -0.5, 0.0, r_pos, "SIG_SRC"),
                make_pad("2", 0.5, 0.0, r_pos, "SIG_DST"),
            ],
        };
        let fp_anchor = |ref_name: &str, x: f64, y: f64, net: &str| FootprintInfo {
            ref_name: ref_name.to_string(),
            fp_id: "Anchor".to_string(),
            pos: Pt::new(x, y),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 },
            courtyard_prims: Vec::new(),
            pads: vec![make_pad("1", 0.0, 0.0, Pt::new(x, y), net)],
        };
        let fps = vec![
            fp_res,
            fp_anchor("U_SRC", 6.0, 0.0, "SIG_SRC"),
            fp_anchor("U_DST", 24.0, 0.0, "SIG_DST"),
        ];
        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["R99".into()];
        cfg.locked_refs = vec!["U_SRC".into(), "U_DST".into()];
        cfg.movable_region_x = Some([8.0, 22.0]);
        cfg.movable_region_y = Some([-8.0, 8.0]);
        cfg.auto_circuit_rules = true;
        cfg.inline_weight = 6.0;
        cfg.num_starts = 4;
        cfg.sa_steps = 8000;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, fps, cfg, &[], &[]);
        assert_eq!(ctx.resolved_inline.len(), 1, "expected R_SER inline rule discovered");
        let (_, ps, _) = ctx.run_sa_chain(0);
        let audit = ctx.audit_placement(&ps);
        assert!(
            audit.inline_resistors[0].detour_mm < 0.80,
            "expected R_SER inline detour < 0.80mm, got {:.2}mm",
            audit.inline_resistors[0].detour_mm
        );
    }

    #[test]
    fn test_parse_real_courtyard_primitives() {
        let pcb = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../probepen_ai.kicad_pcb"));
        if !pcb.is_file() {
            return;
        }
        let fps = parse_footprints_from_kicad_pcb(pcb).expect("parse footprints");
        let by_ref = |r: &str| fps.iter().find(|f| f.ref_name == r).expect(r);
        let prim_area = |f: &FootprintInfo| -> f64 {
            f.courtyard_prims
                .iter()
                .map(|p| match *p {
                    CourtyardPrim::Rect { x0, y0, x1, y1 } => (x1 - x0) * (y1 - y0),
                    CourtyardPrim::Circle { r, .. } => std::f64::consts::PI * r * r,
                })
                .sum()
        };

        let h2 = by_ref("H2");
        assert_eq!(h2.courtyard_prims.len(), 1);
        match h2.courtyard_prims[0] {
            CourtyardPrim::Circle { cx, cy, r } => {
                assert!(cx.abs() < 1e-4 && cy.abs() < 1e-4 && (r - 2.45).abs() < 1e-3);
            }
            other => panic!("expected H2 circle, got {other:?}"),
        }

        let tp = by_ref("TP_AGND");
        assert_eq!(tp.courtyard_prims.len(), 1);
        match tp.courtyard_prims[0] {
            CourtyardPrim::Circle { cx, cy, r } => {
                assert!(cx.abs() < 1e-4 && cy.abs() < 1e-4 && (r - 1.0).abs() < 1e-3);
            }
            other => panic!("expected TP_AGND circle, got {other:?}"),
        }

        let u2 = by_ref("U2");
        assert_eq!(u2.courtyard_prims.len(), 5, "expected U2 5 slabs, got {:?}", u2.courtyard_prims);
        assert!((prim_area(u2) - 91.53).abs() < 0.25, "U2 area={:.2}", prim_area(u2));

        let j3 = by_ref("J3");
        assert_eq!(j3.courtyard_prims.len(), 5, "expected J3 5 slabs, got {:?}", j3.courtyard_prims);
        assert!((prim_area(j3) - 57.57).abs() < 0.25, "J3 area={:.2}", prim_area(j3));

        let q1 = by_ref("Q1");
        assert_eq!(q1.courtyard_prims.len(), 7, "expected Q1 7 slabs, got {:?}", q1.courtyard_prims);
        assert!((prim_area(q1) - 9.54).abs() < 0.25, "Q1 area={:.2}", prim_area(q1));
    }

    #[test]
    fn test_circular_and_notched_keepout_legality() {
        let nets = vec![make_synth_net(0, "SIG")];
        let make_pad = |pos: Pt, net: &str| LocalPad {
            pad_num: "1".to_string(),
            lx: 0.0,
            ly: 0.0,
            orig_center: pos,
            w: 0.4,
            h: 0.4,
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
        let fp_hole = FootprintInfo {
            ref_name: "H_CIRC".to_string(),
            fp_id: "MountingHole".to_string(),
            pos: Pt::new(10.0, 0.0),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -2.45, y0: -2.45, x1: 2.45, y1: 2.45 },
            courtyard_prims: vec![CourtyardPrim::Circle { cx: 0.0, cy: 0.0, r: 2.45 }],
            pads: vec![],
        };
        // Cruciform / notched IC at (22, 0): leaves corners |x-22|>1.5 && |y|>1.5 open
        let fp_cross = FootprintInfo {
            ref_name: "U_CROSS".to_string(),
            fp_id: "Cross".to_string(),
            pos: Pt::new(22.0, 0.0),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -3.0, y0: -3.0, x1: 3.0, y1: 3.0 },
            courtyard_prims: vec![
                CourtyardPrim::Rect { x0: -1.5, y0: -3.0, x1: 1.5, y1: -1.5 },
                CourtyardPrim::Rect { x0: -3.0, y0: -1.5, x1: 3.0, y1: 1.5 },
                CourtyardPrim::Rect { x0: -1.5, y0: 1.5, x1: 1.5, y1: 3.0 },
            ],
            pads: vec![make_pad(Pt::new(22.0, 0.0), "SIG")],
        };
        let fp_p = FootprintInfo {
            ref_name: "C_PROBE".to_string(),
            fp_id: "C_0402".to_string(),
            pos: Pt::new(5.0, 0.0),
            rot_deg: 0.0,
            side: 0,
            courtyard_local: BBox { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 },
            courtyard_prims: vec![CourtyardPrim::Rect { x0: -0.4, y0: -0.4, x1: 0.4, y1: 0.4 }],
            pads: vec![make_pad(Pt::new(5.0, 0.0), "SIG")],
        };

        let board = make_synth_board(nets);
        let mut cfg = PlaceConfig::default();
        cfg.movable_refs = vec!["C_PROBE".into()];
        cfg.locked_refs = vec!["H_CIRC".into(), "U_CROSS".into()];
        cfg.courtyard_margin_mm = 0.16;
        cfg.edge_margin_mm = 0.0;
        cfg.route_top_k = 0;

        let ctx = PlacerContext::new(board, vec![fp_hole, fp_cross, fp_p], cfg, &[], &[]);
        let poses = ctx.initial_poses();

        // At 45 deg from H_CIRC (10,0): dx=dy=2.25 => rect corner at (11.85, -1.85) has d = sqrt(1.85^2+1.85^2) = 2.616 > 2.45 + 0.16 (2.61)
        // Inside the old [-2.53, +2.53] square keepout, yet legally outside the circle!
        assert!(
            ctx.is_legal_at(&poses, 2, Pt::new(12.25, -2.25), 0.0),
            "expected 45-deg corner outside circle r+margin to be legal"
        );
        // Slightly closer: dx=dy=2.10 => corner at (11.70, -1.70) has d = 2.404 < 2.61 => illegal
        assert!(
            !ctx.is_legal_at(&poses, 2, Pt::new(12.10, -2.10), 0.0),
            "expected corner inside circle r+margin to be illegal"
        );

        // Tucked into notched corner of U_CROSS at (24.20, -2.20): rect [23.80..24.60] x [-2.60..-1.80]
        // Inside U_CROSS AABB [19..25]x[-3..3], yet clear of all 3 slabs by >= 0.30 mm (> 0.16)!
        assert!(
            ctx.is_legal_at(&poses, 2, Pt::new(24.20, -2.20), 0.0),
            "expected passive tucked into notched corner of U_CROSS to be legal"
        );
        // Overlapping U_CROSS top slab [20.5..23.5] x [-3.0..-1.5]
        assert!(
            !ctx.is_legal_at(&poses, 2, Pt::new(22.0, -2.20), 0.0),
            "expected passive overlapping U_CROSS slab to be illegal"
        );
    }
}
