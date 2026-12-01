use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

use cudarc::driver::{
    CudaContext, CudaFunction, CudaModule, CudaSlice, CudaStream, DeviceRepr, LaunchConfig,
    PushKernelArg, ValidAsZeroBits,
};
use cudarc::nvrtc::Ptx;
use rayon::prelude::*;

use crate::clusters::NetTask;
use crate::grid::{
    lidx, wx, wy, FLG_IN_SMD_PAD, FLG_NO_TRACK, FLG_NO_VIA, GH, GW, NCELLS, RES,
    TOTAL_CELLS, RoutingGrid,
};
use crate::model::{BoardModel, NetRole, LAYER_F};
use crate::plan::RoutingPlan;
use crate::solver::{allowed_layers_for_net, cluster_anchor_cells};

const PTX_SRC: &str = include_str!(concat!(env!("OUT_DIR"), "/rroute_kernels.ptx"));

static GPU_ENABLED: AtomicBool = AtomicBool::new(true);
static GPU_ENGINE: OnceLock<Option<Arc<GpuEngine>>> = OnceLock::new();

pub fn set_enabled(en: bool) {
    GPU_ENABLED.store(en, Ordering::SeqCst);
}

pub fn is_enabled() -> bool {
    GPU_ENABLED.load(Ordering::SeqCst)
}

pub fn global() -> Option<Arc<GpuEngine>> {
    if !is_enabled() {
        return None;
    }
    GPU_ENGINE
        .get_or_init(|| match GpuEngine::new() {
            Ok(eng) => {
                eprintln!("[rroute-gpu] active on {}", eng.device_name);
                Some(Arc::new(eng))
            }
            Err(e) => {
                eprintln!("[rroute-gpu] unavailable ({e}); using CPU fallback");
                None
            }
        })
        .clone()
}

pub fn try_edt_2d(occ: &[u8], w: usize, h: usize) -> Option<Vec<u32>> {
    if w * h < 40_000 {
        return None;
    }
    let eng = global()?;
    eng.edt_2d_gpu(occ, w, h).ok()
}

pub fn try_morph_open_and_ccl(
    blocked: &[u8],
    w: usize,
    h: usize,
    erode_r2: u32,
) -> Option<(Vec<i32>, usize)> {
    if w * h < 40_000 {
        return None;
    }
    let eng = global()?;
    eng.morph_open_and_ccl_gpu(blocked, w, h, erode_r2).ok()
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuTask {
    pub box_offset: u64,
    pub q_offset: u64,
    pub path_offset: u64,
    pub net_id: u32,
    pub q_cap: u32,
    pub max_path_len: u32,
    pub src_x: u16,
    pub src_y: u16,
    pub dst_x: u16,
    pub dst_y: u16,
    pub bx0: u16,
    pub by0: u16,
    pub bx1: u16,
    pub by1: u16,
    pub src_orig_owner: u16,
    pub dst_orig_owner: u16,
    pub src_layer_mask: u8,
    pub dst_layer_mask: u8,
    pub net_layer_mask: u8,
    pub _pad1: u8,
    pub req_static_um: u32,
}

unsafe impl DeviceRepr for GpuTask {}
unsafe impl ValidAsZeroBits for GpuTask {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPortfolioParams {
    pub via_cost: u32,
    pub in1_extra: u32,
    pub in2_extra: u32,
    pub jitter_seed: u32,
}

unsafe impl DeviceRepr for GpuPortfolioParams {}
unsafe impl ValidAsZeroBits for GpuPortfolioParams {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuRubberVertex {
    pub x: f32,
    pub y: f32,
    pub half_w: f32,
    pub req_obs_mm: f32,
    pub net_id: u32,
    pub layer: u32,
    pub prev_idx: i32,
    pub next_idx: i32,
    pub pinned: u32,
    pub _pad: u32,
}

unsafe impl DeviceRepr for GpuRubberVertex {}
unsafe impl ValidAsZeroBits for GpuRubberVertex {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuDrawSeg {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub hw: f32,
    pub layer: u32,
    pub color: u32,
    pub _pad: u32,
}

unsafe impl DeviceRepr for GpuDrawSeg {}
unsafe impl ValidAsZeroBits for GpuDrawSeg {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuDrawCircle {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub r: f32,
    pub layer_mask: u32,
    pub color: u32,
    pub is_hole: u32,
}

unsafe impl DeviceRepr for GpuDrawCircle {}
unsafe impl ValidAsZeroBits for GpuDrawCircle {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuDrawPad {
    pub cx: f32,
    pub cy: f32,
    pub ux: f32,
    pub uy: f32,
    pub hx: f32,
    pub hy: f32,
    pub cr: f32,
    pub layer: u32,
    pub color: u32,
    pub _pad: u32,
}

unsafe impl DeviceRepr for GpuDrawPad {}
unsafe impl ValidAsZeroBits for GpuDrawPad {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuDrawArc {
    pub cx: f32,
    pub cy: f32,
    pub r: f32,
    pub hw: f32,
    pub a0: f32,
    pub a1: f32,
    pub layer: u32,
    pub color: u32,
}

unsafe impl DeviceRepr for GpuDrawArc {}
unsafe impl ValidAsZeroBits for GpuDrawArc {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuObsCapsule {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub base_r: f32,
    pub min_hole_r: f32,
    pub net_id: u32,
    pub flags: u32,
}

unsafe impl DeviceRepr for GpuObsCapsule {}
unsafe impl ValidAsZeroBits for GpuObsCapsule {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuObsPadMeta {
    pub v_start: u32,
    pub v_count: u32,
    pub net_id: u32,
    pub flags: u32,
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub pad_clr: f32,
    pub _pad: f32,
}

unsafe impl DeviceRepr for GpuObsPadMeta {}
unsafe impl ValidAsZeroBits for GpuObsPadMeta {}

pub struct GpuPourLayerUpload {
    pub d_caps: CudaSlice<GpuObsCapsule>,
    pub n_caps: u32,
    pub d_pads: CudaSlice<GpuObsPadMeta>,
    pub d_pad_verts: CudaSlice<f32>,
    pub n_pads: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuStaticDist {
    pub d1: f32,
    pub d2: f32,
    pub net1: u16,
    pub net2: u16,
}

unsafe impl DeviceRepr for GpuStaticDist {}
unsafe impl ValidAsZeroBits for GpuStaticDist {}

pub const PT_MAX_FP: usize = 256;
pub const PT_MAX_NETS: usize = 128;
pub const PT_MAX_SWAPS: usize = 64;
#[allow(dead_code)]
pub const PT_MAX_NETPINS: usize = 24;
pub const PT_THREADS: u32 = 128;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerParams {
    pub n_fps: u32,
    pub n_mov: u32,
    pub n_nets: u32,
    pub n_static_pins: u32,
    pub n_doms: u32,
    pub n_swaps: u32,
    pub n_holes: u32,
    pub n_pre_segs: u32,
    pub n_barriers: u32,
    pub n_max_dist: u32,
    pub n_pads: u32,
    pub n_replicas: u32,
    pub steps_per_epoch: u32,
    pub epoch_id: u32,
    pub total_epochs: u32,
    pub grid_w: u32,
    pub grid_h: u32,
    pub grid_x0: f32,
    pub grid_y0: f32,
    pub grid_res: f32,
    pub courtyard_margin: f32,
    pub edge_margin: f32,
    pub hole_margin: f32,
    pub diff_clearance: f32,
    pub auto_ground_domain: u32,
    pub has_agnd_sdf: u32,
    pub seed_lo: u32,
    pub seed_hi: u32,
    pub cong_x0: f32,
    pub cong_y0: f32,
    pub cong_inv_dx: f32,
    pub cong_inv_dy: f32,
    pub soft_epochs: u32,
    pub ov_weight: f32,
    pub pseg_weight: f32,
    pub pseg_x0: f32,
    pub pseg_y0: f32,
    pub pseg_x1: f32,
    pub pseg_y1: f32,
    pub n_sym_pairs: u32,
    pub n_axial: u32,
    pub n_inline: u32,
    pub n_dyn_corridors: u32,
    pub edge_comfort_ic: f32,
    pub edge_comfort_passive: f32,
    pub edge_comfort_weight: f32,
    pub hole_comfort: f32,
    pub hole_comfort_weight: f32,
    pub n_crtyd_prims: u32,
}

unsafe impl DeviceRepr for GpuPlacerParams {}
unsafe impl ValidAsZeroBits for GpuPlacerParams {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerCrtydPrim {
    pub a: f32,
    pub b: f32,
    pub c: f32,
    pub d: f32,
    pub kind: u32, // 0 = Rect(x0,y0,x1,y1), 1 = Circle(cx,cy,r,0)
}

unsafe impl DeviceRepr for GpuPlacerCrtydPrim {}
unsafe impl ValidAsZeroBits for GpuPlacerCrtydPrim {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerFp {
    pub cr_x0: f32,
    pub cr_y0: f32,
    pub cr_x1: f32,
    pub cr_y1: f32,
    pub ib_x0: f32,
    pub ib_y0: f32,
    pub ib_x1: f32,
    pub ib_y1: f32,
    pub reg_x0: f32,
    pub reg_y0: f32,
    pub reg_x1: f32,
    pub reg_y1: f32,
    pub cos_r: [f32; 4],
    pub sin_r: [f32; 4],
    pub rail_min: f32,
    pub rail_max: f32,
    pub rail_fixed: f32,
    pub rail_axis: i32,
    pub pad_start: u32,
    pub pad_count: u32,
    pub compat_id: u32,
    pub side: u8,
    pub is_movable: u8,
    pub ground_dom: u8,
    pub allowed_rot_mask: u8,
    pub has_inner_body: u8,
    pub has_region_box: u8,
    pub _p0: u8,
    pub _p1: u8,
    pub adj_fp: [i16; 4],
    pub sym_axis_y: f32,
    pub sym_partner: i32,
    pub sym_rot_map: [u8; 4],
    pub crtyd_start: u32,
    pub crtyd_count: u32,
}

unsafe impl DeviceRepr for GpuPlacerFp {}
unsafe impl ValidAsZeroBits for GpuPlacerFp {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerPad {
    pub lx: f32,
    pub ly: f32,
    pub radius: f32,
    pub net_id: i32,
    pub is_npth: u8,
    pub is_fcu: u8,
    pub _p0: u8,
    pub _p1: u8,
}

unsafe impl DeviceRepr for GpuPlacerPad {}
unsafe impl ValidAsZeroBits for GpuPlacerPad {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerNet {
    pub weight: f32,
    pub net_id: i32,
    pub static_start: u32,
    pub static_len: u32,
    pub dom_id: i32,
    pub swap_sym: i32,
    pub is_in2_rail: u8,
    pub _p0: u8,
    pub _p1: u8,
    pub _p2: u8,
}

unsafe impl DeviceRepr for GpuPlacerNet {}
unsafe impl ValidAsZeroBits for GpuPlacerNet {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerPin {
    pub lx: f32,
    pub ly: f32,
    pub fp_idx: u32,
    pub is_fcu: u8,
    pub has_inner_body: u8,
    pub _p0: u8,
    pub _p1: u8,
}

unsafe impl DeviceRepr for GpuPlacerPin {}
unsafe impl ValidAsZeroBits for GpuPlacerPin {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerDomain {
    pub slot_start: u32,
    pub slot_count: u32,
    pub net_start: u32,
    pub net_count: u32,
}

unsafe impl DeviceRepr for GpuPlacerDomain {}
unsafe impl ValidAsZeroBits for GpuPlacerDomain {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerSwapSlot {
    pub lx: f32,
    pub ly: f32,
    pub fp_idx: u32,
    pub is_fcu: u8,
    pub has_inner_body: u8,
    pub _p0: u8,
    pub _p1: u8,
}

unsafe impl DeviceRepr for GpuPlacerSwapSlot {}
unsafe impl ValidAsZeroBits for GpuPlacerSwapSlot {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerHole {
    pub ax: f32,
    pub ay: f32,
    pub bx: f32,
    pub by: f32,
    pub r: f32,
    pub owner_fp: i32,
}

unsafe impl DeviceRepr for GpuPlacerHole {}
unsafe impl ValidAsZeroBits for GpuPlacerHole {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerPreSeg {
    pub ax: f32,
    pub ay: f32,
    pub bx: f32,
    pub by: f32,
    pub half_w: f32,
    pub net_id: i32,
}

unsafe impl DeviceRepr for GpuPlacerPreSeg {}
unsafe impl ValidAsZeroBits for GpuPlacerPreSeg {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerBarrier {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub penalty: f32,
    pub n_exempt: u32,
    pub exempt: [i32; 10],
}

unsafe impl DeviceRepr for GpuPlacerBarrier {}
unsafe impl ValidAsZeroBits for GpuPlacerBarrier {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerMaxDist {
    pub fp_a: u32,
    pub fp_b: u32,
    pub lx_a: f32,
    pub ly_a: f32,
    pub lx_b: f32,
    pub ly_b: f32,
    pub max_mm: f32,
    pub weight: f32,
}

unsafe impl DeviceRepr for GpuPlacerMaxDist {}
unsafe impl ValidAsZeroBits for GpuPlacerMaxDist {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerSymPair {
    pub fp_a: u32,
    pub fp_b: u32,
    pub axis_y: f32,
    pub weight: f32,
    pub is_2pin_a: u32,
}

unsafe impl DeviceRepr for GpuPlacerSymPair {}
unsafe impl ValidAsZeroBits for GpuPlacerSymPair {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerAxial {
    pub fp_passive: u32,
    pub fp_ic: u32,
    pub p_lx: f32,
    pub p_ly: f32,
    pub opp_lx: f32,
    pub opp_ly: f32,
    pub ic_lx: f32,
    pub ic_ly: f32,
    pub lnx: f32,
    pub lny: f32,
    pub max_range_mm: f32,
    pub weight: f32,
    pub max_along_mm: f32,
}

unsafe impl DeviceRepr for GpuPlacerAxial {}
unsafe impl ValidAsZeroBits for GpuPlacerAxial {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerInline {
    pub fp_res: u32,
    pub fp_src: u32,
    pub fp_dst: u32,
    pub weight: f32,
    pub src_lx: f32,
    pub src_ly: f32,
    pub dst_lx: f32,
    pub dst_ly: f32,
}

unsafe impl DeviceRepr for GpuPlacerInline {}
unsafe impl ValidAsZeroBits for GpuPlacerInline {}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GpuPlacerDynCorridor {
    pub fp_mid: u32,
    pub net_a: i32,
    pub net_b: i32,
    pub sx: f32,
    pub sy: f32,
    pub tx: f32,
    pub ty: f32,
    pub half_clear: f32,
    pub weight: f32,
}

unsafe impl DeviceRepr for GpuPlacerDynCorridor {}
unsafe impl ValidAsZeroBits for GpuPlacerDynCorridor {}

pub struct GpuPlacerInput {
    pub params: GpuPlacerParams,
    pub fps: Vec<GpuPlacerFp>,
    pub mov_indices: Vec<u32>,
    pub mov_cluster_nb: Vec<i32>,
    pub mov_cluster_cnt: Vec<u8>,
    pub pads: Vec<GpuPlacerPad>,
    pub crtyd_prims: Vec<GpuPlacerCrtydPrim>,
    pub nets: Vec<GpuPlacerNet>,
    pub static_pins: Vec<GpuPlacerPin>,
    pub doms: Vec<GpuPlacerDomain>,
    pub swap_slots_meta: Vec<GpuPlacerSwapSlot>,
    pub swap_allowed_masks: Vec<u64>,
    pub swap_net_mov_fp: Vec<i32>,
    pub holes: Vec<GpuPlacerHole>,
    pub pre_segs: Vec<GpuPlacerPreSeg>,
    pub barriers: Vec<GpuPlacerBarrier>,
    pub max_dists: Vec<GpuPlacerMaxDist>,
    pub sym_pairs: Vec<GpuPlacerSymPair>,
    pub axial_rules: Vec<GpuPlacerAxial>,
    pub inline_rules: Vec<GpuPlacerInline>,
    pub dyn_corridors: Vec<GpuPlacerDynCorridor>,
    pub edge_sdf: Vec<f32>,
    pub agnd_sdf: Vec<f32>,
    pub keepout_mask: Vec<u8>,
    pub init_px: Vec<f32>,
    pub init_py: Vec<f32>,
    pub init_prot: Vec<u8>,
    pub init_swaps: Vec<i16>,
    pub init_rng: Vec<u64>,
}

#[derive(Debug, Clone)]
pub struct GpuPlacerReplicaOut {
    pub px: Vec<f32>,
    pub py: Vec<f32>,
    pub prot: Vec<u8>,
    pub swaps: Vec<i16>,
    pub best_cost: f32,
}

#[derive(Debug, Clone)]
pub struct PinSwapEval {
    pub candidate_id: usize,
    pub label: String,
    pub unrouted: usize,
    pub overlap_cells: usize,
    pub total_cost: u64,
}

struct GpuScratch {
    d_occ: CudaSlice<u8>,
    d_seed_a: CudaSlice<u32>,
    d_seed_b: CudaSlice<u32>,
    d_dist_sq: CudaSlice<u32>,
    d_core: CudaSlice<u8>,
    d_opened: CudaSlice<u8>,
    d_parent: CudaSlice<u32>,
    d_changed: CudaSlice<u32>,
}

pub struct GpuEngine {
    #[allow(dead_code)]
    pub ctx: Arc<CudaContext>,
    pub stream: Arc<CudaStream>,
    #[allow(dead_code)]
    pub module: Arc<CudaModule>,
    pub device_name: String,
    f_jfa_init: CudaFunction,
    f_jfa_step: CudaFunction,
    f_jfa_finalize: CudaFunction,
    f_jfa_finalize_seed: CudaFunction,
    f_thresh_erode: CudaFunction,
    f_thresh_dilate: CudaFunction,
    f_ccl_init: CudaFunction,
    f_ccl_hook: CudaFunction,
    f_ccl_compress: CudaFunction,
    f_vor_init: CudaFunction,
    f_vor_step: CudaFunction,
    f_grow_rails: CudaFunction,
    f_rubber_step: CudaFunction,
    f_raster_panel: CudaFunction,
    f_wavefront: CudaFunction,
    f_pf_clear: CudaFunction,
    f_pf_accum: CudaFunction,
    f_pf_update: CudaFunction,
    f_pour_merge_hi: CudaFunction,
    f_pour_raster_caps: CudaFunction,
    f_pour_raster_pads: CudaFunction,
    f_ex_occ_set: CudaFunction,
    f_ex_hist: CudaFunction,
    f_ex_base_cong: CudaFunction,
    f_ex_track_cong: CudaFunction,
    f_ex_via_cong: CudaFunction,
    f_ex_static_track: CudaFunction,
    f_ex_static_via: CudaFunction,
    f_placer_pt_sa: CudaFunction,
    scratch: Mutex<GpuScratch>,
}

impl GpuEngine {
    pub fn new() -> Result<Self, String> {
        let ctx = CudaContext::new(0).map_err(|e| format!("CudaContext::new(0): {:?}", e))?;
        let device_name = ctx.name().unwrap_or_else(|_| "CUDA GPU".to_string());
        let stream = ctx.default_stream();
        let module = ctx
            .load_module(Ptx::from_src(PTX_SRC))
            .map_err(|e| format!("load_module PTX: {:?}", e))?;

        let load = |name: &str| -> Result<CudaFunction, String> {
            module
                .load_function(name)
                .map_err(|e| format!("load_function({name}): {:?}", e))
        };

        let scratch = GpuScratch {
            d_occ: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_seed_a: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_seed_b: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_dist_sq: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_core: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_opened: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_parent: stream.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            d_changed: stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?,
        };

        Ok(Self {
            f_jfa_init: load("jfa_init")?,
            f_jfa_step: load("jfa_step")?,
            f_jfa_finalize: load("jfa_finalize")?,
            f_jfa_finalize_seed: load("jfa_finalize_with_seed")?,
            f_thresh_erode: load("thresh_erode_core")?,
            f_thresh_dilate: load("thresh_dilate_open")?,
            f_ccl_init: load("ccl_init")?,
            f_ccl_hook: load("ccl_hook")?,
            f_ccl_compress: load("ccl_compress")?,
            f_vor_init: load("voronoi_jfa_init")?,
            f_vor_step: load("voronoi_jfa_step")?,
            f_grow_rails: load("grow_power_rail_mask")?,
            f_rubber_step: load("rubberband_relax_step")?,
            f_raster_panel: load("raster_board_panel")?,
            f_wavefront: load("wavefront_route_batch")?,
            f_pf_clear: load("pathfinder_clear_occ")?,
            f_pf_accum: load("pathfinder_accumulate_occ")?,
            f_pf_update: load("pathfinder_update_costs")?,
            f_pour_merge_hi: load("pour_merge_hi_edt")?,
            f_pour_raster_caps: load("pour_raster_capsules")?,
            f_pour_raster_pads: load("pour_raster_pads")?,
            f_ex_occ_set: load("exact_occ_set_words")?,
            f_ex_hist: load("exact_hist_apply_deltas")?,
            f_ex_base_cong: load("exact_precompute_base_cong")?,
            f_ex_track_cong: load("exact_max_filter_tracks")?,
            f_ex_via_cong: load("exact_max_filter_via")?,
            f_ex_static_track: load("exact_precompute_static_fast_track")?,
            f_ex_static_via: load("exact_precompute_static_fast_via")?,
            f_placer_pt_sa: load("placer_pt_sa_epoch")?,
            ctx,
            stream,
            module,
            device_name,
            scratch: Mutex::new(scratch),
        })
    }

    fn run_jfa2_in_scratch(
        &self,
        sc: &mut GpuScratch,
        occ_is_core: bool,
        w: usize,
        h: usize,
    ) -> Result<(), String> {
        let wu = w as u32;
        let hu = h as u32;
        let layers = 1u32;
        let cfg2d = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), 1),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };

        {
            let inp_occ = if occ_is_core { &sc.d_core } else { &sc.d_occ };
            unsafe {
                self.stream
                    .launch_builder(&self.f_jfa_init)
                    .arg(inp_occ)
                    .arg(&mut sc.d_seed_a)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&layers)
                    .launch(cfg2d)
                    .map_err(|e| format!("jfa_init: {:?}", e))?;
            }
        }

        let mut steps = vec![1i32];
        let mut s = w.max(h).next_power_of_two() as i32 / 2;
        while s >= 1 {
            steps.push(s);
            s /= 2;
        }
        steps.extend([16, 8, 4, 2, 1, 2, 1]);

        let mut ping = true;
        for step in steps {
            let (inp, outp) = if ping {
                (&sc.d_seed_a, &mut sc.d_seed_b)
            } else {
                (&sc.d_seed_b, &mut sc.d_seed_a)
            };
            unsafe {
                self.stream
                    .launch_builder(&self.f_jfa_step)
                    .arg(inp)
                    .arg(outp)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&layers)
                    .arg(&step)
                    .launch(cfg2d)
                    .map_err(|e| format!("jfa_step: {:?}", e))?;
            }
            ping = !ping;
        }

        let final_seed = if ping { &sc.d_seed_a } else { &sc.d_seed_b };
        unsafe {
            self.stream
                .launch_builder(&self.f_jfa_finalize)
                .arg(final_seed)
                .arg(&mut sc.d_dist_sq)
                .arg(&wu)
                .arg(&hu)
                .arg(&layers)
                .launch(cfg2d)
                .map_err(|e| format!("jfa_finalize: {:?}", e))?;
        }
        Ok(())
    }

    pub fn edt_2d_gpu(&self, occ: &[u8], w: usize, h: usize) -> Result<Vec<u32>, String> {
        let n = w * h;
        if n > NCELLS {
            return Err(format!("grid {n} exceeds NCELLS {NCELLS}"));
        }
        let mut sc = self.scratch.lock().map_err(|_| "gpu scratch poisoned")?;
        self.stream
            .memcpy_htod(occ, &mut sc.d_occ.slice_mut(0..n))
            .map_err(|e| format!("htod occ: {:?}", e))?;
        self.run_jfa2_in_scratch(&mut sc, false, w, h)?;
        let mut out = vec![0u32; n];
        self.stream
            .memcpy_dtoh(&sc.d_dist_sq.slice(0..n), &mut out)
            .map_err(|e| format!("dtoh dist_sq: {:?}", e))?;
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        Ok(out)
    }

    fn run_morph_open_and_ccl_in_scratch(
        &self,
        sc: &mut GpuScratch,
        w: usize,
        h: usize,
        erode_r2: u32,
    ) -> Result<(Vec<i32>, usize), String> {
        let n = w * h;
        let nu = n as u32;
        let wu = w as u32;
        let hu = h as u32;
        let layers = 1u32;
        let cfg1d = LaunchConfig::for_num_elems(nu);
        let cfg2d = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), 1),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };

        // 1. JFA^2 distance to blocked -> core (erode)
        self.run_jfa2_in_scratch(sc, false, w, h)?;
        unsafe {
            self.stream
                .launch_builder(&self.f_thresh_erode)
                .arg(&sc.d_dist_sq)
                .arg(&mut sc.d_core)
                .arg(&nu)
                .arg(&erode_r2)
                .launch(cfg1d)
                .map_err(|e| format!("thresh_erode: {:?}", e))?;
        }

        // 2. JFA^2 distance to core -> opened (dilate clipped to !blocked)
        self.run_jfa2_in_scratch(sc, true, w, h)?;
        unsafe {
            self.stream
                .launch_builder(&self.f_thresh_dilate)
                .arg(&sc.d_occ)
                .arg(&sc.d_dist_sq)
                .arg(&mut sc.d_opened)
                .arg(&nu)
                .arg(&erode_r2)
                .launch(cfg1d)
                .map_err(|e| format!("thresh_dilate: {:?}", e))?;
        }

        // 3. Shiloach-Vishkin CCL in VRAM
        unsafe {
            self.stream
                .launch_builder(&self.f_ccl_init)
                .arg(&sc.d_opened)
                .arg(&mut sc.d_parent)
                .arg(&nu)
                .launch(cfg1d)
                .map_err(|e| format!("ccl_init: {:?}", e))?;
        }
        let zero = [0u32];
        let mut h_chg = [0u32];
        for _ in 0..64 {
            self.stream
                .memcpy_htod(&zero, &mut sc.d_changed)
                .map_err(|e| format!("{:?}", e))?;
            unsafe {
                self.stream
                    .launch_builder(&self.f_ccl_hook)
                    .arg(&sc.d_opened)
                    .arg(&mut sc.d_parent)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&layers)
                    .arg(&mut sc.d_changed)
                    .launch(cfg2d)
                    .map_err(|e| format!("ccl_hook: {:?}", e))?;
                self.stream
                    .launch_builder(&self.f_ccl_compress)
                    .arg(&sc.d_opened)
                    .arg(&mut sc.d_parent)
                    .arg(&nu)
                    .launch(cfg1d)
                    .map_err(|e| format!("ccl_compress: {:?}", e))?;
            }
            self.stream
                .memcpy_dtoh(&sc.d_changed, &mut h_chg)
                .map_err(|e| format!("{:?}", e))?;
            if h_chg[0] == 0 {
                break;
            }
        }

        let mut parents = vec![u32::MAX; n];
        self.stream
            .memcpy_dtoh(&sc.d_parent.slice(0..n), &mut parents)
            .map_err(|e| format!("dtoh parent: {:?}", e))?;
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;

        let mut labels = vec![-1i32; n];
        let mut root_to_id: HashMap<u32, i32> = HashMap::new();
        let mut next_id = 0i32;
        for i in 0..n {
            let p = parents[i];
            if p != u32::MAX {
                let id = *root_to_id.entry(p).or_insert_with(|| {
                    let v = next_id;
                    next_id += 1;
                    v
                });
                labels[i] = id;
            }
        }
        Ok((labels, next_id as usize))
    }

    pub fn morph_open_and_ccl_gpu(
        &self,
        blocked: &[u8],
        w: usize,
        h: usize,
        erode_r2: u32,
    ) -> Result<(Vec<i32>, usize), String> {
        let n = w * h;
        if n > NCELLS {
            return Err(format!("grid {n} exceeds NCELLS {NCELLS}"));
        }
        let mut guard = self.scratch.lock().map_err(|_| "gpu scratch poisoned")?;
        let sc = &mut *guard;
        self.stream
            .memcpy_htod(blocked, &mut sc.d_occ.slice_mut(0..n))
            .map_err(|e| format!("htod blocked: {:?}", e))?;
        self.run_morph_open_and_ccl_in_scratch(sc, w, h, erode_r2)
    }

    pub fn upload_pour_layer(
        &self,
        caps: &[GpuObsCapsule],
        pads: &[GpuObsPadMeta],
        pad_verts: &[f32],
    ) -> Result<GpuPourLayerUpload, String> {
        let d_caps = if caps.is_empty() {
            self.stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?
        } else {
            self.stream.clone_htod(caps).map_err(|e| format!("{:?}", e))?
        };
        let d_pads = if pads.is_empty() {
            self.stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?
        } else {
            self.stream.clone_htod(pads).map_err(|e| format!("{:?}", e))?
        };
        let d_pad_verts = if pad_verts.is_empty() {
            self.stream.alloc_zeros(2).map_err(|e| format!("{:?}", e))?
        } else {
            self.stream.clone_htod(pad_verts).map_err(|e| format!("{:?}", e))?
        };
        Ok(GpuPourLayerUpload {
            d_caps,
            n_caps: caps.len() as u32,
            d_pads,
            d_pad_verts,
            n_pads: pads.len() as u32,
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn pour_zone_gpu(
        &self,
        layer_gpu: &GpuPourLayerUpload,
        init_blocked: &[u8],
        hi_occ: Option<&[u8]>,
        hi_thresh: u32,
        bx0: usize,
        by0: usize,
        zw: usize,
        zh: usize,
        z_net_id: u32,
        z_flags: u32,
        z_clr: f32,
        erode_r2: u32,
    ) -> Result<(Vec<i32>, usize), String> {
        let n = zw * zh;
        if n > NCELLS {
            return Err(format!("zone grid {n} exceeds NCELLS {NCELLS}"));
        }
        let nu = n as u32;
        let bx0u = bx0 as u32;
        let by0u = by0 as u32;
        let zwu = zw as u32;
        let zhu = zh as u32;
        let cfg1d = LaunchConfig::for_num_elems(nu);

        let mut guard = self.scratch.lock().map_err(|_| "gpu scratch poisoned")?;
        let sc = &mut *guard;

        if let Some(hi) = hi_occ {
            self.stream
                .memcpy_htod(hi, &mut sc.d_occ.slice_mut(0..n))
                .map_err(|e| format!("htod hi_occ: {:?}", e))?;
            self.run_jfa2_in_scratch(sc, false, zw, zh)?;
            self.stream
                .memcpy_htod(init_blocked, &mut sc.d_occ.slice_mut(0..n))
                .map_err(|e| format!("htod init_blocked: {:?}", e))?;
            unsafe {
                self.stream
                    .launch_builder(&self.f_pour_merge_hi)
                    .arg(&sc.d_dist_sq)
                    .arg(&mut sc.d_occ)
                    .arg(&nu)
                    .arg(&hi_thresh)
                    .launch(cfg1d)
                    .map_err(|e| format!("pour_merge_hi: {:?}", e))?;
            }
        } else {
            self.stream
                .memcpy_htod(init_blocked, &mut sc.d_occ.slice_mut(0..n))
                .map_err(|e| format!("htod init_blocked: {:?}", e))?;
        }

        if layer_gpu.n_caps > 0 {
            let cfg_caps = LaunchConfig {
                grid_dim: (layer_gpu.n_caps, 1, 1),
                block_dim: (128, 1, 1),
                shared_mem_bytes: 0,
            };
            unsafe {
                self.stream
                    .launch_builder(&self.f_pour_raster_caps)
                    .arg(&layer_gpu.d_caps)
                    .arg(&layer_gpu.n_caps)
                    .arg(&mut sc.d_occ)
                    .arg(&bx0u)
                    .arg(&by0u)
                    .arg(&zwu)
                    .arg(&zhu)
                    .arg(&z_net_id)
                    .arg(&z_flags)
                    .arg(&z_clr)
                    .launch(cfg_caps)
                    .map_err(|e| format!("pour_raster_caps: {:?}", e))?;
            }
        }
        if layer_gpu.n_pads > 0 {
            let cfg_pads = LaunchConfig {
                grid_dim: (layer_gpu.n_pads, 1, 1),
                block_dim: (128, 1, 1),
                shared_mem_bytes: 0,
            };
            unsafe {
                self.stream
                    .launch_builder(&self.f_pour_raster_pads)
                    .arg(&layer_gpu.d_pads)
                    .arg(&layer_gpu.d_pad_verts)
                    .arg(&layer_gpu.n_pads)
                    .arg(&mut sc.d_occ)
                    .arg(&bx0u)
                    .arg(&by0u)
                    .arg(&zwu)
                    .arg(&zhu)
                    .arg(&z_net_id)
                    .arg(&z_flags)
                    .arg(&z_clr)
                    .launch(cfg_pads)
                    .map_err(|e| format!("pour_raster_pads: {:?}", e))?;
            }
        }

        self.run_morph_open_and_ccl_in_scratch(sc, zw, zh, erode_r2)
    }

    pub fn sweep_pin_swaps_gpu(
        &self,
        board: &BoardModel,
        grid: &RoutingGrid,
        plan: &RoutingPlan,
        tasks: &[NetTask],
        num_candidates: usize,
        pf_iters: usize,
    ) -> Result<(Vec<PinSwapEval>, f64), String> {
        let num_cands = num_candidates.clamp(1, 32);
        let t_build = Instant::now();

        // Build 4-layer static masks in SoA layout compatible with wavefront_route_batch
        let mut hard_block = vec![0u8; TOTAL_CELLS];
        let mut copper_owner = vec![0u16; TOTAL_CELLS];
        let mut dilated_owner = vec![0u16; TOTAL_CELLS];
        let mut via_ok = vec![0u8; NCELLS];

        for l in 0..4 {
            let base = l * NCELLS;
            hard_block[base..base + NCELLS]
                .par_iter_mut()
                .zip(copper_owner[base..base + NCELLS].par_iter_mut())
                .zip(dilated_owner[base..base + NCELLS].par_iter_mut())
                .enumerate()
                .for_each(|(c, ((hb, co), dl))| {
                    let li = base + c;
                    let fl = grid.flags[li];
                    if (fl & FLG_NO_TRACK) != 0
                        || (grid.edge_dist[c] as f64) < 0.38
                        || (grid.npth_dist[c] as f64) < 0.33
                    {
                        *hb = 1u8 << l;
                    }
                    let sd = grid.static_cu[li];
                    if sd.net1 != 0 {
                        if sd.d1 <= 0.01 {
                            *co = sd.net1;
                        }
                        if sd.d1 <= 0.16 {
                            *dl = sd.net1;
                        }
                    }
                });
        }
        via_ok.par_iter_mut().enumerate().for_each(|(c, vo)| {
            let fl = grid.flags[lidx(LAYER_F, c)];
            if (fl & (FLG_NO_VIA | FLG_IN_SMD_PAD)) == 0
                && (grid.edge_dist[c] as f64) >= 0.54
                && (grid.npth_dist[c] as f64) >= 0.48
                && (grid.pth_hole[c].d1 as f64 >= 0.48 || grid.pth_hole[c].net1 == 0)
            {
                *vo = 1;
            }
        });

        #[derive(Clone)]
        struct BaseTask {
            net_id: usize,
            src_x: u16,
            src_y: u16,
            dst_x: u16,
            dst_y: u16,
            src_mask: u8,
            dst_mask: u8,
            src_is_u1: bool,
            dst_is_u1: bool,
        }

        let u1_box = |x: f64, y: f64| -> bool {
            (x - board.ux).abs() <= 5.6 && (y - board.uy).abs() <= 5.6
        };

        let mut base_tasks: Vec<BaseTask> = Vec::new();
        for nt in tasks {
            let net = &board.nets[nt.net_id];
            if matches!(net.role, NetRole::GroundPlane | NetRole::UnusedNc) || nt.clusters.len() < 2 {
                continue;
            }
            let l_ok = allowed_layers_for_net(plan, net.role, nt.net_id, &net.name);
            let mut lmask = 0u8;
            for l in 0..4 {
                if l_ok[l] {
                    lmask |= 1u8 << l;
                }
            }
            let cl_cells: Vec<(usize, usize, usize, bool)> = nt
                .clusters
                .iter()
                .filter_map(|cl| {
                    let anc = cluster_anchor_cells(board, grid, nt.net_id, cl);
                    let &(l, ix, iy) = anc.first()?;
                    let is_u1 = cl
                        .pad_ids
                        .iter()
                        .any(|&pid| board.pads[pid].ref_name == "U1")
                        || u1_box(wx(ix), wy(iy));
                    Some((l, ix, iy, is_u1))
                })
                .collect();
            if cl_cells.len() < 2 {
                continue;
            }
            let anchor = cl_cells[0];
            for &other in &cl_cells[1..] {
                base_tasks.push(BaseTask {
                    net_id: nt.net_id,
                    src_x: anchor.1 as u16,
                    src_y: anchor.2 as u16,
                    dst_x: other.1 as u16,
                    dst_y: other.2 as u16,
                    src_mask: lmask & (1u8 << anchor.0),
                    dst_mask: lmask & (1u8 << other.0),
                    src_is_u1: anchor.3,
                    dst_is_u1: other.3,
                });
            }
        }
        let num_tasks = base_tasks.len();
        if num_tasks == 0 {
            return Ok((Vec::new(), 0.0));
        }

        // Discover U1 endpoint slot per net in pin_swap_groups
        let mut u1_slot_by_net: HashMap<usize, (u16, u16, u8)> = HashMap::new();
        for bt in &base_tasks {
            if bt.src_is_u1 {
                u1_slot_by_net
                    .entry(bt.net_id)
                    .or_insert((bt.src_x, bt.src_y, bt.src_mask));
            } else if bt.dst_is_u1 {
                u1_slot_by_net
                    .entry(bt.net_id)
                    .or_insert((bt.dst_x, bt.dst_y, bt.dst_mask));
            }
        }

        // Generate candidate 0 (baseline) + legal group swap permutations
        let mut swap_maps: Vec<(String, HashMap<usize, (u16, u16, u8, u16)>)> = Vec::new();
        swap_maps.push(("baseline".to_string(), HashMap::new()));
        for grp in &plan.pin_swap_groups {
            let valid: Vec<usize> = grp
                .net_ids
                .iter()
                .copied()
                .filter(|nid| u1_slot_by_net.contains_key(nid))
                .collect();
            for i in 0..valid.len() {
                for j in (i + 1)..valid.len() {
                    if swap_maps.len() >= num_cands {
                        break;
                    }
                    let na = valid[i];
                    let nb = valid[j];
                    let (ax, ay, am) = u1_slot_by_net[&na];
                    let (bx, by, bm) = u1_slot_by_net[&nb];
                    let mut m = HashMap::new();
                    m.insert(na, (bx, by, bm, (nb + 1) as u16));
                    m.insert(nb, (ax, ay, am, (na + 1) as u16));
                    let lbl = format!(
                        "{}:{}<->{}",
                        grp.name,
                        board.net_name(na),
                        board.net_name(nb)
                    );
                    swap_maps.push((lbl, m));
                }
                if swap_maps.len() >= num_cands {
                    break;
                }
            }
            if swap_maps.len() >= num_cands {
                break;
            }
        }
        while swap_maps.len() < num_cands {
            let idx = swap_maps.len();
            swap_maps.push((format!("jitter_{idx}"), HashMap::new()));
        }

        let n_boards = swap_maps.len();
        let mut gpu_tasks = Vec::with_capacity(n_boards * num_tasks);
        let mut box_off = 0u64;
        let mut q_off = 0u64;
        let mut path_off = 0u64;
        let pad_cells = (4.5 / RES) as u16;

        for (_, smap) in &swap_maps {
            for bt in &base_tasks {
                let mut sx = bt.src_x;
                let mut sy = bt.src_y;
                let mut smask = bt.src_mask.max(1);
                let mut so = (bt.net_id + 1) as u16;
                let mut dx = bt.dst_x;
                let mut dy = bt.dst_y;
                let mut dmask = bt.dst_mask.max(1);
                let mut d_o = (bt.net_id + 1) as u16;
                if let Some(&(nx, ny, nm, no)) = smap.get(&bt.net_id) {
                    if bt.src_is_u1 {
                        sx = nx;
                        sy = ny;
                        smask = nm.max(1);
                        so = no;
                    } else if bt.dst_is_u1 {
                        dx = nx;
                        dy = ny;
                        dmask = nm.max(1);
                        d_o = no;
                    }
                }
                let bx0 = sx.min(dx).saturating_sub(pad_cells);
                let bx1 = (sx.max(dx) + pad_cells).min((GW - 1) as u16);
                let by0 = sy.min(dy).saturating_sub(pad_cells);
                let by1 = (sy.max(dy) + pad_cells).min((GH - 1) as u16);
                let bw = (bx1 - bx0 + 1) as u32;
                let bh = (by1 - by0 + 1) as u32;
                let box_cells = 4 * bw * bh;
                let q_cap = (box_cells / 2).max(16384).min(box_cells);
                let max_path_len = ((bw + bh) * 3).max(256);

                gpu_tasks.push(GpuTask {
                    box_offset: box_off,
                    q_offset: q_off,
                    path_offset: path_off,
                    net_id: (bt.net_id + 1) as u32,
                    q_cap,
                    max_path_len,
                    src_x: sx,
                    src_y: sy,
                    dst_x: dx,
                    dst_y: dy,
                    bx0,
                    by0,
                    bx1,
                    by1,
                    src_orig_owner: so,
                    dst_orig_owner: d_o,
                    src_layer_mask: smask,
                    dst_layer_mask: dmask,
                    net_layer_mask: 0,
                    _pad1: 0,
                    req_static_um: 0,
                });
                box_off += box_cells as u64;
                q_off += q_cap as u64;
                path_off += max_path_len as u64;
            }
        }

        let gpu_params: Vec<GpuPortfolioParams> = (0..n_boards)
            .map(|b| GpuPortfolioParams {
                via_cost: 400,
                in1_extra: 1_000_000,
                in2_extra: 180,
                jitter_seed: (b as u32) * 17 + 1,
            })
            .collect();

        let total_grid_cells = n_boards * TOTAL_CELLS;
        let est_bytes = total_grid_cells * 16
            + (box_off as usize) * 8
            + (q_off as usize) * 8
            + (path_off as usize) * 4;
        if est_bytes > 14_500_000_000 {
            return Err(format!("pin-swap sweep exceeds 14.5 GB VRAM ({est_bytes} bytes)"));
        }

        let d_tasks = self.stream.clone_htod(&gpu_tasks).map_err(|e| format!("{:?}", e))?;
        let d_hard = self.stream.clone_htod(&hard_block).map_err(|e| format!("{:?}", e))?;
        let d_dil = self.stream.clone_htod(&dilated_owner).map_err(|e| format!("{:?}", e))?;
        let d_static_d1: CudaSlice<u16> = self.stream.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let d_cop = self.stream.clone_htod(&copper_owner).map_err(|e| format!("{:?}", e))?;
        let d_via = self.stream.clone_htod(&via_ok).map_err(|e| format!("{:?}", e))?;
        let d_params = self.stream.clone_htod(&gpu_params).map_err(|e| format!("{:?}", e))?;

        let mut d_penalty: CudaSlice<u32> = self.stream.alloc_zeros(total_grid_cells).map_err(|e| format!("{:?}", e))?;
        let mut d_occ: CudaSlice<u32> = self.stream.alloc_zeros(total_grid_cells).map_err(|e| format!("{:?}", e))?;
        let mut d_hist: CudaSlice<u32> = self.stream.alloc_zeros(total_grid_cells).map_err(|e| format!("{:?}", e))?;
        let mut d_last: CudaSlice<u32> = self.stream.alloc_zeros(total_grid_cells).map_err(|e| format!("{:?}", e))?;

        let mut d_state: CudaSlice<u32> = self.stream.alloc_zeros(box_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_stamp: CudaSlice<u32> = self.stream.alloc_zeros(box_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_qa: CudaSlice<u32> = self.stream.alloc_zeros(q_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_qb: CudaSlice<u32> = self.stream.alloc_zeros(q_off as usize).map_err(|e| format!("{:?}", e))?;

        let mut d_costs: CudaSlice<u32> = self.stream.alloc_zeros(n_boards * num_tasks).map_err(|e| format!("{:?}", e))?;
        let mut d_lens: CudaSlice<u32> = self.stream.alloc_zeros(n_boards * num_tasks).map_err(|e| format!("{:?}", e))?;
        let mut d_paths: CudaSlice<u32> = self.stream.alloc_zeros(path_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_ov: CudaSlice<u32> = self.stream.alloc_zeros(n_boards).map_err(|e| format!("{:?}", e))?;
        let mut d_qov: CudaSlice<u32> = self.stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?;

        let wu = GW as u32;
        let hu = GH as u32;
        let escape_r2 = 81u32; // (0.45 / 0.05)^2
        let num_tasks_u32 = num_tasks as u32;
        let num_boards_u32 = n_boards as u32;
        let total_inst = (n_boards * num_tasks) as u32;
        let grid_total_u32 = TOTAL_CELLS as u32;
        let total_grid_u32 = total_grid_cells as u32;
        let present_mult = 150u32;
        let hist_step = 80u32;
        let zero_off = 0u32;

        let cfg_batch = LaunchConfig {
            grid_dim: (total_inst, 1, 1),
            block_dim: (256, 1, 1),
            shared_mem_bytes: 0,
        };
        let cfg_grid1d = LaunchConfig::for_num_elems(total_grid_u32);
        let cfg_accum = LaunchConfig {
            grid_dim: (num_boards_u32, 1, 1),
            block_dim: (256, 1, 1),
            shared_mem_bytes: 0,
        };

        let t_kern = Instant::now();
        for it in 0..pf_iters {
            let it_u32 = it as u32;
            unsafe {
                self.stream
                    .launch_builder(&self.f_wavefront)
                    .arg(&d_tasks)
                    .arg(&num_tasks_u32)
                    .arg(&total_inst)
                    .arg(&zero_off)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&escape_r2)
                    .arg(&d_hard)
                    .arg(&d_dil)
                    .arg(&d_static_d1)
                    .arg(&d_cop)
                    .arg(&d_via)
                    .arg(&d_penalty)
                    .arg(&d_params)
                    .arg(&mut d_state)
                    .arg(&mut d_stamp)
                    .arg(&mut d_qa)
                    .arg(&mut d_qb)
                    .arg(&it_u32)
                    .arg(&mut d_costs)
                    .arg(&mut d_lens)
                    .arg(&mut d_paths)
                    .arg(&mut d_qov)
                    .launch(cfg_batch)
                    .map_err(|e| format!("wavefront: {:?}", e))?;
            }
            if pf_iters > 1 {
                let zeros = vec![0u32; n_boards];
                self.stream.memcpy_htod(&zeros, &mut d_ov).map_err(|e| format!("{:?}", e))?;
                unsafe {
                    self.stream
                        .launch_builder(&self.f_pf_clear)
                        .arg(&mut d_occ)
                        .arg(&mut d_last)
                        .arg(&total_grid_u32)
                        .launch(cfg_grid1d)
                        .map_err(|e| format!("pf_clear: {:?}", e))?;
                    self.stream
                        .launch_builder(&self.f_pf_accum)
                        .arg(&d_tasks)
                        .arg(&num_tasks_u32)
                        .arg(&num_boards_u32)
                        .arg(&grid_total_u32)
                        .arg(&d_lens)
                        .arg(&d_paths)
                        .arg(&mut d_occ)
                        .arg(&mut d_last)
                        .launch(cfg_accum)
                        .map_err(|e| format!("pf_accum: {:?}", e))?;
                    self.stream
                        .launch_builder(&self.f_pf_update)
                        .arg(&d_occ)
                        .arg(&mut d_hist)
                        .arg(&mut d_penalty)
                        .arg(&total_grid_u32)
                        .arg(&grid_total_u32)
                        .arg(&present_mult)
                        .arg(&hist_step)
                        .arg(&mut d_ov)
                        .launch(cfg_grid1d)
                        .map_err(|e| format!("pf_update: {:?}", e))?;
                }
            }
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        let kern_ms = t_kern.elapsed().as_secs_f64() * 1000.0;

        let h_ov = self.stream.clone_dtoh(&d_ov).map_err(|e| format!("{:?}", e))?;
        let h_costs = self.stream.clone_dtoh(&d_costs).map_err(|e| format!("{:?}", e))?;
        let mut h_qov = [0u32];
        self.stream.memcpy_dtoh(&d_qov, &mut h_qov).map_err(|e| format!("{:?}", e))?;
        if h_qov[0] > 0 {
            eprintln!("[rroute-gpu] warning: sweep queue overflowed {} times", h_qov[0]);
        }

        let mut evals: Vec<PinSwapEval> = swap_maps
            .into_iter()
            .enumerate()
            .map(|(bi, (label, _))| {
                let mut unrouted = 0usize;
                let mut tot = 0u64;
                for ti in 0..num_tasks {
                    let c = h_costs[bi * num_tasks + ti];
                    if c == u32::MAX {
                        unrouted += 1;
                    } else {
                        tot += c as u64;
                    }
                }
                PinSwapEval {
                    candidate_id: bi,
                    label,
                    unrouted,
                    overlap_cells: h_ov[bi] as usize,
                    total_cost: tot,
                }
            })
            .collect();
        evals.sort_by_key(|e| (e.unrouted, e.overlap_cells, e.total_cost));
        let _ = t_build;
        Ok((evals, kern_ms))
    }

    /// 4-layer GPU JFA^2 returning `(dist_sq, nearest_seed)` across `[4 * NCELLS]`.
    pub fn edt_4layer_with_seeds_gpu(
        &self,
        occ4: &[u8],
        w: usize,
        h: usize,
    ) -> Result<(Vec<u32>, Vec<u32>), String> {
        let total = 4 * w * h;
        assert_eq!(occ4.len(), total);
        let wu = w as u32;
        let hu = h as u32;
        let layers = 4u32;
        let cfg = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), layers),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };

        let d_occ = self.stream.clone_htod(occ4).map_err(|e| format!("{:?}", e))?;
        let mut d_sa: CudaSlice<u32> = self.stream.alloc_zeros(total).map_err(|e| format!("{:?}", e))?;
        let mut d_sb: CudaSlice<u32> = self.stream.alloc_zeros(total).map_err(|e| format!("{:?}", e))?;
        let mut d_d2: CudaSlice<u32> = self.stream.alloc_zeros(total).map_err(|e| format!("{:?}", e))?;
        let mut d_seed: CudaSlice<u32> = self.stream.alloc_zeros(total).map_err(|e| format!("{:?}", e))?;

        unsafe {
            self.stream
                .launch_builder(&self.f_jfa_init)
                .arg(&d_occ)
                .arg(&mut d_sa)
                .arg(&wu)
                .arg(&hu)
                .arg(&layers)
                .launch(cfg)
                .map_err(|e| format!("jfa_init 4L: {:?}", e))?;
        }
        let mut steps = vec![1i32];
        let mut s = w.max(h).next_power_of_two() as i32 / 2;
        while s >= 1 {
            steps.push(s);
            s /= 2;
        }
        steps.extend([8, 4, 2, 1, 2, 1]);
        let mut ping = true;
        for step in steps {
            let (inp, outp) = if ping { (&d_sa, &mut d_sb) } else { (&d_sb, &mut d_sa) };
            unsafe {
                self.stream
                    .launch_builder(&self.f_jfa_step)
                    .arg(inp)
                    .arg(outp)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&layers)
                    .arg(&step)
                    .launch(cfg)
                    .map_err(|e| format!("jfa_step 4L: {:?}", e))?;
            }
            ping = !ping;
        }
        let final_seed = if ping { &d_sa } else { &d_sb };
        unsafe {
            self.stream
                .launch_builder(&self.f_jfa_finalize_seed)
                .arg(final_seed)
                .arg(&mut d_d2)
                .arg(&mut d_seed)
                .arg(&wu)
                .arg(&hu)
                .arg(&layers)
                .launch(cfg)
                .map_err(|e| format!("jfa_finalize_seed 4L: {:?}", e))?;
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        let h_d2 = self.stream.clone_dtoh(&d_d2).map_err(|e| format!("{:?}", e))?;
        let h_seed = self.stream.clone_dtoh(&d_seed).map_err(|e| format!("{:?}", e))?;
        Ok((h_d2, h_seed))
    }

    /// GPU Voronoi + SDF variable-width power rail owner computation on `In2.Cu` (`w x h`).
    pub fn grow_power_rails_gpu(
        &self,
        hard_blocked: &[u8],
        rail_seed_map: &[u8],
        req_obs_cells: &[f32],
        max_balloon_cells: &[f32],
        bisector_gap_cells: f32,
    ) -> Result<Vec<u8>, String> {
        let n = GW * GH;
        assert_eq!(hard_blocked.len(), n);
        assert_eq!(rail_seed_map.len(), n);
        let wu = GW as u32;
        let hu = GH as u32;
        let cfg2d = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), 1),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };

        // 1. Obstacle JFA^2
        let mut guard = self.scratch.lock().map_err(|_| "gpu scratch poisoned")?;
        let sc = &mut *guard;
        self.stream
            .memcpy_htod(hard_blocked, &mut sc.d_occ)
            .map_err(|e| format!("{:?}", e))?;
        self.run_jfa2_in_scratch(sc, false, GW, GH)?;

        // 2. Multi-label Voronoi JFA^2
        let d_rmap = self.stream.clone_htod(rail_seed_map).map_err(|e| format!("{:?}", e))?;
        let mut d_s1a: CudaSlice<u32> = self.stream.alloc_zeros(n).map_err(|e| format!("{:?}", e))?;
        let mut d_s2a: CudaSlice<u32> = self.stream.alloc_zeros(n).map_err(|e| format!("{:?}", e))?;
        let mut d_s1b: CudaSlice<u32> = self.stream.alloc_zeros(n).map_err(|e| format!("{:?}", e))?;
        let mut d_s2b: CudaSlice<u32> = self.stream.alloc_zeros(n).map_err(|e| format!("{:?}", e))?;
        let d_req = self.stream.clone_htod(req_obs_cells).map_err(|e| format!("{:?}", e))?;
        let d_bal = self.stream.clone_htod(max_balloon_cells).map_err(|e| format!("{:?}", e))?;
        let mut d_owner: CudaSlice<u8> = self.stream.alloc_zeros(n).map_err(|e| format!("{:?}", e))?;

        unsafe {
            self.stream
                .launch_builder(&self.f_vor_init)
                .arg(&d_rmap)
                .arg(&mut d_s1a)
                .arg(&mut d_s2a)
                .arg(&wu)
                .arg(&hu)
                .launch(cfg2d)
                .map_err(|e| format!("vor_init: {:?}", e))?;
        }
        let mut steps = vec![1i32];
        let mut s = GW.max(GH).next_power_of_two() as i32 / 2;
        while s >= 1 {
            steps.push(s);
            s /= 2;
        }
        steps.extend([8, 4, 2, 1, 2, 1]);
        let mut ping = true;
        for step in steps {
            let (i1, i2, o1, o2) = if ping {
                (&d_s1a, &d_s2a, &mut d_s1b, &mut d_s2b)
            } else {
                (&d_s1b, &d_s2b, &mut d_s1a, &mut d_s2a)
            };
            unsafe {
                self.stream
                    .launch_builder(&self.f_vor_step)
                    .arg(i1)
                    .arg(i2)
                    .arg(o1)
                    .arg(o2)
                    .arg(&wu)
                    .arg(&hu)
                    .arg(&step)
                    .launch(cfg2d)
                    .map_err(|e| format!("vor_step: {:?}", e))?;
            }
            ping = !ping;
        }
        let (fs1, fs2) = if ping { (&d_s1a, &d_s2a) } else { (&d_s1b, &d_s2b) };
        unsafe {
            self.stream
                .launch_builder(&self.f_grow_rails)
                .arg(&sc.d_occ)
                .arg(&sc.d_dist_sq)
                .arg(fs1)
                .arg(fs2)
                .arg(&d_req)
                .arg(&d_bal)
                .arg(&bisector_gap_cells)
                .arg(&mut d_owner)
                .arg(&wu)
                .arg(&hu)
                .launch(cfg2d)
                .map_err(|e| format!("grow_rails: {:?}", e))?;
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        self.stream.clone_dtoh(&d_owner).map_err(|e| format!("{:?}", e))
    }

    /// Run multi-scale GPU rubber-band relaxation over all signal polyline vertices.
    pub fn relax_polylines_gpu(
        &self,
        verts: &mut [GpuRubberVertex],
        static_obs_seeds: &[u32],
        iters: usize,
    ) -> Result<(), String> {
        if verts.is_empty() || iters == 0 {
            return Ok(());
        }
        let n = verts.len() as u32;
        let wu = GW as u32;
        let hu = GH as u32;
        let res_f = RES as f32;
        let hwy_f = crate::grid::HWY as f32;
        let mut d_va = self.stream.clone_htod(verts).map_err(|e| format!("{:?}", e))?;
        let mut d_vb = self.stream.clone_htod(verts).map_err(|e| format!("{:?}", e))?;
        let d_seeds = self.stream.clone_htod(static_obs_seeds).map_err(|e| format!("{:?}", e))?;
        let cfg = LaunchConfig::for_num_elems(n);

        let schedule = [(16i32, 10usize), (8, 10), (4, 10), (2, 10), (1, 12)];
        let mut ping = true;
        for &(stride, steps) in &schedule {
            for _ in 0..steps {
                let (inp, outp) = if ping { (&d_va, &mut d_vb) } else { (&d_vb, &mut d_va) };
                unsafe {
                    self.stream
                        .launch_builder(&self.f_rubber_step)
                        .arg(inp)
                        .arg(outp)
                        .arg(&n)
                        .arg(&d_seeds)
                        .arg(&wu)
                        .arg(&hu)
                        .arg(&res_f)
                        .arg(&hwy_f)
                        .arg(&stride)
                        .launch(cfg)
                        .map_err(|e| format!("rubber_step: {:?}", e))?;
                }
                ping = !ping;
            }
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        let final_buf = if ping { &d_va } else { &d_vb };
        let res = self.stream.clone_dtoh(final_buf).map_err(|e| format!("{:?}", e))?;
        verts.copy_from_slice(&res);
        Ok(())
    }

    /// Fast 10-iteration single-board PathFinder on GPU producing dilated `hug_cells` and
    /// tightened `(bx0, by0, bx1, by1)` corridor bounding boxes per `net_id`.
    pub fn guide_corridors_gpu(
        &self,
        board: &BoardModel,
        grid: &RoutingGrid,
        plan: &RoutingPlan,
        tasks: &[NetTask],
        via_cost: u32,
        in2_extra: u32,
        jitter_seed: u32,
    ) -> Result<(HashMap<usize, Vec<usize>>, HashMap<usize, (usize, usize, usize, usize)>, f64), String> {
        let t0 = Instant::now();
        let mut hard_block = vec![0u8; TOTAL_CELLS];
        let mut copper_owner = vec![0u16; TOTAL_CELLS];
        let mut dilated_owner = vec![0u16; TOTAL_CELLS];
        let mut static_d1_um = vec![u16::MAX; TOTAL_CELLS];
        let mut via_ok = vec![0u8; NCELLS];

        for l in 0..4 {
            let base = l * NCELLS;
            hard_block[base..base + NCELLS]
                .par_iter_mut()
                .zip(copper_owner[base..base + NCELLS].par_iter_mut())
                .zip(dilated_owner[base..base + NCELLS].par_iter_mut())
                .zip(static_d1_um[base..base + NCELLS].par_iter_mut())
                .enumerate()
                .for_each(|(c, (((hb, co), dl), sd_um))| {
                    let li = base + c;
                    let fl = grid.flags[li];
                    if (fl & FLG_NO_TRACK) != 0
                        || (grid.edge_dist[c] as f64) < 0.38
                        || (grid.npth_dist[c] as f64) < 0.33
                    {
                        *hb = 1u8 << l;
                    }
                    let sd = grid.static_cu[li];
                    if sd.net1 != 0 {
                        if sd.d1 <= 0.01 { *co = sd.net1; }
                        if sd.d1 <= 0.50 {
                            *dl = sd.net1;
                            *sd_um = ((sd.d1 as f64) * 1000.0).round().clamp(0.0, 65534.0) as u16;
                        }
                    }
                });
        }
        via_ok.par_iter_mut().enumerate().for_each(|(c, vo)| {
            let fl = grid.flags[lidx(LAYER_F, c)];
            if (fl & (FLG_NO_VIA | FLG_IN_SMD_PAD)) == 0
                && (grid.edge_dist[c] as f64) >= 0.54
                && (grid.npth_dist[c] as f64) >= 0.48
                && (grid.pth_hole[c].d1 as f64 >= 0.48 || grid.pth_hole[c].net1 == 0)
            {
                *vo = 1;
            }
        });

        let mut gpu_tasks = Vec::new();
        let mut anchor_bounds: HashMap<usize, (usize, usize, usize, usize)> = HashMap::new();
        let mut box_off = 0u64;
        let mut q_off = 0u64;
        let mut path_off = 0u64;
        let pad_cells = (5.0 / RES) as u16;
        for nt in tasks {
            let net = &board.nets[nt.net_id];
            if matches!(net.role, NetRole::GroundPlane | NetRole::UnusedNc) || nt.clusters.len() < 2 {
                continue;
            }
            let l_ok = allowed_layers_for_net(plan, net.role, nt.net_id, &net.name);
            let mut lmask = 0u8;
            for l in 0..4 {
                if l_ok[l] { lmask |= 1u8 << l; }
            }
            let extra_clr = if net.is_hv { 0.155 } else if net.is_analog { 0.018 } else { 0.0 };
            let req_um = ((net.outer_width * 0.5 + 0.072 + extra_clr) * 1000.0)
                .round()
                .clamp(1.0, 65000.0) as u32;
            let cl_cells: Vec<(usize, usize, usize)> = nt
                .clusters
                .iter()
                .filter_map(|cl| {
                    let anc = cluster_anchor_cells(board, grid, nt.net_id, cl);
                    anc.first().copied()
                })
                .collect();
            if cl_cells.len() < 2 { continue; }
            let mut ab = (GW, GH, 0usize, 0usize);
            for &(_, ax, ay) in &cl_cells {
                ab.0 = ab.0.min(ax);
                ab.1 = ab.1.min(ay);
                ab.2 = ab.2.max(ax);
                ab.3 = ab.3.max(ay);
            }
            anchor_bounds.insert(nt.net_id, ab);
            let anchor = cl_cells[0];
            for &other in &cl_cells[1..] {
                let sx = anchor.1 as u16;
                let sy = anchor.2 as u16;
                let dx = other.1 as u16;
                let dy = other.2 as u16;
                let bx0 = sx.min(dx).saturating_sub(pad_cells);
                let bx1 = (sx.max(dx) + pad_cells).min((GW - 1) as u16);
                let by0 = sy.min(dy).saturating_sub(pad_cells);
                let by1 = (sy.max(dy) + pad_cells).min((GH - 1) as u16);
                let bw = (bx1 - bx0 + 1) as u32;
                let bh = (by1 - by0 + 1) as u32;
                let box_cells = 4 * bw * bh;
                let q_cap = (box_cells / 2).max(16384).min(box_cells);
                let max_path_len = ((bw + bh) * 3).max(256);
                gpu_tasks.push(GpuTask {
                    box_offset: box_off,
                    q_offset: q_off,
                    path_offset: path_off,
                    net_id: (nt.net_id + 1) as u32,
                    q_cap,
                    max_path_len,
                    src_x: sx,
                    src_y: sy,
                    dst_x: dx,
                    dst_y: dy,
                    bx0,
                    by0,
                    bx1,
                    by1,
                    src_orig_owner: (nt.net_id + 1) as u16,
                    dst_orig_owner: (nt.net_id + 1) as u16,
                    src_layer_mask: (lmask & (1u8 << anchor.0)).max(1),
                    dst_layer_mask: (lmask & (1u8 << other.0)).max(1),
                    net_layer_mask: lmask,
                    _pad1: 0,
                    req_static_um: req_um,
                });
                box_off += box_cells as u64;
                q_off += q_cap as u64;
                path_off += max_path_len as u64;
            }
        }
        let num_tasks = gpu_tasks.len();
        if num_tasks == 0 {
            return Ok((HashMap::new(), HashMap::new(), 0.0));
        }

        let params = [GpuPortfolioParams {
            via_cost,
            in1_extra: 1_000_000,
            in2_extra,
            jitter_seed,
        }];

        let d_tasks = self.stream.clone_htod(&gpu_tasks).map_err(|e| format!("{:?}", e))?;
        let d_hard = self.stream.clone_htod(&hard_block).map_err(|e| format!("{:?}", e))?;
        let d_dil = self.stream.clone_htod(&dilated_owner).map_err(|e| format!("{:?}", e))?;
        let d_static_d1 = self.stream.clone_htod(&static_d1_um).map_err(|e| format!("{:?}", e))?;
        let d_cop = self.stream.clone_htod(&copper_owner).map_err(|e| format!("{:?}", e))?;
        let d_via = self.stream.clone_htod(&via_ok).map_err(|e| format!("{:?}", e))?;
        let d_params = self.stream.clone_htod(&params).map_err(|e| format!("{:?}", e))?;

        let mut d_penalty: CudaSlice<u32> = self.stream.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_occ: CudaSlice<u32> = self.stream.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_hist: CudaSlice<u32> = self.stream.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_last: CudaSlice<u32> = self.stream.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_state: CudaSlice<u32> = self.stream.alloc_zeros(box_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_stamp: CudaSlice<u32> = self.stream.alloc_zeros(box_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_qa: CudaSlice<u32> = self.stream.alloc_zeros(q_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_qb: CudaSlice<u32> = self.stream.alloc_zeros(q_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_costs: CudaSlice<u32> = self.stream.alloc_zeros(num_tasks).map_err(|e| format!("{:?}", e))?;
        let mut d_lens: CudaSlice<u32> = self.stream.alloc_zeros(num_tasks).map_err(|e| format!("{:?}", e))?;
        let mut d_paths: CudaSlice<u32> = self.stream.alloc_zeros(path_off as usize).map_err(|e| format!("{:?}", e))?;
        let mut d_ov: CudaSlice<u32> = self.stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?;
        let mut d_qov: CudaSlice<u32> = self.stream.alloc_zeros(1).map_err(|e| format!("{:?}", e))?;

        let wu = GW as u32;
        let hu = GH as u32;
        let escape_r2 = 81u32;
        let num_tasks_u32 = num_tasks as u32;
        let num_boards_u32 = 1u32;
        let total_u32 = TOTAL_CELLS as u32;
        let zero_off = 0u32;
        let cfg_batch = LaunchConfig {
            grid_dim: (num_tasks_u32, 1, 1),
            block_dim: (256, 1, 1),
            shared_mem_bytes: 0,
        };
        let cfg_grid = LaunchConfig::for_num_elems(total_u32);
        let cfg_acc = LaunchConfig { grid_dim: (1, 1, 1), block_dim: (256, 1, 1), shared_mem_bytes: 0 };

        for it in 0..6u32 {
            let pm = 180u32 + it * 160u32;
            let hs = 100u32 + it * 70u32;
            unsafe {
                self.stream
                    .launch_builder(&self.f_wavefront)
                    .arg(&d_tasks).arg(&num_tasks_u32).arg(&num_tasks_u32).arg(&zero_off)
                    .arg(&wu).arg(&hu).arg(&escape_r2)
                    .arg(&d_hard).arg(&d_dil).arg(&d_static_d1).arg(&d_cop).arg(&d_via)
                    .arg(&d_penalty).arg(&d_params)
                    .arg(&mut d_state).arg(&mut d_stamp).arg(&mut d_qa).arg(&mut d_qb)
                    .arg(&it).arg(&mut d_costs).arg(&mut d_lens).arg(&mut d_paths).arg(&mut d_qov)
                    .launch(cfg_batch).map_err(|e| format!("guide wf: {:?}", e))?;
                self.stream
                    .launch_builder(&self.f_pf_clear)
                    .arg(&mut d_occ).arg(&mut d_last).arg(&total_u32)
                    .launch(cfg_grid).map_err(|e| format!("{:?}", e))?;
                self.stream
                    .launch_builder(&self.f_pf_accum)
                    .arg(&d_tasks).arg(&num_tasks_u32).arg(&num_boards_u32).arg(&total_u32)
                    .arg(&d_lens).arg(&d_paths).arg(&mut d_occ).arg(&mut d_last)
                    .launch(cfg_acc).map_err(|e| format!("{:?}", e))?;
                self.stream
                    .launch_builder(&self.f_pf_update)
                    .arg(&d_occ).arg(&mut d_hist).arg(&mut d_penalty)
                    .arg(&total_u32).arg(&total_u32).arg(&pm).arg(&hs).arg(&mut d_ov)
                    .launch(cfg_grid).map_err(|e| format!("{:?}", e))?;
            }
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        let h_lens = self.stream.clone_dtoh(&d_lens).map_err(|e| format!("{:?}", e))?;
        let h_paths = self.stream.clone_dtoh(&d_paths).map_err(|e| format!("{:?}", e))?;

        let mut map: HashMap<usize, Vec<usize>> = HashMap::new();
        let mut net_bounds: HashMap<usize, (usize, usize, usize, usize, bool)> = HashMap::new();
        for (ti, gt) in gpu_tasks.iter().enumerate() {
            let nid = (gt.net_id as usize).saturating_sub(1);
            let len = h_lens[ti] as usize;
            let nb = net_bounds.entry(nid).or_insert_with(|| {
                let ab = anchor_bounds.get(&nid).copied().unwrap_or((GW, GH, 0, 0));
                (ab.0, ab.1, ab.2, ab.3, true)
            });
            if len == 0 {
                nb.4 = false;
                continue;
            }
            let entry = map.entry(nid).or_default();
            let off = gt.path_offset as usize;
            for k in 0..len {
                let c = (h_paths[off + k] as usize) % NCELLS;
                let ix = c % GW;
                let iy = c / GW;
                nb.0 = nb.0.min(ix);
                nb.1 = nb.1.min(iy);
                nb.2 = nb.2.max(ix);
                nb.3 = nb.3.max(iy);
                if k % 2 == 0 {
                    for dy in -5isize..=5 {
                        for dx in -5isize..=5 {
                            if dx * dx + dy * dy <= 25 {
                                let nx = ix as isize + dx;
                                let ny = iy as isize + dy;
                                if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                                    entry.push((ny as usize) * GW + (nx as usize));
                                }
                            }
                        }
                    }
                }
            }
        }
        for v in map.values_mut() {
            v.sort_unstable();
            v.dedup();
        }
        let corr_pad = (3.5 / RES) as usize;
        let mut corridors: HashMap<usize, (usize, usize, usize, usize)> = HashMap::new();
        for (nid, (x0, y0, x1, y1, ok)) in net_bounds {
            if ok && x0 <= x1 && y0 <= y1 {
                corridors.insert(
                    nid,
                    (
                        x0.saturating_sub(corr_pad),
                        y0.saturating_sub(corr_pad),
                        (x1 + corr_pad).min(GW - 1),
                        (y1 + corr_pad).min(GH - 1),
                    ),
                );
            }
        }
        Ok((map, corridors, t0.elapsed().as_secs_f64() * 1000.0))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn raster_board_panels_gpu(
        &self,
        rgb: &mut [u8],
        img_w: u32,
        img_h: u32,
        panels: &[(u32, u32, u32, u32, f32, f32, f32, u32)], // (x0, y0, pw, ph, wx0, wy0, ppm, lmask)
        pour_owner: &[i32],
        net_ids: [i32; 6], // [agnd, gnd, 3v3d, 3v3a, 5v, 3v0]
        pads: &[GpuDrawPad],
        segs: &[GpuDrawSeg],
        arcs: &[GpuDrawArc],
        circles: &[GpuDrawCircle],
    ) -> Result<(), String> {
        let mut d_rgb = self.stream.clone_htod(rgb).map_err(|e| format!("{:?}", e))?;
        let d_pour = self.stream.clone_htod(pour_owner).map_err(|e| format!("{:?}", e))?;
        let empty_p = [GpuDrawPad::default()];
        let empty_s = [GpuDrawSeg::default()];
        let empty_a = [GpuDrawArc::default()];
        let empty_c = [GpuDrawCircle::default()];

        let gw_u32 = GW as u32;
        let gh_u32 = GH as u32;
        let res_f = RES as f32;
        let hwy_f = crate::grid::HWY as f32;

        for &(px0, py0, pw, ph, wx0, wy0, ppm, lmask) in panels {
            let wx1 = wx0 + (pw as f32) / ppm + 1.0;
            let wy1 = wy0 + (ph as f32) / ppm + 1.0;
            let wx_min = wx0 - 1.0;
            let wy_min = wy0 - 1.0;

            let p_pads: Vec<GpuDrawPad> = pads
                .iter()
                .copied()
                .filter(|p| {
                    (lmask & (1u32 << p.layer)) != 0
                        && p.cx + p.hx + p.hy >= wx_min
                        && p.cx - p.hx - p.hy <= wx1
                        && p.cy + p.hx + p.hy >= wy_min
                        && p.cy - p.hx - p.hy <= wy1
                })
                .collect();
            let p_segs: Vec<GpuDrawSeg> = segs
                .iter()
                .copied()
                .filter(|s| {
                    (lmask & (1u32 << s.layer)) != 0
                        && s.x0.max(s.x1) + s.hw >= wx_min
                        && s.x0.min(s.x1) - s.hw <= wx1
                        && s.y0.max(s.y1) + s.hw >= wy_min
                        && s.y0.min(s.y1) - s.hw <= wy1
                })
                .collect();
            let p_arcs: Vec<GpuDrawArc> = arcs
                .iter()
                .copied()
                .filter(|a| {
                    let ext = a.r + a.hw;
                    (lmask & (1u32 << a.layer)) != 0
                        && a.cx + ext >= wx_min
                        && a.cx - ext <= wx1
                        && a.cy + ext >= wy_min
                        && a.cy - ext <= wy1
                })
                .collect();
            let p_circles: Vec<GpuDrawCircle> = circles
                .iter()
                .copied()
                .filter(|c| {
                    (lmask & c.layer_mask) != 0
                        && c.x0.max(c.x1) + c.r >= wx_min
                        && c.x0.min(c.x1) - c.r <= wx1
                        && c.y0.max(c.y1) + c.r >= wy_min
                        && c.y0.min(c.y1) - c.r <= wy1
                })
                .collect();

            let d_pads = self.stream.clone_htod(if p_pads.is_empty() { &empty_p[..] } else { &p_pads }).map_err(|e| format!("{:?}", e))?;
            let d_segs = self.stream.clone_htod(if p_segs.is_empty() { &empty_s[..] } else { &p_segs }).map_err(|e| format!("{:?}", e))?;
            let d_arcs = self.stream.clone_htod(if p_arcs.is_empty() { &empty_a[..] } else { &p_arcs }).map_err(|e| format!("{:?}", e))?;
            let d_circles = self.stream.clone_htod(if p_circles.is_empty() { &empty_c[..] } else { &p_circles }).map_err(|e| format!("{:?}", e))?;
            let np = p_pads.len() as u32;
            let ns = p_segs.len() as u32;
            let na = p_arcs.len() as u32;
            let nc = p_circles.len() as u32;

            let cfg = LaunchConfig {
                grid_dim: (pw.div_ceil(16), ph.div_ceil(16), 1),
                block_dim: (16, 16, 1),
                shared_mem_bytes: 0,
            };
            unsafe {
                self.stream
                    .launch_builder(&self.f_raster_panel)
                    .arg(&mut d_rgb)
                    .arg(&img_w)
                    .arg(&img_h)
                    .arg(&px0)
                    .arg(&py0)
                    .arg(&pw)
                    .arg(&ph)
                    .arg(&wx0)
                    .arg(&wy0)
                    .arg(&ppm)
                    .arg(&lmask)
                    .arg(&d_pour)
                    .arg(&gw_u32)
                    .arg(&gh_u32)
                    .arg(&res_f)
                    .arg(&hwy_f)
                    .arg(&net_ids[0])
                    .arg(&net_ids[1])
                    .arg(&net_ids[2])
                    .arg(&net_ids[3])
                    .arg(&net_ids[4])
                    .arg(&net_ids[5])
                    .arg(&d_pads)
                    .arg(&np)
                    .arg(&d_segs)
                    .arg(&ns)
                    .arg(&d_arcs)
                    .arg(&na)
                    .arg(&d_circles)
                    .arg(&nc)
                    .launch(cfg)
                    .map_err(|e| format!("raster_panel: {:?}", e))?;
            }
        }
        self.stream.synchronize().map_err(|e| format!("{:?}", e))?;
        let out = self.stream.clone_dtoh(&d_rgb).map_err(|e| format!("{:?}", e))?;
        rgb.copy_from_slice(&out);
        Ok(())
    }
}

/// GPU-precomputed exact track non-zero bitmask and via congestion downloaded to host for `run_astar`.
#[derive(Default)]
pub struct HostCongestion {
    pub track_nz: Vec<u8>,
    pub via_cong: Vec<f32>,
    pub pres_factor: f32,
}

/// Immutable GPU-precomputed 1-byte static legality tables shared across GPU wavefront and CPU `run_astar`.
#[derive(Default)]
pub struct StaticFastTables {
    pub track: Vec<u8>,
    pub rail: Vec<u8>,
    pub via: Vec<u8>,
}

/// Persistent GPU session holding dynamic `RoutingGrid` occupancy and history
/// to accelerate exact congestion precompute and static legality table generation.
pub struct GpuSolverSession {
    eng: Arc<GpuEngine>,
    d_occ4: CudaSlice<u64>,
    d_hist: CudaSlice<f32>,
    d_base_cong: CudaSlice<f32>,
    d_track_nz: CudaSlice<u8>,
    d_via_cong: CudaSlice<f32>,
    pub static_fast: StaticFastTables,
}

impl GpuSolverSession {
    pub fn new(
        eng: Arc<GpuEngine>,
        _board: &BoardModel,
        grid: &RoutingGrid,
        _plan: &RoutingPlan,
    ) -> Result<Self, String> {
        let s = &eng.stream;
        let pth_hole: Vec<GpuStaticDist> = grid
            .pth_hole
            .iter()
            .map(|sd| GpuStaticDist {
                d1: sd.d1,
                d2: sd.d2,
                net1: sd.net1,
                net2: sd.net2,
            })
            .collect();
        let static_cu: Vec<GpuStaticDist> = grid
            .static_cu
            .iter()
            .map(|sd| GpuStaticDist {
                d1: sd.d1,
                d2: sd.d2,
                net1: sd.net1,
                net2: sd.net2,
            })
            .collect();
        let occ4: Vec<u64> = grid
            .occ
            .iter()
            .map(|o| {
                (o.nets[0] as u64)
                    | ((o.nets[1] as u64) << 16)
                    | ((o.nets[2] as u64) << 32)
                    | ((o.nets[3] as u64) << 48)
            })
            .collect();

        let d_flags = s.clone_htod(&grid.flags).map_err(|e| format!("{:?}", e))?;
        let d_edge_dist = s.clone_htod(&grid.edge_dist).map_err(|e| format!("{:?}", e))?;
        let d_npth_dist = s.clone_htod(&grid.npth_dist).map_err(|e| format!("{:?}", e))?;
        let d_hv_dist_f = s.clone_htod(&grid.hv_dist[0]).map_err(|e| format!("{:?}", e))?;
        let d_hv_dist_b = s.clone_htod(&grid.hv_dist[1]).map_err(|e| format!("{:?}", e))?;
        let d_pth_hole = s.clone_htod(&pth_hole).map_err(|e| format!("{:?}", e))?;
        let d_static_cu = s.clone_htod(&static_cu).map_err(|e| format!("{:?}", e))?;
        let mut d_static_fast_track: CudaSlice<u8> =
            s.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_static_fast_rail: CudaSlice<u8> =
            s.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?;
        let mut d_static_fast_via: CudaSlice<u8> =
            s.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?;

        let plane_u32 = NCELLS as u32;
        let total_u32 = TOTAL_CELLS as u32;
        let mcu_3v3_u32 = grid.mcu_3v3_layer as u32;
        unsafe {
            s.launch_builder(&eng.f_ex_static_track)
                .arg(&d_flags)
                .arg(&d_edge_dist)
                .arg(&d_npth_dist)
                .arg(&d_hv_dist_f)
                .arg(&d_hv_dist_b)
                .arg(&d_pth_hole)
                .arg(&d_static_cu)
                .arg(&mut d_static_fast_track)
                .arg(&mut d_static_fast_rail)
                .arg(&plane_u32)
                .arg(&total_u32)
                .launch(LaunchConfig::for_num_elems(total_u32))
                .map_err(|e| format!("ex_static_track: {:?}", e))?;
            s.launch_builder(&eng.f_ex_static_via)
                .arg(&d_flags)
                .arg(&d_edge_dist)
                .arg(&d_npth_dist)
                .arg(&d_hv_dist_f)
                .arg(&d_hv_dist_b)
                .arg(&d_pth_hole)
                .arg(&d_static_cu)
                .arg(&mcu_3v3_u32)
                .arg(&mut d_static_fast_via)
                .arg(&plane_u32)
                .launch(LaunchConfig::for_num_elems(plane_u32))
                .map_err(|e| format!("ex_static_via: {:?}", e))?;
        }
        let sf_track = s.clone_dtoh(&d_static_fast_track).map_err(|e| format!("{:?}", e))?;
        let sf_rail = s.clone_dtoh(&d_static_fast_rail).map_err(|e| format!("{:?}", e))?;
        let sf_via = s.clone_dtoh(&d_static_fast_via).map_err(|e| format!("{:?}", e))?;

        Ok(Self {
            d_occ4: s.clone_htod(&occ4).map_err(|e| format!("{:?}", e))?,
            d_hist: s.clone_htod(&grid.hist).map_err(|e| format!("{:?}", e))?,
            d_base_cong: s.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?,
            d_track_nz: s.alloc_zeros(TOTAL_CELLS).map_err(|e| format!("{:?}", e))?,
            d_via_cong: s.alloc_zeros(NCELLS).map_err(|e| format!("{:?}", e))?,
            static_fast: StaticFastTables {
                track: sf_track,
                rail: sf_rail,
                via: sf_via,
            },
            eng,
        })
    }

    /// Reset dynamic GPU occupancy and history buffers from `grid` while retaining cached `static_fast`.
    pub fn reset_dynamic(&mut self, grid: &RoutingGrid) -> Result<(), String> {
        let occ4: Vec<u64> = grid
            .occ
            .iter()
            .map(|o| {
                (o.nets[0] as u64)
                    | ((o.nets[1] as u64) << 16)
                    | ((o.nets[2] as u64) << 32)
                    | ((o.nets[3] as u64) << 48)
            })
            .collect();
        let s = &self.eng.stream;
        s.memcpy_htod(&occ4, &mut self.d_occ4)
            .map_err(|e| format!("reset d_occ4: {:?}", e))?;
        s.memcpy_htod(&grid.hist, &mut self.d_hist)
            .map_err(|e| format!("reset d_hist: {:?}", e))?;
        Ok(())
    }

    pub fn sync_occ_from_grid(
        &mut self,
        grid: &RoutingGrid,
        dirty_cells: &mut Vec<usize>,
    ) -> Result<(), String> {
        if dirty_cells.is_empty() {
            return Ok(());
        }
        dirty_cells.sort_unstable();
        dirty_cells.dedup();
        let n = dirty_cells.len() as u32;
        let mut cells = Vec::with_capacity(dirty_cells.len());
        let mut words = Vec::with_capacity(dirty_cells.len());
        for &li in dirty_cells.iter() {
            let o = &grid.occ[li];
            let w = (o.nets[0] as u64)
                | ((o.nets[1] as u64) << 16)
                | ((o.nets[2] as u64) << 32)
                | ((o.nets[3] as u64) << 48);
            cells.push(li as u32);
            words.push(w);
        }
        dirty_cells.clear();
        let s = &self.eng.stream;
        let d_cells = s.clone_htod(&cells).map_err(|e| format!("{:?}", e))?;
        let d_words = s.clone_htod(&words).map_err(|e| format!("{:?}", e))?;
        let cfg = LaunchConfig::for_num_elems(n);
        unsafe {
            s.launch_builder(&self.eng.f_ex_occ_set)
                .arg(&mut self.d_occ4)
                .arg(&d_cells)
                .arg(&d_words)
                .arg(&n)
                .launch(cfg)
                .map_err(|e| format!("ex_occ_set: {:?}", e))?;
        }
        Ok(())
    }

    pub fn sync_hist_from_grid(
        &mut self,
        grid: &RoutingGrid,
        dirty_cells: &mut Vec<usize>,
    ) -> Result<(), String> {
        if dirty_cells.is_empty() {
            return Ok(());
        }
        dirty_cells.sort_unstable();
        dirty_cells.dedup();
        let n = dirty_cells.len() as u32;
        let mut cells = Vec::with_capacity(dirty_cells.len());
        let mut vals = Vec::with_capacity(dirty_cells.len());
        for &li in dirty_cells.iter() {
            cells.push(li as u32);
            vals.push(grid.hist[li]);
        }
        dirty_cells.clear();
        let s = &self.eng.stream;
        let d_cells = s.clone_htod(&cells).map_err(|e| format!("{:?}", e))?;
        let d_vals = s.clone_htod(&vals).map_err(|e| format!("{:?}", e))?;
        let cfg = LaunchConfig::for_num_elems(n);
        unsafe {
            s.launch_builder(&self.eng.f_ex_hist)
                .arg(&mut self.d_hist)
                .arg(&d_cells)
                .arg(&d_vals)
                .arg(&n)
                .launch(cfg)
                .map_err(|e| format!("ex_hist: {:?}", e))?;
        }
        Ok(())
    }

    pub fn precompute_congestion(&mut self, pres_factor: f32) -> Result<(), String> {
        let s = &self.eng.stream;
        let total_u32 = TOTAL_CELLS as u32;
        let wu = GW as u32;
        let hu = GH as u32;
        let cfg_1d = LaunchConfig::for_num_elems(total_u32);
        let cfg_tracks = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), 4),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };
        let cfg_via = LaunchConfig {
            grid_dim: (wu.div_ceil(16), hu.div_ceil(16), 1),
            block_dim: (16, 16, 1),
            shared_mem_bytes: 0,
        };
        unsafe {
            s.launch_builder(&self.eng.f_ex_base_cong)
                .arg(&self.d_occ4)
                .arg(&self.d_hist)
                .arg(&pres_factor)
                .arg(&mut self.d_base_cong)
                .arg(&total_u32)
                .launch(cfg_1d)
                .map_err(|e| format!("ex_base_cong: {:?}", e))?;
            s.launch_builder(&self.eng.f_ex_track_cong)
                .arg(&self.d_base_cong)
                .arg(&mut self.d_track_nz)
                .arg(&wu)
                .arg(&hu)
                .launch(cfg_tracks)
                .map_err(|e| format!("ex_track_cong: {:?}", e))?;
            s.launch_builder(&self.eng.f_ex_via_cong)
                .arg(&self.d_base_cong)
                .arg(&mut self.d_via_cong)
                .arg(&wu)
                .arg(&hu)
                .launch(cfg_via)
                .map_err(|e| format!("ex_via_cong: {:?}", e))?;
        }
        Ok(())
    }

    /// Download compact track non-zero bitmask (`3.7 MB`) and exact via congestion (`3.7 MB`)
    /// into reusable host buffers so CPU Rayon threads skip empty cells and 580-cell via scans.
    pub fn download_host_congestion(
        &self,
        pres_factor: f32,
        out: &mut HostCongestion,
    ) -> Result<(), String> {
        if out.track_nz.len() != TOTAL_CELLS {
            out.track_nz.resize(TOTAL_CELLS, 0);
        }
        if out.via_cong.len() != NCELLS {
            out.via_cong.resize(NCELLS, 0.0);
        }
        let s = &self.eng.stream;
        s.memcpy_dtoh(&self.d_track_nz, &mut out.track_nz)
            .map_err(|e| format!("dtoh track_nz: {:?}", e))?;
        s.memcpy_dtoh(&self.d_via_cong, &mut out.via_cong)
            .map_err(|e| format!("dtoh via_cong: {:?}", e))?;
        s.synchronize().map_err(|e| format!("{:?}", e))?;
        out.pres_factor = pres_factor;
        Ok(())
    }
}

impl GpuEngine {
    pub fn run_placer_pt_sa(
        &self,
        inp: &GpuPlacerInput,
        mut on_snapshot: Option<&mut dyn FnMut(u32, u32, &[f32], &[f32], &[u8], f32)>,
    ) -> Result<(Vec<GpuPlacerReplicaOut>, usize, usize), String> {
        let s = &self.stream;
        let non_empty = |v: &[u32]| if v.is_empty() { vec![0u32] } else { v.to_vec() };
        let non_empty_i32 = |v: &[i32]| if v.is_empty() { vec![0i32] } else { v.to_vec() };
        let non_empty_u8 = |v: &[u8]| if v.is_empty() { vec![0u8] } else { v.to_vec() };
        let non_empty_u64 = |v: &[u64]| if v.is_empty() { vec![0u64] } else { v.to_vec() };
        let non_empty_f32 = |v: &[f32]| if v.is_empty() { vec![0.0f32] } else { v.to_vec() };
        fn non_empty_t<T: Clone + Default>(v: &[T]) -> Vec<T> {
            if v.is_empty() { vec![T::default()] } else { v.to_vec() }
        }

        let d_fps = s.clone_htod(&non_empty_t(&inp.fps)).map_err(|e| format!("{:?}", e))?;
        let d_mov = s.clone_htod(&non_empty(&inp.mov_indices)).map_err(|e| format!("{:?}", e))?;
        let d_cnb = s.clone_htod(&non_empty_i32(&inp.mov_cluster_nb)).map_err(|e| format!("{:?}", e))?;
        let d_ccnt = s.clone_htod(&non_empty_u8(&inp.mov_cluster_cnt)).map_err(|e| format!("{:?}", e))?;
        let d_pads = s.clone_htod(&non_empty_t(&inp.pads)).map_err(|e| format!("{:?}", e))?;
        let d_crtyd = s.clone_htod(&non_empty_t(&inp.crtyd_prims)).map_err(|e| format!("{:?}", e))?;
        let d_nets = s.clone_htod(&non_empty_t(&inp.nets)).map_err(|e| format!("{:?}", e))?;
        let d_spins = s.clone_htod(&non_empty_t(&inp.static_pins)).map_err(|e| format!("{:?}", e))?;
        let d_doms = s.clone_htod(&non_empty_t(&inp.doms)).map_err(|e| format!("{:?}", e))?;
        let non_empty_snet = |v: &[i32]| if v.is_empty() { vec![-1i32] } else { v.to_vec() };
        let d_smeta = s.clone_htod(&non_empty_t(&inp.swap_slots_meta)).map_err(|e| format!("{:?}", e))?;
        let d_smask = s.clone_htod(&non_empty_u64(&inp.swap_allowed_masks)).map_err(|e| format!("{:?}", e))?;
        let d_snet_fp = s.clone_htod(&non_empty_snet(&inp.swap_net_mov_fp)).map_err(|e| format!("{:?}", e))?;
        let d_holes = s.clone_htod(&non_empty_t(&inp.holes)).map_err(|e| format!("{:?}", e))?;
        let d_psegs = s.clone_htod(&non_empty_t(&inp.pre_segs)).map_err(|e| format!("{:?}", e))?;
        let d_barriers = s.clone_htod(&non_empty_t(&inp.barriers)).map_err(|e| format!("{:?}", e))?;
        let d_maxd = s.clone_htod(&non_empty_t(&inp.max_dists)).map_err(|e| format!("{:?}", e))?;
        let d_sym = s.clone_htod(&non_empty_t(&inp.sym_pairs)).map_err(|e| format!("{:?}", e))?;
        let d_axial = s.clone_htod(&non_empty_t(&inp.axial_rules)).map_err(|e| format!("{:?}", e))?;
        let d_inline = s.clone_htod(&non_empty_t(&inp.inline_rules)).map_err(|e| format!("{:?}", e))?;
        let d_dyn = s.clone_htod(&non_empty_t(&inp.dyn_corridors)).map_err(|e| format!("{:?}", e))?;
        let d_edge_sdf = s.clone_htod(&non_empty_f32(&inp.edge_sdf)).map_err(|e| format!("{:?}", e))?;
        let d_agnd_sdf = s.clone_htod(&non_empty_f32(&inp.agnd_sdf)).map_err(|e| format!("{:?}", e))?;
        let d_ko = s.clone_htod(&non_empty_u8(&inp.keepout_mask)).map_err(|e| format!("{:?}", e))?;

        let n_rep = inp.params.n_replicas as usize;
        let mut d_rep_px = s.clone_htod(&inp.init_px).map_err(|e| format!("{:?}", e))?;
        let mut d_rep_py = s.clone_htod(&inp.init_py).map_err(|e| format!("{:?}", e))?;
        let mut d_rep_prot = s.clone_htod(&inp.init_prot).map_err(|e| format!("{:?}", e))?;
        let mut d_rep_swaps = s.clone_htod(&inp.init_swaps).map_err(|e| format!("{:?}", e))?;
        let mut d_best_px = s.clone_htod(&inp.init_px).map_err(|e| format!("{:?}", e))?;
        let mut d_best_py = s.clone_htod(&inp.init_py).map_err(|e| format!("{:?}", e))?;
        let mut d_best_prot = s.clone_htod(&inp.init_prot).map_err(|e| format!("{:?}", e))?;
        let mut d_best_swaps = s.clone_htod(&inp.init_swaps).map_err(|e| format!("{:?}", e))?;

        let init_costs = vec![1e30f32; n_rep];
        let mut d_cur_cost = s.clone_htod(&init_costs).map_err(|e| format!("{:?}", e))?;
        let mut d_best_cost = s.clone_htod(&init_costs).map_err(|e| format!("{:?}", e))?;
        let mut d_rng = s.clone_htod(&inp.init_rng).map_err(|e| format!("{:?}", e))?;

        // Multi-island Parallel Tempering temperature ladders (64 replicas per island, T=0.04..18.0)
        let n_islands = (n_rep / 64).max(1);
        let island_sz = n_rep / n_islands;
        let t_min = 0.04f32;
        let t_max = 18.0f32;
        let mut ladder = vec![t_min; n_rep];
        for isl in 0..n_islands {
            let i0 = isl * island_sz;
            let i1 = if isl + 1 == n_islands { n_rep } else { i0 + island_sz };
            let isl_len = i1 - i0;
            for loc in 0..isl_len {
                ladder[i0 + loc] = if isl_len <= 1 {
                    t_min
                } else {
                    let frac = (loc as f32) / ((isl_len - 1) as f32);
                    t_min * (t_max / t_min).powf(frac)
                };
            }
        }
        let mut temp_to_rep: Vec<usize> = (0..n_rep).collect();
        let mut rep_temps = ladder.clone();
        let mut d_temps = s.clone_htod(&rep_temps).map_err(|e| format!("{:?}", e))?;

        let cfg = LaunchConfig {
            grid_dim: (n_rep as u32, 1, 1),
            block_dim: (PT_THREADS, 1, 1),
            shared_mem_bytes: 0,
        };

        let mut h_cur_cost = vec![0.0f32; n_rep];
        let mut swap_attempts = 0usize;
        let mut swap_accepts = 0usize;
        let mut pt_rng = ((inp.params.seed_hi as u64) << 32) | (inp.params.seed_lo as u64) | 1u64;
        let mut next_f64 = || -> f64 {
            pt_rng ^= pt_rng << 13;
            pt_rng ^= pt_rng >> 7;
            pt_rng ^= pt_rng << 17;
            ((pt_rng >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
        };

        let n_epochs = inp.params.total_epochs.max(1);
        let steps_per_epoch = inp.params.steps_per_epoch;
        let n_fps_snap = inp.params.n_fps as usize;
        let snap_interval_ms = if std::env::var_os("RROUTE_RECORD_DIR").is_some() { 120 } else { 500 };
        let mut t_last_snap = std::time::Instant::now() - std::time::Duration::from_secs(1);
        let mut max_ep_ms = 0.0f64;
        let mut warned_slow = false;
        for epoch in 0..n_epochs {
            let t_ep = std::time::Instant::now();
            let mut pr = inp.params;
            pr.epoch_id = epoch;
            let soft_ep = pr.soft_epochs.min(n_epochs);
            if epoch < soft_ep {
                let frac = if soft_ep <= 1 {
                    1.0f32
                } else {
                    (epoch as f32) / ((soft_ep - 1) as f32)
                };
                pr.ov_weight = 8.0f32 * (450.0f32 / 8.0f32).powf(frac);
                pr.pseg_weight = 15.0f32 * (600.0f32 / 15.0f32).powf(frac);
            } else {
                pr.ov_weight = 3500.0f32;
                pr.pseg_weight = 3500.0f32;
            }
            unsafe {
                s.launch_builder(&self.f_placer_pt_sa)
                    .arg(&pr)
                    .arg(&d_fps)
                    .arg(&d_mov)
                    .arg(&d_cnb)
                    .arg(&d_ccnt)
                    .arg(&d_pads)
                    .arg(&d_crtyd)
                    .arg(&d_nets)
                    .arg(&d_spins)
                    .arg(&d_doms)
                    .arg(&d_smeta)
                    .arg(&d_smask)
                    .arg(&d_snet_fp)
                    .arg(&d_holes)
                    .arg(&d_psegs)
                    .arg(&d_barriers)
                    .arg(&d_maxd)
                    .arg(&d_sym)
                    .arg(&d_axial)
                    .arg(&d_inline)
                    .arg(&d_dyn)
                    .arg(&d_edge_sdf)
                    .arg(&d_agnd_sdf)
                    .arg(&d_ko)
                    .arg(&mut d_rep_px)
                    .arg(&mut d_rep_py)
                    .arg(&mut d_rep_prot)
                    .arg(&mut d_rep_swaps)
                    .arg(&mut d_best_px)
                    .arg(&mut d_best_py)
                    .arg(&mut d_best_prot)
                    .arg(&mut d_best_swaps)
                    .arg(&mut d_cur_cost)
                    .arg(&mut d_best_cost)
                    .arg(&d_temps)
                    .arg(&mut d_rng)
                    .launch(cfg)
                    .map_err(|e| {
                        let ms = t_ep.elapsed().as_secs_f64() * 1000.0;
                        format!(
                            "placer_pt_sa_epoch launch failed at epoch {epoch}/{n_epochs} (steps={steps_per_epoch}, {ms:.0}ms): {:?}",
                            e
                        )
                    })?;
            }

            if epoch + 1 < n_epochs && n_rep >= 2 {
                s.memcpy_dtoh(&d_cur_cost, &mut h_cur_cost).map_err(|e| {
                    let ms = t_ep.elapsed().as_secs_f64() * 1000.0;
                    format!(
                        "placer_pt_sa_epoch dtoh failed at epoch {epoch}/{n_epochs} (steps={steps_per_epoch}, {ms:.0}ms): {:?}",
                        e
                    )
                })?;
                s.synchronize().map_err(|e| {
                    let ms = t_ep.elapsed().as_secs_f64() * 1000.0;
                    format!(
                        "placer_pt_sa_epoch sync failed at epoch {epoch}/{n_epochs} (steps={steps_per_epoch}, {ms:.0}ms): {:?}",
                        e
                    )
                })?;
                for isl in 0..n_islands {
                    let i0 = isl * island_sz;
                    let i1 = if isl + 1 == n_islands { n_rep } else { i0 + island_sz };
                    let mut k = i0 + ((epoch as usize) & 1usize);
                    while k + 1 < i1 {
                        let ri = temp_to_rep[k];
                        let rj = temp_to_rep[k + 1];
                        let ti = ladder[k] as f64;
                        let tj = ladder[k + 1] as f64;
                        let ei = h_cur_cost[ri] as f64;
                        let ej = h_cur_cost[rj] as f64;
                        let delta = (1.0 / ti - 1.0 / tj) * (ei - ej);
                        swap_attempts += 1;
                        if delta >= 0.0 || next_f64() < delta.exp() {
                            temp_to_rep.swap(k, k + 1);
                            rep_temps[ri] = tj as f32;
                            rep_temps[rj] = ti as f32;
                            swap_accepts += 1;
                        }
                        k += 2;
                    }
                }
                s.memcpy_htod(&rep_temps, &mut d_temps).map_err(|e| {
                    let ms = t_ep.elapsed().as_secs_f64() * 1000.0;
                    format!(
                        "placer_pt_sa_epoch htod failed at epoch {epoch}/{n_epochs} (steps={steps_per_epoch}, {ms:.0}ms): {:?}",
                        e
                    )
                })?;
                if let Some(cb) = on_snapshot.as_deref_mut() {
                    if t_last_snap.elapsed() >= std::time::Duration::from_millis(snap_interval_ms) {
                        let (best_rid, best_c) = h_cur_cost
                            .iter()
                            .enumerate()
                            .min_by(|a, b| a.1.total_cmp(b.1))
                            .map(|(i, &c)| (i, c))
                            .unwrap_or((0, 0.0));
                        let f0 = best_rid * PT_MAX_FP;
                        let f1 = f0 + n_fps_snap;
                        if let (Ok(spx), Ok(spy), Ok(srot)) = (
                            s.clone_dtoh(&d_rep_px.slice(f0..f1)),
                            s.clone_dtoh(&d_rep_py.slice(f0..f1)),
                            s.clone_dtoh(&d_rep_prot.slice(f0..f1)),
                        ) {
                            cb(epoch + 1, n_epochs, &spx, &spy, &srot, best_c);
                        }
                        t_last_snap = std::time::Instant::now();
                    }
                }
            } else {
                s.synchronize().map_err(|e| {
                    let ms = t_ep.elapsed().as_secs_f64() * 1000.0;
                    format!(
                        "placer_pt_sa_epoch final sync failed at epoch {epoch}/{n_epochs} (steps={steps_per_epoch}, {ms:.0}ms): {:?}",
                        e
                    )
                })?;
            }
            let ep_ms = t_ep.elapsed().as_secs_f64() * 1000.0;
            if ep_ms > max_ep_ms {
                max_ep_ms = ep_ms;
            }
            if !warned_slow && ep_ms > 800.0 {
                eprintln!(
                    "[rroute-gpu] warning: slow PT-SA epoch {epoch}/{n_epochs} took {ep_ms:.0}ms (steps={steps_per_epoch}, replicas={n_rep}); risking WDDM 2s TDR"
                );
                warned_slow = true;
            }
        }
        eprintln!(
            "[rroute-gpu] PT-SA completed {n_epochs} epochs ({steps_per_epoch} steps/ep, max_ep={max_ep_ms:.0}ms)"
        );

        let mut out_px = vec![0.0f32; n_rep * PT_MAX_FP];
        let mut out_py = vec![0.0f32; n_rep * PT_MAX_FP];
        let mut out_prot = vec![0u8; n_rep * PT_MAX_FP];
        let mut out_swaps = vec![0i16; n_rep * PT_MAX_SWAPS];
        let mut out_cost = vec![0.0f32; n_rep];

        s.memcpy_dtoh(&d_best_px, &mut out_px).map_err(|e| format!("{:?}", e))?;
        s.memcpy_dtoh(&d_best_py, &mut out_py).map_err(|e| format!("{:?}", e))?;
        s.memcpy_dtoh(&d_best_prot, &mut out_prot).map_err(|e| format!("{:?}", e))?;
        s.memcpy_dtoh(&d_best_swaps, &mut out_swaps).map_err(|e| format!("{:?}", e))?;
        s.memcpy_dtoh(&d_best_cost, &mut out_cost).map_err(|e| format!("{:?}", e))?;
        s.synchronize().map_err(|e| format!("{:?}", e))?;

        let n_fps = inp.params.n_fps as usize;
        let n_swaps = inp.params.n_swaps as usize;
        let mut results = Vec::with_capacity(n_rep);
        for r in 0..n_rep {
            let f0 = r * PT_MAX_FP;
            let s0 = r * PT_MAX_SWAPS;
            results.push(GpuPlacerReplicaOut {
                px: out_px[f0..f0 + n_fps].to_vec(),
                py: out_py[f0..f0 + n_fps].to_vec(),
                prot: out_prot[f0..f0 + n_fps].to_vec(),
                swaps: out_swaps[s0..s0 + n_swaps].to_vec(),
                best_cost: out_cost[r],
            });
        }
        Ok((results, swap_accepts, swap_attempts))
    }
}
