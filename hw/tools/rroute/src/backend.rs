use std::collections::{HashMap, VecDeque};

use rayon::prelude::*;

use crate::clusters::NetTask;
use crate::geom::{in_poly, Pt};
use crate::grid::{cidx, gx, gy, lidx, wx, wy, GH, GW, RoutingGrid};
use crate::model::{BoardModel, NetRole, LAYER_B, LAYER_F, LAYER_IN2};
use crate::plan::RoutingPlan;
use crate::solver::{route_single_task, AstarScratch, NetRoute};

/// GPU-ready per-net routing parameters (`#[repr(C)]` for direct host-to-device upload).
#[allow(dead_code)]
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct NetParams {
    pub net_id: u32,
    pub width_outer_mm: f32,
    pub width_in2_mm: f32,
    pub extra_clr_mm: f32,
    pub via_cost: f32,
    pub in2_cost_mult: f32,
    pub crit_scale: f32,
    pub allowed_layers_mask: u8,
    pub role_id: u8,
    pub is_hv: u8,
    pub is_plane_tap: u8,
}

impl NetParams {
    pub fn from_net(board: &BoardModel, net_id: usize) -> Self {
        let net = &board.nets[net_id];
        let extra_clr = if net.is_hv {
            0.155
        } else if net.is_analog {
            0.018
        } else {
            0.0
        };
        let (mask, role_id, via_cost, in2_mult, crit_scale) = match net.role {
            NetRole::HvInput => (0b0001, 0, 1e9, 1.0, 1.0),
            NetRole::Crystal => (0b0001, 1, 1e9, 1.0, 1.0),
            NetRole::UsbMcuPair => (0b0001, 2, 1e9, 1.0, 1.0),
            NetRole::AdcBus => (0b0001, 3, 1e9, 1.0, 1.0),
            NetRole::AfeSumming => (0b1001, 4, 9.0, 1.0, 0.9),
            NetRole::AfeSignal => {
                let vc = if matches!(net.name.as_str(), "REF_MID" | "CH1_VDIV" | "CH2_VDIV") {
                    6.0
                } else {
                    4.0
                };
                (0b1001, 5, vc, 1.0, 0.9)
            }
            NetRole::UsbConnPair => (0b1001, 6, 3.0, 1.0, 1.0),
            NetRole::PowerLocal => {
                let m = if net.name == "LCD_LEDA" { 0b1101 } else { 0b1001 };
                (m, 7, 2.5, 1.8, 1.0)
            }
            NetRole::DigitalFast => (0b1001, 8, 3.0, 1.0, 1.0),
            NetRole::DigitalSlow => (0b1101, 9, 2.0, 1.8, 1.0),
            NetRole::In2SupplyRail => (0b1101, 10, 1.0, 0.85, 1.0),
            NetRole::GroundPlane => (0b1001, 11, 0.8, 1.0, 1.0),
            NetRole::UnusedNc => (0, 12, 1e9, 1.0, 1.0),
        };
        Self {
            net_id: net_id as u32,
            width_outer_mm: net.outer_width as f32,
            width_in2_mm: net.in2_width as f32,
            extra_clr_mm: extra_clr as f32,
            via_cost,
            in2_cost_mult: in2_mult,
            crit_scale,
            allowed_layers_mask: mask,
            role_id,
            is_hv: net.is_hv as u8,
            is_plane_tap: (net.role == NetRole::GroundPlane) as u8,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PourReport {
    pub b_3v3_components: usize,
    pub f_1v1_components: usize,
    pub ok: bool,
}

/// Pluggable routing backend trait shared between CPU Rayon and future CUDA/CubeCL GPU kernels.
pub trait RouterBackend {
    #[allow(dead_code)]
    fn route_batch(
        &mut self,
        board: &BoardModel,
        grid: &RoutingGrid,
        plan: &RoutingPlan,
        tasks: &[&NetTask],
        params: &[NetParams],
        pres_factor: f64,
        fixed_vias: &[Pt],
        hug_map: &HashMap<usize, Vec<usize>>,
    ) -> Vec<NetRoute>;

    fn check_pour_connectivity(&self, board: &BoardModel, grid: &RoutingGrid) -> PourReport;
}

pub struct CpuRayonBackend;

impl CpuRayonBackend {
    pub fn new() -> Self {
        Self
    }
}

impl RouterBackend for CpuRayonBackend {
    fn route_batch(
        &mut self,
        board: &BoardModel,
        grid: &RoutingGrid,
        plan: &RoutingPlan,
        tasks: &[&NetTask],
        params: &[NetParams],
        pres_factor: f64,
        _fixed_vias: &[Pt],
        hug_map: &HashMap<usize, Vec<usize>>,
    ) -> Vec<NetRoute> {
        tasks
            .par_iter()
            .zip(params.par_iter())
            .map_init(AstarScratch::new, |scratch, (task, p)| {
                let hug = hug_map.get(&task.net_id).map(|v| v.as_slice());
                route_single_task(
                    board,
                    grid,
                    plan,
                    scratch,
                    task,
                    pres_factor,
                    p.in2_cost_mult as f64,
                    hug,
                )
            })
            .collect()
    }

    fn check_pour_connectivity(&self, board: &BoardModel, grid: &RoutingGrid) -> PourReport {
        let count_components = |zone_name: &str, prio_min: i32, layer: usize, net_name: &str| -> usize {
            let nid = match board.net_by_name.get(net_name) {
                Some(&id) => id,
                None => return 1,
            };
            let z = match board.zones.iter().find(|z| z.name == zone_name && z.priority >= prio_min) {
                Some(z) => z,
                None => return 1,
            };
            if z.polys.is_empty() {
                return 1;
            }
            let poly = &z.polys[0];
            let mut x0 = GW;
            let mut x1 = 0usize;
            let mut y0 = GH;
            let mut y1 = 0usize;
            for pt in poly {
                x0 = x0.min(gx(pt.x).clamp(0, (GW - 1) as isize) as usize);
                x1 = x1.max(gx(pt.x).clamp(0, (GW - 1) as isize) as usize);
                y0 = y0.min(gy(pt.y).clamp(0, (GH - 1) as isize) as usize);
                y1 = y1.max(gy(pt.y).clamp(0, (GH - 1) as isize) as usize);
            }
            let w = x1 - x0 + 1;
            let h = y1 - y0 + 1;
            let mut walk = vec![false; w * h];
            for dy in 0..h {
                let iy = y0 + dy;
                for dx in 0..w {
                    let ix = x0 + dx;
                    let pt = Pt::new(wx(ix), wy(iy));
                    if !in_poly(pt, poly) {
                        continue;
                    }
                    let c = cidx(ix, iy);
                    let li = lidx(layer, c);
                    if grid.static_cu[li].foreign_dist(nid) < 0.14 {
                        continue;
                    }
                    if grid.foreign_occ_count(li, nid) > 0 {
                        continue;
                    }
                    walk[dy * w + dx] = true;
                }
            }
            // Count connected components containing at least one fixed anchor (via or pad) of net_name
            let mut vis = vec![false; w * h];
            let mut seeds = Vec::new();
            for v in &board.fixed_vias {
                if v.net_id == nid {
                    let ix = gx(v.xy.x) as usize;
                    let iy = gy(v.xy.y) as usize;
                    if ix >= x0 && ix <= x1 && iy >= y0 && iy <= y1 {
                        seeds.push((ix - x0, iy - y0));
                    }
                }
            }
            for &pid in &board.nets[nid].pad_ids {
                let p = &board.pads[pid];
                if p.layer == layer {
                    let ix = gx(p.center.x) as usize;
                    let iy = gy(p.center.y) as usize;
                    if ix >= x0 && ix <= x1 && iy >= y0 && iy <= y1 {
                        seeds.push((ix - x0, iy - y0));
                    }
                }
            }
            let mut comps = 0usize;
            let mut q = VecDeque::new();
            for (sx, sy) in seeds {
                let sidx = sy * w + sx;
                if !walk[sidx] || vis[sidx] {
                    continue;
                }
                comps += 1;
                vis[sidx] = true;
                q.push_back((sx, sy));
                while let Some((cx, cy)) = q.pop_front() {
                    for (nx, ny) in [
                        (cx.wrapping_sub(1), cy),
                        (cx + 1, cy),
                        (cx, cy.wrapping_sub(1)),
                        (cx, cy + 1),
                    ] {
                        if nx < w && ny < h {
                            let ni = ny * w + nx;
                            if walk[ni] && !vis[ni] {
                                vis[ni] = true;
                                q.push_back((nx, ny));
                            }
                        }
                    }
                }
            }
            comps
        };

        let b3v3 = if board
            .zones
            .iter()
            .any(|z| z.name == "In2 +3V3_DIG under MCU")
        {
            count_components("In2 +3V3_DIG under MCU", 0, LAYER_IN2, "+3V3_DIG")
        } else {
            count_components("B +3V3_DIG under MCU", 0, LAYER_B, "+3V3_DIG")
        };
        let f1v1 = count_components("regulator +1V1_CORE", 14, LAYER_F, "+1V1_CORE");
        PourReport {
            b_3v3_components: b3v3,
            f_1v1_components: f1v1,
            ok: b3v3 <= 1 && f1v1 <= 1,
        }
    }
}
