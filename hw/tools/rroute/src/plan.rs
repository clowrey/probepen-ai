use std::collections::HashMap;
use std::fs;
use std::path::Path;

use crate::geom::{pt_seg_dist, Pt};
use crate::grid::{cidx, gx, gy, wx, wy, GH, GW, NCELLS};
use crate::json::{parse_json, Json};
use crate::model::{layer_idx, BoardModel, NetRole};

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct CorridorSpec {
    pub id: String,
    pub layer_mask: u8,
    pub outside_penalty_mult: f64,
    pub repel_foreign_step_mult: f64,
    pub repel_foreign_via_mm: f64,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct NetOverride {
    pub preferred_layers: Option<[bool; 4]>,
    pub allow_in2_jumper_mm: Option<f64>,
    pub priority: Option<u8>,
}

#[derive(Debug, Clone)]
pub struct PinSwapGroup {
    pub name: String,
    pub net_ids: Vec<usize>,
}

pub struct RoutingPlan {
    pub corridors: Vec<CorridorSpec>,
    pub cell_corridor_bits: Vec<u16>,
    pub member_bits: Vec<u16>,
    pub foreign_bits: Vec<u16>,
    pub overrides: HashMap<usize, NetOverride>,
    pub pin_swap_groups: Vec<PinSwapGroup>,
}

impl RoutingPlan {
    pub fn empty(n_nets: usize) -> Self {
        Self {
            corridors: Vec::new(),
            cell_corridor_bits: vec![0; NCELLS],
            member_bits: vec![0; n_nets],
            foreign_bits: vec![0; n_nets],
            overrides: HashMap::new(),
            pin_swap_groups: Vec::new(),
        }
    }

    pub fn load_file(path: &Path, board: &BoardModel) -> Result<Self, String> {
        let src = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let root = parse_json(&src).map_err(|e| format!("parse {}: {e}", path.display()))?;
        Self::from_json(&root, board)
    }

    pub fn from_json(root: &Json, board: &BoardModel) -> Result<Self, String> {
        let mut plan = Self::empty(board.nets.len());

        if let Some(arr) = root.get("corridors").and_then(|v| v.as_arr()) {
            for (ci, cj) in arr.iter().enumerate() {
                if ci >= 16 {
                    break;
                }
                let id = cj
                    .get("id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("corridor")
                    .to_string();

                let mut layer_mask = 0u8;
                if let Some(ls) = cj.get("preferred_layers").and_then(|v| v.as_arr()) {
                    for l_j in ls {
                        if let Some(ls_str) = l_j.as_str() {
                            layer_mask |= 1u8 << layer_idx(ls_str);
                        }
                    }
                }
                if layer_mask == 0 {
                    layer_mask = 0b1001; // F + B default
                }

                let outside_penalty_mult = cj
                    .get("outside_penalty_mult")
                    .and_then(|v| v.as_f64())
                    .unwrap_or_else(|| {
                        let bonus = cj
                            .get("attract_bonus")
                            .and_then(|v| v.as_f64())
                            .unwrap_or(0.0);
                        if bonus > 0.0 {
                            1.0 + bonus * 0.02
                        } else {
                            1.0
                        }
                    });
                let repel_foreign_step_mult = cj
                    .get("repel_foreign_step_mult")
                    .and_then(|v| v.as_f64())
                    .unwrap_or_else(|| {
                        let rep = cj
                            .get("repel_foreign_penalty")
                            .and_then(|v| v.as_f64())
                            .unwrap_or(0.0);
                        if rep > 0.0 {
                            1.0 + rep * 0.05
                        } else {
                            1.0
                        }
                    });
                let repel_foreign_via_mm = cj
                    .get("repel_foreign_via_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);

                let bit = 1u16 << ci;
                let mut is_member = vec![false; board.nets.len()];
                if let Some(nets_j) = cj.get("nets").and_then(|v| v.as_arr()) {
                    for nj in nets_j {
                        if let Some(nname) = nj.as_str() {
                            if let Some(&nid) = board.net_by_name.get(nname) {
                                plan.member_bits[nid] |= bit;
                                is_member[nid] = true;
                            }
                        }
                    }
                }
                for (nid, &mem) in is_member.iter().enumerate() {
                    if !mem {
                        plan.foreign_bits[nid] |= bit;
                    }
                }

                // Rasterize corridor area into cell_corridor_bits
                if let Some(ra) = cj.get("rect_mm").and_then(|v| v.as_arr()) {
                    if ra.len() == 4 {
                        let x0 = ra[0].as_f64().unwrap_or(0.0);
                        let y0 = ra[1].as_f64().unwrap_or(0.0);
                        let x1 = ra[2].as_f64().unwrap_or(0.0);
                        let y1 = ra[3].as_f64().unwrap_or(0.0);
                        let ix0 = gx(x0.min(x1)).clamp(0, (GW - 1) as isize) as usize;
                        let ix1 = gx(x0.max(x1)).clamp(0, (GW - 1) as isize) as usize;
                        let iy0 = gy(y0.min(y1)).clamp(0, (GH - 1) as isize) as usize;
                        let iy1 = gy(y0.max(y1)).clamp(0, (GH - 1) as isize) as usize;
                        for iy in iy0..=iy1 {
                            for ix in ix0..=ix1 {
                                let px = wx(ix);
                                let py = wy(iy);
                                if px >= x0.min(x1) - 1e-6
                                    && px <= x0.max(x1) + 1e-6
                                    && py >= y0.min(y1) - 1e-6
                                    && py <= y0.max(y1) + 1e-6
                                {
                                    plan.cell_corridor_bits[cidx(ix, iy)] |= bit;
                                }
                            }
                        }
                    }
                } else if let Some(wps) = cj.get("waypoints_mm").and_then(|v| v.as_arr()) {
                    let half_w = cj
                        .get("half_width_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.8);
                    let mut pts = Vec::with_capacity(wps.len());
                    for wp in wps {
                        if let Some(a) = wp.as_arr() {
                            if a.len() >= 2 {
                                pts.push(Pt::new(
                                    a[0].as_f64().unwrap_or(0.0),
                                    a[1].as_f64().unwrap_or(0.0),
                                ));
                            }
                        }
                    }
                    if !pts.is_empty() {
                        let mut x0 = pts[0].x;
                        let mut x1 = pts[0].x;
                        let mut y0 = pts[0].y;
                        let mut y1 = pts[0].y;
                        for &p in &pts {
                            x0 = x0.min(p.x);
                            x1 = x1.max(p.x);
                            y0 = y0.min(p.y);
                            y1 = y1.max(p.y);
                        }
                        let ix0 = gx(x0 - half_w).clamp(0, (GW - 1) as isize) as usize;
                        let ix1 = gx(x1 + half_w).clamp(0, (GW - 1) as isize) as usize;
                        let iy0 = gy(y0 - half_w).clamp(0, (GH - 1) as isize) as usize;
                        let iy1 = gy(y1 + half_w).clamp(0, (GH - 1) as isize) as usize;
                        for iy in iy0..=iy1 {
                            for ix in ix0..=ix1 {
                                let p = Pt::new(wx(ix), wy(iy));
                                let mut d_min = f64::INFINITY;
                                if pts.len() == 1 {
                                    d_min = ((p.x - pts[0].x).powi(2) + (p.y - pts[0].y).powi(2)).sqrt();
                                } else {
                                    for w in pts.windows(2) {
                                        d_min = d_min.min(pt_seg_dist(p, w[0], w[1]));
                                    }
                                }
                                if d_min <= half_w {
                                    plan.cell_corridor_bits[cidx(ix, iy)] |= bit;
                                }
                            }
                        }
                    }
                }

                plan.corridors.push(CorridorSpec {
                    id,
                    layer_mask,
                    outside_penalty_mult,
                    repel_foreign_step_mult,
                    repel_foreign_via_mm,
                });
            }
        }

        if let Some(ov_obj) = root.get("net_overrides").and_then(|v| v.as_obj()) {
            for (nname, ovj) in ov_obj {
                let Some(&nid) = board.net_by_name.get(nname) else {
                    continue;
                };
                let preferred_layers = ovj
                    .get("preferred_layers")
                    .and_then(|v| v.as_arr())
                    .map(|arr| {
                        let mut m = [false; 4];
                        for l in arr {
                            if let Some(s) = l.as_str() {
                                m[layer_idx(s)] = true;
                            }
                        }
                        m
                    });
                let allow_in2_jumper_mm = ovj.get("allow_in2_jumper_mm").and_then(|v| v.as_f64());
                let priority = ovj
                    .get("priority")
                    .and_then(|v| v.as_f64())
                    .map(|p| p.clamp(0.0, 255.0) as u8);
                plan.overrides.insert(
                    nid,
                    NetOverride {
                        preferred_layers,
                        allow_in2_jumper_mm,
                        priority,
                    },
                );
            }
        }

        if let Some(ps_arr) = root.get("pin_swap_groups").and_then(|v| v.as_arr()) {
            for gj in ps_arr {
                let name = gj
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("group")
                    .to_string();
                let mut net_ids = Vec::new();
                if let Some(nets_j) = gj.get("nets").and_then(|v| v.as_arr()) {
                    for nj in nets_j {
                        if let Some(nname) = nj.as_str() {
                            if let Some(&nid) = board.net_by_name.get(nname) {
                                net_ids.push(nid);
                            }
                        }
                    }
                }
                if net_ids.len() >= 2 {
                    plan.pin_swap_groups.push(PinSwapGroup { name, net_ids });
                }
            }
        }

        Ok(plan)
    }

    #[inline]
    pub fn step_mult(&self, net_id: usize, layer: usize, c: usize, near_own: bool) -> f64 {
        if self.corridors.is_empty() {
            return 1.0;
        }
        let cbits = self.cell_corridor_bits[c];
        let mbits = self.member_bits[net_id];
        let mut mult = 1.0f64;

        if mbits != 0 {
            let mut m = mbits;
            while m != 0 {
                let ci = m.trailing_zeros() as usize;
                m &= m - 1;
                let spec = &self.corridors[ci];
                if spec.outside_penalty_mult > 1.0 {
                    let in_corr = (cbits & (1u16 << ci)) != 0;
                    let on_pref = (spec.layer_mask & (1u8 << layer)) != 0;
                    if !in_corr || !on_pref {
                        mult = mult.max(spec.outside_penalty_mult);
                    }
                }
            }
        }

        if !near_own && cbits != 0 {
            let mut f = cbits & self.foreign_bits[net_id];
            while f != 0 {
                let ci = f.trailing_zeros() as usize;
                f &= f - 1;
                let spec = &self.corridors[ci];
                if (spec.layer_mask & (1u8 << layer)) != 0 && spec.repel_foreign_step_mult > 1.0 {
                    mult = mult.max(spec.repel_foreign_step_mult);
                }
            }
        }
        mult
    }

    #[inline]
    pub fn via_penalty_mm(&self, net_id: usize, c: usize) -> f64 {
        if self.corridors.is_empty() {
            return 0.0;
        }
        let cbits = self.cell_corridor_bits[c];
        if cbits == 0 {
            return 0.0;
        }
        let mut f = cbits & self.foreign_bits[net_id];
        let mut pen = 0.0f64;
        while f != 0 {
            let ci = f.trailing_zeros() as usize;
            f &= f - 1;
            pen = pen.max(self.corridors[ci].repel_foreign_via_mm);
        }
        pen
    }

    #[inline]
    pub fn allowed_layers_for(&self, net_id: usize, default: [bool; 4]) -> [bool; 4] {
        if let Some(ov) = self.overrides.get(&net_id) {
            if let Some(pref) = ov.preferred_layers {
                return pref;
            }
        }
        default
    }

    #[inline]
    pub fn in2_max_steps_for(&self, net_id: usize, role: NetRole, default_steps: u16) -> u16 {
        if let Some(ov) = self.overrides.get(&net_id) {
            if let Some(mm) = ov.allow_in2_jumper_mm {
                if role != NetRole::In2SupplyRail {
                    return ((mm / 0.05).round() as usize).min(u16::MAX as usize) as u16;
                }
            }
        }
        default_steps
    }
}
