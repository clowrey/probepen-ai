use std::collections::HashMap;
use rayon::prelude::*;

use crate::geom::{dist, in_poly, pt_poly_signed_dist, pt_seg_dist, BBox, Pt};
use crate::model::{
    BoardModel, NetRole, LAYER_B, LAYER_F, LAYER_IN1, VIA_DRILL_R, VIA_PAD_R,
};

pub const RES: f64 = 0.05;
pub const GW: usize = 2501; // 0.0 .. 125.0 mm
pub const GH: usize = 353;  // -8.80 .. +8.80 mm
pub const HWY: f64 = 8.80;
pub const NCELLS: usize = GW * GH;
pub const TOTAL_CELLS: usize = 4 * NCELLS;

// Rule flags per (layer, cell)
pub const FLG_NO_TRACK: u16 = 1 << 0;
pub const FLG_NO_VIA: u16 = 1 << 1;
pub const FLG_IN_SMD_PAD: u16 = 1 << 2;
pub const FLG_MCU_CORE: u16 = 1 << 3;
pub const FLG_NOSE: u16 = 1 << 4;
pub const FLG_AFE_TOP_DIG: u16 = 1 << 5;
pub const FLG_XTAL_F: u16 = 1 << 6;
pub const FLG_VALID_GND_VIA: u16 = 1 << 7;
pub const FLG_VALID_AGND_VIA: u16 = 1 << 8;
pub const FLG_B_3V3_CORE: u16 = 1 << 9;
pub const FLG_REG_ZONE: u16 = 1 << 10;
pub const FLG_MCU_COLLAR: u16 = 1 << 11;
pub const FLG_B_3V3_SPOKE: u16 = 1 << 12;

#[inline]
pub fn gx(x: f64) -> isize {
    (x / RES).round() as isize
}

#[inline]
pub fn gy(y: f64) -> isize {
    ((y + HWY) / RES).round() as isize
}

#[inline]
pub fn wx(ix: usize) -> f64 {
    (ix as f64) * RES
}

#[inline]
pub fn wy(iy: usize) -> f64 {
    (iy as f64) * RES - HWY
}

#[inline]
pub fn cidx(ix: usize, iy: usize) -> usize {
    iy * GW + ix
}

#[inline]
pub fn lidx(layer: usize, c: usize) -> usize {
    layer * NCELLS + c
}

#[derive(Clone, Copy, Default)]
pub struct StaticDist {
    pub net1: u16,
    pub d1: f32,
    pub net2: u16,
    pub d2: f32,
}

impl StaticDist {
    #[inline]
    pub fn foreign_dist(&self, net_id: usize) -> f64 {
        let nid = (net_id + 1) as u16;
        if self.net1 == 0 {
            100.0
        } else if self.net1 != nid {
            self.d1 as f64
        } else if self.net2 != 0 {
            self.d2 as f64
        } else {
            100.0
        }
    }

    #[inline]
    pub fn own_dist(&self, net_id: usize) -> f64 {
        let nid = (net_id + 1) as u16;
        if self.net1 == nid {
            self.d1 as f64
        } else if self.net2 == nid {
            self.d2 as f64
        } else {
            100.0
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct CellOcc {
    pub nets: [u16; 4], // net_id + 1, 0 = unused
    pub cnts: [u16; 4],
    pub n_distinct: u8,
}

pub struct RoutingGrid {
    pub static_cu: Vec<StaticDist>, // [4 * NCELLS]
    pub hv_dist: [Vec<f32>; 2],     // [F.Cu, B.Cu] distance to nearest HV static/routed copper
    pub edge_dist: Vec<f32>,        // [NCELLS] signed distance inside board edge
    pub npth_dist: Vec<f32>,        // [NCELLS] distance outside NPTH holes
    pub pth_hole: Vec<StaticDist>,  // [NCELLS] distance outside PTH drill holes
    pub flags: Vec<u16>,            // [4 * NCELLS]
    pub gnd_via_dist: Vec<f32>,     // [NCELLS] admissible distance (mm) to nearest valid GND via
    pub agnd_via_dist: Vec<f32>,    // [NCELLS] admissible distance (mm) to nearest valid AGND via
    pub occ: Vec<CellOcc>,          // [4 * NCELLS]
    pub extra_occ: HashMap<usize, Vec<(u16, u16)>>,
    pub hist: Vec<f32>,             // [4 * NCELLS]
    pub via_stamp_offsets: Vec<(isize, isize)>,
    pub via_check_offsets: Vec<(isize, isize)>,
    pub mcu_3v3_layer: usize,
}

fn disk_offsets(radius_mm: f64) -> Vec<(isize, isize)> {
    let r = (radius_mm / RES).ceil() as isize;
    let r2 = radius_mm * radius_mm + 1e-9;
    let mut out = Vec::new();
    for dy in -r..=r {
        for dx in -r..=r {
            let fx = (dx as f64) * RES;
            let fy = (dy as f64) * RES;
            if fx * fx + fy * fy <= r2 {
                out.push((dx, dy));
            }
        }
    }
    out
}

pub fn make_disk_offsets(radius_mm: f64) -> Vec<(isize, isize)> {
    disk_offsets(radius_mm)
}

pub fn make_step_delta_offsets(radius_mm: f64) -> [Vec<(isize, isize)>; 8] {
    let base = disk_offsets(radius_mm);
    let base_set: std::collections::HashSet<(isize, isize)> = base.iter().copied().collect();
    const DIRS: [(isize, isize); 8] = [
        (1, 0),
        (1, 1),
        (0, 1),
        (-1, 1),
        (-1, 0),
        (-1, -1),
        (0, -1),
        (1, -1),
    ];
    let mut out: [Vec<(isize, isize)>; 8] = Default::default();
    for (d, (dx, dy)) in DIRS.iter().enumerate() {
        let mut delta = Vec::new();
        for &(ox, oy) in &base {
            if !base_set.contains(&(ox + dx, oy + dy)) {
                delta.push((ox, oy));
            }
        }
        out[d] = delta;
    }
    out
}

fn insert_top2(sd: &mut StaticDist, nid1: u16, d: f32) {
    if sd.net1 == 0 {
        sd.net1 = nid1;
        sd.d1 = d;
    } else if sd.net1 == nid1 {
        if d < sd.d1 {
            sd.d1 = d;
        }
    } else if sd.net2 == nid1 {
        if d < sd.d2 {
            sd.d2 = d;
            if sd.d2 < sd.d1 {
                std::mem::swap(&mut sd.net1, &mut sd.net2);
                std::mem::swap(&mut sd.d1, &mut sd.d2);
            }
        }
    } else if d < sd.d1 {
        sd.net2 = sd.net1;
        sd.d2 = sd.d1;
        sd.net1 = nid1;
        sd.d1 = d;
    } else if sd.net2 == 0 || d < sd.d2 {
        sd.net2 = nid1;
        sd.d2 = d;
    }
}

impl RoutingGrid {
    pub fn build(board: &BoardModel) -> Self {
        // Precompute static_cu per layer in parallel over rows
        let mut static_cu = vec![StaticDist::default(); TOTAL_CELLS];
        let reg_zones: Vec<(usize, usize, BBox, &[Pt])> = board
            .zones
            .iter()
            .filter(|z| z.name.starts_with("regulator ") && !(z.name == "regulator +1V1_CORE" && z.priority >= 14))
            .flat_map(|z| {
                z.polys.iter().flat_map(move |poly| {
                    let bb = BBox::from_pts(poly);
                    (0..4)
                        .filter(move |&l| z.layers[l])
                        .map(move |l| (l, z.net_id, bb, poly.as_slice()))
                })
            })
            .collect();

        for layer in 0..4 {
            let slice = &mut static_cu[layer * NCELLS..(layer + 1) * NCELLS];
            let reg_on_l: Vec<_> = reg_zones.iter().filter(|r| r.0 == layer).collect();
            slice.par_chunks_mut(GW).enumerate().for_each(|(iy, row)| {
                let y = wy(iy);
                let mut cand_pads = Vec::new();
                let mut seen_pads = vec![0u32; board.pads.len()];
                let mut cand_segs = Vec::new();
                let mut seen_segs = vec![0u32; board.fixed_segs.len()];
                let mut stamp = 0u32;

                for ix in 0..GW {
                    let x = wx(ix);
                    let p = Pt::new(x, y);
                    stamp += 1;
                    let mut sd = StaticDist::default();

                    board.pad_grid[layer].query_pt(p, 0.85, &mut cand_pads, &mut seen_pads, stamp);
                    for &pid in &cand_pads {
                        let pad = &board.pads[pid];
                        if x < pad.bbox.x0 - 0.85
                            || x > pad.bbox.x1 + 0.85
                            || y < pad.bbox.y0 - 0.85
                            || y > pad.bbox.y1 + 0.85
                        {
                            continue;
                        }
                        let raw_d = -pt_poly_signed_dist(p, &pad.poly);
                        let extra = if pad.clr > 0.105 { pad.clr + 0.01 - 0.105 } else { 0.0 };
                        let d = (raw_d - extra) as f32;
                        insert_top2(&mut sd, (pad.net_id + 1) as u16, d);
                    }

                    board.fixed_seg_grid[layer].query_pt(p, 0.85, &mut cand_segs, &mut seen_segs, stamp);
                    for &sid in &cand_segs {
                        let seg = &board.fixed_segs[sid];
                        let d = (pt_seg_dist(p, seg.a, seg.b) - seg.width * 0.5) as f32;
                        insert_top2(&mut sd, (seg.net_id + 1) as u16, d);
                    }

                    for fv in &board.fixed_vias {
                        if (x - fv.xy.x).abs() < 0.85 && (y - fv.xy.y).abs() < 0.85 {
                            let d = (dist(p, fv.xy) - VIA_PAD_R) as f32;
                            insert_top2(&mut sd, (fv.net_id + 1) as u16, d);
                        }
                    }

                    for r in &reg_on_l {
                        if x >= r.2.x0 - 0.85
                            && x <= r.2.x1 + 0.85
                            && y >= r.2.y0 - 0.85
                            && y <= r.2.y1 + 0.85
                        {
                            let d = -pt_poly_signed_dist(p, r.3) as f32;
                            insert_top2(&mut sd, (r.1 + 1) as u16, d);
                        }
                    }

                    row[ix] = sd;
                }
            });
        }

        // Precompute edge_dist, npth_dist, pth_hole, and per-layer hv_dist [F, B]
        let mut hv_dist_f = vec![100.0f32; NCELLS];
        let mut hv_dist_b = vec![100.0f32; NCELLS];
        let hv_pads_f: Vec<&crate::model::Pad> = board.pads.iter().filter(|p| p.layer == LAYER_F && board.nets[p.net_id].is_hv).collect();
        let hv_pads_b: Vec<&crate::model::Pad> = board.pads.iter().filter(|p| p.layer == LAYER_B && board.nets[p.net_id].is_hv).collect();
        let mut edge_dist = vec![0.0f32; NCELLS];
        let mut npth_dist = vec![100.0f32; NCELLS];
        let mut pth_hole = vec![StaticDist::default(); NCELLS];
        let npth_holes: Vec<_> = board.holes.iter().filter(|h| h.npth).collect();
        let pth_holes: Vec<_> = board.holes.iter().filter(|h| !h.npth).collect();
        let edge_polys = &board.edge;

        edge_dist
            .par_chunks_mut(GW)
            .zip(npth_dist.par_chunks_mut(GW))
            .zip(pth_hole.par_chunks_mut(GW))
            .zip(hv_dist_f.par_chunks_mut(GW))
            .zip(hv_dist_b.par_chunks_mut(GW))
            .enumerate()
            .for_each(|(iy, ((((erow, nrow), hrow), hvf), hvb))| {
                let y = wy(iy);
                for ix in 0..GW {
                    let x = wx(ix);
                    let p = Pt::new(x, y);
                    let mut ed = f64::NEG_INFINITY;
                    for ep in edge_polys {
                        let d = pt_poly_signed_dist(p, ep);
                        if d > ed {
                            ed = d;
                        }
                    }
                    erow[ix] = ed as f32;

                    let mut nd = 100.0f64;
                    for nh in &npth_holes {
                        let ext = nh.half_extent() + 1.5;
                        if (x - nh.xy.x).abs() < ext && (y - nh.xy.y).abs() < ext {
                            let d = nh.dist_from_pt(p);
                            if d < nd {
                                nd = d;
                            }
                        }
                    }
                    nrow[ix] = nd as f32;

                    let mut sd = StaticDist::default();
                    for ph in &pth_holes {
                        let ext = ph.half_extent() + 1.0;
                        if (x - ph.xy.x).abs() < ext && (y - ph.xy.y).abs() < ext {
                            let d = ph.dist_from_pt(p) as f32;
                            if let Some(nid) = ph.net_id {
                                insert_top2(&mut sd, (nid + 1) as u16, d);
                            }
                        }
                    }
                    for fv in &board.fixed_vias {
                        if (x - fv.xy.x).abs() < 1.0 && (y - fv.xy.y).abs() < 1.0 {
                            let d = (dist(p, fv.xy) - VIA_DRILL_R) as f32;
                            insert_top2(&mut sd, (fv.net_id + 1) as u16, d);
                        }
                    }
                    hrow[ix] = sd;

                    let mut hdf = 100.0f64;
                    let mut hdb = 100.0f64;
                    if x < 28.0 {
                        for hp in &hv_pads_f {
                            if x >= hp.bbox.x0 - 0.8 && x <= hp.bbox.x1 + 0.8 && y >= hp.bbox.y0 - 0.8 && y <= hp.bbox.y1 + 0.8 {
                                let d = -pt_poly_signed_dist(p, &hp.poly);
                                if d < hdf { hdf = d; }
                            }
                        }
                        for hp in &hv_pads_b {
                            if x >= hp.bbox.x0 - 0.8 && x <= hp.bbox.x1 + 0.8 && y >= hp.bbox.y0 - 0.8 && y <= hp.bbox.y1 + 0.8 {
                                let d = -pt_poly_signed_dist(p, &hp.poly);
                                if d < hdb { hdb = d; }
                            }
                        }
                    }
                    hvf[ix] = hdf as f32;
                    hvb[ix] = hdb as f32;
                }
            });

        // Precompute flags
        let mut flags = vec![0u16; TOTAL_CELLS];

        // Find In1/In2 GND and AGND zone polygons
        let mut gnd_polys: Vec<&[Pt]> = Vec::new();
        let mut agnd_polys: Vec<&[Pt]> = Vec::new();
        let mut b3v3_polys: Vec<&[Pt]> = Vec::new();
        let mut mcu_3v3_layer = crate::model::LAYER_B;
        for z in &board.zones {
            if z.name == "In1 GND" || z.name == "In2 GND" {
                for p in &z.polys {
                    gnd_polys.push(p.as_slice());
                }
            } else if z.name == "In1 AGND" || z.name == "In2 AGND" {
                for p in &z.polys {
                    agnd_polys.push(p.as_slice());
                }
            } else if z.name == "In2 +3V3_DIG under MCU" || z.name == "B +3V3_DIG under MCU" {
                if z.layers[crate::model::LAYER_IN2] {
                    mcu_3v3_layer = crate::model::LAYER_IN2;
                }
                for p in &z.polys {
                    b3v3_polys.push(p.as_slice());
                }
            }
        }
        // Deduplicate identical polys
        gnd_polys.truncate(1);
        agnd_polys.truncate(1);

        let no_track_areas: Vec<(usize, Vec<Pt>)> = board
            .areas
            .iter()
            .filter(|a| a.no_tracks)
            .flat_map(|a| {
                a.polys.iter().flat_map(move |poly| {
                    (0..4)
                        .filter(move |&l| a.layers[l])
                        .map(move |l| (l, poly.clone()))
                })
            })
            .collect();

        let no_via_areas: Vec<&[Pt]> = board
            .areas
            .iter()
            .filter(|a| a.no_vias || a.no_pour && a.name.contains("keepout"))
            .flat_map(|a| a.polys.iter().map(|p| p.as_slice()))
            .collect();

        let mcu_core_polys: Vec<&[Pt]> = board
            .areas
            .iter()
            .filter(|a| a.name == "mcu_core_b")
            .flat_map(|a| a.polys.iter().map(|p| p.as_slice()))
            .collect();

        // Find Y1 crystal bounding box on F.Cu
        let mut y1_x0 = f64::INFINITY;
        let mut y1_x1 = f64::NEG_INFINITY;
        let mut y1_y0 = f64::INFINITY;
        let mut y1_y1 = f64::NEG_INFINITY;
        for p in &board.pads {
            if p.ref_name == "Y1" {
                y1_x0 = y1_x0.min(p.bbox.x0);
                y1_x1 = y1_x1.max(p.bbox.x1);
                y1_y0 = y1_y0.min(p.bbox.y0);
                y1_y1 = y1_y1.max(p.bbox.y1);
            }
        }
        let has_y1 = y1_x0.is_finite();

        let b3v3_spokes: Vec<(Pt, Pt)> = board
            .fixed_vias
            .iter()
            .filter(|v| {
                board.net_name(v.net_id) == "+3V3_DIG"
                    && (v.xy.x - board.ux).abs() < 4.4
                    && (v.xy.y - board.uy).abs() < 4.4
            })
            .map(|v| {
                let inner = Pt::new(
                    v.xy.x.clamp(board.ux - 1.5, board.ux + 1.5),
                    v.xy.y.clamp(board.uy - 1.5, board.uy + 1.5),
                );
                (v.xy, inner)
            })
            .collect();

        let smd_pads_all: Vec<&crate::model::Pad> = board
            .pads
            .iter()
            .filter(|p| !p.pth && !p.is_thermal_ep)
            .collect();
        let mut smd_grid = crate::geom::SpatialGrid::new(1.0);
        for (i, p) in smd_pads_all.iter().enumerate() {
            smd_grid.insert(i, p.bbox);
        }

        // Fill per-(iy) flags across all 4 layers
        let mut flag_rows = vec![vec![0u16; 4 * GW]; GH];
        flag_rows.par_iter_mut().enumerate().for_each(|(iy, row)| {
            let y = wy(iy);
            let mut cand_smd = Vec::new();
            let mut seen_smd = vec![0u32; smd_pads_all.len()];
            let mut stamp = 0u32;

            for ix in 0..GW {
                let x = wx(ix);
                let p = Pt::new(x, y);
                let c = cidx(ix, iy);
                let ed = edge_dist[c] as f64;
                let nd = npth_dist[c] as f64;

                let mut base_fl: u16 = 0;
                if x < 30.8 {
                    base_fl |= FLG_NOSE;
                }
                if ed < 0.305 + VIA_PAD_R || nd < 0.255 + VIA_PAD_R {
                    base_fl |= FLG_NO_VIA;
                }
                let mdx = (x - board.ux).abs();
                let mdy = (y - board.uy).abs();
                if mdx < 2.85 && mdy < 2.85 {
                    base_fl |= FLG_MCU_CORE;
                } else if mcu_core_polys.iter().any(|poly| pt_poly_signed_dist(p, poly) > -0.09) {
                    base_fl |= FLG_MCU_COLLAR;
                }
                if b3v3_polys.iter().any(|poly| in_poly(p, poly)) {
                    base_fl |= FLG_B_3V3_CORE;
                }

                // Check if inside or too close to any SMD pad (or inside pad bbox)
                stamp += 1;
                smd_grid.query_pt(p, 0.22, &mut cand_smd, &mut seen_smd, stamp);
                for &sid in &cand_smd {
                    let sp = smd_pads_all[sid];
                    if x >= sp.bbox.x0 - 0.05
                        && x <= sp.bbox.x1 + 0.05
                        && y >= sp.bbox.y0 - 0.05
                        && y <= sp.bbox.y1 + 0.05
                    {
                        base_fl |= FLG_IN_SMD_PAD | FLG_NO_VIA;
                        break;
                    }
                    if x >= sp.bbox.x0 - 0.22
                        && x <= sp.bbox.x1 + 0.22
                        && y >= sp.bbox.y0 - 0.22
                        && y <= sp.bbox.y1 + 0.22
                    {
                        if pt_poly_signed_dist(p, &sp.poly) > -0.15 {
                            base_fl |= FLG_IN_SMD_PAD | FLG_NO_VIA;
                            break;
                        }
                    }
                }

                // Check no_via_areas
                if (base_fl & FLG_NO_VIA) == 0 {
                    for poly in &no_via_areas {
                        if pt_poly_signed_dist(p, poly) > -0.25 {
                            base_fl |= FLG_NO_VIA;
                            break;
                        }
                    }
                }

                // Valid GND / AGND via site checks (must clear NO_VIA and NPTH/edge)
                if (base_fl & FLG_NO_VIA) == 0 && ed >= 0.35 + VIA_PAD_R && nd >= 0.26 + VIA_PAD_R {
                    let agnd_sd = agnd_polys
                        .iter()
                        .map(|poly| pt_poly_signed_dist(p, poly))
                        .fold(f64::NEG_INFINITY, f64::max);
                    let gnd_sd = gnd_polys
                        .iter()
                        .map(|poly| pt_poly_signed_dist(p, poly))
                        .fold(f64::NEG_INFINITY, f64::max);
                    // Allow AGND plane vias across the main AGND island (x >= afe_cutout_x.1, inset >= 0.42 mm
                    // so vias stay inside In1 AGND's 0.40 mm clearance + 0.14 mm min_thickness edge) AND inside
                    // the 4-layer center AGND tongue east of J5.2 (x >= 18.0, where agnd_sd >= 0.28 keeps
                    // vias strictly within |y| <= 0.87 mm, clearing R1/R1B HV pads by ~0.70 mm).
                    let min_agnd_sd = if x < board.afe_cutout_x.1 { 0.28 } else { 0.42 };
                    if agnd_sd >= min_agnd_sd && x >= 18.0 {
                        base_fl |= FLG_VALID_AGND_VIA;
                    } else if gnd_sd >= 0.28 && agnd_sd <= -0.66 {
                        base_fl |= FLG_VALID_GND_VIA;
                    }
                }

                for layer in 0..4 {
                    let mut fl = base_fl;
                    if layer == LAYER_IN1 {
                        fl |= FLG_NO_TRACK;
                    }
                    for (nl, poly) in &no_track_areas {
                        if *nl == layer && pt_poly_signed_dist(p, poly) > -0.28 {
                            fl |= FLG_NO_TRACK;
                            break;
                        }
                    }
                    if layer == LAYER_F {
                        if x >= 31.0 && x <= 62.5 && y <= 4.45 {
                            fl |= FLG_AFE_TOP_DIG;
                        }
                        if has_y1 && x >= y1_x0 - 0.2 && x <= y1_x1 + 0.2 && y >= y1_y0 - 0.2 && y <= y1_y1 + 0.2 {
                            fl |= FLG_XTAL_F;
                        }
                        for r in &reg_zones {
                            if r.0 == LAYER_F && pt_poly_signed_dist(p, r.3) > -0.15 {
                                fl |= FLG_REG_ZONE | FLG_NO_VIA;
                                break;
                            }
                        }
                    } else if layer == mcu_3v3_layer {
                        if b3v3_spokes.iter().any(|&(a, b)| pt_seg_dist(p, a, b) <= 0.55) {
                            fl |= FLG_B_3V3_SPOKE;
                        }
                    }
                    row[layer * GW + ix] = fl;
                }
            }
        });

        for iy in 0..GH {
            for layer in 0..4 {
                let dst = &mut flags[layer * NCELLS + iy * GW..layer * NCELLS + (iy + 1) * GW];
                dst.copy_from_slice(&flag_rows[iy][layer * GW..(layer + 1) * GW]);
            }
        }

        let compute_via_dist = |flag: u16| -> Vec<f32> {
            let mut seeds_mask = vec![0u8; NCELLS];
            let mut any_seed = false;
            for c in 0..NCELLS {
                if (flags[c] & flag) != 0 {
                    seeds_mask[c] = 1;
                    any_seed = true;
                }
            }
            if any_seed {
                if let Some(d2) = crate::gpu::try_edt_2d(&seeds_mask, GW, GH) {
                    let scale = (RES * 0.99) as f32;
                    return d2
                        .into_iter()
                        .map(|v| if v >= 0x3FFF_FFFF { f32::INFINITY } else { (v as f32).sqrt() * scale })
                        .collect();
                }
            }
            let mut d = vec![f32::INFINITY; NCELLS];
            let mut q = std::collections::VecDeque::with_capacity(65536);
            for c in 0..NCELLS {
                if seeds_mask[c] != 0 {
                    d[c] = 0.0;
                    q.push_back(c);
                }
            }
            let step = (RES * 0.70) as f32;
            while let Some(c) = q.pop_front() {
                let nd = d[c] + step;
                let ix = c % GW;
                let iy = c / GW;
                if ix > 0 && nd < d[c - 1] { d[c - 1] = nd; q.push_back(c - 1); }
                if ix + 1 < GW && nd < d[c + 1] { d[c + 1] = nd; q.push_back(c + 1); }
                if iy > 0 && nd < d[c - GW] { d[c - GW] = nd; q.push_back(c - GW); }
                if iy + 1 < GH && nd < d[c + GW] { d[c + GW] = nd; q.push_back(c + GW); }
            }
            d
        };
        let gnd_via_dist = compute_via_dist(FLG_VALID_GND_VIA);
        let agnd_via_dist = compute_via_dist(FLG_VALID_AGND_VIA);

        let via_disk = disk_offsets(0.340);
        let mut grid = Self {
            static_cu,
            hv_dist: [hv_dist_f, hv_dist_b],
            edge_dist,
            npth_dist,
            pth_hole,
            flags,
            gnd_via_dist,
            agnd_via_dist,
            occ: vec![CellOcc::default(); TOTAL_CELLS],
            extra_occ: HashMap::new(),
            hist: vec![0.0f32; TOTAL_CELLS],
            via_stamp_offsets: via_disk.clone(),
            via_check_offsets: via_disk,
            mcu_3v3_layer,
        };

        // Stamp fixed regulator_ck vias (cannot be ripped up)
        for v in &board.fixed_vias {
            grid.stamp_via_fixed(v.net_id, v.xy);
        }
        grid
    }

    pub fn add_hv_segments(&mut self, segs: &[(usize, Pt, Pt, f64)]) {
        if segs.is_empty() {
            return;
        }
        let max_ix = (gx(30.0) as usize).min(GW - 1);
        for iy in 0..GH {
            let y = wy(iy);
            for ix in 0..=max_ix {
                let x = wx(ix);
                let p = Pt::new(x, y);
                let c = cidx(ix, iy);
                let mut best_f = self.hv_dist[0][c] as f64;
                let mut best_b = self.hv_dist[1][c] as f64;
                for &(layer, a, b, w) in segs {
                    let d = pt_seg_dist(p, a, b) - w * 0.5;
                    if layer == LAYER_F && d < best_f {
                        best_f = d;
                    } else if layer == LAYER_B && d < best_b {
                        best_b = d;
                    }
                }
                self.hv_dist[0][c] = best_f as f32;
                self.hv_dist[1][c] = best_b as f32;
            }
        }
    }

    pub fn stamp_via_fixed(&mut self, net_id: usize, xy: Pt) {
        let ix = gx(xy.x);
        let iy = gy(xy.y);
        let offsets = self.via_stamp_offsets.clone();
        for layer in 0..4 {
            for &(dx, dy) in &offsets {
                let nx = ix + dx;
                let ny = iy + dy;
                if nx >= 0 && nx < GW as isize && ny >= 0 && ny < GH as isize {
                    let li = lidx(layer, cidx(nx as usize, ny as usize));
                    self.add_occ(li, net_id);
                }
            }
        }
    }

    pub fn block_vias_near_pre_route(
        &mut self,
        segs: &[crate::model::Seg],
        arcs: &[crate::model::ArcSeg],
    ) {
        let mut mark_seg = |a: Pt, b: Pt, rad: f64| {
            let x0 = gx(a.x.min(b.x) - rad).max(0) as usize;
            let x1 = gx(a.x.max(b.x) + rad).min((GW - 1) as isize) as usize;
            let y0 = gy(a.y.min(b.y) - rad).max(0) as usize;
            let y1 = gy(a.y.max(b.y) + rad).min((GH - 1) as isize) as usize;
            for iy in y0..=y1 {
                let py = wy(iy);
                for ix in x0..=x1 {
                    let pt = Pt::new(wx(ix), py);
                    if pt_seg_dist(pt, a, b) < rad {
                        let c = cidx(ix, iy);
                        for l in 0..4 {
                            self.flags[lidx(l, c)] |= FLG_NO_VIA;
                        }
                    }
                }
            }
        };
        for s in segs {
            let rad = VIA_DRILL_R + 0.258 + s.width * 0.5;
            mark_seg(s.a, s.b, rad);
        }
        for arc in arcs {
            let rad = VIA_DRILL_R + 0.258 + arc.width * 0.5;
            for cw in arc.to_chords(0.05).windows(2) {
                mark_seg(cw[0], cw[1], rad);
            }
        }
    }

    #[inline]
    pub fn add_occ(&mut self, li: usize, net_id: usize) {
        let nid = (net_id + 1) as u16;
        let o = &mut self.occ[li];
        for i in 0..4 {
            if o.nets[i] == nid {
                o.cnts[i] = o.cnts[i].saturating_add(1);
                return;
            }
            if o.nets[i] == 0 {
                o.nets[i] = nid;
                o.cnts[i] = 1;
                o.n_distinct += 1;
                return;
            }
        }
        let vec = self.extra_occ.entry(li).or_default();
        for (en, ec) in vec.iter_mut() {
            if *en == nid {
                *ec = ec.saturating_add(1);
                return;
            }
        }
        vec.push((nid, 1));
        o.n_distinct = o.n_distinct.saturating_add(1);
    }

    #[inline]
    pub fn remove_occ(&mut self, li: usize, net_id: usize) {
        let nid = (net_id + 1) as u16;
        let o = &mut self.occ[li];
        for i in 0..4 {
            if o.nets[i] == nid {
                if o.cnts[i] > 1 {
                    o.cnts[i] -= 1;
                } else {
                    o.nets[i] = 0;
                    o.cnts[i] = 0;
                    o.n_distinct -= 1;
                    // Compact from extra_occ if available
                    if let Some(vec) = self.extra_occ.get_mut(&li) {
                        if let Some((en, ec)) = vec.pop() {
                            o.nets[i] = en;
                            o.cnts[i] = ec;
                            if vec.is_empty() {
                                self.extra_occ.remove(&li);
                            }
                        }
                    }
                }
                return;
            }
        }
        if let Some(vec) = self.extra_occ.get_mut(&li) {
            if let Some(pos) = vec.iter().position(|(en, _)| *en == nid) {
                if vec[pos].1 > 1 {
                    vec[pos].1 -= 1;
                } else {
                    vec.swap_remove(pos);
                    o.n_distinct -= 1;
                    if vec.is_empty() {
                        self.extra_occ.remove(&li);
                    }
                }
            }
        }
    }

    #[inline]
    pub fn foreign_occ_count(&self, li: usize, net_id: usize) -> usize {
        let o = &self.occ[li];
        if o.n_distinct == 0 {
            return 0;
        }
        let nid = (net_id + 1) as u16;
        if o.n_distinct == 1 {
            for i in 0..4 {
                if o.nets[i] != 0 {
                    return if o.nets[i] == nid { 0 } else { 1 };
                }
            }
        }
        let mut has_self = false;
        for i in 0..4 {
            if o.nets[i] == nid {
                has_self = true;
                break;
            }
        }
        if !has_self {
            if let Some(vec) = self.extra_occ.get(&li) {
                has_self = vec.iter().any(|(en, _)| *en == nid);
            }
        }
        (o.n_distinct as usize) - (if has_self { 1 } else { 0 })
    }

    #[inline]
    pub fn has_net_occ(&self, li: usize, net_id: usize) -> bool {
        let o = &self.occ[li];
        if o.n_distinct == 0 {
            return false;
        }
        let nid = (net_id + 1) as u16;
        if o.nets.contains(&nid) {
            return true;
        }
        if let Some(extra) = self.extra_occ.get(&li) {
            return extra.iter().any(|&(n, _)| n == nid);
        }
        false
    }

    #[inline]
    pub fn is_shared(&self, li: usize) -> bool {
        self.occ[li].n_distinct > 1
    }

    #[inline]
    pub fn static_track_legal(&self, board: &BoardModel, net_id: usize, layer: usize, c: usize, width: f64, near_own_target: bool) -> bool {
        let net = &board.nets[net_id];
        let li = lidx(layer, c);
        let fl = self.flags[li];
        if (fl & FLG_NO_TRACK) != 0 {
            return false;
        }
        if (fl & FLG_NOSE) != 0 && !net.is_nose_ok {
            return false;
        }
        if (fl & FLG_MCU_CORE) != 0 && !matches!(net.name.as_str(), "+3V3_DIG" | "+1V1_CORE" | "GND") {
            return false;
        }
        if (fl & FLG_XTAL_F) != 0 && net.role != NetRole::Crystal && net.name != "GND" {
            return false;
        }
        if (fl & FLG_REG_ZONE) != 0 && !matches!(net.name.as_str(), "+3V3_DIG" | "+1V1_CORE" | "GND" | "VREG_LX") {
            return false;
        }
        if (fl & FLG_B_3V3_SPOKE) != 0 && net.name != "+3V3_DIG" {
            return false;
        }
        let hw = width * 0.5;
        let ed = self.edge_dist[c] as f64;
        if ed < 0.312 + hw {
            return false;
        }
        let nd = self.npth_dist[c] as f64;
        if nd < 0.268 + hw {
            return false;
        }
        let pth_d = self.pth_hole[c].foreign_dist(net_id);
        if pth_d < 0.268 + hw {
            return false;
        }

        let fcu = self.static_cu[li].foreign_dist(net_id);
        let need = if net.is_hv {
            0.42 + hw
        } else if net.is_analog {
            0.140 + hw
        } else {
            0.105 + hw
        };
        if !net.is_hv && (layer == LAYER_F || layer == LAYER_B) {
            let hvd = self.hv_dist[if layer == LAYER_F { 0 } else { 1 }][c] as f64;
            if hvd < 0.42 + hw {
                return false;
            }
        }
        if fcu < need {
            // Allow if we are strictly inside our own pad (or exiting it) and still above fab floor 0.095
            if near_own_target && fcu >= 0.098 + hw {
                return true;
            }
            return false;
        }
        true
    }

    #[inline]
    pub fn static_via_legal(&self, board: &BoardModel, net_id: usize, c: usize) -> bool {
        let net = &board.nets[net_id];
        let fl0 = self.flags[lidx(0, c)];
        if (fl0 & FLG_NO_VIA) != 0 {
            return false;
        }
        if (fl0 & FLG_NOSE) != 0 && !net.is_nose_ok {
            return false;
        }
        if (fl0 & FLG_MCU_CORE) != 0 && !matches!(net.name.as_str(), "+3V3_DIG" | "+1V1_CORE" | "GND") {
            return false;
        }
        if (fl0 & FLG_XTAL_F) != 0 && net.role != NetRole::Crystal {
            return false;
        }
        if (self.flags[lidx(self.mcu_3v3_layer, c)] & FLG_B_3V3_SPOKE) != 0 && net.name != "+3V3_DIG" {
            return false;
        }
        if !net.is_hv {
            let hvd = (self.hv_dist[0][c].min(self.hv_dist[1][c])) as f64;
            if hvd < 0.42 + VIA_PAD_R {
                return false;
            }
        }
        let ed = self.edge_dist[c] as f64;
        if ed < 0.31 + VIA_PAD_R {
            return false;
        }
        let nd = self.npth_dist[c] as f64;
        if nd < 0.258 + VIA_PAD_R {
            return false;
        }
        // Check PTH drill clearances (both foreign and same-net hole_to_hole)
        let pth_f = self.pth_hole[c].foreign_dist(net_id);
        if pth_f < 0.26 + VIA_PAD_R {
            return false;
        }
        let pth_o = self.pth_hole[c].own_dist(net_id);
        if pth_o < 0.26 + VIA_DRILL_R {
            return false;
        }
        // Check static copper on all 4 layers (both pad clearance 0.11+0.225 and hole clearance 0.26+0.125 = 0.385!)
        let need_cu = if net.is_hv { 0.42 + VIA_PAD_R } else { 0.385 };
        for layer in 0..4 {
            let li = lidx(layer, c);
            if (self.flags[li] & FLG_REG_ZONE) != 0 {
                return false;
            }
            if self.static_cu[li].foreign_dist(net_id) < need_cu {
                return false;
            }
        }
        true
    }
}
