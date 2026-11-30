use std::collections::VecDeque;
use rayon::prelude::*;

use crate::geom::{dist, in_poly, pt_seg_dist, seg_poly_dist, BBox, Pt};
use crate::grid::{cidx, gx, gy, lidx, wx, wy, GH, GW, NCELLS, RES, TOTAL_CELLS};
use crate::model::{ArcSeg, BoardModel, PolyZone, Seg, Via, LAYER_F};

const EDT_INF: u32 = 0x3FFF_FFFF;

/// Exact 1D Felzenszwalb-Huttenlocher squared Euclidean Distance Transform pass.
fn edt_1d(f: &[u32], d: &mut [u32], v: &mut [usize], z: &mut [f64]) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        let fq = f[q] as f64;
        if fq >= 1e14 {
            continue;
        }
        loop {
            let r = v[k];
            let fr = f[r] as f64;
            let s = ((fq + (q * q) as f64) - (fr + (r * r) as f64))
                / (2.0 * (q as f64 - r as f64));
            if s <= z[k] {
                if k == 0 {
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = f64::INFINITY;
                break;
            }
        }
        if k == 0 && (f[v[0]] as f64) >= 1e14 {
            v[0] = q;
            z[0] = f64::NEG_INFINITY;
            z[1] = f64::INFINITY;
        }
    }
    let mut k = 0usize;
    for q in 0..n {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let r = v[k];
        let fr = f[r];
        if fr >= EDT_INF {
            d[q] = EDT_INF;
        } else {
            let diff = q as isize - r as isize;
            d[q] = fr.saturating_add((diff * diff) as u32);
        }
    }
}

/// 2D squared EDT over `occ` (`0` = empty, `!= 0` = seed with distance 0).
pub fn edt_2d(occ: &[u8], w: usize, h: usize) -> Vec<u32> {
    let mut tmp = vec![EDT_INF; w * h];
    let mut out = vec![EDT_INF; w * h];
    let max_dim = w.max(h);
    let mut f = vec![0u32; max_dim];
    let mut d = vec![0u32; max_dim];
    let mut v = vec![0usize; max_dim];
    let mut z = vec![0.0f64; max_dim + 1];

    for x in 0..w {
        for y in 0..h {
            f[y] = if occ[y * w + x] != 0 { 0 } else { EDT_INF };
        }
        edt_1d(&f[..h], &mut d[..h], &mut v[..h], &mut z[..h + 1]);
        for y in 0..h {
            tmp[y * w + x] = d[y];
        }
    }
    for y in 0..h {
        let row = &tmp[y * w..(y + 1) * w];
        edt_1d(row, &mut d[..w], &mut v[..w], &mut z[..w + 1]);
        out[y * w..(y + 1) * w].copy_from_slice(&d[..w]);
    }
    out
}

/// 4-connected BFS Connected-Component Labeling on `walkable` (`1` = walkable).
pub fn ccl_2d(walkable: &[u8], w: usize, h: usize) -> (Vec<i32>, usize) {
    let n = w * h;
    let mut labels = vec![-1i32; n];
    let mut q = VecDeque::with_capacity(4096);
    let mut comp_count = 0usize;

    for start in 0..n {
        if walkable[start] == 0 || labels[start] >= 0 {
            continue;
        }
        let cid = comp_count as i32;
        comp_count += 1;
        labels[start] = cid;
        q.clear();
        q.push_back(start);
        while let Some(cur) = q.pop_front() {
            let x = cur % w;
            let y = cur / w;
            if x + 1 < w && walkable[cur + 1] != 0 && labels[cur + 1] < 0 {
                labels[cur + 1] = cid;
                q.push_back(cur + 1);
            }
            if x > 0 && walkable[cur - 1] != 0 && labels[cur - 1] < 0 {
                labels[cur - 1] = cid;
                q.push_back(cur - 1);
            }
            if y + 1 < h && walkable[cur + w] != 0 && labels[cur + w] < 0 {
                labels[cur + w] = cid;
                q.push_back(cur + w);
            }
            if y > 0 && walkable[cur - w] != 0 && labels[cur - w] < 0 {
                labels[cur - w] = cid;
                q.push_back(cur - w);
            }
        }
    }
    (labels, comp_count)
}

#[inline]
fn rasterize_disk(buf: &mut [u8], bx0: usize, by0: usize, zw: usize, zh: usize, cx_mm: f64, cy_mm: f64, r_mm: f64) {
    let i0 = (gx(cx_mm - r_mm) as isize).max(bx0 as isize) as usize;
    let i1 = (gx(cx_mm + r_mm) as isize).min((bx0 + zw - 1) as isize) as usize;
    let j0 = (gy(cy_mm - r_mm) as isize).max(by0 as isize) as usize;
    let j1 = (gy(cy_mm + r_mm) as isize).min((by0 + zh - 1) as isize) as usize;
    let r2 = r_mm * r_mm + 1e-9;
    for iy in j0..=j1 {
        let dy = wy(iy) - cy_mm;
        let row = (iy - by0) * zw;
        for ix in i0..=i1 {
            let dx = wx(ix) - cx_mm;
            if dx * dx + dy * dy <= r2 {
                buf[row + (ix - bx0)] = 1;
            }
        }
    }
}

#[inline]
fn rasterize_capsule(buf: &mut [u8], bx0: usize, by0: usize, zw: usize, zh: usize, a: Pt, b: Pt, r_mm: f64) {
    let i0 = (gx(a.x.min(b.x) - r_mm) as isize).max(bx0 as isize) as usize;
    let i1 = (gx(a.x.max(b.x) + r_mm) as isize).min((bx0 + zw - 1) as isize) as usize;
    let j0 = (gy(a.y.min(b.y) - r_mm) as isize).max(by0 as isize) as usize;
    let j1 = (gy(a.y.max(b.y) + r_mm) as isize).min((by0 + zh - 1) as isize) as usize;
    for iy in j0..=j1 {
        let y = wy(iy);
        let row = (iy - by0) * zw;
        for ix in i0..=i1 {
            let x = wx(ix);
            if pt_seg_dist(Pt::new(x, y), a, b) <= r_mm + 1e-6 {
                buf[row + (ix - bx0)] = 1;
            }
        }
    }
}

#[inline]
fn rasterize_poly(buf: &mut [u8], bx0: usize, by0: usize, zw: usize, zh: usize, poly: &[Pt], expand_mm: f64) {
    let bb = BBox::from_pts(poly).expanded(expand_mm);
    let i0 = (gx(bb.x0) as isize).max(bx0 as isize) as usize;
    let i1 = (gx(bb.x1) as isize).min((bx0 + zw - 1) as isize) as usize;
    let j0 = (gy(bb.y0) as isize).max(by0 as isize) as usize;
    let j1 = (gy(bb.y1) as isize).min((by0 + zh - 1) as isize) as usize;
    for iy in j0..=j1 {
        let y = wy(iy);
        let row = (iy - by0) * zw;
        for ix in i0..=i1 {
            let p = Pt::new(wx(ix), y);
            if in_poly(p, poly) || (expand_mm > 0.0 && crate::geom::pt_poly_dist(p, poly) <= expand_mm + 1e-6) {
                buf[row + (ix - bx0)] = 1;
            }
        }
    }
}

#[allow(dead_code)]
pub struct FilledZones {
    pub owner_net: Vec<i32>,   // [4 * NCELLS], -1 = empty
    pub island_id: Vec<i32>,   // [4 * NCELLS], -1 = none
    pub island_nets: Vec<usize>,
    pub island_layers: Vec<usize>,
    pub island_samples: Vec<Pt>,
    pub island_anchored: Vec<bool>,
}

impl FilledZones {
    pub fn compute(
        board: &BoardModel,
        segs: &[Seg],
        arcs: &[ArcSeg],
        vias: &[Via],
        power_polys: &[PolyZone],
    ) -> Self {
        Self::compute_opts(board, segs, arcs, vias, power_polys, false)
    }

    pub fn compute_opts(
        board: &BoardModel,
        segs: &[Seg],
        arcs: &[ArcSeg],
        vias: &[Via],
        power_polys: &[PolyZone],
        keep_unanchored: bool,
    ) -> Self {
        let mut owner_net = vec![-1i32; TOTAL_CELLS];
        let mut island_id = vec![-1i32; TOTAL_CELLS];
        let mut island_nets = Vec::new();
        let mut island_layers = Vec::new();
        let mut island_samples = Vec::new();
        let mut island_anchored = Vec::new();

        #[derive(Clone)]
        struct JobZone<'a> {
            net_id: usize,
            priority: i32,
            clearance: f64,
            erode_r2: u32,
            polys: &'a [Vec<Pt>],
            poly_single: Option<&'a Vec<Pt>>,
        }

        let mut all_jobs: Vec<(i32, usize, usize, bool)> = Vec::new(); // (priority, idx, layer, is_power_poly)
        for (zi, z) in board.zones.iter().enumerate() {
            for l in 0..4 {
                if z.layers[l] {
                    all_jobs.push((z.priority, zi, l, false));
                }
            }
        }
        for (pi, pz) in power_polys.iter().enumerate() {
            all_jobs.push((pz.priority, pi, pz.layer, true));
        }
        all_jobs.sort_by(|a, b| {
            b.0.cmp(&a.0)
                .then_with(|| a.3.cmp(&b.3))
                .then_with(|| a.1.cmp(&b.1))
                .then_with(|| a.2.cmp(&b.2))
        });

        // Flatten arcs into chord segments for carving & anchor checking
        let mut arc_chords: Vec<Seg> = Vec::with_capacity(arcs.len() * 8);
        for a in arcs {
            let pts = a.to_chords(0.18);
            for w in pts.windows(2) {
                arc_chords.push(Seg {
                    net_id: a.net_id,
                    layer: a.layer,
                    width: a.width,
                    a: w[0],
                    b: w[1],
                    fixed: a.fixed,
                });
            }
        }

        let mut segs_by_layer: [Vec<&Seg>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
        for s in segs {
            segs_by_layer[s.layer].push(s);
        }
        for s in &arc_chords {
            segs_by_layer[s.layer].push(s);
        }
        let mut pads_by_layer: [Vec<&crate::model::Pad>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
        for p in &board.pads {
            pads_by_layer[p.layer].push(p);
        }

        // Precompute full board inside mask on NCELLS
        let mut no_pour_mask = vec![vec![0u8; NCELLS]; 4];
        for area in &board.areas {
            if !area.no_pour {
                continue;
            }
            for poly in &area.polys {
                for l in 0..4 {
                    if area.layers[l] {
                        rasterize_poly(&mut no_pour_mask[l], 0, 0, GW, GH, poly, 0.0);
                    }
                }
            }
        }

        let eng_opt = crate::gpu::global();
        let net_hv_ana = |nid: usize| -> u32 {
            let net = &board.nets[nid];
            (net.is_hv as u32) | ((net.is_analog as u32) << 1)
        };
        let layer_uploads: [Option<crate::gpu::GpuPourLayerUpload>; 4] = if let Some(ref eng) = eng_opt {
            let mut arr: [Option<crate::gpu::GpuPourLayerUpload>; 4] = [None, None, None, None];
            for lay in 0..4 {
                let mut caps = Vec::with_capacity(board.holes.len() + vias.len() + segs_by_layer[lay].len());
                for h in &board.holes {
                    let (ax, ay, bx, by) = if h.is_slot() {
                        (h.a.x, h.a.y, h.b.x, h.b.y)
                    } else {
                        (h.xy.x, h.xy.y, h.xy.x, h.xy.y)
                    };
                    caps.push(crate::gpu::GpuObsCapsule {
                        x0: ax as f32,
                        y0: ay as f32,
                        x1: bx as f32,
                        y1: by as f32,
                        base_r: h.r as f32,
                        min_hole_r: 0.0,
                        net_id: h.net_id.map(|id| id as u32).unwrap_or(u32::MAX),
                        flags: if h.npth { 4 } else { 8 },
                    });
                }
                for v in vias {
                    caps.push(crate::gpu::GpuObsCapsule {
                        x0: v.xy.x as f32,
                        y0: v.xy.y as f32,
                        x1: v.xy.x as f32,
                        y1: v.xy.y as f32,
                        base_r: (v.size * 0.5) as f32,
                        min_hole_r: (v.drill * 0.5 + 0.25) as f32,
                        net_id: v.net_id as u32,
                        flags: 16 | net_hv_ana(v.net_id),
                    });
                }
                for s in &segs_by_layer[lay] {
                    caps.push(crate::gpu::GpuObsCapsule {
                        x0: s.a.x as f32,
                        y0: s.a.y as f32,
                        x1: s.b.x as f32,
                        y1: s.b.y as f32,
                        base_r: (s.width * 0.5) as f32,
                        min_hole_r: 0.0,
                        net_id: s.net_id as u32,
                        flags: net_hv_ana(s.net_id),
                    });
                }
                let mut pads_meta = Vec::with_capacity(pads_by_layer[lay].len());
                let mut pad_verts: Vec<f32> = Vec::with_capacity(pads_by_layer[lay].len() * 8);
                for p in &pads_by_layer[lay] {
                    let v_start = (pad_verts.len() / 2) as u32;
                    for pt in &p.poly {
                        pad_verts.push(pt.x as f32);
                        pad_verts.push(pt.y as f32);
                    }
                    pads_meta.push(crate::gpu::GpuObsPadMeta {
                        v_start,
                        v_count: p.poly.len() as u32,
                        net_id: p.net_id as u32,
                        flags: net_hv_ana(p.net_id),
                        x0: p.bbox.x0 as f32,
                        y0: p.bbox.y0 as f32,
                        x1: p.bbox.x1 as f32,
                        y1: p.bbox.y1 as f32,
                        pad_clr: p.clr as f32,
                        _pad: 0.0,
                    });
                }
                arr[lay] = eng.upload_pour_layer(&caps, &pads_meta, &pad_verts).ok();
            }
            arr
        } else {
            [None, None, None, None]
        };

        let per_layer: Vec<(Vec<i32>, Vec<i32>, Vec<(usize, Pt, bool)>)> = (0..4usize)
            .into_par_iter()
            .map(|layer| {
                let mut l_owner = vec![-1i32; NCELLS];
                let mut l_isl = vec![-1i32; NCELLS];
                let mut l_isl_info: Vec<(usize, Pt, bool)> = Vec::new();
                let layer_jobs: Vec<(usize, bool)> = all_jobs
                    .iter()
                    .filter(|j| j.2 == layer)
                    .map(|j| (j.1, j.3))
                    .collect();

                for (zi, is_pp) in layer_jobs {
                    let jz = if is_pp {
                        let pz = &power_polys[zi];
                        JobZone {
                            net_id: pz.net_id,
                            priority: pz.priority,
                            clearance: pz.clearance,
                            erode_r2: 1, // already morphologically opened at 0.20 mm during GPU Voronoi growth
                            polys: &[],
                            poly_single: Some(&pz.outline),
                        }
                    } else {
                        let z = &board.zones[zi];
                        JobZone {
                            net_id: z.net_id,
                            priority: z.priority,
                            clearance: z.clearance,
                            erode_r2: 3,
                            polys: &z.polys,
                            poly_single: None,
                        }
                    };

                    let poly_list: Vec<&Vec<Pt>> = if let Some(ps) = jz.poly_single {
                        if ps.len() < 3 { continue; }
                        vec![ps]
                    } else {
                        if jz.polys.is_empty() { continue; }
                        jz.polys.iter().collect()
                    };

                    let mut bb = BBox::from_pts(poly_list[0]);
                    for poly in &poly_list[1..] {
                        let b2 = BBox::from_pts(poly);
                        bb.x0 = bb.x0.min(b2.x0);
                        bb.y0 = bb.y0.min(b2.y0);
                        bb.x1 = bb.x1.max(b2.x1);
                        bb.y1 = bb.y1.max(b2.y1);
                    }
                    let bx0 = (gx(bb.x0) as isize - 1).max(0) as usize;
                    let bx1 = (gx(bb.x1) as isize + 1).min((GW - 1) as isize) as usize;
                    let by0 = (gy(bb.y0) as isize - 1).max(0) as usize;
                    let by1 = (gy(bb.y1) as isize + 1).min((GH - 1) as isize) as usize;
                    let zw = bx1 - bx0 + 1;
                    let zh = by1 - by0 + 1;

                    let mut inside = vec![0u8; zw * zh];
                    for poly in &poly_list {
                        rasterize_poly(&mut inside, bx0, by0, zw, zh, poly, 0.0);
                    }

                    let mut blocked = vec![0u8; zw * zh];
                    for ry in 0..zh {
                        let iy = by0 + ry;
                        for rx in 0..zw {
                            let ix = bx0 + rx;
                            let idx = ry * zw + rx;
                            if inside[idx] == 0 || no_pour_mask[layer][cidx(ix, iy)] != 0 {
                                blocked[idx] = 1;
                            }
                        }
                    }

                    let mut hi_occ = vec![0u8; zw * zh];
                    let mut any_hi = false;
                    for ry in 0..zh {
                        let iy = by0 + ry;
                        for rx in 0..zw {
                            let ix = bx0 + rx;
                            let o = l_owner[cidx(ix, iy)];
                            if o >= 0 && o != jz.net_id as i32 {
                                hi_occ[ry * zw + rx] = 1;
                                any_hi = true;
                            }
                        }
                    }
                    let clr_cells = (jz.clearance / RES).ceil();
                    let hi_thresh = (clr_cells * clr_cells) as u32;
                    let erode_r2 = jz.erode_r2;

                    let gpu_res = if zw * zh >= 20_000 {
                        if let (Some(eng), Some(up)) = (&eng_opt, &layer_uploads[layer]) {
                            eng.pour_zone_gpu(
                                up,
                                &blocked,
                                if any_hi { Some(hi_occ.as_slice()) } else { None },
                                hi_thresh,
                                bx0,
                                by0,
                                zw,
                                zh,
                                jz.net_id as u32,
                                net_hv_ana(jz.net_id),
                                jz.clearance as f32,
                                erode_r2,
                            )
                            .ok()
                        } else {
                            None
                        }
                    } else {
                        None
                    };

                    let (labels, n_comp) = gpu_res.unwrap_or_else(|| {
                        if any_hi {
                            let d2 = crate::gpu::try_edt_2d(&hi_occ, zw, zh)
                                .unwrap_or_else(|| edt_2d(&hi_occ, zw, zh));
                            for i in 0..zw * zh {
                                if d2[i] <= hi_thresh {
                                    blocked[i] = 1;
                                }
                            }
                        }

                        for h in &board.holes {
                            if h.npth || h.net_id != Some(jz.net_id) {
                                let clr = jz.clearance.max(0.25);
                                if h.is_slot() {
                                    rasterize_capsule(&mut blocked, bx0, by0, zw, zh, h.a, h.b, h.r + clr);
                                } else {
                                    rasterize_disk(&mut blocked, bx0, by0, zw, zh, h.xy.x, h.xy.y, h.r + clr);
                                }
                            }
                        }

                        for v in vias {
                            if v.net_id != jz.net_id {
                                let clr = jz.clearance.max(board.min_clearance(jz.net_id, v.net_id));
                                let r_pad = v.size * 0.5 + clr;
                                let r_hole = v.drill * 0.5 + 0.25;
                                rasterize_disk(&mut blocked, bx0, by0, zw, zh, v.xy.x, v.xy.y, r_pad.max(r_hole));
                            }
                        }

                        for p in &pads_by_layer[layer] {
                            if p.net_id != jz.net_id {
                                let clr = jz.clearance.max(board.min_clearance(jz.net_id, p.net_id)).max(p.clr);
                                rasterize_poly(&mut blocked, bx0, by0, zw, zh, &p.poly, clr);
                            }
                        }

                        for s in &segs_by_layer[layer] {
                            if s.net_id != jz.net_id {
                                let clr = jz.clearance.max(board.min_clearance(jz.net_id, s.net_id));
                                rasterize_capsule(&mut blocked, bx0, by0, zw, zh, s.a, s.b, s.width * 0.5 + clr);
                            }
                        }

                        crate::gpu::try_morph_open_and_ccl(&blocked, zw, zh, erode_r2)
                            .unwrap_or_else(|| {
                                let d2_blk = edt_2d(&blocked, zw, zh);
                                let mut core = vec![0u8; zw * zh];
                                for i in 0..zw * zh {
                                    if d2_blk[i] > erode_r2 {
                                        core[i] = 1;
                                    }
                                }
                                let d2_core = edt_2d(&core, zw, zh);
                                let mut opened = vec![0u8; zw * zh];
                                for i in 0..zw * zh {
                                    if blocked[i] == 0 && d2_core[i] <= erode_r2 {
                                        opened[i] = 1;
                                    }
                                }
                                ccl_2d(&opened, zw, zh)
                            })
                    });
                    if n_comp == 0 {
                        continue;
                    }
                    let mut has_anchor = vec![false; n_comp];
                    for v in vias {
                        if v.net_id == jz.net_id {
                            let ix = gx(v.xy.x) as isize;
                            let iy = gy(v.xy.y) as isize;
                            if ix >= bx0 as isize && ix <= bx1 as isize && iy >= by0 as isize && iy <= by1 as isize {
                                let lb = labels[(iy as usize - by0) * zw + (ix as usize - bx0)];
                                if lb >= 0 {
                                    has_anchor[lb as usize] = true;
                                }
                            }
                        }
                    }
                    for p in &pads_by_layer[layer] {
                        if p.net_id == jz.net_id {
                            let i0 = (gx(p.bbox.x0) as isize).max(bx0 as isize) as usize;
                            let i1 = (gx(p.bbox.x1) as isize).min(bx1 as isize) as usize;
                            let j0 = (gy(p.bbox.y0) as isize).max(by0 as isize) as usize;
                            let j1 = (gy(p.bbox.y1) as isize).min(by1 as isize) as usize;
                            for iy in j0..=j1 {
                                for ix in i0..=i1 {
                                    let lb = labels[(iy - by0) * zw + (ix - bx0)];
                                    if lb >= 0 && in_poly(Pt::new(wx(ix), wy(iy)), &p.poly) {
                                        has_anchor[lb as usize] = true;
                                    }
                                }
                            }
                        }
                    }
                    for s in &segs_by_layer[layer] {
                        if s.net_id == jz.net_id {
                            for pt in [s.a, s.b, Pt::new((s.a.x + s.b.x) * 0.5, (s.a.y + s.b.y) * 0.5)] {
                                let ix = gx(pt.x) as isize;
                                let iy = gy(pt.y) as isize;
                                if ix >= bx0 as isize && ix <= bx1 as isize && iy >= by0 as isize && iy <= by1 as isize {
                                    let lb = labels[(iy as usize - by0) * zw + (ix as usize - bx0)];
                                    if lb >= 0 {
                                        has_anchor[lb as usize] = true;
                                    }
                                }
                            }
                        }
                    }

                    let mut comp_to_global = vec![-1i32; n_comp];
                    let mut comp_sample: Vec<Option<Pt>> = vec![None; n_comp];
                    for ry in 0..zh {
                        let iy = by0 + ry;
                        for rx in 0..zw {
                            let lb = labels[ry * zw + rx];
                            if lb >= 0 && (has_anchor[lb as usize] || (keep_unanchored && !is_pp)) && comp_sample[lb as usize].is_none() {
                                comp_sample[lb as usize] = Some(Pt::new(wx(bx0 + rx), wy(iy)));
                            }
                        }
                    }
                    for c in 0..n_comp {
                        if has_anchor[c] || (keep_unanchored && !is_pp) {
                            let gid = l_isl_info.len() as i32;
                            l_isl_info.push((jz.net_id, comp_sample[c].unwrap_or(Pt::new(0.0, 0.0)), has_anchor[c]));
                            comp_to_global[c] = gid;
                        }
                    }

                    for ry in 0..zh {
                        let iy = by0 + ry;
                        for rx in 0..zw {
                            let lb = labels[ry * zw + rx];
                            if lb >= 0 {
                                let gid = comp_to_global[lb as usize];
                                if gid >= 0 {
                                    let c = cidx(bx0 + rx, iy);
                                    if l_owner[c] < 0 {
                                        l_owner[c] = jz.net_id as i32;
                                        l_isl[c] = gid;
                                    }
                                }
                            }
                        }
                    }
                    let _ = jz.priority;
                }
                (l_owner, l_isl, l_isl_info)
            })
            .collect();

        for (layer, (lo, li, linfo)) in per_layer.into_iter().enumerate() {
            let base_id = island_nets.len() as i32;
            for (nid, pt, anc) in linfo {
                island_nets.push(nid);
                island_layers.push(layer);
                island_samples.push(pt);
                island_anchored.push(anc);
            }
            let off = layer * NCELLS;
            for c in 0..NCELLS {
                owner_net[off + c] = lo[c];
                if li[c] >= 0 {
                    island_id[off + c] = base_id + li[c];
                }
            }
        }

        let _ = (LAYER_F, dist, seg_poly_dist);
        Self {
            owner_net,
            island_id,
            island_nets,
            island_layers,
            island_samples,
            island_anchored,
        }
    }

    #[inline]
    pub fn island_at(&self, layer: usize, pt: Pt) -> i32 {
        let ix = gx(pt.x);
        let iy = gy(pt.y);
        if ix < 0 || ix >= GW as isize || iy < 0 || iy >= GH as isize {
            return -1;
        }
        self.island_id[lidx(layer, cidx(ix as usize, iy as usize))]
    }
}
