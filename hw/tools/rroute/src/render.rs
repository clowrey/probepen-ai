use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;

use crate::geom::{dist, pt_arc_dist, pt_seg_dist, Pt};
use crate::gpu::{GpuDrawArc, GpuDrawCircle, GpuDrawPad, GpuDrawSeg};
use crate::grid::{cidx, gx, gy, lidx, GH, GW, RES, HWY};
use crate::model::{ArcSeg, BoardModel, NetRole, Seg, Via, LAYER_B, LAYER_F, LAYER_IN1, LAYER_IN2};
use crate::polygons::{poly_abs_area, rdp_closed};
use crate::pour::FilledZones;
use crate::tidy::round4;
use crate::triage::{draw_text, write_rgb_png};

const NET_TIE_RGBA: u32 = 0xFF4FD8F8u32;

fn layer_rgba(layer: usize, role: NetRole) -> u32 {
    let (r, g, b) = match layer {
        LAYER_F => match role {
            NetRole::HvInput => (255, 110, 90),
            NetRole::AdcBus => (255, 85, 85),
            NetRole::UsbMcuPair | NetRole::UsbConnPair => (255, 200, 75),
            _ => (224, 90, 72),
        },
        LAYER_IN1 => (70, 175, 130),
        LAYER_IN2 => (240, 185, 65),
        LAYER_B => (75, 165, 245),
        _ => (200, 200, 200),
    };
    ((r as u32) << 24) | ((g as u32) << 16) | ((b as u32) << 8) | 0xE8u32
}

fn draw_text_2x(img: &mut [u8], w: usize, h: usize, x0: usize, y0: usize, text: &str, rgb: [u8; 3]) {
    // Paint into small temp buffer and scale 2x
    let tw = text.len() * 6 + 2;
    let th = 9usize;
    let mut tmp = vec![0u8; tw * th * 3];
    draw_text(&mut tmp, tw, th, 0, 0, text, rgb);
    for py in 0..th {
        for px in 0..tw {
            let ti = (py * tw + px) * 3;
            if tmp[ti] == 0 && tmp[ti + 1] == 0 && tmp[ti + 2] == 0 {
                continue;
            }
            for dy in 0..2 {
                for dx in 0..2 {
                    let ox = x0 + px * 2 + dx;
                    let oy = y0 + py * 2 + dy;
                    if ox < w && oy < h {
                        let oi = (oy * w + ox) * 3;
                        img[oi] = tmp[ti];
                        img[oi + 1] = tmp[ti + 1];
                        img[oi + 2] = tmp[ti + 2];
                    }
                }
            }
        }
    }
}

fn blend_px_rgba(px: &mut [u8], rgba: u32) {
    let r = ((rgba >> 24) & 0xFF) as f32;
    let g = ((rgba >> 16) & 0xFF) as f32;
    let b = ((rgba >> 8) & 0xFF) as f32;
    let af = (rgba & 0xFF) as f32 / 255.0;
    px[0] = (px[0] as f32 * (1.0 - af) + r * af) as u8;
    px[1] = (px[1] as f32 * (1.0 - af) + g * af) as u8;
    px[2] = (px[2] as f32 * (1.0 - af) + b * af) as u8;
}

fn raster_cpu_panels(
    rgb: &mut [u8],
    img_w: usize,
    panels: &[(u32, u32, u32, u32, f32, f32, f32, u32)],
    pour_owner: &[i32],
    net_ids: [i32; 6],
    pads: &[GpuDrawPad],
    segs: &[GpuDrawSeg],
    arcs: &[GpuDrawArc],
    circles: &[GpuDrawCircle],
) {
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

        let rows: Vec<Vec<u8>> = (0..ph as usize)
            .into_par_iter()
            .map(|ly| {
                let mut row = vec![0u8; pw as usize * 3];
                for lx in 0..pw as usize {
                    let mut acc = [0u32; 3];
                    for ssy in 0..2 {
                        let wy_mm = (wy0 + (ly as f32 + 0.25 + 0.5 * ssy as f32) / ppm) as f64;
                        let gy_i = gy(wy_mm);
                        for ssx in 0..2 {
                            let wx_mm = (wx0 + (lx as f32 + 0.25 + 0.5 * ssx as f32) / ppm) as f64;
                            let mut spx = [16u8, 20u8, 28u8];
                            let ix_i = gx(wx_mm);
                            if ix_i >= 0 && ix_i < GW as isize && gy_i >= 0 && gy_i < GH as isize {
                                let c = cidx(ix_i as usize, gy_i as usize);
                                for l in (0..4usize).rev() {
                                    if (lmask & (1 << l)) == 0 { continue; }
                                    let own = pour_owner[lidx(l, c)];
                                    if own < 0 { continue; }
                                    let col = if own == net_ids[1] {
                                        if l == 1 { 0x204035BB } else { 0x1E3D2FA0 }
                                    } else if own == net_ids[0] {
                                        if l == 1 { 0x2A4F48BB } else { 0x25473EA0 }
                                    } else if own == net_ids[4] {
                                        0xD95F02E0
                                    } else if own == net_ids[2] {
                                        0xE6AB02E0
                                    } else if own == net_ids[3] {
                                        0x66A61EE0
                                    } else if own == net_ids[5] {
                                        0xA6761DE0
                                    } else {
                                        0x385848CC
                                    };
                                    blend_px_rgba(&mut spx, col);
                                }
                            }
                            let wxf = wx_mm as f32;
                            let wyf = wy_mm as f32;
                            for b in &p_pads {
                                let dx = wxf - b.cx;
                                let dy = wyf - b.cy;
                                if dx.abs() > b.hx + b.hy || dy.abs() > b.hx + b.hy { continue; }
                                let lxp = (dx * b.ux + dy * b.uy).abs() - (b.hx - b.cr);
                                let lyp = (-dx * b.uy + dy * b.ux).abs() - (b.hy - b.cr);
                                let qx = lxp.max(0.0);
                                let qy = lyp.max(0.0);
                                let sdf = (qx * qx + qy * qy).sqrt() + lxp.max(lyp).min(0.0) - b.cr;
                                if sdf <= 0.0 {
                                    blend_px_rgba(&mut spx, b.color);
                                }
                            }
                            for s in &p_segs {
                                let minx = s.x0.min(s.x1) - s.hw;
                                let maxx = s.x0.max(s.x1) + s.hw;
                                let miny = s.y0.min(s.y1) - s.hw;
                                let maxy = s.y0.max(s.y1) + s.hw;
                                if wxf >= minx && wxf <= maxx && wyf >= miny && wyf <= maxy {
                                    if pt_seg_dist(Pt::new(wx_mm, wy_mm), Pt::new(s.x0 as f64, s.y0 as f64), Pt::new(s.x1 as f64, s.y1 as f64)) <= s.hw as f64 {
                                        blend_px_rgba(&mut spx, s.color);
                                    }
                                }
                            }
                            for a in &p_arcs {
                                let ext = a.r + a.hw;
                                if (wxf - a.cx).abs() <= ext && (wyf - a.cy).abs() <= ext {
                                    let c = Pt::new(a.cx as f64, a.cy as f64);
                                    let st = Pt::new(c.x + (a.r as f64) * (a.a0 as f64).cos(), c.y + (a.r as f64) * (a.a0 as f64).sin());
                                    let en = Pt::new(c.x + (a.r as f64) * (a.a1 as f64).cos(), c.y + (a.r as f64) * (a.a1 as f64).sin());
                                    if pt_arc_dist(Pt::new(wx_mm, wy_mm), c, a.r as f64, a.a0 as f64, a.a1 as f64, st, en) <= a.hw as f64 {
                                        blend_px_rgba(&mut spx, a.color);
                                    }
                                }
                            }
                            for c in &p_circles {
                                if c.is_hole == 0 {
                                    let hit = if c.x0 == c.x1 && c.y0 == c.y1 {
                                        let dx = wxf - c.x0;
                                        let dy = wyf - c.y0;
                                        dx * dx + dy * dy <= c.r * c.r
                                    } else {
                                        pt_seg_dist(
                                            Pt::new(wx_mm, wy_mm),
                                            Pt::new(c.x0 as f64, c.y0 as f64),
                                            Pt::new(c.x1 as f64, c.y1 as f64),
                                        ) <= c.r as f64
                                    };
                                    if hit {
                                        blend_px_rgba(&mut spx, c.color);
                                    }
                                }
                            }
                            for c in &p_circles {
                                if c.is_hole != 0 {
                                    let hit = if c.x0 == c.x1 && c.y0 == c.y1 {
                                        let dx = wxf - c.x0;
                                        let dy = wyf - c.y0;
                                        dx * dx + dy * dy <= c.r * c.r
                                    } else {
                                        pt_seg_dist(
                                            Pt::new(wx_mm, wy_mm),
                                            Pt::new(c.x0 as f64, c.y0 as f64),
                                            Pt::new(c.x1 as f64, c.y1 as f64),
                                        ) <= c.r as f64
                                    };
                                    if hit {
                                        blend_px_rgba(&mut spx, c.color);
                                    }
                                }
                            }
                            acc[0] += spx[0] as u32;
                            acc[1] += spx[1] as u32;
                            acc[2] += spx[2] as u32;
                        }
                    }
                    row[lx * 3] = (acc[0] >> 2) as u8;
                    row[lx * 3 + 1] = (acc[1] >> 2) as u8;
                    row[lx * 3 + 2] = (acc[2] >> 2) as u8;
                }
                row
            })
            .collect();
        for (ly, row) in rows.into_iter().enumerate() {
            let py = py0 as usize + ly;
            let base = (py * img_w + px0 as usize) * 3;
            rgb[base..base + pw as usize * 3].copy_from_slice(&row);
        }
    }
}

fn prepare_primitives(
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
) -> (Vec<GpuDrawPad>, Vec<GpuDrawSeg>, Vec<GpuDrawArc>, Vec<GpuDrawCircle>, [i32; 6]) {
    let mut pads: Vec<GpuDrawPad> = Vec::with_capacity(board.pads.len());
    let mut nt_pads: HashMap<(String, usize), (Option<Pt>, Option<Pt>)> = HashMap::new();
    for p in &board.pads {
        let is_nt = p.ref_name.starts_with("NT");
        if is_nt && (p.layer == LAYER_F || p.layer == LAYER_B) {
            let entry = nt_pads.entry((p.ref_name.clone(), p.layer)).or_insert((None, None));
            if p.pad_num == "1" {
                entry.0 = Some(p.center);
            } else if p.pad_num == "2" {
                entry.1 = Some(p.center);
            }
        }
        let col = if is_nt {
            NET_TIE_RGBA
        } else {
            match p.layer {
                LAYER_F => 0xD9B56CE0,
                LAYER_B => 0x70B5F5D8,
                _ => 0x80C8A0C0,
            }
        };
        let mut best_len = 0.0f64;
        let mut ux = 1.0f64;
        let mut uy = 0.0f64;
        if p.poly.len() >= 2 {
            for k in 0..p.poly.len() {
                let a = p.poly[k];
                let b = p.poly[(k + 1) % p.poly.len()];
                let l = dist(a, b);
                if l > best_len {
                    best_len = l;
                    ux = (b.x - a.x) / l;
                    uy = (b.y - a.y) / l;
                }
            }
        }
        let mut hx = 0.0f64;
        let mut hy = 0.0f64;
        for &q in &p.poly {
            let dx = q.x - p.center.x;
            let dy = q.y - p.center.y;
            hx = hx.max((dx * ux + dy * uy).abs());
            hy = hy.max((-dx * uy + dy * ux).abs());
        }
        if hx <= 1e-4 { hx = (p.bbox.x1 - p.bbox.x0) * 0.5; }
        if hy <= 1e-4 { hy = (p.bbox.y1 - p.bbox.y0) * 0.5; }
        let cr = if p.poly.len() >= 12 {
            hx.min(hy)
        } else {
            (hx.min(hy) * 0.25).min(0.10)
        };
        pads.push(GpuDrawPad {
            cx: p.center.x as f32,
            cy: p.center.y as f32,
            ux: ux as f32,
            uy: uy as f32,
            hx: hx as f32,
            hy: hy as f32,
            cr: cr as f32,
            layer: p.layer as u32,
            color: col,
            _pad: 0,
        });
    }
    pads.sort_by(|a, b| b.layer.cmp(&a.layer));

    let mut dsegs: Vec<GpuDrawSeg> = Vec::with_capacity(segs.len() + 32);
    for ((_, layer), (p1, p2)) in &nt_pads {
        if let (Some(a), Some(b)) = (p1, p2) {
            dsegs.push(GpuDrawSeg {
                x0: a.x as f32,
                y0: a.y as f32,
                x1: b.x as f32,
                y1: b.y as f32,
                hw: 0.25,
                layer: *layer as u32,
                color: NET_TIE_RGBA,
                _pad: 0,
            });
        }
    }
    for s in segs {
        dsegs.push(GpuDrawSeg {
            x0: s.a.x as f32,
            y0: s.a.y as f32,
            x1: s.b.x as f32,
            y1: s.b.y as f32,
            hw: (s.width * 0.5) as f32,
            layer: s.layer as u32,
            color: layer_rgba(s.layer, board.nets[s.net_id].role),
            _pad: 0,
        });
    }
    let mut darcs: Vec<GpuDrawArc> = Vec::with_capacity(arcs.len());
    for a in arcs {
        let col = layer_rgba(a.layer, board.nets[a.net_id].role);
        if let Some((c, r, a0, a1)) = a.circle_geom() {
            darcs.push(GpuDrawArc {
                cx: c.x as f32,
                cy: c.y as f32,
                r: r as f32,
                hw: (a.width * 0.5) as f32,
                a0: a0 as f32,
                a1: a1 as f32,
                layer: a.layer as u32,
                color: col,
            });
        } else {
            dsegs.push(GpuDrawSeg {
                x0: a.start.x as f32,
                y0: a.start.y as f32,
                x1: a.end.x as f32,
                y1: a.end.y as f32,
                hw: (a.width * 0.5) as f32,
                layer: a.layer as u32,
                color: col,
                _pad: 0,
            });
        }
    }
    // Board outline Edge.Cuts stroke
    for ep in &board.edge {
        for w in ep.windows(2) {
            dsegs.push(GpuDrawSeg {
                x0: w[0].x as f32,
                y0: w[0].y as f32,
                x1: w[1].x as f32,
                y1: w[1].y as f32,
                hw: 0.05,
                layer: 0,
                color: 0xD8DCE4FF,
                _pad: 0,
            });
            for l in 1..4u32 {
                dsegs.push(GpuDrawSeg {
                    x0: w[0].x as f32,
                    y0: w[0].y as f32,
                    x1: w[1].x as f32,
                    y1: w[1].y as f32,
                    hw: 0.05,
                    layer: l,
                    color: 0xD8DCE4FF,
                    _pad: 0,
                });
            }
        }
        if ep.len() >= 3 {
            let a = ep[ep.len() - 1];
            let b = ep[0];
            for l in 0..4u32 {
                dsegs.push(GpuDrawSeg {
                    x0: a.x as f32,
                    y0: a.y as f32,
                    x1: b.x as f32,
                    y1: b.y as f32,
                    hw: 0.05,
                    layer: l,
                    color: 0xD8DCE4FF,
                    _pad: 0,
                });
            }
        }
    }
    dsegs.sort_by(|a, b| b.layer.cmp(&a.layer));

    let mut circles: Vec<GpuDrawCircle> = Vec::with_capacity(vias.len() * 2 + board.holes.len());
    for v in vias {
        circles.push(GpuDrawCircle {
            x0: v.xy.x as f32,
            y0: v.xy.y as f32,
            x1: v.xy.x as f32,
            y1: v.xy.y as f32,
            r: (v.size * 0.5) as f32,
            layer_mask: 0x0F,
            color: 0xE6E0B8F0,
            is_hole: 0,
        });
        circles.push(GpuDrawCircle {
            x0: v.xy.x as f32,
            y0: v.xy.y as f32,
            x1: v.xy.x as f32,
            y1: v.xy.y as f32,
            r: (v.drill * 0.5) as f32,
            layer_mask: 0x0F,
            color: 0x10141CFF,
            is_hole: 1,
        });
    }
    for h in &board.holes {
        circles.push(GpuDrawCircle {
            x0: h.a.x as f32,
            y0: h.a.y as f32,
            x1: h.b.x as f32,
            y1: h.b.y as f32,
            r: h.r as f32,
            layer_mask: 0x0F,
            color: 0x10141CFF,
            is_hole: 1,
        });
    }

    let get_id = |n: &str| board.net_by_name.get(n).map(|&id| id as i32).unwrap_or(-99);
    let net_ids = [
        get_id("AGND"),
        get_id("GND"),
        get_id("+3V3_DIG"),
        get_id("+3V3_ANA"),
        get_id("+5V_VBUS"),
        get_id("+3V0_REF"),
    ];
    let _ = (RES, HWY);
    (pads, dsegs, darcs, circles, net_ids)
}

fn render_stack_image(
    path: &Path,
    board: &BoardModel,
    filled: &FilledZones,
    pads: &[GpuDrawPad],
    dsegs: &[GpuDrawSeg],
    darcs: &[GpuDrawArc],
    circles: &[GpuDrawCircle],
    net_ids: [i32; 6],
    wx0: f32,
    wx1: f32,
    ppm: f32,
    panel_defs: &[(&str, u32)],
) -> Result<(), String> {
    let wy0 = -(board.width as f32) * 0.5 - 0.6;
    let wy1 = (board.width as f32) * 0.5 + 0.6;
    let pw = ((wx1 - wx0) * ppm).ceil() as u32;
    let ph = ((wy1 - wy0) * ppm).ceil() as u32;
    let pad_x = 24u32;
    let cap_h = 26u32;
    let gap = 12u32;
    let top_pad = 14u32;
    let img_w = pw + 2 * pad_x;
    let img_h = top_pad + (panel_defs.len() as u32) * (cap_h + ph + gap) + 10;

    let mut rgb = vec![0u8; (img_w as usize) * (img_h as usize) * 3];
    for px in rgb.chunks_exact_mut(3) {
        px[0] = 16;
        px[1] = 20;
        px[2] = 28;
    }

    let mut gpu_panels = Vec::with_capacity(panel_defs.len());
    for (idx, &(label, lmask)) in panel_defs.iter().enumerate() {
        let y_cap = (top_pad as usize) + idx * (cap_h as usize + ph as usize + gap as usize);
        draw_text_2x(&mut rgb, img_w as usize, img_h as usize, pad_x as usize, y_cap + 2, label, [225, 232, 244]);
        let y_pan = (y_cap + cap_h as usize) as u32;
        gpu_panels.push((pad_x, y_pan, pw, ph, wx0, wy0, ppm, lmask));
    }

    let mut gpu_ok = false;
    if let Some(eng) = crate::gpu::global() {
        if eng
            .raster_board_panels_gpu(
                &mut rgb,
                img_w,
                img_h,
                &gpu_panels,
                &filled.owner_net,
                net_ids,
                pads,
                dsegs,
                darcs,
                circles,
            )
            .is_ok()
        {
            gpu_ok = true;
        }
    }
    if !gpu_ok {
        raster_cpu_panels(
            &mut rgb,
            img_w as usize,
            &gpu_panels,
            &filled.owner_net,
            net_ids,
            pads,
            dsegs,
            darcs,
            circles,
        );
    }

    write_rgb_png(path, img_w as usize, img_h as usize, &rgb).map_err(|e| e.to_string())
}

pub fn render_board_images(
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    filled: &FilledZones,
    layers_png: Option<&Path>,
    detail_png: Option<&Path>,
) -> Result<(), String> {
    if layers_png.is_none() && detail_png.is_none() {
        return Ok(());
    }
    let t0 = Instant::now();
    let (pads, dsegs, darcs, circles, net_ids) = prepare_primitives(board, segs, arcs, vias);

    if let Some(lp) = layers_png {
        let defs = [
            ("F.Cu (tangent arcs + pads, NT1 star-GND tie)", 1u32 << LAYER_F),
            ("In1.Cu (GND / AGND ground planes)", 1u32 << LAYER_IN1),
            ("In2.Cu (GPU Voronoi power polygons + ground)", 1u32 << LAYER_IN2),
            ("B.Cu (signals + LCD / TPs)", 1u32 << LAYER_B),
            ("All copper layers", 0x0Fu32),
        ];
        render_stack_image(
            lp,
            board,
            filled,
            &pads,
            &dsegs,
            &darcs,
            &circles,
            net_ids,
            -0.5,
            (board.length as f32) + 0.5,
            16.0,
            &defs,
        )?;
    }

    if let Some(dp) = detail_png {
        let defs = [
            ("DETAIL F.Cu (ADC -> MCU tangent arcs, x=56..110 mm)", 1u32 << LAYER_F),
            ("DETAIL In2.Cu (Voronoi power polygons + ground, x=56..110 mm)", 1u32 << LAYER_IN2),
            ("DETAIL B.Cu (x=56..110 mm)", 1u32 << LAYER_B),
            ("DETAIL All copper layers (x=56..110 mm)", 0x0Fu32),
        ];
        render_stack_image(
            dp,
            board,
            filled,
            &pads,
            &dsegs,
            &darcs,
            &circles,
            net_ids,
            56.0,
            110.0,
            34.0,
            &defs,
        )?;
    }

    eprintln!(
        "[rroute-render] rendered PNGs in {:.1} ms",
        t0.elapsed().as_secs_f64() * 1000.0
    );
    Ok(())
}

fn rgba_hex_alpha(rgba: u32) -> (String, f64) {
    let r = (rgba >> 24) & 0xFF;
    let g = (rgba >> 16) & 0xFF;
    let b = (rgba >> 8) & 0xFF;
    let a = (rgba & 0xFF) as f64 / 255.0;
    (format!("#{:02X}{:02X}{:02X}", r, g, b), a)
}

fn pour_rgba_for_net(layer: usize, own: i32, net_ids: [i32; 6]) -> u32 {
    if own == net_ids[1] {
        if layer == LAYER_IN1 { 0x204035BB } else { 0x1E3D2FA0 }
    } else if own == net_ids[0] {
        if layer == LAYER_IN1 { 0x2A4F48BB } else { 0x25473EA0 }
    } else if own == net_ids[4] {
        0xD95F02E0
    } else if own == net_ids[2] {
        0xE6AB02E0
    } else if own == net_ids[3] {
        0x66A61EE0
    } else if own == net_ids[5] {
        0xA6761DE0
    } else {
        0x385848CC
    }
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// Extract all closed outer + hole boundaries from `filled.owner_net` on `layer` over `[wx_min, wx_max]`.
fn extract_pour_svg_paths(
    filled: &FilledZones,
    layer: usize,
    wx_min: f32,
    wx_max: f32,
) -> Vec<(i32, String)> {
    let i0 = (gx(wx_min as f64 - 0.5).max(0) as usize).min(GW - 1);
    let i1 = (gx(wx_max as f64 + 0.5).min((GW - 1) as isize) as usize).max(i0);
    let mut owners: Vec<i32> = Vec::new();
    let mut owner_seen: HashSet<i32> = HashSet::new();
    for iy in 0..GH {
        for ix in i0..=i1 {
            let own = filled.owner_net[lidx(layer, cidx(ix, iy))];
            if own >= 0 && owner_seen.insert(own) {
                owners.push(own);
            }
        }
    }
    owners.sort_unstable();

    let mut out = Vec::with_capacity(owners.len());
    for own in owners {
        let mut adj: HashMap<(u16, u16), Vec<(u16, u16, u8)>> = HashMap::new();
        for iy in 0..GH {
            for ix in i0..=i1 {
                if filled.owner_net[lidx(layer, cidx(ix, iy))] != own {
                    continue;
                }
                let up = iy == 0 || filled.owner_net[lidx(layer, cidx(ix, iy - 1))] != own;
                let dn = iy + 1 >= GH || filled.owner_net[lidx(layer, cidx(ix, iy + 1))] != own;
                let lf = ix == i0 || filled.owner_net[lidx(layer, cidx(ix - 1, iy))] != own;
                let rt = ix + 1 > i1 || filled.owner_net[lidx(layer, cidx(ix + 1, iy))] != own;
                if up {
                    adj.entry((ix as u16, iy as u16))
                        .or_default()
                        .push(((ix + 1) as u16, iy as u16, 0));
                }
                if rt {
                    adj.entry(((ix + 1) as u16, iy as u16))
                        .or_default()
                        .push(((ix + 1) as u16, (iy + 1) as u16, 1));
                }
                if dn {
                    adj.entry(((ix + 1) as u16, (iy + 1) as u16))
                        .or_default()
                        .push((ix as u16, (iy + 1) as u16, 2));
                }
                if lf {
                    adj.entry((ix as u16, (iy + 1) as u16))
                        .or_default()
                        .push((ix as u16, iy as u16, 3));
                }
            }
        }
        if adj.is_empty() {
            continue;
        }

        let mut used: HashSet<((u16, u16), (u16, u16))> = HashSet::new();
        let mut keys: Vec<(u16, u16)> = adj.keys().copied().collect();
        keys.sort_unstable();
        let mut d_str = String::new();

        for start_v in keys {
            let len_edges = adj[&start_v].len();
            for ei in 0..len_edges {
                let (nx, ny, mut prev_dir) = adj[&start_v][ei];
                if !used.insert((start_v, (nx, ny))) {
                    continue;
                }
                let mut loop_v = vec![start_v];
                let mut cur = (nx, ny);
                let mut steps = 0usize;
                while cur != start_v && steps < 250_000 {
                    loop_v.push(cur);
                    steps += 1;
                    let Some(cands) = adj.get(&cur) else { break; };
                    let pref = [(prev_dir + 1) % 4, prev_dir, (prev_dir + 3) % 4, (prev_dir + 2) % 4];
                    let mut picked = None;
                    for d in pref {
                        if let Some(&(tx, ty, td)) =
                            cands.iter().find(|x| x.2 == d && !used.contains(&(cur, (x.0, x.1))))
                        {
                            picked = Some((tx, ty, td));
                            break;
                        }
                    }
                    if let Some((tx, ty, td)) = picked {
                        used.insert((cur, (tx, ty)));
                        cur = (tx, ty);
                        prev_dir = td;
                    } else {
                        break;
                    }
                }
                if cur != start_v || loop_v.len() < 4 {
                    continue;
                }
                let mut merged: Vec<Pt> = Vec::with_capacity(loop_v.len());
                for &(vx, vy) in &loop_v {
                    let p = Pt::new((vx as f64) * RES - 0.5 * RES, (vy as f64) * RES - HWY - 0.5 * RES);
                    if merged.len() >= 2 {
                        let a = merged[merged.len() - 2];
                        let b = merged[merged.len() - 1];
                        let cross = (b.x - a.x) * (p.y - b.y) - (b.y - a.y) * (p.x - b.x);
                        if cross.abs() < 1e-6 {
                            merged.pop();
                        }
                    }
                    merged.push(p);
                }
                while merged.len() >= 3 {
                    let n = merged.len();
                    let a = merged[n - 2];
                    let b = merged[n - 1];
                    let c = merged[0];
                    if ((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)).abs() < 1e-6 {
                        merged.pop();
                    } else {
                        break;
                    }
                }
                if merged.len() < 3 || poly_abs_area(&merged) < 0.006 {
                    continue;
                }
                let simp = rdp_closed(&merged, 0.024);
                if simp.len() < 3 {
                    continue;
                }
                let mut smooth = Vec::with_capacity(simp.len() * 2);
                let m = simp.len();
                for i in 0..m {
                    let a = simp[i];
                    let b = simp[(i + 1) % m];
                    if dist(a, b) > 0.12 {
                        smooth.push(Pt::new(round4(0.78 * a.x + 0.22 * b.x), round4(0.78 * a.y + 0.22 * b.y)));
                        smooth.push(Pt::new(round4(0.22 * a.x + 0.78 * b.x), round4(0.22 * a.y + 0.78 * b.y)));
                    } else {
                        smooth.push(Pt::new(round4(0.5 * (a.x + b.x)), round4(0.5 * (a.y + b.y))));
                    }
                }
                if smooth.len() < 3 {
                    continue;
                }
                let _ = write!(d_str, "M{:.3} {:.3}", smooth[0].x, smooth[0].y);
                for pt in &smooth[1..] {
                    let _ = write!(d_str, " L{:.3} {:.3}", pt.x, pt.y);
                }
                d_str.push_str(" Z ");
            }
        }
        if !d_str.is_empty() {
            d_str.pop();
            out.push((own, d_str));
        }
    }
    out
}

fn render_stack_svg(
    path: &Path,
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    filled: &FilledZones,
    net_ids: [i32; 6],
    wx0: f32,
    wx1: f32,
    ppm: f32,
    panel_defs: &[(&str, u32)],
) -> Result<(), String> {
    let wy0 = -(board.width as f32) * 0.5 - 0.6;
    let wy1 = (board.width as f32) * 0.5 + 0.6;
    let pw = ((wx1 - wx0) * ppm).ceil() as u32;
    let ph = ((wy1 - wy0) * ppm).ceil() as u32;
    let pad_x = 24u32;
    let cap_h = 26u32;
    let gap = 12u32;
    let top_pad = 14u32;
    let img_w = pw + 2 * pad_x;
    let img_h = top_pad + (panel_defs.len() as u32) * (cap_h + ph + gap) + 10;

    let mut pour_by_layer: [Vec<(i32, String)>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
    let active_layers: u32 = panel_defs.iter().fold(0u32, |acc, &(_, m)| acc | m);
    for l in 0..4usize {
        if (active_layers & (1u32 << l)) != 0 {
            pour_by_layer[l] = extract_pour_svg_paths(filled, l, wx0, wx1);
        }
    }

    let mut svg = String::with_capacity(256 * 1024);
    let _ = writeln!(
        svg,
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{img_w}\" height=\"{img_h}\" viewBox=\"0 0 {img_w} {img_h}\">"
    );
    svg.push_str("<defs>\n");
    for (idx, _) in panel_defs.iter().enumerate() {
        let y_pan = top_pad + (idx as u32) * (cap_h + ph + gap) + cap_h;
        let _ = writeln!(
            svg,
            "  <clipPath id=\"pclip_{idx}\"><rect x=\"{pad_x}\" y=\"{y_pan}\" width=\"{pw}\" height=\"{ph}\"/></clipPath>"
        );
    }
    svg.push_str("</defs>\n");
    let _ = writeln!(svg, "<rect width=\"{img_w}\" height=\"{img_h}\" fill=\"#10141C\"/>");

    let wx_min = (wx0 as f64) - 1.0;
    let wx_max = (wx1 as f64) + 1.0;

    for (idx, &(label, lmask)) in panel_defs.iter().enumerate() {
        let y_cap = top_pad + (idx as u32) * (cap_h + ph + gap);
        let y_pan = y_cap + cap_h;
        let _ = writeln!(
            svg,
            "<text x=\"{pad_x}\" y=\"{}\" font-family=\"ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace\" font-size=\"14\" font-weight=\"700\" fill=\"#E1E8F4\">{}</text>",
            y_cap + 16,
            xml_escape(label)
        );
        let _ = writeln!(
            svg,
            "<g clip-path=\"url(#pclip_{idx})\"><g transform=\"translate({pad_x},{y_pan}) scale({ppm:.3}) translate({:.4},{:.4})\">",
            -wx0, -wy0
        );

        // 1. Pours + Voronoi Power Polygons (B -> In2 -> In1 -> F)
        for l in (0..4usize).rev() {
            if (lmask & (1u32 << l)) == 0 {
                continue;
            }
            for (own, d) in &pour_by_layer[l] {
                let (hex, alpha) = rgba_hex_alpha(pour_rgba_for_net(l, *own, net_ids));
                let _ = writeln!(
                    svg,
                    "  <path d=\"{d}\" fill=\"{hex}\" fill-opacity=\"{alpha:.3}\" fill-rule=\"evenodd\"/>"
                );
            }
        }

        // 2. Pads (polygonal rotated/roundrect geometry directly from board.pads)
        for l in [LAYER_B, LAYER_IN2, LAYER_IN1, LAYER_F] {
            if (lmask & (1u32 << l)) == 0 {
                continue;
            }
            let rgba = match l {
                LAYER_F => 0xD9B56CE0u32,
                LAYER_B => 0x70B5F5D8u32,
                _ => 0x80C8A0C0u32,
            };
            let (hex, alpha) = rgba_hex_alpha(rgba);
            let mut pad_d = String::new();
            for p in &board.pads {
                if p.ref_name.starts_with("NT")
                    || p.layer != l
                    || p.bbox.x1 < wx_min
                    || p.bbox.x0 > wx_max
                    || p.poly.len() < 3
                {
                    continue;
                }
                let _ = write!(pad_d, "M{:.3} {:.3}", p.poly[0].x, p.poly[0].y);
                for q in &p.poly[1..] {
                    let _ = write!(pad_d, " L{:.3} {:.3}", q.x, q.y);
                }
                pad_d.push_str(" Z ");
            }
            if !pad_d.is_empty() {
                pad_d.pop();
                let _ = writeln!(
                    svg,
                    "  <path d=\"{pad_d}\" fill=\"{hex}\" fill-opacity=\"{alpha:.3}\"/>"
                );
            }
        }

        // Highlighted NetTie pads & copper bridges (NT*, e.g. NT1 AGND-GND tie)
        let (nt_hex, nt_alpha) = rgba_hex_alpha(NET_TIE_RGBA);
        let mut nt_pad_d = String::new();
        let mut nt_pairs: HashMap<(String, usize), (Option<Pt>, Option<Pt>)> = HashMap::new();
        for p in &board.pads {
            if !p.ref_name.starts_with("NT")
                || (lmask & (1u32 << p.layer)) == 0
                || p.bbox.x1 < wx_min
                || p.bbox.x0 > wx_max
                || p.poly.len() < 3
            {
                continue;
            }
            if p.layer == LAYER_F || p.layer == LAYER_B {
                let e = nt_pairs.entry((p.ref_name.clone(), p.layer)).or_insert((None, None));
                if p.pad_num == "1" {
                    e.0 = Some(p.center);
                } else if p.pad_num == "2" {
                    e.1 = Some(p.center);
                }
            }
            let _ = write!(nt_pad_d, "M{:.3} {:.3}", p.poly[0].x, p.poly[0].y);
            for q in &p.poly[1..] {
                let _ = write!(nt_pad_d, " L{:.3} {:.3}", q.x, q.y);
            }
            nt_pad_d.push_str(" Z ");
        }
        if !nt_pad_d.is_empty() {
            nt_pad_d.pop();
            let _ = writeln!(
                svg,
                "  <path d=\"{nt_pad_d}\" fill=\"{nt_hex}\" fill-opacity=\"{nt_alpha:.3}\"/>"
            );
        }
        let mut nt_markers: HashSet<String> = HashSet::new();
        for ((rname, _), (p1, p2)) in &nt_pairs {
            if let (Some(a), Some(b)) = (p1, p2) {
                let _ = writeln!(
                    svg,
                    "  <line x1=\"{:.3}\" y1=\"{:.3}\" x2=\"{:.3}\" y2=\"{:.3}\" stroke=\"{nt_hex}\" stroke-opacity=\"{nt_alpha:.3}\" stroke-width=\"0.500\" stroke-linecap=\"butt\"/>",
                    a.x, a.y, b.x, b.y
                );
                if nt_markers.insert(rname.clone()) {
                    let cx = (a.x + b.x) * 0.5;
                    let cy = (a.y + b.y) * 0.5;
                    let _ = writeln!(
                        svg,
                        "  <circle cx=\"{cx:.3}\" cy=\"{cy:.3}\" r=\"1.450\" fill=\"none\" stroke=\"{nt_hex}\" stroke-width=\"0.160\" stroke-opacity=\"0.85\"/>"
                    );
                }
            }
        }

        // 3. Straight Segments + Analytic Tangent Circular Arcs grouped by (layer, rgba, width_um)
        let mut seg_groups: BTreeMap<(usize, u32, u32), String> = BTreeMap::new();
        for s in segs {
            if (lmask & (1u32 << s.layer)) == 0 {
                continue;
            }
            if s.a.x.max(s.b.x) + s.width * 0.5 < wx_min || s.a.x.min(s.b.x) - s.width * 0.5 > wx_max {
                continue;
            }
            let inv_l = 3usize.saturating_sub(s.layer);
            let rgba = layer_rgba(s.layer, board.nets[s.net_id].role);
            let w_um = (s.width * 1000.0).round() as u32;
            let entry = seg_groups.entry((inv_l, rgba, w_um)).or_default();
            let _ = write!(entry, "M{:.3} {:.3} L{:.3} {:.3} ", s.a.x, s.a.y, s.b.x, s.b.y);
        }
        for a in arcs {
            if (lmask & (1u32 << a.layer)) == 0 {
                continue;
            }
            if a.start.x.max(a.end.x).max(a.mid.x) + 3.0 < wx_min
                || a.start.x.min(a.end.x).min(a.mid.x) - 3.0 > wx_max
            {
                continue;
            }
            let inv_l = 3usize.saturating_sub(a.layer);
            let rgba = layer_rgba(a.layer, board.nets[a.net_id].role);
            let w_um = (a.width * 1000.0).round() as u32;
            let entry = seg_groups.entry((inv_l, rgba, w_um)).or_default();
            if let Some((_c, r, a0, a1)) = a.circle_geom() {
                let large = ((a1 - a0).abs() > std::f64::consts::PI) as u8;
                let sweep = (a1 >= a0) as u8;
                let _ = write!(
                    entry,
                    "M{:.3} {:.3} A{:.3} {:.3} 0 {large} {sweep} {:.3} {:.3} ",
                    a.start.x, a.start.y, r, r, a.end.x, a.end.y
                );
            } else {
                let _ = write!(entry, "M{:.3} {:.3} L{:.3} {:.3} ", a.start.x, a.start.y, a.end.x, a.end.y);
            }
        }
        for ((_, rgba, w_um), mut d) in seg_groups {
            if d.ends_with(' ') {
                d.pop();
            }
            let (hex, alpha) = rgba_hex_alpha(rgba);
            let w_mm = (w_um as f64) / 1000.0;
            let _ = writeln!(
                svg,
                "  <path d=\"{d}\" fill=\"none\" stroke=\"{hex}\" stroke-opacity=\"{alpha:.3}\" stroke-width=\"{w_mm:.3}\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>"
            );
        }

        // 4. Edge.Cuts outline
        for ep in &board.edge {
            if ep.len() < 3 {
                continue;
            }
            let mut pts_s = String::new();
            for q in ep {
                let _ = write!(pts_s, "{:.3},{:.3} ", q.x, q.y);
            }
            let _ = writeln!(
                svg,
                "  <polygon points=\"{}\" fill=\"none\" stroke=\"#D8DCE4\" stroke-width=\"0.100\" stroke-linejoin=\"round\"/>",
                pts_s.trim_end()
            );
        }

        // 5. Vias & Holes
        svg.push_str("  <g fill=\"#E6E0B8\" fill-opacity=\"0.94\">\n");
        for v in vias {
            if v.xy.x + v.size * 0.5 >= wx_min && v.xy.x - v.size * 0.5 <= wx_max {
                let _ = writeln!(
                    svg,
                    "    <circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\"/>",
                    v.xy.x,
                    v.xy.y,
                    v.size * 0.5
                );
            }
        }
        svg.push_str("  </g>\n  <g fill=\"#10141C\">\n");
        for v in vias {
            if v.xy.x + v.drill * 0.5 >= wx_min && v.xy.x - v.drill * 0.5 <= wx_max {
                let _ = writeln!(
                    svg,
                    "    <circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\"/>",
                    v.xy.x,
                    v.xy.y,
                    v.drill * 0.5
                );
            }
        }
        for h in &board.holes {
            let hx_min = h.a.x.min(h.b.x) - h.r;
            let hx_max = h.a.x.max(h.b.x) + h.r;
            if hx_max >= wx_min && hx_min <= wx_max {
                if h.is_slot() {
                    let _ = writeln!(
                        svg,
                        "    <line x1=\"{:.3}\" y1=\"{:.3}\" x2=\"{:.3}\" y2=\"{:.3}\" stroke=\"#10141C\" stroke-width=\"{:.3}\" stroke-linecap=\"round\"/>",
                        h.a.x,
                        h.a.y,
                        h.b.x,
                        h.b.y,
                        h.r * 2.0
                    );
                } else {
                    let _ = writeln!(
                        svg,
                        "    <circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\"/>",
                        h.xy.x, h.xy.y, h.r
                    );
                }
            }
        }
        svg.push_str("  </g>\n</g></g>\n");
    }

    svg.push_str("</svg>\n");
    fs::write(path, svg).map_err(|e| format!("write {}: {e}", path.display()))
}

pub fn render_board_svgs(
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    filled: &FilledZones,
    layers_svg: Option<&Path>,
    detail_svg: Option<&Path>,
) -> Result<(), String> {
    if layers_svg.is_none() && detail_svg.is_none() {
        return Ok(());
    }
    let t0 = Instant::now();
    let get_id = |n: &str| board.net_by_name.get(n).map(|&id| id as i32).unwrap_or(-99);
    let net_ids = [
        get_id("AGND"),
        get_id("GND"),
        get_id("+3V3_DIG"),
        get_id("+3V3_ANA"),
        get_id("+5V_VBUS"),
        get_id("+3V0_REF"),
    ];

    if let Some(ls) = layers_svg {
        let defs = [
            ("F.Cu (tangent arcs + pads, NT1 star-GND tie)", 1u32 << LAYER_F),
            ("In1.Cu (GND / AGND ground planes)", 1u32 << LAYER_IN1),
            ("In2.Cu (GPU Voronoi power polygons + ground)", 1u32 << LAYER_IN2),
            ("B.Cu (signals + LCD / TPs)", 1u32 << LAYER_B),
            ("All copper layers", 0x0Fu32),
        ];
        render_stack_svg(
            ls,
            board,
            segs,
            arcs,
            vias,
            filled,
            net_ids,
            -0.5,
            (board.length as f32) + 0.5,
            16.0,
            &defs,
        )?;
    }

    if let Some(ds) = detail_svg {
        let defs = [
            ("DETAIL F.Cu (ADC -> MCU tangent arcs, x=56..110 mm)", 1u32 << LAYER_F),
            ("DETAIL In2.Cu (Voronoi power polygons + ground, x=56..110 mm)", 1u32 << LAYER_IN2),
            ("DETAIL B.Cu (x=56..110 mm)", 1u32 << LAYER_B),
            ("DETAIL All copper layers (x=56..110 mm)", 0x0Fu32),
        ];
        render_stack_svg(
            ds,
            board,
            segs,
            arcs,
            vias,
            filled,
            net_ids,
            56.0,
            110.0,
            34.0,
            &defs,
        )?;
    }

    eprintln!(
        "[rroute-render] rendered SVGs in {:.1} ms",
        t0.elapsed().as_secs_f64() * 1000.0
    );
    Ok(())
}
