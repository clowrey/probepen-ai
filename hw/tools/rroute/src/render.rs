use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;

use crate::geom::{dist, pt_arc_dist, pt_seg_dist, Pt};
use crate::gpu::{GpuDrawArc, GpuDrawCircle, GpuDrawPad, GpuDrawSeg};
use crate::grid::{cidx, gx, gy, lidx, GH, GW, RES, HWY};
use crate::model::{ArcSeg, BoardModel, NetRole, Seg, Via, LAYER_B, LAYER_F, LAYER_IN1, LAYER_IN2};
use crate::pour::FilledZones;
use crate::triage::{draw_text, write_rgb_png};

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
                    && c.x + c.r >= wx_min
                    && c.x - c.r <= wx1
                    && c.y + c.r >= wy_min
                    && c.y - c.r <= wy1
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
                                    let dx = wxf - c.x;
                                    let dy = wyf - c.y;
                                    if dx * dx + dy * dy <= c.r * c.r {
                                        blend_px_rgba(&mut spx, c.color);
                                    }
                                }
                            }
                            for c in &p_circles {
                                if c.is_hole != 0 {
                                    let dx = wxf - c.x;
                                    let dy = wyf - c.y;
                                    if dx * dx + dy * dy <= c.r * c.r {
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
    for p in &board.pads {
        let col = match p.layer {
            LAYER_F => 0xD9B56CE0,
            LAYER_B => 0x70B5F5D8,
            _ => 0x80C8A0C0,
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
            x: v.xy.x as f32,
            y: v.xy.y as f32,
            r: (v.size * 0.5) as f32,
            layer_mask: 0x0F,
            color: 0xE6E0B8F0,
            is_hole: 0,
        });
        circles.push(GpuDrawCircle {
            x: v.xy.x as f32,
            y: v.xy.y as f32,
            r: (v.drill * 0.5) as f32,
            layer_mask: 0x0F,
            color: 0x10141CFF,
            is_hole: 1,
        });
    }
    for h in &board.holes {
        circles.push(GpuDrawCircle {
            x: h.xy.x as f32,
            y: h.xy.y as f32,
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
            ("F.Cu (TopoR arcs + pads)", 1u32 << LAYER_F),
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
            ("DETAIL F.Cu (ADC -> MCU TopoR tangent+arcs, x=56..110 mm)", 1u32 << LAYER_F),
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
