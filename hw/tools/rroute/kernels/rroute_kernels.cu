#include <stdint.h>

__device__ __constant__ int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
__device__ __constant__ int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};

struct GpuTask {
    uint64_t box_offset;
    uint64_t q_offset;
    uint64_t path_offset;
    uint32_t net_id;
    uint32_t q_cap;
    uint32_t max_path_len;
    uint16_t src_x;
    uint16_t src_y;
    uint16_t dst_x;
    uint16_t dst_y;
    uint16_t bx0;
    uint16_t by0;
    uint16_t bx1;
    uint16_t by1;
    uint16_t src_orig_owner;
    uint16_t dst_orig_owner;
    uint8_t  src_layer_mask;
    uint8_t  dst_layer_mask;
    uint8_t  net_layer_mask;
    uint8_t  _pad1;
    uint32_t req_static_um;
};

struct PortfolioParams {
    uint32_t via_cost;
    uint32_t in1_extra;
    uint32_t in2_extra;
    uint32_t jitter_seed;
};

// ============================================================================
// Jump Flooding Algorithm (JFA^2) for 2D/4-Layer Squared EDT
// ============================================================================

extern "C" __global__ void jfa_init(
    const uint8_t* __restrict__ occ,
    uint32_t* __restrict__ seed,
    uint32_t w,
    uint32_t h,
    uint32_t layers
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    uint32_t l = blockIdx.z;
    if (x >= w || y >= h || l >= layers) return;

    uint32_t idx = (l * h + y) * w + x;
    seed[idx] = (occ[idx] != 0) ? ((x << 16) | y) : 0xFFFFFFFFu;
}

extern "C" __global__ void jfa_step(
    const uint32_t* __restrict__ seed_in,
    uint32_t* __restrict__ seed_out,
    uint32_t w,
    uint32_t h,
    uint32_t layers,
    int step
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    uint32_t l = blockIdx.z;
    if (x >= w || y >= h || l >= layers) return;

    uint32_t plane = w * h;
    uint32_t base = l * plane;
    uint32_t idx = base + y * w + x;

    uint32_t best_seed = seed_in[idx];
    uint32_t best_d2 = 0xFFFFFFFFu;
    if (best_seed != 0xFFFFFFFFu) {
        int ox = (int)(best_seed >> 16);
        int oy = (int)(best_seed & 0xFFFFu);
        int dx = (int)x - ox;
        int dy = (int)y - oy;
        best_d2 = (uint32_t)(dx * dx + dy * dy);
    }

    #pragma unroll
    for (int j = -1; j <= 1; ++j) {
        int ny = (int)y + j * step;
        if (ny < 0 || ny >= (int)h) continue;
        #pragma unroll
        for (int i = -1; i <= 1; ++i) {
            if (i == 0 && j == 0) continue;
            int nx = (int)x + i * step;
            if (nx < 0 || nx >= (int)w) continue;
            uint32_t s = seed_in[base + (uint32_t)ny * w + (uint32_t)nx];
            if (s == 0xFFFFFFFFu) continue;
            int ox = (int)(s >> 16);
            int oy = (int)(s & 0xFFFFu);
            int dx = (int)x - ox;
            int dy = (int)y - oy;
            uint32_t d2 = (uint32_t)(dx * dx + dy * dy);
            if (d2 < best_d2) {
                best_d2 = d2;
                best_seed = s;
            }
        }
    }
    seed_out[idx] = best_seed;
}

extern "C" __global__ void jfa_finalize(
    const uint32_t* __restrict__ seed,
    uint32_t* __restrict__ dist_sq,
    uint32_t w,
    uint32_t h,
    uint32_t layers
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    uint32_t l = blockIdx.z;
    if (x >= w || y >= h || l >= layers) return;

    uint32_t idx = (l * h + y) * w + x;
    uint32_t s = seed[idx];
    if (s == 0xFFFFFFFFu) {
        dist_sq[idx] = 0x3FFFFFFFu;
        return;
    }
    int ox = (int)(s >> 16);
    int oy = (int)(s & 0xFFFFu);
    int dx = (int)x - ox;
    int dy = (int)y - oy;
    dist_sq[idx] = (uint32_t)(dx * dx + dy * dy);
}

extern "C" __global__ void jfa_finalize_with_seed(
    const uint32_t* __restrict__ seed,
    uint32_t* __restrict__ dist_sq,
    uint32_t* __restrict__ out_seed,
    uint32_t w,
    uint32_t h,
    uint32_t layers
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    uint32_t l = blockIdx.z;
    if (x >= w || y >= h || l >= layers) return;

    uint32_t idx = (l * h + y) * w + x;
    uint32_t s = seed[idx];
    out_seed[idx] = s;
    if (s == 0xFFFFFFFFu) {
        dist_sq[idx] = 0x3FFFFFFFu;
        return;
    }
    int ox = (int)(s >> 16);
    int oy = (int)(s & 0xFFFFu);
    int dx = (int)x - ox;
    int dy = (int)y - oy;
    dist_sq[idx] = (uint32_t)(dx * dx + dy * dy);
}

// ============================================================================
// Multi-Label Voronoi JFA for GPU Variable-Width Power Polygons
// Packed seed format: ((rail_id & 0xFF) << 24) | ((x & 0xFFF) << 12) | (y & 0xFFF)
// ============================================================================

__device__ __forceinline__ uint32_t vor_pack(uint32_t rail, uint32_t x, uint32_t y) {
    return ((rail & 0xFFu) << 24) | ((x & 0xFFFu) << 12) | (y & 0xFFFu);
}

__device__ __forceinline__ uint32_t vor_rail(uint32_t s) { return s >> 24; }
__device__ __forceinline__ int vor_x(uint32_t s) { return (int)((s >> 12) & 0xFFFu); }
__device__ __forceinline__ int vor_y(uint32_t s) { return (int)(s & 0xFFFu); }

__device__ __forceinline__ void vor_consider(
    uint32_t cand,
    int x,
    int y,
    uint32_t& b1,
    uint32_t& d1,
    uint32_t& b2,
    uint32_t& d2
) {
    if (cand == 0xFFFFFFFFu) return;
    int dx = x - vor_x(cand);
    int dy = y - vor_y(cand);
    uint32_t d = (uint32_t)(dx * dx + dy * dy);
    uint32_t r = vor_rail(cand);

    if (b1 == 0xFFFFFFFFu) {
        b1 = cand; d1 = d;
    } else if (vor_rail(b1) == r) {
        if (d < d1) { b1 = cand; d1 = d; }
    } else if (d < d1) {
        b2 = b1; d2 = d1;
        b1 = cand; d1 = d;
    } else if (b2 == 0xFFFFFFFFu || vor_rail(b2) == r) {
        if (d < d2) { b2 = cand; d2 = d; }
    } else if (d < d2) {
        b2 = cand; d2 = d;
    }
}

extern "C" __global__ void voronoi_jfa_init(
    const uint8_t* __restrict__ rail_seed_map,
    uint32_t* __restrict__ seed1,
    uint32_t* __restrict__ seed2,
    uint32_t w,
    uint32_t h
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= w || y >= h) return;
    uint32_t idx = y * w + x;
    uint8_t rid = rail_seed_map[idx];
    seed1[idx] = (rid != 0u) ? vor_pack((uint32_t)rid, x, y) : 0xFFFFFFFFu;
    seed2[idx] = 0xFFFFFFFFu;
}

extern "C" __global__ void voronoi_jfa_step(
    const uint32_t* __restrict__ s1_in,
    const uint32_t* __restrict__ s2_in,
    uint32_t* __restrict__ s1_out,
    uint32_t* __restrict__ s2_out,
    uint32_t w,
    uint32_t h,
    int step
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= w || y >= h) return;
    uint32_t idx = y * w + x;

    uint32_t b1 = 0xFFFFFFFFu, d1 = 0xFFFFFFFFu;
    uint32_t b2 = 0xFFFFFFFFu, d2 = 0xFFFFFFFFu;
    vor_consider(s1_in[idx], (int)x, (int)y, b1, d1, b2, d2);
    vor_consider(s2_in[idx], (int)x, (int)y, b1, d1, b2, d2);

    #pragma unroll
    for (int j = -1; j <= 1; ++j) {
        int ny = (int)y + j * step;
        if (ny < 0 || ny >= (int)h) continue;
        #pragma unroll
        for (int i = -1; i <= 1; ++i) {
            if (i == 0 && j == 0) continue;
            int nx = (int)x + i * step;
            if (nx < 0 || nx >= (int)w) continue;
            uint32_t nidx = (uint32_t)ny * w + (uint32_t)nx;
            vor_consider(s1_in[nidx], (int)x, (int)y, b1, d1, b2, d2);
            vor_consider(s2_in[nidx], (int)x, (int)y, b1, d1, b2, d2);
        }
    }
    s1_out[idx] = b1;
    s2_out[idx] = b2;
}

extern "C" __global__ void grow_power_rail_mask(
    const uint8_t* __restrict__ hard_blocked,
    const uint32_t* __restrict__ obs_d2,
    const uint32_t* __restrict__ vor_s1,
    const uint32_t* __restrict__ vor_s2,
    const float* __restrict__ req_obs_cells,
    const float* __restrict__ max_balloon_cells,
    float bisector_gap_cells,
    uint8_t* __restrict__ owner_out,
    uint32_t w,
    uint32_t h
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= w || y >= h) return;
    uint32_t idx = y * w + x;

    if (hard_blocked[idx] != 0u) {
        owner_out[idx] = 0u;
        return;
    }
    uint32_t s1 = vor_s1[idx];
    if (s1 == 0xFFFFFFFFu) {
        owner_out[idx] = 0u;
        return;
    }
    uint32_t rid = vor_rail(s1);
    float obs_d = sqrtf((float)obs_d2[idx]);
    if (obs_d < req_obs_cells[rid]) {
        owner_out[idx] = 0u;
        return;
    }
    int dx1 = (int)x - vor_x(s1);
    int dy1 = (int)y - vor_y(s1);
    float d1 = sqrtf((float)(dx1 * dx1 + dy1 * dy1));
    if (d1 > max_balloon_cells[rid]) {
        owner_out[idx] = 0u;
        return;
    }
    uint32_t s2 = vor_s2[idx];
    if (s2 != 0xFFFFFFFFu) {
        int dx2 = (int)x - vor_x(s2);
        int dy2 = (int)y - vor_y(s2);
        float d2 = sqrtf((float)(dx2 * dx2 + dy2 * dy2));
        if (d2 - d1 < bisector_gap_cells) {
            owner_out[idx] = 0u;
            return;
        }
    }
    owner_out[idx] = (uint8_t)rid;
}

// ============================================================================
// GPU TopoR Rubber-Band & Circular-Clearance Relaxation Kernel
// ============================================================================

struct GpuRubberVertex {
    float x;
    float y;
    float half_w;
    float req_obs_mm;
    uint32_t net_id;
    uint32_t layer;
    int32_t prev_idx;
    int32_t next_idx;
    uint32_t pinned;
    uint32_t _pad;
};

extern "C" __global__ void rubberband_relax_step(
    const GpuRubberVertex* __restrict__ vin,
    GpuRubberVertex* __restrict__ vout,
    uint32_t n_verts,
    const uint32_t* __restrict__ static_obs_seed,
    uint32_t w,
    uint32_t h,
    float res_mm,
    float hwy_mm,
    int32_t stride
) {
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n_verts) return;
    GpuRubberVertex v = vin[i];
    if (v.pinned != 0u || v.prev_idx < 0 || v.next_idx < 0) {
        vout[i] = v;
        return;
    }

    int32_t p_idx = (int32_t)i;
    for (int32_t k = 0; k < stride; ++k) {
        int32_t np = vin[p_idx].prev_idx;
        if (np < 0) break;
        p_idx = np;
    }
    int32_t n_idx = (int32_t)i;
    for (int32_t k = 0; k < stride; ++k) {
        int32_t nn = vin[n_idx].next_idx;
        if (nn < 0) break;
        n_idx = nn;
    }
    GpuRubberVertex vp = vin[p_idx];
    GpuRubberVertex vn = vin[n_idx];

    // 1. Multi-scale tautness spring force toward midpoint of +/- stride chain neighbors
    float mx = 0.5f * (vp.x + vn.x);
    float my = 0.5f * (vp.y + vn.y);
    float fx = (mx - v.x) * 0.42f;
    float fy = (my - v.y) * 0.42f;

    // 2. Smooth radial repulsion from nearest static obstacle (via/pad/keepout/edge) using JFA seed
    int ix = (int)roundf(v.x / res_mm);
    int iy = (int)roundf((v.y + hwy_mm) / res_mm);
    if (ix >= 0 && ix < (int)w && iy >= 0 && iy < (int)h) {
        uint32_t s = static_obs_seed[(v.layer * h + (uint32_t)iy) * w + (uint32_t)ix];
        if (s != 0xFFFFFFFFu) {
            float ox = (float)(s >> 16) * res_mm;
            float oy = (float)(s & 0xFFFFu) * res_mm - hwy_mm;
            float dx = v.x - ox;
            float dy = v.y - oy;
            float d = sqrtf(dx * dx + dy * dy);
            float req = v.req_obs_mm;
            if (d < req && d > 1e-4f) {
                float push = (req - d) * 0.75f;
                fx += (dx / d) * push;
                fy += (dy / d) * push;
            }
        }
    }

    // 3. Peer same-layer foreign signal vertex repulsion (keeps parallel curved bundles evenly spaced)
    float vx = v.x;
    float vy = v.y;
    for (uint32_t j = 0; j < n_verts; ++j) {
        if (j == i) continue;
        GpuRubberVertex o = vin[j];
        if (o.layer != v.layer || o.net_id == v.net_id) continue;
        float dx = vx - o.x;
        float dy = vy - o.y;
        if (fabsf(dx) > 0.75f || fabsf(dy) > 0.75f) continue;
        float d2 = dx * dx + dy * dy;
        float min_sep = v.half_w + o.half_w + fmaxf(v.req_obs_mm, o.req_obs_mm) * 0.55f + 0.05f;
        if (d2 < min_sep * min_sep && d2 > 1e-6f) {
            float d = sqrtf(d2);
            float push = (min_sep - d) * 0.28f;
            fx += (dx / d) * push;
            fy += (dy / d) * push;
        }
    }

    // Clamp max displacement per iteration to prevent overshoot
    float flen = sqrtf(fx * fx + fy * fy);
    if (flen > 0.045f) {
        float sc = 0.045f / flen;
        fx *= sc;
        fy *= sc;
    }
    v.x += fx;
    v.y += fy;
    vout[i] = v;
}

// ============================================================================
// GPU PCB Layer Image Rasterizer (4x SSAA, analytic Pad + Arc SDFs)
// ============================================================================

struct GpuDrawSeg {
    float x0, y0, x1, y1, hw;
    uint32_t layer;
    uint32_t color;
    uint32_t _pad;
};

struct GpuDrawArc {
    float cx, cy, r, hw, a0, a1;
    uint32_t layer;
    uint32_t color;
};

struct GpuDrawCircle {
    float x0, y0, x1, y1, r;
    uint32_t layer_mask;
    uint32_t color;
    uint32_t is_hole;
};

struct GpuDrawPad {
    float cx, cy, ux, uy, hx, hy, cr;
    uint32_t layer;
    uint32_t color;
    uint32_t _pad;
};

__device__ __forceinline__ void blend_pixel(uint8_t* px, uint32_t rgba) {
    uint8_t r = (rgba >> 24) & 0xFFu;
    uint8_t g = (rgba >> 16) & 0xFFu;
    uint8_t b = (rgba >> 8) & 0xFFu;
    uint8_t a = rgba & 0xFFu;
    if (a == 255u) {
        px[0] = r; px[1] = g; px[2] = b;
    } else if (a > 0u) {
        float af = (float)a / 255.0f;
        px[0] = (uint8_t)((float)px[0] * (1.0f - af) + (float)r * af);
        px[1] = (uint8_t)((float)px[1] * (1.0f - af) + (float)g * af);
        px[2] = (uint8_t)((float)px[2] * (1.0f - af) + (float)b * af);
    }
}

__device__ __forceinline__ float dev_pt_seg_d2(float px, float py, float ax, float ay, float bx, float by) {
    float dx = bx - ax;
    float dy = by - ay;
    float l2 = dx * dx + dy * dy;
    if (l2 < 1e-9f) {
        float ex = px - ax, ey = py - ay;
        return ex * ex + ey * ey;
    }
    float t = ((px - ax) * dx + (py - ay) * dy) / l2;
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float qx = ax + t * dx;
    float qy = ay + t * dy;
    float ex = px - qx, ey = py - qy;
    return ex * ex + ey * ey;
}

__device__ __forceinline__ bool dev_angle_in_sweep(float ang, float a0, float a1) {
    float lo = fminf(a0, a1);
    float span = fabsf(a1 - a0);
    const float two_pi = 6.28318530718f;
    float d = ang - lo;
    d = d - floorf(d / two_pi) * two_pi;
    return d <= span + 1e-4f || d >= two_pi - 1e-4f;
}

__device__ __forceinline__ float dev_pt_arc_d2(float wx, float wy, const GpuDrawArc& a) {
    float dx = wx - a.cx;
    float dy = wy - a.cy;
    float ang = atan2f(dy, dx);
    if (dev_angle_in_sweep(ang, a.a0, a.a1)) {
        float dr = hypotf(dx, dy) - a.r;
        return dr * dr;
    }
    float sx = a.cx + a.r * cosf(a.a0), sy = a.cy + a.r * sinf(a.a0);
    float ex = a.cx + a.r * cosf(a.a1), ey = a.cy + a.r * sinf(a.a1);
    float d1 = (wx - sx) * (wx - sx) + (wy - sy) * (wy - sy);
    float d2 = (wx - ex) * (wx - ex) + (wy - ey) * (wy - ey);
    return d1 < d2 ? d1 : d2;
}

extern "C" __global__ void raster_board_panel(
    uint8_t* __restrict__ rgb,
    uint32_t img_w,
    uint32_t img_h,
    uint32_t panel_x0,
    uint32_t panel_y0,
    uint32_t panel_w,
    uint32_t panel_h,
    float wx0,
    float wy0,
    float px_per_mm,
    uint32_t layer_mask,
    const int32_t* __restrict__ pour_owner,
    uint32_t gw,
    uint32_t gh,
    float grid_res,
    float hwy_mm,
    int32_t agnd_net_id,
    int32_t gnd_net_id,
    int32_t p3v3d_net_id,
    int32_t p3v3a_net_id,
    int32_t p5v_net_id,
    int32_t p3v0_net_id,
    const GpuDrawPad* __restrict__ pads,
    uint32_t n_pads,
    const GpuDrawSeg* __restrict__ segs,
    uint32_t n_segs,
    const GpuDrawArc* __restrict__ arcs,
    uint32_t n_arcs,
    const GpuDrawCircle* __restrict__ circles,
    uint32_t n_circles
) {
    uint32_t lx = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t ly = blockIdx.y * blockDim.y + threadIdx.y;
    if (lx >= panel_w || ly >= panel_h) return;

    uint32_t px_x = panel_x0 + lx;
    uint32_t px_y = panel_y0 + ly;
    if (px_x >= img_w || px_y >= img_h) return;

    uint32_t acc_r = 0u, acc_g = 0u, acc_b = 0u;
    uint32_t plane = gw * gh;

    for (int ssy = 0; ssy < 2; ++ssy) {
        float wy = wy0 + ((float)ly + 0.25f + 0.5f * (float)ssy) / px_per_mm;
        int gy_i = (int)roundf((wy + hwy_mm) / grid_res);
        for (int ssx = 0; ssx < 2; ++ssx) {
            float wx = wx0 + ((float)lx + 0.25f + 0.5f * (float)ssx) / px_per_mm;
            uint8_t spx[3] = {16u, 20u, 28u};

            // 1. Pours + Voronoi Power Polygons
            int gx_i = (int)roundf(wx / grid_res);
            if (gx_i >= 0 && gx_i < (int)gw && gy_i >= 0 && gy_i < (int)gh) {
                uint32_t c = (uint32_t)gy_i * gw + (uint32_t)gx_i;
                for (int l = 3; l >= 0; --l) {
                    if ((layer_mask & (1u << l)) == 0u) continue;
                    int32_t own = pour_owner[l * plane + c];
                    if (own < 0) continue;
                    uint32_t col = 0x2A3F2EFF;
                    if (own == gnd_net_id) col = (l == 1) ? 0x204035BBu : 0x1E3D2FA0u;
                    else if (own == agnd_net_id) col = (l == 1) ? 0x2A4F48BBu : 0x25473EA0u;
                    else if (own == p5v_net_id) col = 0xD95F02E0u;
                    else if (own == p3v3d_net_id) col = 0xE6AB02E0u;
                    else if (own == p3v3a_net_id) col = 0x66A61EE0u;
                    else if (own == p3v0_net_id) col = 0xA6761DE0u;
                    else col = 0x385848CCu;
                    blend_pixel(spx, col);
                }
            }

            // 2. Oriented rounded-rect SMD/PTH pads (analytic SDF)
            for (uint32_t bi = 0; bi < n_pads; ++bi) {
                GpuDrawPad b = pads[bi];
                if ((layer_mask & (1u << b.layer)) == 0u) continue;
                float dx = wx - b.cx, dy = wy - b.cy;
                if (fabsf(dx) > b.hx + b.hy || fabsf(dy) > b.hx + b.hy) continue;
                float lx_p = fabsf(dx * b.ux + dy * b.uy) - (b.hx - b.cr);
                float ly_p = fabsf(-dx * b.uy + dy * b.ux) - (b.hy - b.cr);
                float qx = fmaxf(lx_p, 0.0f), qy = fmaxf(ly_p, 0.0f);
                float sdf = sqrtf(qx * qx + qy * qy) + fminf(fmaxf(lx_p, ly_p), 0.0f) - b.cr;
                if (sdf <= 0.0f) {
                    blend_pixel(spx, b.color);
                }
            }

            // 3. Straight Segments + Analytic TopoR Circular Arcs
            for (uint32_t si = 0; si < n_segs; ++si) {
                GpuDrawSeg s = segs[si];
                if ((layer_mask & (1u << s.layer)) == 0u) continue;
                float m = s.hw;
                float minx = (s.x0 < s.x1 ? s.x0 : s.x1) - m;
                float maxx = (s.x0 > s.x1 ? s.x0 : s.x1) + m;
                float miny = (s.y0 < s.y1 ? s.y0 : s.y1) - m;
                float maxy = (s.y0 > s.y1 ? s.y0 : s.y1) + m;
                if (wx < minx || wx > maxx || wy < miny || wy > maxy) continue;
                if (dev_pt_seg_d2(wx, wy, s.x0, s.y0, s.x1, s.y1) <= m * m) {
                    blend_pixel(spx, s.color);
                }
            }
            for (uint32_t ai = 0; ai < n_arcs; ++ai) {
                GpuDrawArc a = arcs[ai];
                if ((layer_mask & (1u << a.layer)) == 0u) continue;
                float ext = a.r + a.hw;
                if (fabsf(wx - a.cx) > ext || fabsf(wy - a.cy) > ext) continue;
                if (dev_pt_arc_d2(wx, wy, a) <= a.hw * a.hw) {
                    blend_pixel(spx, a.color);
                }
            }

            // 4. Vias & Holes/Slots (copper pads first, then drill centers)
            for (uint32_t ci = 0; ci < n_circles; ++ci) {
                GpuDrawCircle c = circles[ci];
                if (c.is_hole != 0u || (layer_mask & c.layer_mask) == 0u) continue;
                bool hit = (c.x0 == c.x1 && c.y0 == c.y1)
                    ? ((wx - c.x0) * (wx - c.x0) + (wy - c.y0) * (wy - c.y0) <= c.r * c.r)
                    : (dev_pt_seg_d2(wx, wy, c.x0, c.y0, c.x1, c.y1) <= c.r * c.r);
                if (hit) {
                    blend_pixel(spx, c.color);
                }
            }
            for (uint32_t ci = 0; ci < n_circles; ++ci) {
                GpuDrawCircle c = circles[ci];
                if (c.is_hole == 0u || (layer_mask & c.layer_mask) == 0u) continue;
                bool hit = (c.x0 == c.x1 && c.y0 == c.y1)
                    ? ((wx - c.x0) * (wx - c.x0) + (wy - c.y0) * (wy - c.y0) <= c.r * c.r)
                    : (dev_pt_seg_d2(wx, wy, c.x0, c.y0, c.x1, c.y1) <= c.r * c.r);
                if (hit) {
                    blend_pixel(spx, c.color);
                }
            }

            acc_r += spx[0];
            acc_g += spx[1];
            acc_b += spx[2];
        }
    }

    uint8_t* out = rgb + (px_y * img_w + px_x) * 3u;
    out[0] = (uint8_t)(acc_r >> 2);
    out[1] = (uint8_t)(acc_g >> 2);
    out[2] = (uint8_t)(acc_b >> 2);
}

// ============================================================================
// In-VRAM Morphological Opening Kernels (Zone Min-Thickness Opening)
// ============================================================================

extern "C" __global__ void thresh_erode_core(
    const uint32_t* __restrict__ d2_blk,
    uint8_t* __restrict__ core,
    uint32_t n,
    uint32_t erode_r2
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        core[idx] = (d2_blk[idx] > erode_r2) ? 1u : 0u;
    }
}

extern "C" __global__ void thresh_dilate_open(
    const uint8_t* __restrict__ blocked,
    const uint32_t* __restrict__ d2_core,
    uint8_t* __restrict__ opened,
    uint32_t n,
    uint32_t erode_r2
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        opened[idx] = (blocked[idx] == 0u && d2_core[idx] <= erode_r2) ? 1u : 0u;
    }
}

// ============================================================================
// Shiloach-Vishkin Parallel Connected-Components Labeling (CCL)
// ============================================================================

extern "C" __global__ void ccl_init(
    const uint8_t* __restrict__ walkable,
    uint32_t* __restrict__ parent,
    uint32_t total
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < total) {
        parent[idx] = walkable[idx] ? idx : 0xFFFFFFFFu;
    }
}

__device__ __forceinline__ uint32_t ccl_find(const uint32_t* parent, uint32_t x) {
    uint32_t p = parent[x];
    while (p != x) {
        x = p;
        p = parent[x];
    }
    return x;
}

extern "C" __global__ void ccl_hook(
    const uint8_t* __restrict__ walkable,
    uint32_t* __restrict__ parent,
    uint32_t w,
    uint32_t h,
    uint32_t layers,
    uint32_t* __restrict__ changed
) {
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    uint32_t l = blockIdx.z;
    if (x >= w || y >= h || l >= layers) return;

    uint32_t idx = (l * h + y) * w + x;
    if (!walkable[idx]) return;

    if (x + 1 < w) {
        uint32_t nidx = idx + 1;
        if (walkable[nidx]) {
            uint32_t ra = ccl_find(parent, idx);
            uint32_t rb = ccl_find(parent, nidx);
            if (ra != rb) {
                uint32_t hi = ra > rb ? ra : rb;
                uint32_t lo = ra < rb ? ra : rb;
                atomicMin(&parent[hi], lo);
                *changed = 1;
            }
        }
    }

    if (y + 1 < h) {
        uint32_t nidx = idx + w;
        if (walkable[nidx]) {
            uint32_t ra = ccl_find(parent, idx);
            uint32_t rb = ccl_find(parent, nidx);
            if (ra != rb) {
                uint32_t hi = ra > rb ? ra : rb;
                uint32_t lo = ra < rb ? ra : rb;
                atomicMin(&parent[hi], lo);
                *changed = 1;
            }
        }
    }
}

extern "C" __global__ void ccl_compress(
    const uint8_t* __restrict__ walkable,
    uint32_t* __restrict__ parent,
    uint32_t total
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total || !walkable[idx]) return;
    uint32_t p = parent[idx];
    while (parent[p] != p) {
        p = parent[p];
    }
    parent[idx] = p;
}

// ============================================================================
// Batched SM-per-Net Wavefront & In-VRAM PathFinder (Multi-Board Portfolio)
// ============================================================================

__device__ __forceinline__ bool is_cell_walkable(
    uint32_t global_idx,
    uint32_t layer,
    uint16_t gx,
    uint16_t gy,
    uint32_t net_id,
    const GpuTask& t,
    uint32_t escape_r2,
    const uint8_t* __restrict__ hard_block,
    const uint16_t* __restrict__ dilated_owner,
    const uint16_t* __restrict__ static_d1_um,
    const uint16_t* __restrict__ copper_owner
) {
    if (hard_block[global_idx] & (uint8_t)(1u << layer)) return false;
    if (t.net_layer_mask != 0 && !(t.net_layer_mask & (uint8_t)(1u << layer))) {
        int sdx = (int)gx - (int)t.src_x;
        int sdy = (int)gy - (int)t.src_y;
        bool in_src = ((uint32_t)(sdx * sdx + sdy * sdy) <= escape_r2 && (t.src_layer_mask & (1u << layer)));
        int ddx = (int)gx - (int)t.dst_x;
        int ddy = (int)gy - (int)t.dst_y;
        bool in_dst = ((uint32_t)(ddx * ddx + ddy * ddy) <= escape_r2 && (t.dst_layer_mask & (1u << layer)));
        if (!in_src && !in_dst) return false;
    }

    uint16_t d_own = dilated_owner[global_idx];
    if (d_own == 0 || d_own == (uint16_t)net_id) return true;
    if (t.req_static_um > 0u && static_d1_um[global_idx] >= t.req_static_um) return true;

    int sdx = (int)gx - (int)t.src_x;
    int sdy = (int)gy - (int)t.src_y;
    if ((uint32_t)(sdx * sdx + sdy * sdy) <= escape_r2 && (t.src_layer_mask & (1u << layer))) {
        uint16_t c_own = copper_owner[global_idx];
        return (c_own == 0 || c_own == (uint16_t)net_id ||
                (t.src_orig_owner != 0 && c_own == t.src_orig_owner));
    }

    int ddx = (int)gx - (int)t.dst_x;
    int ddy = (int)gy - (int)t.dst_y;
    if ((uint32_t)(ddx * ddx + ddy * ddy) <= escape_r2 && (t.dst_layer_mask & (1u << layer))) {
        uint16_t c_own = copper_owner[global_idx];
        return (c_own == 0 || c_own == (uint16_t)net_id ||
                (t.dst_orig_owner != 0 && c_own == t.dst_orig_owner));
    }

    return false;
}

__device__ __forceinline__ uint32_t octilinear_h_dev(uint16_t gx, uint16_t gy, uint16_t dx, uint16_t dy) {
    uint32_t ax = (uint32_t)(gx > dx ? gx - dx : dx - gx);
    uint32_t ay = (uint32_t)(gy > dy ? gy - dy : dy - gy);
    uint32_t diag = ax < ay ? ax : ay;
    uint32_t ortho = (ax > ay ? ax : ay) - diag;
    return diag * 141u + ortho * 100u;
}

extern "C" __global__ void wavefront_route_batch(
    const GpuTask* __restrict__ tasks,
    uint32_t num_tasks,
    uint32_t total_task_instances,
    uint32_t task_offset,
    uint32_t w,
    uint32_t h,
    uint32_t escape_r2,
    const uint8_t* __restrict__ hard_block,
    const uint16_t* __restrict__ dilated_owner,
    const uint16_t* __restrict__ static_d1_um,
    const uint16_t* __restrict__ copper_owner,
    const uint8_t* __restrict__ via_ok,
    const uint32_t* __restrict__ cell_penalty,
    const PortfolioParams* __restrict__ params,
    uint32_t* __restrict__ packed_state,
    uint32_t* __restrict__ wave_stamp,
    uint32_t* __restrict__ queue_buf_a,
    uint32_t* __restrict__ queue_buf_b,
    uint32_t iter_idx,
    uint32_t* __restrict__ out_costs,
    uint32_t* __restrict__ out_lens,
    uint32_t* __restrict__ out_paths,
    uint32_t* __restrict__ q_overflow_out
) {
    uint32_t inst = blockIdx.x + task_offset;
    if (inst >= total_task_instances) return;

    uint32_t board_idx = inst / num_tasks;
    uint32_t task_idx = inst % num_tasks;
    GpuTask t = tasks[inst];
    PortfolioParams p = params[board_idx];

    uint32_t plane = w * h;
    uint32_t grid_total = 4u * plane;
    uint32_t bw = (uint32_t)(t.bx1 - t.bx0 + 1u);
    uint32_t bh = (uint32_t)(t.by1 - t.by0 + 1u);
    uint32_t box_plane = bw * bh;
    uint32_t box_cells = 4u * box_plane;

    uint64_t pen_off = (uint64_t)board_idx * (uint64_t)grid_total;

    uint32_t* st = packed_state + t.box_offset;
    uint32_t* ws = wave_stamp + t.box_offset;
    uint32_t* qA = queue_buf_a + t.q_offset;
    uint32_t* qB = queue_buf_b + t.q_offset;

    for (uint32_t i = threadIdx.x; i < box_cells; i += blockDim.x) {
        st[i] = 0xFFFFFFFFu;
        ws[i] = 0u;
    }

    __shared__ uint32_t s_q_len;
    __shared__ uint32_t s_next_len;
    __shared__ uint32_t s_best_goal;
    __shared__ uint32_t s_wave;

    if (threadIdx.x == 0) {
        s_best_goal = 0x0FFFFFFFu;
        s_wave = 0u;
    }
    __syncthreads();

    if (threadIdx.x == 0) {
        uint32_t slx = (uint32_t)(t.src_x - t.bx0);
        uint32_t sly = (uint32_t)(t.src_y - t.by0);
        uint32_t cnt = 0;
        for (uint32_t l = 0; l < 4u; ++l) {
            if (t.src_layer_mask & (1u << l)) {
                uint32_t lidx = l * box_plane + sly * bw + slx;
                st[lidx] = 15u;
                qA[cnt++] = lidx;
                if (t.src_x == t.dst_x && t.src_y == t.dst_y && (t.dst_layer_mask & (1u << l))) {
                    s_best_goal = 0u;
                }
            }
        }
        s_q_len = cnt;
    }
    __syncthreads();

    uint32_t layer_extra[4] = {0u, p.in1_extra, p.in2_extra, 0u};
    uint32_t task_jitter = (p.jitter_seed == 0u) ? 0u :
        (((task_idx * 2654435761u + iter_idx * 1013904223u + p.jitter_seed) >> 27) & 3u);

    while (s_q_len > 0u) {
        if (threadIdx.x == 0) {
            s_next_len = 0u;
            s_wave += 1u;
        }
        __syncthreads();

        uint32_t q_len = s_q_len;
        uint32_t wave_id = s_wave;
        uint32_t goal_limit = s_best_goal;

        for (uint32_t qi = threadIdx.x; qi < q_len; qi += blockDim.x) {
            uint32_t lidx = qA[qi];
            uint32_t cur_packed = st[lidx];
            uint32_t cur_g = cur_packed >> 4;
            if (cur_g >= goal_limit) continue;

            uint32_t layer = lidx / box_plane;
            uint32_t rem = lidx - layer * box_plane;
            uint32_t ly = rem / bw;
            uint32_t lx = rem - ly * bw;
            uint16_t gx = (uint16_t)(t.bx0 + lx);
            uint16_t gy = (uint16_t)(t.by0 + ly);

            uint32_t cur_f = cur_g + octilinear_h_dev(gx, gy, t.dst_x, t.dst_y);
            if (cur_f >= goal_limit) continue;

            if (gx == t.dst_x && gy == t.dst_y && (t.dst_layer_mask & (1u << layer))) {
                atomicMin(&s_best_goal, cur_g);
                continue;
            }

            uint32_t lextra = layer_extra[layer];

            #pragma unroll
            for (uint32_t d = 0; d < 8u; ++d) {
                int nx = (int)gx + DX[d];
                int ny = (int)gy + DY[d];
                if (nx < (int)t.bx0 || nx > (int)t.bx1 || ny < (int)t.by0 || ny > (int)t.by1) continue;

                uint32_t ng_idx = layer * plane + (uint32_t)ny * w + (uint32_t)nx;
                if (!is_cell_walkable(ng_idx, layer, (uint16_t)nx, (uint16_t)ny, t.net_id, t, escape_r2, hard_block, dilated_owner, static_d1_um, copper_owner)) {
                    continue;
                }

                uint32_t pen = cell_penalty[pen_off + ng_idx];
                uint32_t step = (d < 4u ? 100u : 141u) + lextra + pen + (pen > 0u ? task_jitter : 0u);
                uint32_t new_g = cur_g + step;
                uint32_t nh = octilinear_h_dev((uint16_t)nx, (uint16_t)ny, t.dst_x, t.dst_y);
                if (new_g + nh >= s_best_goal) continue;

                uint32_t n_lidx = layer * box_plane + (uint32_t)(ny - (int)t.by0) * bw + (uint32_t)(nx - (int)t.bx0);
                uint32_t new_packed = (new_g << 4) | d;
                uint32_t old_packed = atomicMin(&st[n_lidx], new_packed);
                if (new_packed < old_packed) {
                    if ((uint16_t)nx == t.dst_x && (uint16_t)ny == t.dst_y && (t.dst_layer_mask & (1u << layer))) {
                        atomicMin(&s_best_goal, new_g);
                    } else if (atomicExch(&ws[n_lidx], wave_id) != wave_id) {
                        uint32_t pos = atomicAdd(&s_next_len, 1u);
                        if (pos < t.q_cap) {
                            qB[pos] = n_lidx;
                        } else {
                            atomicAdd(q_overflow_out, 1u);
                        }
                    }
                }
            }

            bool can_via = (via_ok[(uint32_t)gy * w + (uint32_t)gx] != 0) ||
                           (gx == t.src_x && gy == t.src_y) ||
                           (gx == t.dst_x && gy == t.dst_y);
            if (can_via) {
                uint32_t h_here = octilinear_h_dev(gx, gy, t.dst_x, t.dst_y);
                #pragma unroll
                for (uint32_t nl = 0; nl < 4u; ++nl) {
                    if (nl == layer) continue;
                    uint32_t ng_idx = nl * plane + (uint32_t)gy * w + (uint32_t)gx;
                    if (!is_cell_walkable(ng_idx, nl, gx, gy, t.net_id, t, escape_r2, hard_block, dilated_owner, static_d1_um, copper_owner)) {
                        continue;
                    }
                    uint32_t pen = cell_penalty[pen_off + ng_idx];
                    uint32_t new_g = cur_g + p.via_cost + pen;
                    if (new_g + h_here >= s_best_goal) continue;

                    uint32_t n_lidx = nl * box_plane + ly * bw + lx;
                    uint32_t new_packed = (new_g << 4) | (8u + layer);
                    uint32_t old_packed = atomicMin(&st[n_lidx], new_packed);
                    if (new_packed < old_packed) {
                        if (gx == t.dst_x && gy == t.dst_y && (t.dst_layer_mask & (1u << nl))) {
                            atomicMin(&s_best_goal, new_g);
                        } else if (atomicExch(&ws[n_lidx], wave_id) != wave_id) {
                            uint32_t pos = atomicAdd(&s_next_len, 1u);
                            if (pos < t.q_cap) {
                                qB[pos] = n_lidx;
                            } else {
                                atomicAdd(q_overflow_out, 1u);
                            }
                        }
                    }
                }
            }
        }

        __syncthreads();
        uint32_t* tmp = qA; qA = qB; qB = tmp;
        if (threadIdx.x == 0) {
            s_q_len = (s_next_len < t.q_cap) ? s_next_len : t.q_cap;
        }
        __syncthreads();
    }

    if (threadIdx.x == 0) {
        uint32_t dlx = (uint32_t)(t.dst_x - t.bx0);
        uint32_t dly = (uint32_t)(t.dst_y - t.by0);
        uint32_t best_g = 0x0FFFFFFFu;
        uint32_t cur_lidx = 0xFFFFFFFFu;
        for (uint32_t l = 0; l < 4u; ++l) {
            if (t.dst_layer_mask & (1u << l)) {
                uint32_t lidx = l * box_plane + dly * bw + dlx;
                uint32_t g = st[lidx] >> 4;
                if (g < best_g) {
                    best_g = g;
                    cur_lidx = lidx;
                }
            }
        }

        uint32_t out_idx = board_idx * num_tasks + task_idx;
        if (best_g >= 0x0FFFFFFFu || cur_lidx == 0xFFFFFFFFu) {
            out_costs[out_idx] = 0xFFFFFFFFu;
            out_lens[out_idx] = 0u;
            return;
        }

        out_costs[out_idx] = best_g;
        uint32_t* path_dst = out_paths + t.path_offset;

        uint32_t len = 0u;
        while (len < t.max_path_len) {
            uint32_t layer = cur_lidx / box_plane;
            uint32_t rem = cur_lidx - layer * box_plane;
            uint32_t ly = rem / bw;
            uint32_t lx = rem - ly * bw;
            uint32_t gx = (uint32_t)t.bx0 + lx;
            uint32_t gy = (uint32_t)t.by0 + ly;
            path_dst[len++] = layer * plane + gy * w + gx;

            uint32_t dir = st[cur_lidx] & 0xFu;
            if (dir == 15u) break;
            if (dir < 8u) {
                int px = (int)gx - DX[dir];
                int py = (int)gy - DY[dir];
                cur_lidx = layer * box_plane + (uint32_t)(py - (int)t.by0) * bw + (uint32_t)(px - (int)t.bx0);
            } else {
                uint32_t pl = dir - 8u;
                cur_lidx = pl * box_plane + ly * bw + lx;
            }
        }
        out_lens[out_idx] = len;
    }
}

extern "C" __global__ void pathfinder_clear_occ(
    uint32_t* __restrict__ occ,
    uint32_t* __restrict__ last_net,
    uint32_t total
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < total) {
        occ[idx] = 0u;
        last_net[idx] = 0u;
    }
}

extern "C" __global__ void pathfinder_accumulate_occ(
    const GpuTask* __restrict__ tasks,
    uint32_t num_tasks,
    uint32_t num_boards,
    uint32_t grid_total,
    const uint32_t* __restrict__ out_lens,
    const uint32_t* __restrict__ out_paths,
    uint32_t* __restrict__ occ,
    uint32_t* __restrict__ last_net
) {
    uint32_t board_idx = blockIdx.x;
    if (board_idx >= num_boards) return;

    uint64_t grid_off = (uint64_t)board_idx * (uint64_t)grid_total;
    uint32_t* b_occ = occ + grid_off;
    uint32_t* b_last = last_net + grid_off;

    for (uint32_t ti = 0; ti < num_tasks; ++ti) {
        uint32_t inst = board_idx * num_tasks + ti;
        uint32_t len = out_lens[inst];
        if (len == 0u) continue;
        GpuTask t = tasks[inst];
        uint32_t net_id = t.net_id;
        const uint32_t* p = out_paths + t.path_offset;
        for (uint32_t k = threadIdx.x; k < len; k += blockDim.x) {
            uint32_t gidx = p[k];
            uint32_t prev = atomicExch(&b_last[gidx], net_id);
            if (prev != net_id) {
                atomicAdd(&b_occ[gidx], 1u);
            }
        }
        __syncthreads();
    }
}

extern "C" __global__ void pathfinder_update_costs(
    const uint32_t* __restrict__ occ,
    uint32_t* __restrict__ history,
    uint32_t* __restrict__ cell_penalty,
    uint32_t total,
    uint32_t grid_total_per_board,
    uint32_t present_mult,
    uint32_t hist_step,
    uint32_t* __restrict__ overlap_cells_per_board
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;

    uint32_t c = occ[idx];
    uint32_t h = history[idx];
    if (c > 1u) {
        h += (c - 1u) * hist_step;
        history[idx] = h;
        cell_penalty[idx] = h + (c - 1u) * present_mult;
        uint32_t b = idx / grid_total_per_board;
        atomicAdd(&overlap_cells_per_board[b], 1u);
    } else {
        cell_penalty[idx] = h;
    }
}
