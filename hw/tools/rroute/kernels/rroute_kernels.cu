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
// GPU Rubber-Band & Circular-Clearance Relaxation Kernel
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

            // 3. Straight Segments + Analytic Tangent Circular Arcs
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
        ((((task_idx * 2654435761u + iter_idx * 1013904223u + p.jitter_seed * 2246822519u) >> 26) & 7u) * 8u);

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
                if (new_g + nh >= goal_limit) continue;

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
                    if (new_g + h_here >= goal_limit) continue;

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

// ============================================================================
// Stage 2: GPU Zone Obstacle Rasterization + In-VRAM Pour Fill Support
// ============================================================================

struct GpuObsCapsule {
    float x0;
    float y0;
    float x1;
    float y1;
    float base_r;
    float min_hole_r;
    uint32_t net_id;
    // flags: bit0=is_hv, bit1=is_analog, bit2=is_npth, bit3=is_pth_hole, bit4=is_via
    uint32_t flags;
};

struct GpuObsPadMeta {
    uint32_t v_start;
    uint32_t v_count;
    uint32_t net_id;
    uint32_t flags; // bit0=is_hv, bit1=is_analog
    float x0;
    float y0;
    float x1;
    float y1;
    float pad_clr;
    float _pad;
};

__device__ __forceinline__ float pour_min_clearance(uint32_t z_flags, uint32_t o_flags) {
    if (((z_flags | o_flags) & 1u) != 0u) return 0.42f;
    if (((z_flags ^ o_flags) & 2u) != 0u) return 0.145f;
    return 0.108f;
}

__device__ __forceinline__ float pour_pt_seg_dist_sq(
    float px, float py, float ax, float ay, float bx, float by
) {
    float dx = bx - ax;
    float dy = by - ay;
    float l2 = dx * dx + dy * dy;
    if (l2 <= 1e-12f) {
        float ex = px - ax;
        float ey = py - ay;
        return ex * ex + ey * ey;
    }
    float t = ((px - ax) * dx + (py - ay) * dy) / l2;
    t = fminf(1.0f, fmaxf(0.0f, t));
    float cx = ax + t * dx - px;
    float cy = ay + t * dy - py;
    return cx * cx + cy * cy;
}

extern "C" __global__ void pour_merge_hi_edt(
    const uint32_t* __restrict__ dist_sq,
    uint8_t* __restrict__ blocked,
    uint32_t n,
    uint32_t thresh
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n && dist_sq[idx] <= thresh) {
        blocked[idx] = 1u;
    }
}

extern "C" __global__ void pour_raster_capsules(
    const GpuObsCapsule* __restrict__ caps,
    uint32_t n_caps,
    uint8_t* __restrict__ blocked,
    uint32_t bx0,
    uint32_t by0,
    uint32_t zw,
    uint32_t zh,
    uint32_t z_net_id,
    uint32_t z_flags,
    float z_clr
) {
    uint32_t ci = blockIdx.x;
    if (ci >= n_caps) return;
    GpuObsCapsule c = caps[ci];

    bool is_npth = (c.flags & 4u) != 0u;
    if (!is_npth && c.net_id == z_net_id) return;

    float r_eff;
    if ((c.flags & (4u | 8u)) != 0u) {
        r_eff = c.base_r + fmaxf(z_clr, 0.25f);
    } else if ((c.flags & 16u) != 0u) {
        float clr = fmaxf(z_clr, pour_min_clearance(z_flags, c.flags));
        r_eff = fmaxf(c.base_r + clr, c.min_hole_r);
    } else {
        float clr = fmaxf(z_clr, pour_min_clearance(z_flags, c.flags));
        r_eff = c.base_r + clr;
    }

    float xmin = fminf(c.x0, c.x1) - r_eff;
    float xmax = fmaxf(c.x0, c.x1) + r_eff;
    float ymin = fminf(c.y0, c.y1) - r_eff;
    float ymax = fmaxf(c.y0, c.y1) + r_eff;

    int i0 = (int)llroundf(xmin / 0.05f);
    int i1 = (int)llroundf(xmax / 0.05f);
    int j0 = (int)llroundf((ymin + 8.80f) / 0.05f);
    int j1 = (int)llroundf((ymax + 8.80f) / 0.05f);
    int zbx1 = (int)bx0 + (int)zw - 1;
    int zby1 = (int)by0 + (int)zh - 1;
    i0 = max(i0, (int)bx0);
    i1 = min(i1, zbx1);
    j0 = max(j0, (int)by0);
    j1 = min(j1, zby1);
    if (i0 > i1 || j0 > j1) return;

    uint32_t bw = (uint32_t)(i1 - i0 + 1);
    uint32_t bh = (uint32_t)(j1 - j0 + 1);
    uint32_t total = bw * bh;
    float r_lim = r_eff + 1e-6f;
    float r_lim_sq = r_lim * r_lim;

    for (uint32_t k = threadIdx.x; k < total; k += blockDim.x) {
        uint32_t rx_sub = k % bw;
        uint32_t ry_sub = k / bw;
        uint32_t ix = (uint32_t)i0 + rx_sub;
        uint32_t iy = (uint32_t)j0 + ry_sub;
        float x = (float)ix * 0.05f;
        float y = (float)iy * 0.05f - 8.80f;
        if (pour_pt_seg_dist_sq(x, y, c.x0, c.y0, c.x1, c.y1) <= r_lim_sq) {
            blocked[(iy - by0) * zw + (ix - bx0)] = 1u;
        }
    }
}

extern "C" __global__ void pour_raster_pads(
    const GpuObsPadMeta* __restrict__ pads,
    const float* __restrict__ verts_xy,
    uint32_t n_pads,
    uint8_t* __restrict__ blocked,
    uint32_t bx0,
    uint32_t by0,
    uint32_t zw,
    uint32_t zh,
    uint32_t z_net_id,
    uint32_t z_flags,
    float z_clr
) {
    uint32_t pi = blockIdx.x;
    if (pi >= n_pads) return;
    GpuObsPadMeta p = pads[pi];
    if (p.net_id == z_net_id || p.v_count < 3u) return;

    float clr = fmaxf(z_clr, fmaxf(pour_min_clearance(z_flags, p.flags), p.pad_clr));
    int i0 = (int)llroundf((p.x0 - clr) / 0.05f);
    int i1 = (int)llroundf((p.x1 + clr) / 0.05f);
    int j0 = (int)llroundf((p.y0 - clr + 8.80f) / 0.05f);
    int j1 = (int)llroundf((p.y1 + clr + 8.80f) / 0.05f);
    int zbx1 = (int)bx0 + (int)zw - 1;
    int zby1 = (int)by0 + (int)zh - 1;
    i0 = max(i0, (int)bx0);
    i1 = min(i1, zbx1);
    j0 = max(j0, (int)by0);
    j1 = min(j1, zby1);
    if (i0 > i1 || j0 > j1) return;

    uint32_t bw = (uint32_t)(i1 - i0 + 1);
    uint32_t bh = (uint32_t)(j1 - j0 + 1);
    uint32_t total = bw * bh;
    float clr_lim = clr + 1e-6f;
    float clr_sq = clr_lim * clr_lim;

    for (uint32_t k = threadIdx.x; k < total; k += blockDim.x) {
        uint32_t rx_sub = k % bw;
        uint32_t ry_sub = k / bw;
        uint32_t ix = (uint32_t)i0 + rx_sub;
        uint32_t iy = (uint32_t)j0 + ry_sub;
        float x = (float)ix * 0.05f;
        float y = (float)iy * 0.05f - 8.80f;

        bool inside = false;
        float min_d2 = 1e30f;
        uint32_t n = p.v_count;
        uint32_t j = n - 1u;
        for (uint32_t i = 0u; i < n; ++i) {
            float xi = verts_xy[2u * (p.v_start + i)];
            float yi = verts_xy[2u * (p.v_start + i) + 1u];
            float xj = verts_xy[2u * (p.v_start + j)];
            float yj = verts_xy[2u * (p.v_start + j) + 1u];
            if (((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
            float d2 = pour_pt_seg_dist_sq(x, y, xi, yi, xj, yj);
            if (d2 < min_d2) min_d2 = d2;
            j = i;
        }
        if (inside || (clr > 0.0f && min_d2 <= clr_sq)) {
            blocked[(iy - by0) * zw + (ix - bx0)] = 1u;
        }
    }
}

// ============================================================================
// Stage 3: CUDA Exact Congestion + Static Legality Precompute
// ============================================================================

struct GpuStaticDist {
    float d1;
    float d2;
    uint16_t net1;
    uint16_t net2;
};

extern "C" __global__ void exact_hist_apply_deltas(
    float* __restrict__ hist,
    const uint32_t* __restrict__ cells,
    const float* __restrict__ vals,
    uint32_t n
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        hist[cells[idx]] = vals[idx];
    }
}

extern "C" __global__ void exact_occ_set_words(
    unsigned long long* __restrict__ occ4,
    const uint32_t* __restrict__ cells,
    const unsigned long long* __restrict__ words,
    uint32_t n
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        occ4[cells[idx]] = words[idx];
    }
}

extern "C" __global__ void exact_precompute_base_cong(
    const unsigned long long* __restrict__ occ4,
    const float* __restrict__ hist,
    float pres_factor,
    float* __restrict__ out_base,
    uint32_t total
) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total) return;
    unsigned long long w = occ4[idx];
    uint32_t fc = 0u;
    #pragma unroll
    for (int k = 0; k < 4; ++k) {
        if (((w >> (k * 16)) & 0xFFFFULL) != 0ULL) fc += 1u;
    }
    out_base[idx] = (float)fc * pres_factor + hist[idx];
}

extern "C" __global__ void exact_max_filter_tracks(
    const float* __restrict__ base_cong,
    uint8_t* __restrict__ out_nz,
    uint32_t w,
    uint32_t h
) {
    __shared__ float tile[30][30];
    uint32_t layer = blockIdx.z;
    if (layer >= 4u) return;
    uint32_t plane = w * h;
    const float* base = base_cong + layer * plane;

    int bx0 = (int)blockIdx.x * 16 - 7;
    int by0 = (int)blockIdx.y * 16 - 7;
    uint32_t tid = threadIdx.y * 16u + threadIdx.x;
    for (uint32_t k = tid; k < 900u; k += 256u) {
        int ty = (int)(k / 30u);
        int tx = (int)(k % 30u);
        int gx = bx0 + tx;
        int gy = by0 + ty;
        tile[ty][tx] = (gx >= 0 && gx < (int)w && gy >= 0 && gy < (int)h)
            ? base[(uint32_t)gy * w + (uint32_t)gx]
            : 0.0f;
    }
    __syncthreads();

    uint32_t x = blockIdx.x * 16u + threadIdx.x;
    uint32_t y = blockIdx.y * 16u + threadIdx.y;
    if (x >= w || y >= h) return;

    int sx = (int)threadIdx.x + 7;
    int sy = (int)threadIdx.y + 7;
    float max_r8 = 0.0f;
    float max_r10 = 0.0f;
    float max_w = 0.0f;
    #pragma unroll
    for (int oy = -7; oy <= 7; ++oy) {
        int oy2 = oy * oy;
        for (int ox = -7; ox <= 7; ++ox) {
            int r2 = ox * ox + oy2;
            if (r2 > 42) continue;
            float v = tile[sy + oy][sx + ox];
            if (v > max_w) max_w = v;
            if (r2 <= 10 && v > max_r10) max_r10 = v;
            if (r2 <= 8 && v > max_r8) max_r8 = v;
        }
    }
    uint32_t li = layer * plane + y * w + x;
    uint8_t nz = 0u;
    if (max_r8 > 0.0f) nz |= 1u;
    if (max_r10 > 0.0f) nz |= 2u;
    if (max_w > 0.0f) nz |= 4u;
    out_nz[li] = nz;
}

extern "C" __global__ void exact_max_filter_via(
    const float* __restrict__ base_cong,
    float* __restrict__ out_via,
    uint32_t w,
    uint32_t h
) {
    __shared__ float tile[30][30];
    uint32_t plane = w * h;

    int bx0 = (int)blockIdx.x * 16 - 7;
    int by0 = (int)blockIdx.y * 16 - 7;
    uint32_t tid = threadIdx.y * 16u + threadIdx.x;
    for (uint32_t k = tid; k < 900u; k += 256u) {
        int ty = (int)(k / 30u);
        int tx = (int)(k % 30u);
        int gx = bx0 + tx;
        int gy = by0 + ty;
        float mv = 0.0f;
        if (gx >= 0 && gx < (int)w && gy >= 0 && gy < (int)h) {
            uint32_t c = (uint32_t)gy * w + (uint32_t)gx;
            #pragma unroll
            for (uint32_t l = 0u; l < 4u; ++l) {
                float v = base_cong[l * plane + c];
                if (v > mv) mv = v;
            }
        }
        tile[ty][tx] = mv;
    }
    __syncthreads();

    uint32_t x = blockIdx.x * 16u + threadIdx.x;
    uint32_t y = blockIdx.y * 16u + threadIdx.y;
    if (x >= w || y >= h) return;

    int sx = (int)threadIdx.x + 7;
    int sy = (int)threadIdx.y + 7;
    float max_v = 0.0f;
    #pragma unroll
    for (int oy = -7; oy <= 7; ++oy) {
        int oy2 = oy * oy;
        for (int ox = -7; ox <= 7; ++ox) {
            if (ox * ox + oy2 <= 46) {
                float v = tile[sy + oy][sx + ox];
                if (v > max_v) max_v = v;
            }
        }
    }
    out_via[y * w + x] = max_v;
}

extern "C" __global__ void exact_precompute_static_fast_track(
    const uint16_t* __restrict__ flags,
    const float* __restrict__ edge_dist,
    const float* __restrict__ npth_dist,
    const float* __restrict__ hv_dist_f,
    const float* __restrict__ hv_dist_b,
    const GpuStaticDist* __restrict__ pth_hole,
    const GpuStaticDist* __restrict__ static_cu,
    uint8_t* __restrict__ out_track,
    uint8_t* __restrict__ out_rail,
    uint32_t plane,
    uint32_t total
) {
    uint32_t li = blockIdx.x * blockDim.x + threadIdx.x;
    if (li >= total) return;
    uint32_t layer = li / plane;
    uint32_t c = li - layer * plane;

    uint16_t fl = flags[li];
    float ed = edge_dist[c];
    float nd = npth_dist[c];
    float hvd = (layer == 0u) ? hv_dist_f[c] : ((layer == 3u) ? hv_dist_b[c] : 1e9f);

    GpuStaticDist pth = pth_hole[c];
    GpuStaticDist cu = static_cu[li];
    float pth_min = (pth.net1 == 0u) ? 100.0f : pth.d1;
    float pth_max = (pth.net1 == 0u || pth.net2 == 0u) ? 100.0f : pth.d2;
    float cu_min = (cu.net1 == 0u) ? 100.0f : cu.d1;
    float cu_max = (cu.net1 == 0u || cu.net2 == 0u) ? 100.0f : cu.d2;

    const uint16_t DIG_FORB = (1u<<0)|(1u<<3)|(1u<<4)|(1u<<6)|(1u<<10)|(1u<<12);
    const uint16_t ANA_FORB = (1u<<0)|(1u<<3)|(1u<<6)|(1u<<10)|(1u<<12);
    const uint16_t V33D_FORB = (1u<<0)|(1u<<4)|(1u<<6);
    const float EPS = 1e-5f;

    uint8_t out = 0u;
    // Bits 0..1: Digital 0.15 mm (hw=0.075)
    bool d15_ok = (ed >= 0.387f + EPS && nd >= 0.343f + EPS && hvd >= 0.495f + EPS && (fl & DIG_FORB) == 0u);
    bool d15_ill = (ed < 0.387f - EPS || nd < 0.343f - EPS || hvd < 0.495f - EPS || (fl & DIG_FORB) != 0u);
    if (d15_ok && pth_min >= 0.343f + EPS && cu_min >= 0.180f + EPS) out |= 0x01u;
    if (d15_ill || pth_max < 0.343f - EPS || cu_max < 0.173f - EPS) out |= 0x02u;

    // Bits 2..3: Analog nose-ok 0.15 mm (hw=0.075)
    bool a15_ok = (ed >= 0.387f + EPS && nd >= 0.343f + EPS && hvd >= 0.495f + EPS && (fl & ANA_FORB) == 0u);
    bool a15_ill = (ed < 0.387f - EPS || nd < 0.343f - EPS || hvd < 0.495f - EPS || (fl & ANA_FORB) != 0u);
    if (a15_ok && pth_min >= 0.343f + EPS && cu_min >= 0.215f + EPS) out |= 0x04u;
    if (a15_ill || pth_max < 0.343f - EPS || cu_max < 0.173f - EPS) out |= 0x08u;

    // Bits 4..5: Digital 0.25 mm (hw=0.125)
    bool d25_ok = (ed >= 0.437f + EPS && nd >= 0.393f + EPS && hvd >= 0.545f + EPS && (fl & DIG_FORB) == 0u);
    bool d25_ill = (ed < 0.437f - EPS || nd < 0.393f - EPS || hvd < 0.545f - EPS || (fl & DIG_FORB) != 0u);
    if (d25_ok && pth_min >= 0.393f + EPS && cu_min >= 0.230f + EPS) out |= 0x10u;
    if (d25_ill || pth_max < 0.393f - EPS || cu_max < 0.223f - EPS) out |= 0x20u;

    // Bits 6..7: Digital 0.30 mm (hw=0.150)
    bool d30_ok = (ed >= 0.462f + EPS && nd >= 0.418f + EPS && hvd >= 0.570f + EPS && (fl & DIG_FORB) == 0u);
    bool d30_ill = (ed < 0.462f - EPS || nd < 0.418f - EPS || hvd < 0.570f - EPS || (fl & DIG_FORB) != 0u);
    if (d30_ok && pth_min >= 0.418f + EPS && cu_min >= 0.255f + EPS) out |= 0x40u;
    if (d30_ill || pth_max < 0.418f - EPS || cu_max < 0.248f - EPS) out |= 0x80u;

    out_track[li] = out;

    uint8_t rail = 0u;
    // Bits 0..1: +3V3_DIG (hw = In2? 0.250 : 0.125)
    float hw33 = (layer == 2u) ? 0.250f : 0.125f;
    bool r33d_ok = (ed >= 0.312f + hw33 + EPS && nd >= 0.268f + hw33 + EPS && hvd >= 0.420f + hw33 + EPS && (fl & V33D_FORB) == 0u);
    bool r33d_ill = (ed < 0.312f + hw33 - EPS || nd < 0.268f + hw33 - EPS || hvd < 0.420f + hw33 - EPS || (fl & V33D_FORB) != 0u);
    if (r33d_ok && pth_min >= 0.268f + hw33 + EPS && cu_min >= 0.105f + hw33 + EPS) rail |= 0x01u;
    if (r33d_ill || pth_max < 0.268f + hw33 - EPS || cu_max < 0.098f + hw33 - EPS) rail |= 0x02u;

    if ((fl & (1u<<4)) == 0u) {
        // Bits 2..3: +3V3_ANA (hw = In2? 0.225 : 0.125)
        float hw3a = (layer == 2u) ? 0.225f : 0.125f;
        bool r3a_ok = (ed >= 0.312f + hw3a + EPS && nd >= 0.268f + hw3a + EPS && hvd >= 0.420f + hw3a + EPS && (fl & ANA_FORB) == 0u);
        bool r3a_ill = (ed < 0.312f + hw3a - EPS || nd < 0.268f + hw3a - EPS || hvd < 0.420f + hw3a - EPS || (fl & ANA_FORB) != 0u);
        if (r3a_ok && pth_min >= 0.268f + hw3a + EPS && cu_min >= 0.105f + hw3a + EPS) rail |= 0x04u;
        if (r3a_ill || pth_max < 0.268f + hw3a - EPS || cu_max < 0.098f + hw3a - EPS) rail |= 0x08u;

        // Bits 4..5: +3V0_REF (hw = In2? 0.150 : 0.100)
        float hw30 = (layer == 2u) ? 0.150f : 0.100f;
        bool r30_ok = (ed >= 0.312f + hw30 + EPS && nd >= 0.268f + hw30 + EPS && hvd >= 0.420f + hw30 + EPS && (fl & ANA_FORB) == 0u);
        bool r30_ill = (ed < 0.312f + hw30 - EPS || nd < 0.268f + hw30 - EPS || hvd < 0.420f + hw30 - EPS || (fl & ANA_FORB) != 0u);
        if (r30_ok && pth_min >= 0.268f + hw30 + EPS && cu_min >= 0.105f + hw30 + EPS) rail |= 0x10u;
        if (r30_ill || pth_max < 0.268f + hw30 - EPS || cu_max < 0.098f + hw30 - EPS) rail |= 0x20u;
    }

    out_rail[li] = rail;
}

extern "C" __global__ void exact_precompute_static_fast_via(
    const uint16_t* __restrict__ flags,
    const float* __restrict__ edge_dist,
    const float* __restrict__ npth_dist,
    const float* __restrict__ hv_dist_f,
    const float* __restrict__ hv_dist_b,
    const GpuStaticDist* __restrict__ pth_hole,
    const GpuStaticDist* __restrict__ static_cu,
    uint32_t mcu_3v3_layer,
    uint8_t* __restrict__ out_via,
    uint32_t plane
) {
    uint32_t c = blockIdx.x * blockDim.x + threadIdx.x;
    if (c >= plane) return;

    uint16_t fl0 = flags[c];
    bool spoke_forb = (flags[mcu_3v3_layer * plane + c] & (1u << 12)) != 0u;
    bool any_reg = false;
    float min_cu_d1 = 100.0f;
    float min_cu_d2 = 100.0f;
    #pragma unroll
    for (uint32_t l = 0u; l < 4u; ++l) {
        uint32_t li = l * plane + c;
        if (flags[li] & (1u << 10)) any_reg = true;
        GpuStaticDist cu = static_cu[li];
        float cmin = (cu.net1 == 0u) ? 100.0f : cu.d1;
        float cmax = (cu.net1 == 0u || cu.net2 == 0u) ? 100.0f : cu.d2;
        if (cmin < min_cu_d1) min_cu_d1 = cmin;
        if (cmax < min_cu_d2) min_cu_d2 = cmax;
    }

    float hvd = fminf(hv_dist_f[c], hv_dist_b[c]);
    float ed = edge_dist[c];
    float nd = npth_dist[c];
    GpuStaticDist pth = pth_hole[c];
    float pth_min = (pth.net1 == 0u) ? 100.0f : pth.d1;
    float pth_max = (pth.net1 == 0u || pth.net2 == 0u) ? 100.0f : pth.d2;

    const float EPS = 1e-5f;
    bool common_ok = !any_reg && hvd >= 0.645f + EPS && ed >= 0.535f + EPS && nd >= 0.483f + EPS;
    bool common_ill = any_reg || hvd < 0.645f - EPS || ed < 0.535f - EPS || nd < 0.483f - EPS;
    bool base_ok = common_ok && !spoke_forb;
    bool base_ill = common_ill || spoke_forb;

    const uint16_t DIG_V_FORB = (1u<<1)|(1u<<3)|(1u<<4)|(1u<<6);
    const uint16_t ANA_V_FORB = (1u<<1)|(1u<<3)|(1u<<6);
    const uint16_t V33D_V_FORB = (1u<<1)|(1u<<4)|(1u<<6);

    uint8_t out = 0u;
    bool dig_ok = base_ok && ((fl0 & DIG_V_FORB) == 0u);
    bool dig_ill = base_ill || ((fl0 & DIG_V_FORB) != 0u);
    if (dig_ok && pth_min >= 0.485f + EPS && min_cu_d1 >= 0.385f + EPS) out |= 0x01u;
    if (dig_ill || pth_max < 0.485f - EPS || pth_min < 0.385f - EPS || min_cu_d2 < 0.385f - EPS) out |= 0x02u;

    bool ana_ok = base_ok && ((fl0 & ANA_V_FORB) == 0u);
    bool ana_ill = base_ill || ((fl0 & ANA_V_FORB) != 0u);
    if (ana_ok && pth_min >= 0.485f + EPS && min_cu_d1 >= 0.385f + EPS) out |= 0x04u;
    if (ana_ill || pth_max < 0.485f - EPS || pth_min < 0.385f - EPS || min_cu_d2 < 0.385f - EPS) out |= 0x08u;

    bool v33_ok = common_ok && ((fl0 & V33D_V_FORB) == 0u);
    bool v33_ill = common_ill || ((fl0 & V33D_V_FORB) != 0u);
    if (v33_ok && pth_min >= 0.485f + EPS && min_cu_d1 >= 0.385f + EPS) out |= 0x10u;
    if (v33_ill || pth_max < 0.485f - EPS || pth_min < 0.385f - EPS || min_cu_d2 < 0.385f - EPS) out |= 0x20u;

    out_via[c] = out;
}


// ============================================================================
// Parallel Tempering GPU Auto-Placer + Pin-Swap Co-Optimizer (FP32)
// ============================================================================

#define PT_MAX_FP      256
#define PT_MAX_NETS    128
#define PT_MAX_EDGES   192
#define PT_MAX_SWAPS   64
#define PT_MAX_NETPINS 24
#define PT_THREADS     128

struct GpuPlacerParams {
    uint32_t n_fps;
    uint32_t n_mov;
    uint32_t n_nets;
    uint32_t n_static_pins;
    uint32_t n_doms;
    uint32_t n_swaps;
    uint32_t n_holes;
    uint32_t n_pre_segs;
    uint32_t n_barriers;
    uint32_t n_max_dist;
    uint32_t n_pads;
    uint32_t n_replicas;
    uint32_t steps_per_epoch;
    uint32_t epoch_id;
    uint32_t total_epochs;
    uint32_t grid_w;
    uint32_t grid_h;
    float grid_x0;
    float grid_y0;
    float grid_res;
    float courtyard_margin;
    float edge_margin;
    float hole_margin;
    float diff_clearance;
    uint32_t auto_ground_domain;
    uint32_t has_agnd_sdf;
    uint32_t seed_lo;
    uint32_t seed_hi;
    float cong_x0;
    float cong_y0;
    float cong_inv_dx;
    float cong_inv_dy;
    uint32_t soft_epochs;
    float ov_weight;
    float pseg_weight;
    float pseg_x0;
    float pseg_y0;
    float pseg_x1;
    float pseg_y1;
    uint32_t n_sym_pairs;
    uint32_t n_axial;
    uint32_t n_inline;
    uint32_t n_dyn_corridors;
    float edge_comfort_ic;
    float edge_comfort_passive;
    float edge_comfort_weight;
    float hole_comfort;
    float hole_comfort_weight;
    uint32_t n_crtyd_prims;
};

struct GpuPlacerCrtydPrim {
    float a, b, c, d;
    uint32_t kind; // 0 = Rect(x0,y0,x1,y1), 1 = Circle(cx,cy,r,0)
};

struct GpuPlacerFp {
    float cr_x0, cr_y0, cr_x1, cr_y1;
    float ib_x0, ib_y0, ib_x1, ib_y1;
    float reg_x0, reg_y0, reg_x1, reg_y1;
    float cos_r[4];
    float sin_r[4];
    float rail_min, rail_max, rail_fixed;
    int32_t rail_axis; // -1 none, 0 x, 1 y
    uint32_t pad_start;
    uint32_t pad_count;
    uint32_t compat_id;
    uint8_t side; // 0 = F, 3 = B
    uint8_t is_movable;
    uint8_t ground_dom; // 0 Neutral, 1 NeedsAgnd, 2 NeedsGnd
    uint8_t allowed_rot_mask;
    uint8_t has_inner_body;
    uint8_t has_region_box;
    uint8_t _p0;
    uint8_t _p1;
    int16_t adj_fp[4];
    float sym_axis_y;
    int32_t sym_partner;
    uint8_t sym_rot_map[4];
    uint32_t crtyd_start;
    uint32_t crtyd_count;
};

struct GpuPlacerPad {
    float lx;
    float ly;
    float radius;
    int32_t net_id;
    uint8_t is_npth;
    uint8_t is_fcu;
    uint8_t _p0;
    uint8_t _p1;
};

struct GpuPlacerNet {
    float weight;
    int32_t net_id;
    uint32_t static_start;
    uint32_t static_len;
    int32_t dom_id;
    int32_t swap_sym;
    uint8_t is_in2_rail;
    uint8_t _p0;
    uint8_t _p1;
    uint8_t _p2;
};

struct GpuPlacerPin {
    float lx;
    float ly;
    uint32_t fp_idx;
    uint8_t is_fcu;
    uint8_t has_inner_body;
    uint8_t _p0;
    uint8_t _p1;
};

struct GpuPlacerDomain {
    uint32_t slot_start;
    uint32_t slot_count;
    uint32_t net_start;
    uint32_t net_count;
};

struct GpuPlacerSwapSlot {
    float lx;
    float ly;
    uint32_t fp_idx;
    uint8_t is_fcu;
    uint8_t has_inner_body;
    uint8_t _p0;
    uint8_t _p1;
};

struct GpuPlacerHole {
    float ax, ay, bx, by, r;
    int32_t owner_fp;
};

struct GpuPlacerPreSeg {
    float ax, ay, bx, by, half_w;
    int32_t net_id;
};

struct GpuPlacerBarrier {
    float x0, y0, x1, y1, penalty;
    uint32_t n_exempt;
    int32_t exempt[10];
};

struct GpuPlacerMaxDist {
    uint32_t fp_a;
    uint32_t fp_b;
    float lx_a;
    float ly_a;
    float lx_b;
    float ly_b;
    float max_mm;
    float weight;
};

struct GpuPlacerSymPair {
    uint32_t fp_a;
    uint32_t fp_b;
    float axis_y;
    float weight;
    uint32_t is_2pin_a;
};

struct GpuPlacerAxial {
    uint32_t fp_passive;
    uint32_t fp_ic;
    float p_lx;
    float p_ly;
    float opp_lx;
    float opp_ly;
    float ic_lx;
    float ic_ly;
    float lnx;
    float lny;
    float max_range_mm;
    float weight;
    float max_along_mm;
};

struct GpuPlacerInline {
    uint32_t fp_res;
    uint32_t fp_src;
    uint32_t fp_dst;
    float weight;
    float src_lx;
    float src_ly;
    float dst_lx;
    float dst_ly;
};

struct GpuPlacerDynCorridor {
    uint32_t fp_mid;
    int32_t net_a;
    int32_t net_b;
    float sx;
    float sy;
    float tx;
    float ty;
    float half_clear;
    float weight;
};

__device__ __forceinline__ uint64_t pt_xorshift64(uint64_t* st) {
    uint64_t x = *st;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *st = x;
    return x;
}

__device__ __forceinline__ float pt_rand01(uint64_t* st) {
    return (float)(pt_xorshift64(st) >> 40) * (1.0f / 16777216.0f);
}

__device__ __forceinline__ uint32_t pt_rand_u(uint64_t* st, uint32_t n) {
    return (n <= 1u) ? 0u : (uint32_t)(pt_xorshift64(st) % (uint64_t)n);
}

__device__ __forceinline__ float pt_snap05(float v) {
    return roundf(v * 20.0f) * 0.05f;
}

__device__ __forceinline__ void pt_crtyd_bbox(
    const GpuPlacerFp& fp,
    float px,
    float py,
    uint8_t ri,
    float& out_x0,
    float& out_y0,
    float& out_x1,
    float& out_y1
) {
    float c = fp.cos_r[ri & 3u];
    float s = fp.sin_r[ri & 3u];
    float x[4], y[4];
    x[0] = px + fp.cr_x0 * c + fp.cr_y0 * s; y[0] = py - fp.cr_x0 * s + fp.cr_y0 * c;
    x[1] = px + fp.cr_x1 * c + fp.cr_y0 * s; y[1] = py - fp.cr_x1 * s + fp.cr_y0 * c;
    x[2] = px + fp.cr_x1 * c + fp.cr_y1 * s; y[2] = py - fp.cr_x1 * s + fp.cr_y1 * c;
    x[3] = px + fp.cr_x0 * c + fp.cr_y1 * s; y[3] = py - fp.cr_x0 * s + fp.cr_y1 * c;
    out_x0 = fminf(fminf(x[0], x[1]), fminf(x[2], x[3]));
    out_x1 = fmaxf(fmaxf(x[0], x[1]), fmaxf(x[2], x[3]));
    out_y0 = fminf(fminf(y[0], y[1]), fminf(y[2], y[3]));
    out_y1 = fmaxf(fmaxf(y[0], y[1]), fmaxf(y[2], y[3]));
}

__device__ __forceinline__ void pt_inner_bbox(
    const GpuPlacerFp& fp,
    float px,
    float py,
    uint8_t ri,
    float& out_x0,
    float& out_y0,
    float& out_x1,
    float& out_y1
) {
    float c = fp.cos_r[ri & 3u];
    float s = fp.sin_r[ri & 3u];
    float x[4], y[4];
    x[0] = px + fp.ib_x0 * c + fp.ib_y0 * s; y[0] = py - fp.ib_x0 * s + fp.ib_y0 * c;
    x[1] = px + fp.ib_x1 * c + fp.ib_y0 * s; y[1] = py - fp.ib_x1 * s + fp.ib_y0 * c;
    x[2] = px + fp.ib_x1 * c + fp.ib_y1 * s; y[2] = py - fp.ib_x1 * s + fp.ib_y1 * c;
    x[3] = px + fp.ib_x0 * c + fp.ib_y1 * s; y[3] = py - fp.ib_x0 * s + fp.ib_y1 * c;
    out_x0 = fminf(fminf(x[0], x[1]), fminf(x[2], x[3]));
    out_x1 = fmaxf(fmaxf(x[0], x[1]), fmaxf(x[2], x[3]));
    out_y0 = fminf(fminf(y[0], y[1]), fminf(y[2], y[3]));
    out_y1 = fmaxf(fmaxf(y[0], y[1]), fmaxf(y[2], y[3]));
}

__device__ __forceinline__ float pt_sample_sdf(
    const float* __restrict__ sdf,
    const GpuPlacerParams& pr,
    float x,
    float y
) {
    float fx = (x - pr.grid_x0) / pr.grid_res - 0.5f;
    float fy = (y - pr.grid_y0) / pr.grid_res - 0.5f;
    int ix = (int)floorf(fx);
    int iy = (int)floorf(fy);
    if (ix < 0 || iy < 0 || ix + 1 >= (int)pr.grid_w || iy + 1 >= (int)pr.grid_h) return -10.0f;
    float tx = fx - (float)ix;
    float ty = fy - (float)iy;
    uint32_t row0 = (uint32_t)iy * pr.grid_w + (uint32_t)ix;
    uint32_t row1 = row0 + pr.grid_w;
    float v00 = sdf[row0];
    float v10 = sdf[row0 + 1u];
    float v01 = sdf[row1];
    float v11 = sdf[row1 + 1u];
    return (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) + (v01 * (1.0f - tx) + v11 * tx) * ty;
}

__device__ __forceinline__ uint8_t pt_sample_keepout(
    const uint8_t* __restrict__ ko,
    const GpuPlacerParams& pr,
    float x,
    float y
) {
    int ix = (int)floorf((x - pr.grid_x0) / pr.grid_res);
    int iy = (int)floorf((y - pr.grid_y0) / pr.grid_res);
    if (ix < 0 || iy < 0 || ix >= (int)pr.grid_w || iy >= (int)pr.grid_h) return 0xFFu;
    return ko[(uint32_t)iy * pr.grid_w + (uint32_t)ix];
}

__device__ __forceinline__ float pt_seg_dist_f(float px, float py, float ax, float ay, float bx, float by) {
    float vx = bx - ax;
    float vy = by - ay;
    float d2 = vx * vx + vy * vy;
    if (d2 < 1e-10f) return hypotf(px - ax, py - ay);
    float t = fminf(1.0f, fmaxf(0.0f, ((px - ax) * vx + (py - ay) * vy) / d2));
    return hypotf(px - (ax + t * vx), py - (ay + t * vy));
}

__device__ __forceinline__ float pt_cross_o(float ox, float oy, float ax, float ay, float bx, float by) {
    return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox);
}

__device__ __forceinline__ bool pt_seg_cross_f(
    float ax, float ay, float bx, float by,
    float cx, float cy, float dx, float dy
) {
    float minax = fminf(ax, bx), maxax = fmaxf(ax, bx);
    float mincx = fminf(cx, dx), maxcx = fmaxf(cx, dx);
    if (maxax < mincx || maxcx < minax) return false;
    float minay = fminf(ay, by), maxay = fmaxf(ay, by);
    float mincy = fminf(cy, dy), maxcy = fmaxf(cy, dy);
    if (maxay < mincy || maxcy < minay) return false;
    float o1 = pt_cross_o(ax, ay, bx, by, cx, cy);
    float o2 = pt_cross_o(ax, ay, bx, by, dx, dy);
    float o3 = pt_cross_o(cx, cy, dx, dy, ax, ay);
    float o4 = pt_cross_o(cx, cy, dx, dy, bx, by);
    return ((o1 > 1e-6f && o2 < -1e-6f) || (o1 < -1e-6f && o2 > 1e-6f))
        && ((o3 > 1e-6f && o4 < -1e-6f) || (o3 < -1e-6f && o4 > 1e-6f));
}

__device__ __forceinline__ float pt_seg_seg_dist_f(
    float ax, float ay, float bx, float by,
    float cx, float cy, float dx, float dy
) {
    if (pt_seg_cross_f(ax, ay, bx, by, cx, cy, dx, dy)) return 0.0f;
    float d1 = pt_seg_dist_f(ax, ay, cx, cy, dx, dy);
    float d2 = pt_seg_dist_f(bx, by, cx, cy, dx, dy);
    float d3 = pt_seg_dist_f(cx, cy, ax, ay, bx, by);
    float d4 = pt_seg_dist_f(dx, dy, ax, ay, bx, by);
    return fminf(fminf(d1, d2), fminf(d3, d4));
}

__device__ __forceinline__ float pt_seg_rect_dist_f(
    float ax, float ay, float bx, float by,
    float x0, float y0, float x1, float y1
) {
    if ((ax >= x0 && ax <= x1 && ay >= y0 && ay <= y1) ||
        (bx >= x0 && bx <= x1 && by >= y0 && by <= y1)) {
        return 0.0f;
    }
    float d0 = pt_seg_seg_dist_f(ax, ay, bx, by, x0, y0, x1, y0);
    float d1 = pt_seg_seg_dist_f(ax, ay, bx, by, x1, y0, x1, y1);
    float d2 = pt_seg_seg_dist_f(ax, ay, bx, by, x1, y1, x0, y1);
    float d3 = pt_seg_seg_dist_f(ax, ay, bx, by, x0, y1, x0, y0);
    return fminf(fminf(d0, d1), fminf(d2, d3));
}

__device__ __forceinline__ void pt_prim_world(
    const GpuPlacerFp& fp,
    float px,
    float py,
    uint8_t ri,
    const GpuPlacerCrtydPrim& prm,
    float& out_a,
    float& out_b,
    float& out_c,
    float& out_d,
    uint32_t& out_kind
) {
    float cs = fp.cos_r[ri & 3u];
    float sn = fp.sin_r[ri & 3u];
    out_kind = prm.kind;
    if (prm.kind == 1u) {
        out_a = px + prm.a * cs + prm.b * sn;
        out_b = py - prm.a * sn + prm.b * cs;
        out_c = prm.c;
        out_d = 0.0f;
    } else {
        float x0 = px + prm.a * cs + prm.b * sn, y0 = py - prm.a * sn + prm.b * cs;
        float x1 = px + prm.c * cs + prm.b * sn, y1 = py - prm.c * sn + prm.b * cs;
        float x2 = px + prm.c * cs + prm.d * sn, y2 = py - prm.c * sn + prm.d * cs;
        float x3 = px + prm.a * cs + prm.d * sn, y3 = py - prm.a * sn + prm.d * cs;
        out_a = fminf(fminf(x0, x1), fminf(x2, x3));
        out_b = fminf(fminf(y0, y1), fminf(y2, y3));
        out_c = fmaxf(fmaxf(x0, x1), fmaxf(x2, x3));
        out_d = fmaxf(fmaxf(y0, y1), fmaxf(y2, y3));
    }
}

__device__ __forceinline__ bool pt_prim_pair_overlaps(
    uint32_t ka, float a0, float a1, float a2, float a3,
    uint32_t kb, float b0, float b1, float b2, float b3,
    float margin
) {
    if (ka == 0u && kb == 0u) {
        float hm = 0.5f * margin;
        return (a0 - hm <= b2 + hm) && (a2 + hm >= b0 - hm)
            && (a1 - hm <= b3 + hm) && (a3 + hm >= b1 - hm);
    }
    if (ka == 1u && kb == 1u) {
        float dx = a0 - b0;
        float dy = a1 - b1;
        float req = fmaxf(0.0f, a2 + b2 + margin);
        return dx * dx + dy * dy <= req * req;
    }
    float cx = (ka == 1u) ? a0 : b0;
    float cy = (ka == 1u) ? a1 : b1;
    float r  = (ka == 1u) ? a2 : b2;
    float rx0 = (ka == 0u) ? a0 : b0;
    float ry0 = (ka == 0u) ? a1 : b1;
    float rx1 = (ka == 0u) ? a2 : b2;
    float ry1 = (ka == 0u) ? a3 : b3;
    float qx = fminf(fmaxf(cx, rx0), rx1);
    float qy = fminf(fmaxf(cy, ry0), ry1);
    float dx = cx - qx;
    float dy = cy - qy;
    float req = fmaxf(0.0f, r + margin);
    return dx * dx + dy * dy <= req * req;
}

__device__ __forceinline__ void pt_prim_pair_soft(
    uint32_t ka, float a0, float a1, float a2, float a3,
    uint32_t kb, float b0, float b1, float b2, float b3,
    float margin,
    float& out_area,
    float& out_mmin
) {
    if (ka == 0u && kb == 0u) {
        float hm = 0.5f * margin;
        float ox = fminf(a2 + hm, b2 + hm) - fmaxf(a0 - hm, b0 - hm);
        float oy = fminf(a3 + hm, b3 + hm) - fmaxf(a1 - hm, b1 - hm);
        if (ox > 0.0f && oy > 0.0f) {
            out_area = ox * oy;
            out_mmin = fminf(ox, oy);
        } else {
            out_area = 0.0f;
            out_mmin = 0.0f;
        }
        return;
    }
    if (ka == 1u && kb == 1u) {
        float d = hypotf(a0 - b0, a1 - b1);
        float req = fmaxf(0.0f, a2 + b2 + margin);
        if (d < req) {
            float pen = req - d;
            float span = fmaxf(0.4f, 2.0f * fminf(a2, b2));
            out_area = pen * span;
            out_mmin = pen;
        } else {
            out_area = 0.0f;
            out_mmin = 0.0f;
        }
        return;
    }
    float cx = (ka == 1u) ? a0 : b0;
    float cy = (ka == 1u) ? a1 : b1;
    float r  = (ka == 1u) ? a2 : b2;
    float rx0 = (ka == 0u) ? a0 : b0;
    float ry0 = (ka == 0u) ? a1 : b1;
    float rx1 = (ka == 0u) ? a2 : b2;
    float ry1 = (ka == 0u) ? a3 : b3;
    float qx = fminf(fmaxf(cx, rx0), rx1);
    float qy = fminf(fmaxf(cy, ry0), ry1);
    float d2 = (cx - qx) * (cx - qx) + (cy - qy) * (cy - qy);
    float req = fmaxf(0.0f, r + margin);
    if (d2 < req * req) {
        float pen;
        if (d2 > 1e-12f) {
            pen = req - sqrtf(d2);
        } else {
            float min_in = fminf(fminf(cx - rx0, rx1 - cx), fminf(cy - ry0, ry1 - cy));
            pen = req + min_in;
        }
        float span = fmaxf(0.4f, fminf(2.0f * r, 0.5f * ((rx1 - rx0) + (ry1 - ry0))));
        out_area = pen * span;
        out_mmin = pen;
    } else {
        out_area = 0.0f;
        out_mmin = 0.0f;
    }
}

__device__ __forceinline__ bool pt_fp_pair_overlaps(
    const GpuPlacerFp& fa, float ax, float ay, uint8_t ra,
    const GpuPlacerFp& fb, float bx, float by, uint8_t rb,
    const GpuPlacerCrtydPrim* __restrict__ crtyd_prims,
    float margin
) {
    uint32_t ca = fa.crtyd_count;
    uint32_t cb = fb.crtyd_count;
    for (uint32_t ia = 0u; ia < ca; ++ia) {
        uint32_t ka;
        float a0, a1, a2, a3;
        pt_prim_world(fa, ax, ay, ra, crtyd_prims[fa.crtyd_start + ia], a0, a1, a2, a3, ka);
        for (uint32_t ib = 0u; ib < cb; ++ib) {
            uint32_t kb;
            float b0, b1, b2, b3;
            pt_prim_world(fb, bx, by, rb, crtyd_prims[fb.crtyd_start + ib], b0, b1, b2, b3, kb);
            if (pt_prim_pair_overlaps(ka, a0, a1, a2, a3, kb, b0, b1, b2, b3, margin)) {
                return true;
            }
        }
    }
    return false;
}

__device__ __forceinline__ float pt_fp_edge_sdf(
    const float* __restrict__ edge_sdf,
    const GpuPlacerParams& pr,
    const GpuPlacerFp& fp,
    const GpuPlacerCrtydPrim* __restrict__ crtyd_prims,
    float px,
    float py,
    uint8_t ri
) {
    float min_d = 1e9f;
    for (uint32_t i = 0u; i < fp.crtyd_count; ++i) {
        uint32_t kind;
        float a0, a1, a2, a3;
        pt_prim_world(fp, px, py, ri, crtyd_prims[fp.crtyd_start + i], a0, a1, a2, a3, kind);
        if (kind == 1u) {
            min_d = fminf(min_d, pt_sample_sdf(edge_sdf, pr, a0, a1) - a2);
        } else {
            min_d = fminf(min_d, pt_sample_sdf(edge_sdf, pr, a0, a1));
            min_d = fminf(min_d, pt_sample_sdf(edge_sdf, pr, a2, a1));
            min_d = fminf(min_d, pt_sample_sdf(edge_sdf, pr, a2, a3));
            min_d = fminf(min_d, pt_sample_sdf(edge_sdf, pr, a0, a3));
        }
    }
    return min_d;
}

__device__ __forceinline__ bool pt_fp_keepout_hit(
    const uint8_t* __restrict__ ko,
    const GpuPlacerParams& pr,
    const GpuPlacerFp& fp,
    const GpuPlacerCrtydPrim* __restrict__ crtyd_prims,
    float px,
    float py,
    uint8_t ri,
    uint8_t sbit
) {
    for (uint32_t i = 0u; i < fp.crtyd_count; ++i) {
        uint32_t kind;
        float a0, a1, a2, a3;
        pt_prim_world(fp, px, py, ri, crtyd_prims[fp.crtyd_start + i], a0, a1, a2, a3, kind);
        if (kind == 1u) {
            if ((pt_sample_keepout(ko, pr, a0, a1) & sbit) != 0u) return true;
            const float d7 = 0.70710678f * a2;
            if ((pt_sample_keepout(ko, pr, a0 + a2, a1) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0 - a2, a1) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0, a1 + a2) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0, a1 - a2) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0 + d7, a1 + d7) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0 - d7, a1 + d7) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0 + d7, a1 - d7) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0 - d7, a1 - d7) & sbit) != 0u) {
                return true;
            }
        } else {
            float mx = 0.5f * (a0 + a2), my = 0.5f * (a1 + a3);
            if ((pt_sample_keepout(ko, pr, mx, my) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0, a1) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a2, a1) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a2, a3) & sbit) != 0u ||
                (pt_sample_keepout(ko, pr, a0, a3) & sbit) != 0u) {
                return true;
            }
            if ((a2 - a0) > 1.2f || (a3 - a1) > 1.2f) {
                if ((pt_sample_keepout(ko, pr, mx, a1) & sbit) != 0u ||
                    (pt_sample_keepout(ko, pr, mx, a3) & sbit) != 0u ||
                    (pt_sample_keepout(ko, pr, a0, my) & sbit) != 0u ||
                    (pt_sample_keepout(ko, pr, a2, my) & sbit) != 0u) {
                    return true;
                }
            }
        }
    }
    return false;
}

__device__ __forceinline__ float pt_fp_hole_dist(
    const GpuPlacerHole& hl,
    const GpuPlacerFp& fp,
    const GpuPlacerCrtydPrim* __restrict__ crtyd_prims,
    float px,
    float py,
    uint8_t ri
) {
    float min_d = 1e9f;
    for (uint32_t i = 0u; i < fp.crtyd_count; ++i) {
        uint32_t kind;
        float a0, a1, a2, a3;
        pt_prim_world(fp, px, py, ri, crtyd_prims[fp.crtyd_start + i], a0, a1, a2, a3, kind);
        float d = (kind == 1u)
            ? fmaxf(0.0f, pt_seg_dist_f(a0, a1, hl.ax, hl.ay, hl.bx, hl.by) - a2)
            : pt_seg_rect_dist_f(hl.ax, hl.ay, hl.bx, hl.by, a0, a1, a2, a3);
        min_d = fminf(min_d, d);
    }
    return min_d;
}

__device__ __forceinline__ uint8_t pt_pick_allowed_rot(uint8_t mask, uint64_t* st) {
    uint8_t cand[4];
    uint32_t cnt = 0u;
    for (uint8_t k = 0u; k < 4u; ++k) {
        if ((mask & (1u << k)) != 0u) cand[cnt++] = k;
    }
    return (cnt == 0u) ? 0u : cand[pt_rand_u(st, cnt)];
}

extern "C" __global__ void __launch_bounds__(PT_THREADS) placer_pt_sa_epoch(
    const GpuPlacerParams pr,
    const GpuPlacerFp* __restrict__ fps,
    const uint32_t* __restrict__ mov_indices,
    const int32_t* __restrict__ mov_cluster_nb,
    const uint8_t* __restrict__ mov_cluster_cnt,
    const GpuPlacerPad* __restrict__ pads,
    const GpuPlacerCrtydPrim* __restrict__ crtyd_prims,
    const GpuPlacerNet* __restrict__ nets,
    const GpuPlacerPin* __restrict__ static_pins,
    const GpuPlacerDomain* __restrict__ doms,
    const GpuPlacerSwapSlot* __restrict__ swap_slots_meta,
    const uint64_t* __restrict__ swap_allowed_masks,
    const int32_t* __restrict__ swap_net_mov_fp,
    const GpuPlacerHole* __restrict__ holes,
    const GpuPlacerPreSeg* __restrict__ pre_segs,
    const GpuPlacerBarrier* __restrict__ barriers,
    const GpuPlacerMaxDist* __restrict__ max_dists,
    const GpuPlacerSymPair* __restrict__ sym_pairs,
    const GpuPlacerAxial* __restrict__ axial_rules,
    const GpuPlacerInline* __restrict__ inline_rules,
    const GpuPlacerDynCorridor* __restrict__ dyn_corridors,
    const float* __restrict__ edge_sdf,
    const float* __restrict__ agnd_sdf,
    const uint8_t* __restrict__ keepout_mask,
    float* __restrict__ rep_px,
    float* __restrict__ rep_py,
    uint8_t* __restrict__ rep_prot,
    int16_t* __restrict__ rep_swaps,
    float* __restrict__ rep_best_px,
    float* __restrict__ rep_best_py,
    uint8_t* __restrict__ rep_best_prot,
    int16_t* __restrict__ rep_best_swaps,
    float* __restrict__ rep_cur_cost,
    float* __restrict__ rep_best_cost,
    const float* __restrict__ rep_temps,
    uint64_t* __restrict__ rep_rng
) {
    uint32_t rid = blockIdx.x;
    if (rid >= pr.n_replicas) return;
    uint32_t tid = threadIdx.x;

    __shared__ float sh_px[PT_MAX_FP];
    __shared__ float sh_py[PT_MAX_FP];
    __shared__ uint8_t sh_prot[PT_MAX_FP];
    __shared__ int16_t sh_swaps[PT_MAX_SWAPS];

    __shared__ uint32_t sh_n_edges;
    __shared__ float sh_ex0[PT_MAX_EDGES], sh_ey0[PT_MAX_EDGES], sh_ex1[PT_MAX_EDGES], sh_ey1[PT_MAX_EDGES];
    __shared__ uint16_t sh_efa[PT_MAX_EDGES], sh_efb[PT_MAX_EDGES];
    __shared__ int32_t sh_enid[PT_MAX_EDGES];
    __shared__ uint8_t sh_eba[PT_MAX_EDGES], sh_ebb[PT_MAX_EDGES];
    __shared__ uint8_t sh_elay[PT_MAX_EDGES];
    __shared__ float sh_cong[256];

    __shared__ uint32_t sh_mv_cnt;
    __shared__ uint32_t sh_mv_fi[4];
    __shared__ float sh_old_x[4], sh_old_y[4];
    __shared__ uint8_t sh_old_r[4];
    __shared__ uint32_t sh_do_swap, sh_sw_dom, sh_sw_a, sh_sw_b;
    __shared__ uint8_t sh_skip_step;

    __shared__ float sh_cur_cost, sh_best_cost, sh_cur_ov;
    __shared__ float sh_red[PT_THREADS];
    __shared__ float sh_ov_red[PT_THREADS];
    __shared__ float sh_mbbx0[PT_MAX_FP], sh_mbby0[PT_MAX_FP], sh_mbbx1[PT_MAX_FP], sh_mbby1[PT_MAX_FP];

    // Load replica state into shared memory
    uint32_t fp_base = rid * PT_MAX_FP;
    for (uint32_t i = tid; i < pr.n_fps; i += PT_THREADS) {
        sh_px[i] = rep_px[fp_base + i];
        sh_py[i] = rep_py[fp_base + i];
        sh_prot[i] = rep_prot[fp_base + i];
    }
    uint32_t sw_base = rid * PT_MAX_SWAPS;
    if (tid < pr.n_swaps) {
        sh_swaps[tid] = rep_swaps[sw_base + tid];
    }
    uint64_t rng = 0ull;
    float temp = 1.0f;
    if (tid == 0u) {
        rng = rep_rng[rid];
        temp = fmaxf(0.01f, rep_temps[rid]);
        sh_cur_cost = rep_cur_cost[rid];
        sh_best_cost = rep_best_cost[rid];
        sh_cur_ov = 0.0f;
    }
    __syncthreads();

    uint32_t start_step = 0u;
    for (uint32_t step = start_step; step <= pr.steps_per_epoch; ++step) {
        bool is_init_eval = (step == 0u);
        if (tid == 0u) {
            sh_skip_step = 0u;
            sh_mv_cnt = 0u;
            sh_do_swap = 0u;
            if (!is_init_eval) {
                float global_frac = ((float)pr.epoch_id + (float)step / (float)pr.steps_per_epoch) / fmaxf(1.0f, (float)pr.total_epochs);
                float move_r = 4.5f * powf(0.15f / 4.5f, fminf(1.0f, global_frac * 0.85f));
                if (temp > 1.0f) move_r = fmaxf(move_r, fminf(5.5f, 1.2f * sqrtf(temp)));
                float roll = pt_rand01(&rng);

                if (pr.n_mov == 0u && pr.n_doms > 0u) {
                    sh_do_swap = 1u;
                } else if (pr.n_doms > 0u && roll >= 0.35f && roll < 0.52f) {
                    sh_do_swap = 1u;
                }

                if (sh_do_swap != 0u) {
                    uint32_t di = pt_rand_u(&rng, pr.n_doms);
                    GpuPlacerDomain dm = doms[di];
                    if (dm.slot_count >= 2u) {
                        uint32_t a = dm.slot_start + pt_rand_u(&rng, dm.slot_count);
                        uint32_t b = dm.slot_start + pt_rand_u(&rng, dm.slot_count);
                        if (a != b) {
                            int16_t sa = sh_swaps[a];
                            int16_t sb = sh_swaps[b];
                            uint32_t la = a - dm.slot_start;
                            uint32_t lb = b - dm.slot_start;
                            bool ok_a = (sa < 0) || (((swap_allowed_masks[dm.net_start + (uint32_t)sa] >> lb) & 1ull) != 0ull);
                            bool ok_b = (sb < 0) || (((swap_allowed_masks[dm.net_start + (uint32_t)sb] >> la) & 1ull) != 0ull);
                            if (ok_a && ok_b) {
                                sh_sw_dom = di;
                                sh_sw_a = a;
                                sh_sw_b = b;
                                sh_swaps[a] = sb;
                                sh_swaps[b] = sa;
                                if (pr.n_mov > 0u && pt_rand01(&rng) < 0.40f) {
                                    int32_t fa = (sa >= 0) ? swap_net_mov_fp[dm.net_start + (uint32_t)sa] : -1;
                                    int32_t fb = (sb >= 0) ? swap_net_mov_fp[dm.net_start + (uint32_t)sb] : -1;
                                    uint32_t fp_dom = swap_slots_meta[a].fp_idx;
                                    if (fa >= 0 && fb >= 0 && fa != fb &&
                                        fps[fa].is_movable && fps[fb].is_movable &&
                                        fps[fa].compat_id == fps[fb].compat_id &&
                                        fps[fa].rail_axis < 0 && fps[fb].rail_axis < 0) {
                                        sh_mv_cnt = 2u;
                                        sh_mv_fi[0] = (uint32_t)fa;
                                        sh_old_x[0] = sh_px[fa]; sh_old_y[0] = sh_py[fa]; sh_old_r[0] = sh_prot[fa];
                                        sh_mv_fi[1] = (uint32_t)fb;
                                        sh_old_x[1] = sh_px[fb]; sh_old_y[1] = sh_py[fb]; sh_old_r[1] = sh_prot[fb];
                                        sh_px[fa] = sh_old_x[1]; sh_py[fa] = sh_old_y[1];
                                        sh_px[fb] = sh_old_x[0]; sh_py[fb] = sh_old_y[0];
                                        sh_prot[fa] = pt_pick_allowed_rot(fps[fa].allowed_rot_mask, &rng);
                                        sh_prot[fb] = pt_pick_allowed_rot(fps[fb].allowed_rot_mask, &rng);
                                    } else if (fps[fp_dom].is_movable && fps[fp_dom].rail_axis < 0) {
                                        float dx = (pt_rand01(&rng) < 0.5f) ? 0.0f : pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * 0.45f);
                                        float dy = (pt_rand01(&rng) < 0.5f) ? 0.0f : pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * 0.45f);
                                        sh_mv_cnt = 1u;
                                        sh_mv_fi[0] = fp_dom;
                                        sh_old_x[0] = sh_px[fp_dom]; sh_old_y[0] = sh_py[fp_dom]; sh_old_r[0] = sh_prot[fp_dom];
                                        sh_px[fp_dom] += dx;
                                        sh_py[fp_dom] += dy;
                                        sh_prot[fp_dom] = pt_pick_allowed_rot(fps[fp_dom].allowed_rot_mask, &rng);
                                    } else {
                                        int32_t f_one = (fa >= 0 && fps[fa].is_movable && fps[fa].rail_axis < 0) ? fa
                                            : ((fb >= 0 && fps[fb].is_movable && fps[fb].rail_axis < 0) ? fb : -1);
                                        if (f_one >= 0) {
                                            float step_lim = fminf(2.0f, move_r);
                                            float dx = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * step_lim);
                                            float dy = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * step_lim);
                                            sh_mv_cnt = 1u;
                                            sh_mv_fi[0] = (uint32_t)f_one;
                                            sh_old_x[0] = sh_px[f_one]; sh_old_y[0] = sh_py[f_one]; sh_old_r[0] = sh_prot[f_one];
                                            sh_px[f_one] += dx;
                                            sh_py[f_one] += dy;
                                            if (pt_rand01(&rng) < 0.5f) {
                                                sh_prot[f_one] = pt_pick_allowed_rot(fps[f_one].allowed_rot_mask, &rng);
                                            }
                                        }
                                    }
                                }
                            } else {
                                sh_skip_step = 1u;
                            }
                        } else {
                            sh_skip_step = 1u;
                        }
                    } else {
                        sh_skip_step = 1u;
                    }
                } else if (pr.n_mov > 0u) {
                    if (roll < 0.35f) {
                        uint32_t mi = pt_rand_u(&rng, pr.n_mov);
                        uint32_t fi = mov_indices[mi];
                        const GpuPlacerFp& fp = fps[fi];
                        float dx = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * move_r);
                        float dy = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * move_r);
                        if (fabsf(dx) < 1e-4f && fabsf(dy) < 1e-4f) {
                            sh_skip_step = 1u;
                        } else {
                            float nx = sh_px[fi] + dx;
                            float ny = sh_py[fi] + dy;
                            if (fp.rail_axis == 0) {
                                nx = fminf(fp.rail_max, fmaxf(fp.rail_min, nx));
                                ny = fp.rail_fixed;
                            } else if (fp.rail_axis == 1) {
                                nx = fp.rail_fixed;
                                ny = fminf(fp.rail_max, fmaxf(fp.rail_min, ny));
                            }
                            sh_mv_cnt = 1u;
                            sh_mv_fi[0] = fi;
                            sh_old_x[0] = sh_px[fi]; sh_old_y[0] = sh_py[fi]; sh_old_r[0] = sh_prot[fi];
                            sh_px[fi] = nx; sh_py[fi] = ny;
                            if (fp.sym_partner >= 0 && pt_rand01(&rng) < 0.50f) {
                                uint32_t pj = (uint32_t)fp.sym_partner;
                                if (pj != fi && fps[pj].is_movable && fps[pj].rail_axis < 0) {
                                    sh_mv_cnt = 2u;
                                    sh_mv_fi[1] = pj;
                                    sh_old_x[1] = sh_px[pj]; sh_old_y[1] = sh_py[pj]; sh_old_r[1] = sh_prot[pj];
                                    sh_px[pj] = nx;
                                    sh_py[pj] = 2.0f * fp.sym_axis_y - ny;
                                    sh_prot[pj] = fp.sym_rot_map[sh_prot[fi] & 3u];
                                }
                            }
                        }
                    } else if (roll < 0.70f) {
                        uint32_t mi = pt_rand_u(&rng, pr.n_mov);
                        uint32_t fi = mov_indices[mi];
                        const GpuPlacerFp& fp = fps[fi];
                        uint8_t cur_r = sh_prot[fi];
                        uint8_t nr = pt_pick_allowed_rot(fp.allowed_rot_mask, &rng);
                        bool soft_macro = (pr.epoch_id < pr.soft_epochs) && (fp.pad_count >= 3u);
                        if (soft_macro && (fp.allowed_rot_mask & (fp.allowed_rot_mask - 1u)) != 0u && pt_rand01(&rng) < 0.75f) {
                            for (int at = 0; at < 4 && nr == cur_r; ++at) {
                                nr = pt_pick_allowed_rot(fp.allowed_rot_mask, &rng);
                            }
                        }
                        float n_lim = soft_macro ? fminf(2.5f, move_r) : 0.45f;
                        float dx = (pt_rand01(&rng) < 0.5f) ? 0.0f : pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * n_lim);
                        float dy = (pt_rand01(&rng) < 0.5f) ? 0.0f : pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * n_lim);
                        float nx = sh_px[fi] + dx;
                        float ny = sh_py[fi] + dy;
                        if (fp.rail_axis == 0) {
                            nx = fminf(fp.rail_max, fmaxf(fp.rail_min, nx));
                            ny = fp.rail_fixed;
                        } else if (fp.rail_axis == 1) {
                            nx = fp.rail_fixed;
                            ny = fminf(fp.rail_max, fmaxf(fp.rail_min, ny));
                        }
                        if (nr == sh_prot[fi] && fabsf(nx - sh_px[fi]) < 1e-4f && fabsf(ny - sh_py[fi]) < 1e-4f) {
                            sh_skip_step = 1u;
                        } else {
                            sh_mv_cnt = 1u;
                            sh_mv_fi[0] = fi;
                            sh_old_x[0] = sh_px[fi]; sh_old_y[0] = sh_py[fi]; sh_old_r[0] = sh_prot[fi];
                            sh_px[fi] = nx; sh_py[fi] = ny; sh_prot[fi] = nr;
                            if (fp.sym_partner >= 0 && pt_rand01(&rng) < 0.50f) {
                                uint32_t pj = (uint32_t)fp.sym_partner;
                                if (pj != fi && fps[pj].is_movable && fps[pj].rail_axis < 0) {
                                    sh_mv_cnt = 2u;
                                    sh_mv_fi[1] = pj;
                                    sh_old_x[1] = sh_px[pj]; sh_old_y[1] = sh_py[pj]; sh_old_r[1] = sh_prot[pj];
                                    sh_px[pj] = nx;
                                    sh_py[pj] = 2.0f * fp.sym_axis_y - ny;
                                    sh_prot[pj] = fp.sym_rot_map[nr & 3u];
                                }
                            }
                        }
                    } else if (roll < 0.82f && pr.n_mov >= 2u) {
                        uint32_t ma = pt_rand_u(&rng, pr.n_mov);
                        uint32_t mb = pt_rand_u(&rng, pr.n_mov);
                        uint32_t ia = mov_indices[ma];
                        uint32_t ib = mov_indices[mb];
                        if (ia != ib && fps[ia].compat_id == fps[ib].compat_id && fps[ia].rail_axis < 0 && fps[ib].rail_axis < 0) {
                            sh_mv_cnt = 2u;
                            sh_mv_fi[0] = ia; sh_old_x[0] = sh_px[ia]; sh_old_y[0] = sh_py[ia]; sh_old_r[0] = sh_prot[ia];
                            sh_mv_fi[1] = ib; sh_old_x[1] = sh_px[ib]; sh_old_y[1] = sh_py[ib]; sh_old_r[1] = sh_prot[ib];
                            sh_px[ia] = sh_old_x[1]; sh_py[ia] = sh_old_y[1];
                            sh_px[ib] = sh_old_x[0]; sh_py[ib] = sh_old_y[0];
                            sh_prot[ia] = pt_pick_allowed_rot(fps[ia].allowed_rot_mask, &rng);
                            sh_prot[ib] = pt_pick_allowed_rot(fps[ib].allowed_rot_mask, &rng);
                        } else {
                            sh_skip_step = 1u;
                        }
                    } else if (roll < 0.90f) {
                        uint32_t mi = pt_rand_u(&rng, pr.n_mov);
                        uint32_t fi = mov_indices[mi];
                        float cl_r = fminf(2.0f, fmaxf(0.4f, move_r));
                        float dx = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * cl_r);
                        float dy = pt_snap05((pt_rand01(&rng) * 2.0f - 1.0f) * cl_r);
                        if (fps[fi].rail_axis >= 0 || (fabsf(dx) < 1e-4f && fabsf(dy) < 1e-4f)) {
                            sh_skip_step = 1u;
                        } else {
                            uint32_t cnt = 1u;
                            sh_mv_fi[0] = fi;
                            const uint8_t side0 = fps[fi].side;
                            for (int k = 0; k < 4 && cnt < 4u; ++k) {
                                int32_t nfi = (int32_t)fps[fi].adj_fp[k];
                                if (nfi >= 0
                                    && fps[nfi].is_movable
                                    && fps[nfi].side == side0
                                    && fps[nfi].rail_axis < 0
                                    && hypotf(sh_px[nfi] - sh_px[fi], sh_py[nfi] - sh_py[fi]) <= 6.5f) {
                                    sh_mv_fi[cnt++] = (uint32_t)nfi;
                                }
                            }
                            if (cnt == 1u) {
                                uint8_t nc = mov_cluster_cnt[mi];
                                for (uint8_t k = 0u; k < nc && cnt < 4u; ++k) {
                                    int32_t nfi = mov_cluster_nb[mi * 4u + k];
                                    if (nfi >= 0
                                        && fps[nfi].side == side0
                                        && fps[nfi].rail_axis < 0
                                        && hypotf(sh_px[nfi] - sh_px[fi], sh_py[nfi] - sh_py[fi]) <= 6.5f) {
                                        sh_mv_fi[cnt++] = (uint32_t)nfi;
                                    }
                                }
                            }
                            sh_mv_cnt = cnt;
                            for (uint32_t k = 0u; k < cnt; ++k) {
                                uint32_t idx = sh_mv_fi[k];
                                sh_old_x[k] = sh_px[idx]; sh_old_y[k] = sh_py[idx]; sh_old_r[k] = sh_prot[idx];
                                sh_px[idx] += dx;
                                sh_py[idx] += dy;
                            }
                        }
                    } else {
                        uint32_t mi = pt_rand_u(&rng, pr.n_mov);
                        uint32_t fi = mov_indices[mi];
                        const GpuPlacerFp& fp = fps[fi];
                        if (fp.rail_axis >= 0) {
                            sh_skip_step = 1u;
                        } else {
                            float nx = 0.0f, ny = 0.0f;
                            bool used_centroid = false;
                            if (pt_rand01(&rng) < 0.60f) {
                                float sum_x = 0.0f, sum_y = 0.0f, sum_w = 0.0f;
                                for (uint32_t ni = 0u; ni < pr.n_nets; ++ni) {
                                    const GpuPlacerNet& net = nets[ni];
                                    bool touches_fi = false;
                                    for (uint32_t k = 0u; k < net.static_len; ++k) {
                                        if (static_pins[net.static_start + k].fp_idx == fi) {
                                            touches_fi = true;
                                            break;
                                        }
                                    }
                                    if (!touches_fi && net.dom_id >= 0) {
                                        GpuPlacerDomain dm = doms[net.dom_id];
                                        for (uint32_t s = dm.slot_start; s < dm.slot_start + dm.slot_count; ++s) {
                                            if (sh_swaps[s] == (int16_t)net.swap_sym && swap_slots_meta[s].fp_idx == fi) {
                                                touches_fi = true;
                                                break;
                                            }
                                        }
                                    }
                                    if (!touches_fi) continue;
                                    for (uint32_t k = 0u; k < net.static_len; ++k) {
                                        uint32_t fj = static_pins[net.static_start + k].fp_idx;
                                        if (fj != fi) {
                                            sum_x += net.weight * sh_px[fj];
                                            sum_y += net.weight * sh_py[fj];
                                            sum_w += net.weight;
                                        }
                                    }
                                    if (net.dom_id >= 0) {
                                        GpuPlacerDomain dm = doms[net.dom_id];
                                        for (uint32_t s = dm.slot_start; s < dm.slot_start + dm.slot_count; ++s) {
                                            if (sh_swaps[s] == (int16_t)net.swap_sym) {
                                                uint32_t fj = swap_slots_meta[s].fp_idx;
                                                if (fj != fi) {
                                                    sum_x += net.weight * sh_px[fj];
                                                    sum_y += net.weight * sh_py[fj];
                                                    sum_w += net.weight;
                                                }
                                            }
                                        }
                                    }
                                }
                                if (sum_w > 0.0f) {
                                    float cx = sum_x / sum_w;
                                    float cy = sum_y / sum_w;
                                    nx = pt_snap05(fminf(fp.reg_x1, fmaxf(fp.reg_x0, cx + (pt_rand01(&rng) * 2.0f - 1.0f) * 3.5f)));
                                    ny = pt_snap05(fminf(fp.reg_y1, fmaxf(fp.reg_y0, cy + (pt_rand01(&rng) * 2.0f - 1.0f) * 3.5f)));
                                    used_centroid = true;
                                }
                            }
                            if (!used_centroid) {
                                nx = pt_snap05(fp.reg_x0 + pt_rand01(&rng) * (fp.reg_x1 - fp.reg_x0));
                                ny = pt_snap05(fp.reg_y0 + pt_rand01(&rng) * (fp.reg_y1 - fp.reg_y0));
                            }
                            float dx = nx - sh_px[fi];
                            float dy = ny - sh_py[fi];
                            uint32_t cnt = 1u;
                            sh_mv_fi[0] = fi;
                            sh_old_x[0] = sh_px[fi]; sh_old_y[0] = sh_py[fi]; sh_old_r[0] = sh_prot[fi];
                            sh_px[fi] = nx; sh_py[fi] = ny;
                            sh_prot[fi] = pt_pick_allowed_rot(fp.allowed_rot_mask, &rng);
                            if (pt_rand01(&rng) < 0.40f) {
                                const uint8_t side0 = fp.side;
                                for (int k = 0; k < 4 && cnt < 3u; ++k) {
                                    int32_t nfi = (int32_t)fp.adj_fp[k];
                                    if (nfi >= 0
                                        && fps[nfi].is_movable
                                        && fps[nfi].side == side0
                                        && fps[nfi].rail_axis < 0
                                        && hypotf(sh_px[nfi] - sh_old_x[0], sh_py[nfi] - sh_old_y[0]) <= 6.5f) {
                                        sh_mv_fi[cnt] = (uint32_t)nfi;
                                        sh_old_x[cnt] = sh_px[nfi]; sh_old_y[cnt] = sh_py[nfi]; sh_old_r[cnt] = sh_prot[nfi];
                                        sh_px[nfi] += dx;
                                        sh_py[nfi] += dy;
                                        ++cnt;
                                    }
                                }
                            } else {
                                float nx0, ny0, nx1, ny1;
                                pt_crtyd_bbox(fp, nx, ny, sh_prot[fi], nx0, ny0, nx1, ny1);
                                float em = pr.courtyard_margin;
                                float ex0 = nx0 - em, ey0 = ny0 - em, ex1 = nx1 + em, ey1 = ny1 + em;
                                bool abort_disp = false;
                                for (uint32_t m = 0u; m < pr.n_mov; ++m) {
                                    uint32_t fj = mov_indices[m];
                                    if (fj == fi || fps[fj].side != fp.side) continue;
                                    float jx0, jy0, jx1, jy1;
                                    pt_crtyd_bbox(fps[fj], sh_px[fj], sh_py[fj], sh_prot[fj], jx0, jy0, jx1, jy1);
                                    if (ex0 < jx1 && ex1 > jx0 && ey0 < jy1 && ey1 > jy0 &&
                                        pt_fp_pair_overlaps(fp, nx, ny, sh_prot[fi], fps[fj], sh_px[fj], sh_py[fj], sh_prot[fj], crtyd_prims, em)) {
                                        if (fps[fj].rail_axis >= 0 || cnt >= 3u) {
                                            abort_disp = true;
                                            break;
                                        }
                                        sh_mv_fi[cnt] = fj;
                                        sh_old_x[cnt] = sh_px[fj];
                                        sh_old_y[cnt] = sh_py[fj];
                                        sh_old_r[cnt] = sh_prot[fj];
                                        ++cnt;
                                    }
                                }
                                if (!abort_disp) {
                                    if (cnt == 2u) {
                                        uint32_t fj = sh_mv_fi[1];
                                        sh_px[fj] = sh_old_x[0];
                                        sh_py[fj] = sh_old_y[0];
                                        sh_prot[fj] = pt_pick_allowed_rot(fps[fj].allowed_rot_mask, &rng);
                                    } else if (cnt == 3u) {
                                        bool wide_x = (nx1 - nx0) >= (ny1 - ny0);
                                        uint32_t fa = sh_mv_fi[1];
                                        uint32_t fb = sh_mv_fi[2];
                                        float ox = wide_x ? 0.65f : 0.0f;
                                        float oy = wide_x ? 0.0f : 0.65f;
                                        sh_px[fa] = pt_snap05(sh_old_x[0] - ox);
                                        sh_py[fa] = pt_snap05(sh_old_y[0] - oy);
                                        sh_prot[fa] = pt_pick_allowed_rot(fps[fa].allowed_rot_mask, &rng);
                                        sh_px[fb] = pt_snap05(sh_old_x[0] + ox);
                                        sh_py[fb] = pt_snap05(sh_old_y[0] + oy);
                                        sh_prot[fb] = pt_pick_allowed_rot(fps[fb].allowed_rot_mask, &rng);
                                    }
                                }
                            }
                            sh_mv_cnt = cnt;
                        }
                    }
                }
            }
        }
        __syncthreads();
        uint8_t skip_step = sh_skip_step;
        __syncthreads();

        if (skip_step != 0u) {
            continue;
        }

        bool local_bad = false;
        if (!is_init_eval && sh_mv_cnt > 0u) {
            for (uint32_t k = 0u; k < sh_mv_cnt; ++k) {
                uint32_t fi = sh_mv_fi[k];
                const GpuPlacerFp& fp = fps[fi];
                float px = sh_px[fi];
                float py = sh_py[fi];
                uint8_t ri = sh_prot[fi];
                float bx0, by0, bx1, by1;
                pt_crtyd_bbox(fp, px, py, ri, bx0, by0, bx1, by1);

                if (tid == 0u) {
                    if (fp.rail_axis < 0) {
                        if (fp.has_region_box) {
                            if (px < fp.reg_x0 || px > fp.reg_x1 || py < fp.reg_y0 || py > fp.reg_y1 ||
                                bx0 < fp.reg_x0 - 0.6f || bx1 > fp.reg_x1 + 0.6f ||
                                by0 < fp.reg_y0 - 0.6f || by1 > fp.reg_y1 + 0.6f) {
                                local_bad = true;
                            }
                        } else {
                            if (bx0 < fp.reg_x0 || bx1 > fp.reg_x1 || by0 < fp.reg_y0 || by1 > fp.reg_y1) {
                                local_bad = true;
                            }
                        }
                        if (pr.edge_margin > 0.0f && !local_bad) {
                            float req = pr.edge_margin + 0.02f;
                            if (pt_fp_edge_sdf(edge_sdf, pr, fp, crtyd_prims, px, py, ri) < req) {
                                local_bad = true;
                            }
                        }
                    }
                    if (!local_bad) {
                        uint8_t sbit = (fp.side == 3u) ? 2u : 1u;
                        if (pt_fp_keepout_hit(keepout_mask, pr, fp, crtyd_prims, px, py, ri, sbit)) {
                            local_bad = true;
                        }
                    }
                    if (!local_bad && pr.auto_ground_domain && pr.has_agnd_sdf && fp.ground_dom != 0u) {
                        float cs = fp.cos_r[ri & 3u];
                        float sn = fp.sin_r[ri & 3u];
                        for (uint32_t pi = 0u; pi < fp.pad_count && !local_bad; ++pi) {
                            const GpuPlacerPad& gp = pads[fp.pad_start + pi];
                            if (gp.is_npth) continue;
                            float wpx = px + gp.lx * cs + gp.ly * sn;
                            float wpy = py - gp.lx * sn + gp.ly * cs;
                            float sd = pt_sample_sdf(agnd_sdf, pr, wpx, wpy);
                            if (fp.ground_dom == 1u && sd < 0.27f) local_bad = true;
                            if (fp.ground_dom == 2u && sd > -0.22f) local_bad = true;
                        }
                    }
                }
                float ebx0 = bx0 - pr.courtyard_margin * 0.5f;
                float eby0 = by0 - pr.courtyard_margin * 0.5f;
                float ebx1 = bx1 + pr.courtyard_margin * 0.5f;
                float eby1 = by1 + pr.courtyard_margin * 0.5f;
                for (uint32_t j = tid; j < pr.n_fps && !local_bad; j += PT_THREADS) {
                    if (j == fi || fps[j].is_movable || fps[j].side != fp.side) continue;
                    float obx0, oby0, obx1, oby1;
                    pt_crtyd_bbox(fps[j], sh_px[j], sh_py[j], sh_prot[j], obx0, oby0, obx1, oby1);
                    float hm = pr.courtyard_margin * 0.5f;
                    if (ebx0 <= obx1 + hm && ebx1 >= obx0 - hm && eby0 <= oby1 + hm && eby1 >= oby0 - hm &&
                        pt_fp_pair_overlaps(fp, px, py, ri, fps[j], sh_px[j], sh_py[j], sh_prot[j], crtyd_prims, pr.courtyard_margin)) {
                        local_bad = true;
                    }
                }

                for (uint32_t h = tid; h < pr.n_holes && !local_bad; h += PT_THREADS) {
                    const GpuPlacerHole& hl = holes[h];
                    if (hl.owner_fp == (int32_t)fi) continue;
                    float r_tot = hl.r + pr.hole_margin;
                    float hx0 = fminf(hl.ax, hl.bx) - r_tot;
                    float hy0 = fminf(hl.ay, hl.by) - r_tot;
                    float hx1 = fmaxf(hl.ax, hl.bx) + r_tot;
                    float hy1 = fmaxf(hl.ay, hl.by) + r_tot;
                    if (hx1 < bx0 || hx0 > bx1 || hy1 < by0 || hy0 > by1) continue;
                    if (pt_fp_hole_dist(hl, fp, crtyd_prims, px, py, ri) < r_tot) {
                        local_bad = true;
                        break;
                    }
                }
            }
        }
        unsigned any_bad = __syncthreads_or(local_bad ? 1u : 0u);

        if (any_bad != 0u) {
            if (tid == 0u) {
                for (uint32_t k = 0u; k < sh_mv_cnt; ++k) {
                    uint32_t idx = sh_mv_fi[k];
                    sh_px[idx] = sh_old_x[k];
                    sh_py[idx] = sh_old_y[k];
                    sh_prot[idx] = sh_old_r[k];
                }
                if (sh_do_swap != 0u) {
                    int16_t tmp = sh_swaps[sh_sw_a];
                    sh_swaps[sh_sw_a] = sh_swaps[sh_sw_b];
                    sh_swaps[sh_sw_b] = tmp;
                }
            }
            __syncthreads();
            continue;
        }

        if (tid == 0u) sh_n_edges = 0u;
        __syncthreads();

        float my_wmst = 0.0f;
        if (tid < pr.n_nets) {
            const GpuPlacerNet& net = nets[tid];
            float wx[PT_MAX_NETPINS], wy[PT_MAX_NETPINS];
            uint16_t wfp[PT_MAX_NETPINS];
            uint8_t wfcu[PT_MAX_NETPINS], wbody[PT_MAX_NETPINS];
            uint32_t np = 0u;

            for (uint32_t k = 0u; k < net.static_len && np < PT_MAX_NETPINS; ++k) {
                const GpuPlacerPin& sp = static_pins[net.static_start + k];
                uint32_t fi = sp.fp_idx;
                uint8_t ri = sh_prot[fi] & 3u;
                float cs = fps[fi].cos_r[ri];
                float sn = fps[fi].sin_r[ri];
                wx[np] = sh_px[fi] + sp.lx * cs + sp.ly * sn;
                wy[np] = sh_py[fi] - sp.lx * sn + sp.ly * cs;
                wfp[np] = (uint16_t)fi;
                wfcu[np] = sp.is_fcu;
                wbody[np] = sp.has_inner_body;
                ++np;
            }
            if (net.dom_id >= 0) {
                GpuPlacerDomain dm = doms[net.dom_id];
                for (uint32_t s = dm.slot_start; s < dm.slot_start + dm.slot_count && np < PT_MAX_NETPINS; ++s) {
                    if (sh_swaps[s] == (int16_t)net.swap_sym) {
                        const GpuPlacerSwapSlot& sl = swap_slots_meta[s];
                        uint32_t fi = sl.fp_idx;
                        uint8_t ri = sh_prot[fi] & 3u;
                        float cs = fps[fi].cos_r[ri];
                        float sn = fps[fi].sin_r[ri];
                        wx[np] = sh_px[fi] + sl.lx * cs + sl.ly * sn;
                        wy[np] = sh_py[fi] - sl.lx * sn + sl.ly * cs;
                        wfp[np] = (uint16_t)fi;
                        wfcu[np] = sl.is_fcu;
                        wbody[np] = sl.has_inner_body;
                        ++np;
                    }
                }
            }

            if (np >= 2u) {
                float min_d[PT_MAX_NETPINS];
                uint8_t parent[PT_MAX_NETPINS];
                uint32_t vis = 1u;
                min_d[0] = 0.0f;
                parent[0] = 0u;
                for (uint32_t k = 1u; k < np; ++k) {
                    min_d[k] = hypotf(wx[0] - wx[k], wy[0] - wy[k]);
                    parent[k] = 0u;
                }
                float net_len = 0.0f;
                for (uint32_t it = 1u; it < np; ++it) {
                    uint32_t best_u = 255u;
                    float best_d = 1e20f;
                    for (uint32_t k = 1u; k < np; ++k) {
                        if (((vis >> k) & 1u) == 0u && min_d[k] < best_d) {
                            best_d = min_d[k];
                            best_u = k;
                        }
                    }
                    if (best_u >= np) break;
                    vis |= (1u << best_u);
                    uint32_t pu = parent[best_u];
                    uint16_t fa = wfp[pu], fb = wfp[best_u];
                    if (fa != fb) {
                        net_len += best_d;
                        if (((wfcu[pu] && wfcu[best_u]) || (!wfcu[pu] && !wfcu[best_u])) && !net.is_in2_rail && best_d > 0.05f) {
                            uint32_t eidx = atomicAdd(&sh_n_edges, 1u);
                            if (eidx < PT_MAX_EDGES) {
                                sh_ex0[eidx] = wx[pu]; sh_ey0[eidx] = wy[pu];
                                sh_ex1[eidx] = wx[best_u]; sh_ey1[eidx] = wy[best_u];
                                sh_efa[eidx] = fa; sh_efb[eidx] = fb;
                                sh_enid[eidx] = net.net_id;
                                sh_eba[eidx] = wbody[pu]; sh_ebb[eidx] = wbody[best_u];
                                sh_elay[eidx] = wfcu[pu] ? 0u : 1u;
                            }
                        }
                    }
                    for (uint32_t k = 1u; k < np; ++k) {
                        if (((vis >> k) & 1u) == 0u) {
                            float d = hypotf(wx[best_u] - wx[k], wy[best_u] - wy[k]);
                            if (d < min_d[k]) {
                                min_d[k] = d;
                                parent[k] = (uint8_t)best_u;
                            }
                        }
                    }
                }
                my_wmst = net.weight * net_len;
            }
        }
        __syncthreads();

        uint32_t ne = (sh_n_edges < PT_MAX_EDGES) ? sh_n_edges : PT_MAX_EDGES;
        float my_pen = my_wmst;

        sh_cong[tid] = 0.0f;
        sh_cong[tid + PT_THREADS] = 0.0f;
        __syncthreads();
        if (pr.cong_inv_dx > 0.0f && pr.cong_inv_dy > 0.0f) {
            for (uint32_t i = tid; i < ne; i += PT_THREADS) {
                float ax = sh_ex0[i], ay = sh_ey0[i], bx = sh_ex1[i], by = sh_ey1[i];
                for (uint32_t s = 0u; s < 5u; ++s) {
                    float t = 0.25f * (float)s;
                    float x = ax + (bx - ax) * t;
                    float y = ay + (by - ay) * t;
                    int ix = (int)floorf((x - pr.cong_x0) * pr.cong_inv_dx);
                    int iy = (int)floorf((y - pr.cong_y0) * pr.cong_inv_dy);
                    ix = ix < 0 ? 0 : (ix > 31 ? 31 : ix);
                    iy = iy < 0 ? 0 : (iy > 7 ? 7 : iy);
                    atomicAdd(&sh_cong[(uint32_t)iy * 32u + (uint32_t)ix], 0.45f);
                }
            }
            for (uint32_t k = tid; k < pr.n_mov; k += PT_THREADS) {
                uint32_t fi = mov_indices[k];
                int ix = (int)floorf((sh_px[fi] - pr.cong_x0) * pr.cong_inv_dx);
                int iy = (int)floorf((sh_py[fi] - pr.cong_y0) * pr.cong_inv_dy);
                ix = ix < 0 ? 0 : (ix > 31 ? 31 : ix);
                iy = iy < 0 ? 0 : (iy > 7 ? 7 : iy);
                float pad_w = 0.30f + 0.16f * (float)(fps[fi].pad_count < 8u ? fps[fi].pad_count : 8u);
                atomicAdd(&sh_cong[(uint32_t)iy * 32u + (uint32_t)ix], pad_w);
            }
        }
        __syncthreads();
        if (pr.cong_inv_dx > 0.0f && pr.cong_inv_dy > 0.0f) {
            uint32_t b0 = tid;
            float ex0 = sh_cong[b0] - 3.5f;
            if (ex0 > 0.0f) my_pen += 1.8f * ex0 * ex0;
            uint32_t b1 = tid + PT_THREADS;
            float ex1 = sh_cong[b1] - 3.5f;
            if (ex1 > 0.0f) my_pen += 1.8f * ex1 * ex1;
        }

        for (uint32_t i = tid; i < ne; i += PT_THREADS) {
            float ax = sh_ex0[i], ay = sh_ey0[i], bx = sh_ex1[i], by = sh_ey1[i];
            int32_t nid_a = sh_enid[i];
            uint8_t lay_a = sh_elay[i];

            for (uint32_t j = i + 1u; j < ne; ++j) {
                if (sh_enid[j] == nid_a || sh_elay[j] != lay_a) continue;
                float cx = sh_ex0[j], cy = sh_ey0[j], dx = sh_ex1[j], dy = sh_ey1[j];
                if ((fabsf(ax - cx) + fabsf(ay - cy) < 0.04f) ||
                    (fabsf(ax - dx) + fabsf(ay - dy) < 0.04f) ||
                    (fabsf(bx - cx) + fabsf(by - cy) < 0.04f) ||
                    (fabsf(bx - dx) + fabsf(by - dy) < 0.04f)) continue;
                if (pt_seg_cross_f(ax, ay, bx, by, cx, cy, dx, dy)) {
                    my_pen += (lay_a == 0u) ? 8.5f : 4.5f;
                }
            }

            if (lay_a == 0u) {
                for (uint32_t fs = 0u; fs < pr.n_pre_segs; ++fs) {
                    if (pre_segs[fs].net_id == nid_a) continue;
                    if (pt_seg_cross_f(ax, ay, bx, by, pre_segs[fs].ax, pre_segs[fs].ay, pre_segs[fs].bx, pre_segs[fs].by)) {
                        my_pen += 18.0f;
                    }
                }

                float min_ex = fminf(ax, bx), max_ex = fmaxf(ax, bx);
                float min_ey = fminf(ay, by), max_ey = fmaxf(ay, by);
                for (uint32_t bi = 0u; bi < pr.n_barriers; ++bi) {
                    const GpuPlacerBarrier& br = barriers[bi];
                    if (max_ex < br.x0 || min_ex > br.x1 || max_ey < br.y0 || min_ey > br.y1) continue;
                    bool ex_hit = false;
                    for (uint32_t e = 0u; e < br.n_exempt; ++e) {
                        if (br.exempt[e] == nid_a) { ex_hit = true; break; }
                    }
                    if (ex_hit) continue;
                    bool bhit = (ax >= br.x0 && ax <= br.x1 && ay >= br.y0 && ay <= br.y1) ||
                                (bx >= br.x0 && bx <= br.x1 && by >= br.y0 && by <= br.y1) ||
                                pt_seg_cross_f(ax, ay, bx, by, br.x0, br.y0, br.x1, br.y0) ||
                                pt_seg_cross_f(ax, ay, bx, by, br.x1, br.y0, br.x1, br.y1) ||
                                pt_seg_cross_f(ax, ay, bx, by, br.x1, br.y1, br.x0, br.y1) ||
                                pt_seg_cross_f(ax, ay, bx, by, br.x0, br.y1, br.x0, br.y0);
                    if (bhit) my_pen += br.penalty;
                }
            }

            uint16_t fa = sh_efa[i], fb = sh_efb[i];
            if (fps[fa].is_movable && sh_eba[i]) {
                float ix0, iy0, ix1, iy1;
                pt_inner_bbox(fps[fa], sh_px[fa], sh_py[fa], sh_prot[fa], ix0, iy0, ix1, iy1);
                if (!(ax >= ix0 && ax <= ix1 && ay >= iy0 && ay <= iy1)) {
                    if (pt_seg_cross_f(ax, ay, bx, by, ix0, iy0, ix1, iy0) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix1, iy0, ix1, iy1) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix1, iy1, ix0, iy1) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix0, iy1, ix0, iy0)) {
                        my_pen += 3.0f;
                    }
                }
            }
            if (fps[fb].is_movable && sh_ebb[i]) {
                float ix0, iy0, ix1, iy1;
                pt_inner_bbox(fps[fb], sh_px[fb], sh_py[fb], sh_prot[fb], ix0, iy0, ix1, iy1);
                if (!(bx >= ix0 && bx <= ix1 && by >= iy0 && by <= iy1)) {
                    if (pt_seg_cross_f(ax, ay, bx, by, ix0, iy0, ix1, iy0) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix1, iy0, ix1, iy1) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix1, iy1, ix0, iy1) ||
                        pt_seg_cross_f(ax, ay, bx, by, ix0, iy1, ix0, iy0)) {
                        my_pen += 3.0f;
                    }
                }
            }
        }

        for (uint32_t mi = tid; mi < pr.n_max_dist; mi += PT_THREADS) {
            const GpuPlacerMaxDist& md = max_dists[mi];
            uint8_t ra = sh_prot[md.fp_a] & 3u;
            float csa = fps[md.fp_a].cos_r[ra];
            float sna = fps[md.fp_a].sin_r[ra];
            float ax = sh_px[md.fp_a] + md.lx_a * csa + md.ly_a * sna;
            float ay = sh_py[md.fp_a] - md.lx_a * sna + md.ly_a * csa;
            uint8_t rb = sh_prot[md.fp_b] & 3u;
            float csb = fps[md.fp_b].cos_r[rb];
            float snb = fps[md.fp_b].sin_r[rb];
            float bx = sh_px[md.fp_b] + md.lx_b * csb + md.ly_b * snb;
            float by = sh_py[md.fp_b] - md.lx_b * snb + md.ly_b * csb;
            float d = hypotf(ax - bx, ay - by);
            if (d > md.max_mm) {
                float ex = d - md.max_mm;
                my_pen += md.weight * (ex * ex + 0.35f * ex);
            }
        }

        for (uint32_t si = tid; si < pr.n_sym_pairs; si += PT_THREADS) {
            const GpuPlacerSymPair& sp = sym_pairs[si];
            float dx = fabsf(sh_px[sp.fp_a] - sh_px[sp.fp_b]);
            float dy_asym = fabsf((sh_py[sp.fp_a] - sp.axis_y) + (sh_py[sp.fp_b] - sp.axis_y));
            float dx_c = fminf(1.5f, dx);
            float dy_c = fminf(1.5f, dy_asym);
            uint8_t ra = sh_prot[sp.fp_a] & 3u;
            uint8_t rb = sh_prot[sp.fp_b] & 3u;
            float ca = fps[sp.fp_a].cos_r[ra], sa = fps[sp.fp_a].sin_r[ra];
            float cb = fps[sp.fp_b].cos_r[rb], sb = fps[sp.fp_b].sin_r[rb];
            bool rot_bad = (sp.is_2pin_a != 0u)
                ? (fabsf(ca * sb - sa * cb) > 0.1f)
                : ((ca * cb - sa * sb) < 0.9f);
            my_pen += sp.weight * (dx_c * dx_c + dy_c * dy_c + 0.45f * (dx + dy_asym) + (rot_bad ? 0.35f : 0.0f));
        }

        for (uint32_t ai = tid; ai < pr.n_axial; ai += PT_THREADS) {
            const GpuPlacerAxial& ax = axial_rules[ai];
            uint8_t rp = sh_prot[ax.fp_passive] & 3u;
            float csp = fps[ax.fp_passive].cos_r[rp], snp = fps[ax.fp_passive].sin_r[rp];
            float px = sh_px[ax.fp_passive] + ax.p_lx * csp + ax.p_ly * snp;
            float py = sh_py[ax.fp_passive] - ax.p_lx * snp + ax.p_ly * csp;
            float ox = sh_px[ax.fp_passive] + ax.opp_lx * csp + ax.opp_ly * snp;
            float oy = sh_py[ax.fp_passive] - ax.opp_lx * snp + ax.opp_ly * csp;
            uint8_t ri = sh_prot[ax.fp_ic] & 3u;
            float csi = fps[ax.fp_ic].cos_r[ri], sni = fps[ax.fp_ic].sin_r[ri];
            float qx = sh_px[ax.fp_ic] + ax.ic_lx * csi + ax.ic_ly * sni;
            float qy = sh_py[ax.fp_ic] - ax.ic_lx * sni + ax.ic_ly * csi;
            float vx = px - qx;
            float vy = py - qy;
            float d2 = vx * vx + vy * vy;
            if (d2 <= ax.max_range_mm * ax.max_range_mm) {
                float wnx = ax.lnx * csi + ax.lny * sni;
                float wny = -ax.lnx * sni + ax.lny * csi;
                float along = vx * wnx + vy * wny;
                float perp = fabsf(-vx * wny + vy * wnx);
                float pc = fminf(1.5f, perp);
                my_pen += ax.weight * (pc * pc + 0.30f * perp);
                if (along < 0.3f) {
                    float b = fminf(1.5f, 0.3f - along);
                    my_pen += ax.weight * b * b;
                }
                if (ax.max_along_mm > 0.0f && along > ax.max_along_mm) {
                    float ov = fminf(2.5f, along - ax.max_along_mm);
                    my_pen += ax.weight * (1.25f * ov * ov + 1.80f * ov);
                }
                float d_p = sqrtf(d2);
                float d_opp = hypotf(ox - qx, oy - qy);
                if (d_opp + 0.05f < d_p && perp >= 0.35f) {
                    my_pen += 0.6f * ax.weight;
                }
            }
        }

        for (uint32_t ii = tid; ii < pr.n_inline; ii += PT_THREADS) {
            const GpuPlacerInline& inl = inline_rules[ii];
            uint8_t rs = sh_prot[inl.fp_src] & 3u;
            float css = fps[inl.fp_src].cos_r[rs], sns = fps[inl.fp_src].sin_r[rs];
            float sx = sh_px[inl.fp_src] + inl.src_lx * css + inl.src_ly * sns;
            float sy = sh_py[inl.fp_src] - inl.src_lx * sns + inl.src_ly * css;
            uint8_t rd = sh_prot[inl.fp_dst] & 3u;
            float csd = fps[inl.fp_dst].cos_r[rd], snd = fps[inl.fp_dst].sin_r[rd];
            float dx = sh_px[inl.fp_dst] + inl.dst_lx * csd + inl.dst_ly * snd;
            float dy = sh_py[inl.fp_dst] - inl.dst_lx * snd + inl.dst_ly * csd;
            float rx = sh_px[inl.fp_res], ry = sh_py[inl.fp_res];
            float detour = fmaxf(0.0f, hypotf(rx - sx, ry - sy) + hypotf(rx - dx, ry - dy) - hypotf(dx - sx, dy - sy));
            float dc = fminf(2.0f, detour);
            my_pen += inl.weight * (0.65f * detour + 0.10f * dc * dc);
        }

        for (uint32_t ci = tid; ci < pr.n_dyn_corridors; ci += PT_THREADS) {
            const GpuPlacerDynCorridor& dc = dyn_corridors[ci];
            float mx = sh_px[dc.fp_mid], my = sh_py[dc.fp_mid];
            float det = fmaxf(0.0f, hypotf(mx - dc.sx, my - dc.sy) + hypotf(mx - dc.tx, my - dc.ty) - hypotf(dc.tx - dc.sx, dc.ty - dc.sy));
            my_pen += 3.5f * det;
        }

        float hm_ov = pr.courtyard_margin * 0.5f + 0.015f;
        for (uint32_t mi = tid; mi < pr.n_mov; mi += PT_THREADS) {
            uint32_t fi = mov_indices[mi];
            float bx0, by0, bx1, by1;
            pt_crtyd_bbox(fps[fi], sh_px[fi], sh_py[fi], sh_prot[fi], bx0, by0, bx1, by1);
            sh_mbbx0[mi] = bx0 - hm_ov;
            sh_mbby0[mi] = by0 - hm_ov;
            sh_mbbx1[mi] = bx1 + hm_ov;
            sh_mbby1[mi] = by1 + hm_ov;
        }
        __syncthreads();

        float my_ov_pen = 0.0f;
        float my_ov_raw = 0.0f;
        for (uint32_t mi = tid; mi < pr.n_mov; mi += PT_THREADS) {
            uint32_t fi = mov_indices[mi];
            const GpuPlacerFp& fp = fps[fi];
            float bx0 = sh_mbbx0[mi];
            float by0 = sh_mbby0[mi];
            float bx1 = sh_mbbx1[mi];
            float by1 = sh_mbby1[mi];
            float cbx0 = bx0 + hm_ov;
            float cby0 = by0 + hm_ov;
            float cbx1 = bx1 - hm_ov;
            float cby1 = by1 - hm_ov;
            if (fp.rail_axis < 0) {
                float req_edge = (fp.pad_count >= 3u) ? pr.edge_comfort_ic : pr.edge_comfort_passive;
                if (req_edge > 0.0f) {
                    float dm = pt_fp_edge_sdf(edge_sdf, pr, fp, crtyd_prims, sh_px[fi], sh_py[fi], sh_prot[fi]);
                    if (dm < req_edge) {
                        float ex = req_edge - dm;
                        my_pen += pr.edge_comfort_weight * (ex * ex + 0.35f * ex);
                    }
                }
                if (pr.hole_comfort > 0.0f) {
                    for (uint32_t h = 0u; h < pr.n_holes; ++h) {
                        const GpuPlacerHole& hl = holes[h];
                        if (hl.r < 0.75f) break;
                        if (hl.owner_fp == (int32_t)fi) continue;
                        float req_h = hl.r + pr.hole_comfort;
                        float hx0 = fminf(hl.ax, hl.bx) - req_h;
                        float hy0 = fminf(hl.ay, hl.by) - req_h;
                        float hx1 = fmaxf(hl.ax, hl.bx) + req_h;
                        float hy1 = fmaxf(hl.ay, hl.by) + req_h;
                        if (hx1 < cbx0 || hx0 > cbx1 || hy1 < cby0 || hy0 > cby1) continue;
                        float dh = pt_fp_hole_dist(hl, fp, crtyd_prims, sh_px[fi], sh_py[fi], sh_prot[fi]);
                        if (dh < req_h) {
                            float ex = req_h - dh;
                            my_pen += pr.hole_comfort_weight * (ex * ex + 0.35f * ex);
                        }
                    }
                }
            }
            for (uint32_t mj = mi + 1u; mj < pr.n_mov; ++mj) {
                uint32_t fj = mov_indices[mj];
                if (fps[fj].side != fp.side) continue;
                float ox = fminf(bx1, sh_mbbx1[mj]) - fmaxf(bx0, sh_mbbx0[mj]);
                float oy = fminf(by1, sh_mbby1[mj]) - fmaxf(by0, sh_mbby0[mj]);
                bool need_ov = (ox > 0.0f && oy > 0.0f);
                bool need_halo = false;
                const float halo = 0.42f;
                if (fp.pad_count >= 4u || fps[fj].pad_count >= 4u) {
                    float hox = fminf(bx1 + halo, sh_mbbx1[mj]) - fmaxf(bx0 - halo, sh_mbbx0[mj]);
                    float hoy = fminf(by1 + halo, sh_mbby1[mj]) - fmaxf(by0 - halo, sh_mbby0[mj]);
                    need_halo = (hox > 0.0f && hoy > 0.0f);
                }
                if (need_ov || need_halo) {
                    const GpuPlacerFp& fpj = fps[fj];
                    float px_i = sh_px[fi], py_i = sh_py[fi];
                    uint8_t ri = sh_prot[fi];
                    float px_j = sh_px[fj], py_j = sh_py[fj];
                    uint8_t rj = sh_prot[fj];
                    float ov_margin = pr.courtyard_margin + 0.03f;
                    float halo_margin = ov_margin + halo;
                    for (uint32_t ia = 0u; ia < fp.crtyd_count; ++ia) {
                        uint32_t ka;
                        float a0, a1, a2, a3;
                        pt_prim_world(fp, px_i, py_i, ri, crtyd_prims[fp.crtyd_start + ia], a0, a1, a2, a3, ka);
                        for (uint32_t ib = 0u; ib < fpj.crtyd_count; ++ib) {
                            uint32_t kb;
                            float b0, b1, b2, b3;
                            pt_prim_world(fpj, px_j, py_j, rj, crtyd_prims[fpj.crtyd_start + ib], b0, b1, b2, b3, kb);
                            if (need_ov) {
                                float area, mmin;
                                pt_prim_pair_soft(ka, a0, a1, a2, a3, kb, b0, b1, b2, b3, ov_margin, area, mmin);
                                if (area > 0.0f) {
                                    my_ov_pen += pr.ov_weight * (area + 0.25f * mmin);
                                    my_ov_raw += area + 0.10f * mmin;
                                }
                            }
                            if (need_halo) {
                                float harea, hmmin;
                                pt_prim_pair_soft(ka, a0, a1, a2, a3, kb, b0, b1, b2, b3, halo_margin, harea, hmmin);
                                if (harea > 0.0f) {
                                    my_pen += 2.2f * harea;
                                }
                            }
                        }
                    }
                }
            }
            bool in_pseg = (pr.n_pre_segs > 0u &&
                            bx1 >= pr.pseg_x0 && bx0 <= pr.pseg_x1 &&
                            by1 >= pr.pseg_y0 && by0 <= pr.pseg_y1);
            bool in_dyn = false;
            if (fp.side == 0u && pr.n_dyn_corridors > 0u) {
                for (uint32_t ci = 0u; ci < pr.n_dyn_corridors; ++ci) {
                    const GpuPlacerDynCorridor& dc = dyn_corridors[ci];
                    if (fi == dc.fp_mid) continue;
                    float mx = sh_px[dc.fp_mid], my = sh_py[dc.fp_mid];
                    float pad_m = dc.half_clear + 2.5f;
                    float dx0 = fminf(fminf(dc.sx, dc.tx), mx) - pad_m;
                    float dx1 = fmaxf(fmaxf(dc.sx, dc.tx), mx) + pad_m;
                    float dy0 = fminf(fminf(dc.sy, dc.ty), my) - pad_m;
                    float dy1 = fmaxf(fmaxf(dc.sy, dc.ty), my) + pad_m;
                    if (bx1 >= dx0 && bx0 <= dx1 && by1 >= dy0 && by0 <= dy1) {
                        in_dyn = true;
                        break;
                    }
                }
            }
            if (fp.side == 0u && (in_pseg || in_dyn)) {
                float px = sh_px[fi];
                float py = sh_py[fi];
                uint8_t ri = sh_prot[fi] & 3u;
                float cs = fp.cos_r[ri];
                float sn = fp.sin_r[ri];
                for (uint32_t pi = 0u; pi < fp.pad_count; ++pi) {
                    const GpuPlacerPad& gp = pads[fp.pad_start + pi];
                    if (gp.is_npth || !gp.is_fcu) continue;
                    float wpx = px + gp.lx * cs + gp.ly * sn;
                    float wpy = py - gp.lx * sn + gp.ly * cs;
                    if (in_pseg) {
                        for (uint32_t si = 0u; si < pr.n_pre_segs; ++si) {
                            const GpuPlacerPreSeg& sg = pre_segs[si];
                            if (sg.net_id == gp.net_id) continue;
                            float req = gp.radius + sg.half_w + pr.diff_clearance;
                            float d = pt_seg_dist_f(wpx, wpy, sg.ax, sg.ay, sg.bx, sg.by);
                            if (d < req) {
                                float pen = req - d;
                                my_ov_pen += pr.pseg_weight * (pen + 0.20f);
                                my_ov_raw += pen + 0.05f;
                            }
                        }
                    }
                    if (in_dyn) {
                        for (uint32_t ci = 0u; ci < pr.n_dyn_corridors; ++ci) {
                            const GpuPlacerDynCorridor& dc = dyn_corridors[ci];
                            if (fi == dc.fp_mid || gp.net_id == dc.net_a || gp.net_id == dc.net_b) continue;
                            float mx = sh_px[dc.fp_mid], my = sh_py[dc.fp_mid];
                            float d = fminf(
                                pt_seg_dist_f(wpx, wpy, dc.sx, dc.sy, mx, my),
                                pt_seg_dist_f(wpx, wpy, mx, my, dc.tx, dc.ty)
                            );
                            float req = gp.radius + dc.half_clear;
                            if (d < req) {
                                float ex = req - d;
                                my_pen += dc.weight * (ex + 0.2f) * (ex + 0.2f);
                            }
                        }
                    }
                }
            }
        }
        my_pen += my_ov_pen;

        sh_red[tid] = my_pen;
        sh_ov_red[tid] = my_ov_raw;
        __syncthreads();

        for (uint32_t s = PT_THREADS >> 1; s > 0u; s >>= 1) {
            if (tid < s) {
                sh_red[tid] += sh_red[tid + s];
                sh_ov_red[tid] += sh_ov_red[tid + s];
            }
            __syncthreads();
        }

        if (tid == 0u) {
            float new_cost = sh_red[0];
            float new_ov = sh_ov_red[0];
            if (is_init_eval) {
                sh_cur_cost = new_cost;
                sh_cur_ov = new_ov;
                if (new_ov <= 1e-4f && new_cost < sh_best_cost) {
                    sh_best_cost = new_cost;
                    for (uint32_t k = 0u; k < pr.n_mov; ++k) {
                        uint32_t fi = mov_indices[k];
                        rep_best_px[fp_base + fi] = sh_px[fi];
                        rep_best_py[fp_base + fi] = sh_py[fi];
                        rep_best_prot[fp_base + fi] = sh_prot[fi];
                    }
                    for (uint32_t k = 0u; k < pr.n_swaps; ++k) {
                        rep_best_swaps[sw_base + k] = sh_swaps[k];
                    }
                }
            } else {
                bool hard_reject = false;
                if (pr.epoch_id >= pr.soft_epochs) {
                    if ((sh_cur_ov <= 1e-4f && new_ov > 1e-4f) ||
                        (sh_cur_ov > 1e-4f && new_ov > sh_cur_ov + 1e-5f)) {
                        hard_reject = true;
                    }
                }
                float dc = new_cost - sh_cur_cost;
                if (!hard_reject && (dc <= 0.0f || pt_rand01(&rng) < expf(-dc / temp))) {
                    sh_cur_cost = new_cost;
                    sh_cur_ov = new_ov;
                    if (new_ov <= 1e-4f && new_cost < sh_best_cost) {
                        sh_best_cost = new_cost;
                        for (uint32_t k = 0u; k < pr.n_mov; ++k) {
                            uint32_t fi = mov_indices[k];
                            rep_best_px[fp_base + fi] = sh_px[fi];
                            rep_best_py[fp_base + fi] = sh_py[fi];
                            rep_best_prot[fp_base + fi] = sh_prot[fi];
                        }
                        for (uint32_t k = 0u; k < pr.n_swaps; ++k) {
                            rep_best_swaps[sw_base + k] = sh_swaps[k];
                        }
                    }
                } else {
                    for (uint32_t k = 0u; k < sh_mv_cnt; ++k) {
                        uint32_t idx = sh_mv_fi[k];
                        sh_px[idx] = sh_old_x[k];
                        sh_py[idx] = sh_old_y[k];
                        sh_prot[idx] = sh_old_r[k];
                    }
                    if (sh_do_swap != 0u) {
                        int16_t tmp = sh_swaps[sh_sw_a];
                        sh_swaps[sh_sw_a] = sh_swaps[sh_sw_b];
                        sh_swaps[sh_sw_b] = tmp;
                    }
                }
            }
        }
        __syncthreads();
    }

    bool need_fallback_best = (pr.epoch_id + 1u == pr.total_epochs && sh_best_cost >= 1e29f);
    __syncthreads();
    if (need_fallback_best) {
        for (uint32_t k = tid; k < pr.n_mov; k += PT_THREADS) {
            uint32_t fi = mov_indices[k];
            rep_best_px[fp_base + fi] = sh_px[fi];
            rep_best_py[fp_base + fi] = sh_py[fi];
            rep_best_prot[fp_base + fi] = sh_prot[fi];
        }
        if (tid < pr.n_swaps) {
            rep_best_swaps[sw_base + tid] = sh_swaps[tid];
        }
        if (tid == 0u) {
            sh_best_cost = sh_cur_cost + 1e5f * sh_cur_ov;
        }
        __syncthreads();
    }

    for (uint32_t i = tid; i < pr.n_fps; i += PT_THREADS) {
        rep_px[fp_base + i] = sh_px[i];
        rep_py[fp_base + i] = sh_py[i];
        rep_prot[fp_base + i] = sh_prot[i];
    }
    if (tid < pr.n_swaps) {
        rep_swaps[sw_base + tid] = sh_swaps[tid];
    }
    if (tid == 0u) {
        rep_cur_cost[rid] = sh_cur_cost;
        rep_best_cost[rid] = sh_best_cost;
        rep_rng[rid] = rng;
    }
}
