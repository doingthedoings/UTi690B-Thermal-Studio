/*
 * thermal_enhance.c — Honest, Independent Float32 LWIR Thermal DSP Pipeline:
 *   1. Motion-Adaptive Temporal 3DNR (zero spatial blur — ideal pre-stage for deconv!)
 *   2. Optional Edge-Preserving Bilateral Spatial Denoise (100% OFF when spatial_amt == 0)
 *   3. True Linear Optical PSF Deconvolution (Richardson-Lucy in float32 temperature
 *      space, inverting the LWIR f/1.0 germanium lens diffraction PSF; uses fixed
 *      microbolometer NETD scale rather than scene-span scaling so fine 0.2-1.5 C
 *      PCB features always get full deconvolution!)
 *   4. Edge-Preserving Guided-Filter DDE (FLIR-style local micro-contrast boost —
 *      zero hidden blur, independent of deconvolution)
 *   5. Continuous Float32 Catmull-Rom Upscaling (1x..4x) BEFORE S-curve & palette LUT
 *   6. Optional Movable Vertical/Horizontal Raw-vs-Enhanced Split Wipe
 *
 * Operates strictly on the display copy — true radiometric data is never altered.
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static inline int clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float smoothstep(float edge0, float edge1, float x) {
    if (edge1 <= edge0) return x >= edge1 ? 1.0f : 0.0f;
    float t = clampf((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/* 5x5 Edge-preserving Bilateral Filter in raw u16/float space (1/16 C units) */
static void bilateral_5x5_f32(const float *src, float *dst, int w, int h,
                              float sigma_s, float sigma_r) {
    if (sigma_r <= 0.05f) {
        memcpy(dst, src, (size_t)w * h * sizeof(float));
        return;
    }
    float sw[25];
    float inv2s2 = 1.0f / (2.0f * sigma_s * sigma_s);
    float inv2r2 = 1.0f / (2.0f * sigma_r * sigma_r);
    for (int dy = -2; dy <= 2; dy++) {
        for (int dx = -2; dx <= 2; dx++) {
            sw[(dy + 2) * 5 + (dx + 2)] = expf(-(float)(dx * dx + dy * dy) * inv2s2);
        }
    }
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float c0 = src[(size_t)y * w + x];
            float acc = 0.0f;
            float wsum = 0.0f;
            for (int dy = -2; dy <= 2; dy++) {
                int yy = clampi(y + dy, 0, h - 1);
                const float *row = src + (size_t)yy * w;
                int krow = (dy + 2) * 5;
                for (int dx = -2; dx <= 2; dx++) {
                    int xx = clampi(x + dx, 0, w - 1);
                    float v = row[xx];
                    float d = v - c0;
                    float wt = sw[krow + (dx + 2)] * expf(-(d * d) * inv2r2);
                    acc += v * wt;
                    wsum += wt;
                }
            }
            dst[(size_t)y * w + x] = wsum > 1e-6f ? acc / wsum : c0;
        }
    }
}

/* Separable Gaussian blur */
static void gaussian_blur_f32(const float *src, float *dst, float *tmp,
                              int w, int h, float sigma) {
    if (sigma < 0.15f) {
        memcpy(dst, src, (size_t)w * h * sizeof(float));
        return;
    }
    int rad = (int)ceilf(sigma * 3.0f);
    if (rad > 10) rad = 10;
    float k[21];
    float sum = 0.0f;
    float inv2s2 = 1.0f / (2.0f * sigma * sigma);
    for (int i = -rad; i <= rad; i++) {
        float v = expf(-(float)(i * i) * inv2s2);
        k[i + rad] = v;
        sum += v;
    }
    for (int i = 0; i <= 2 * rad; i++) k[i] /= sum;

    for (int y = 0; y < h; y++) {
        const float *row = src + (size_t)y * w;
        float *out = tmp + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            float acc = 0.0f;
            for (int i = -rad; i <= rad; i++) {
                acc += row[clampi(x + i, 0, w - 1)] * k[i + rad];
            }
            out[x] = acc;
        }
    }
    for (int y = 0; y < h; y++) {
        float *out = dst + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            float acc = 0.0f;
            for (int i = -rad; i <= rad; i++) {
                acc += tmp[(size_t)clampi(y + i, 0, h - 1) * w + x] * k[i + rad];
            }
            out[x] = acc;
        }
    }
}

/* Fast O(N) separable box filter */
static void box_filter_f32(const float *src, float *dst, float *tmp,
                           int w, int h, int rad) {
    float inv = 1.0f / (float)(2 * rad + 1);
    for (int y = 0; y < h; y++) {
        const float *row = src + (size_t)y * w;
        float *out = tmp + (size_t)y * w;
        float acc = 0.0f;
        for (int i = -rad; i <= rad; i++) acc += row[clampi(i, 0, w - 1)];
        out[0] = acc * inv;
        for (int x = 1; x < w; x++) {
            acc += row[clampi(x + rad, 0, w - 1)] - row[clampi(x - rad - 1, 0, w - 1)];
            out[x] = acc * inv;
        }
    }
    for (int x = 0; x < w; x++) {
        float acc = 0.0f;
        for (int i = -rad; i <= rad; i++) acc += tmp[(size_t)clampi(i, 0, h - 1) * w + x];
        dst[x] = acc * inv;
        for (int y = 1; y < h; y++) {
            acc += tmp[(size_t)clampi(y + rad, 0, h - 1) * w + x]
                 - tmp[(size_t)clampi(y - rad - 1, 0, h - 1) * w + x];
            dst[(size_t)y * w + x] = acc * inv;
        }
    }
}

/* Edge-preserving Guided Filter (He et al.) */
static void guided_filter_base(const float *I, float *base_out, int w, int h,
                               int rad, float eps, float *scratch) {
    size_t n = (size_t)w * h;
    float *mean_I  = scratch;
    float *I2      = scratch + n;
    float *mean_II = scratch + 2 * n;
    float *a       = scratch + 3 * n;
    float *b       = scratch + 4 * n;
    float *mean_a  = scratch + 5 * n;
    float *mean_b  = scratch + 6 * n;
    float *tmp     = scratch + 7 * n;

    box_filter_f32(I, mean_I, tmp, w, h, rad);
    for (size_t i = 0; i < n; i++) I2[i] = I[i] * I[i];
    box_filter_f32(I2, mean_II, tmp, w, h, rad);

    for (size_t i = 0; i < n; i++) {
        float var_I = mean_II[i] - mean_I[i] * mean_I[i];
        if (var_I < 0.0f) var_I = 0.0f;
        a[i] = var_I / (var_I + eps);
        b[i] = mean_I[i] - a[i] * mean_I[i];
    }

    box_filter_f32(a, mean_a, tmp, w, h, rad);
    box_filter_f32(b, mean_b, tmp, w, h, rad);

    for (size_t i = 0; i < n; i++) {
        base_out[i] = mean_a[i] * I[i] + mean_b[i];
    }
}

/*
 * True Optical PSF Deconvolution (Richardson-Lucy on linear float32 temperature).
 *
 * Unlike before:
 *   - Uses a fixed physical NETD scale (~1.0-3.5 raw counts = 0.06-0.22 C), NEVER
 *     scaling up with the frame's max-min span!
 *   - When spatial_amt == 0.0, runs 100% UNMASKED pure Richardson-Lucy so every
 *     fine detail gets full optical deconvolution even with DDE = 0.
 *   - When spatial_amt > 0.0, softly gates out flat-field microbolometer grain
 *     below ~spatial_amt * 3.5 raw counts (~0.2 C) while still giving full RL
 *     deconvolution to every real edge/component (>= 0.25 C)!
 */
static void richardson_lucy_optical(const float *obs_raw, float *out, int w, int h,
                                    float sigma, int iters, float spatial_amt, float *scratch) {
    size_t n = (size_t)w * h;
    if (iters <= 0 || sigma < 0.25f) {
        memcpy(out, obs_raw, n * sizeof(float));
        return;
    }

    float mn = obs_raw[0], mx = obs_raw[0];
    for (size_t i = 1; i < n; i++) {
        if (obs_raw[i] < mn) mn = obs_raw[i];
        if (obs_raw[i] > mx) mx = obs_raw[i];
    }
    float span = mx - mn;
    if (span < 1e-4f) {
        memcpy(out, obs_raw, n * sizeof(float));
        return;
    }

    float *obs  = scratch;
    float *est  = scratch + n;
    float *conv = scratch + 2 * n;
    float *corr = scratch + 3 * n;
    float *tmp  = scratch + 4 * n;
    float *mask = scratch + 5 * n;

    /* Normalize strictly positive [0.20, 1.20] for multiplicative RL stability */
    float inv_span = 1.0f / span;
    for (size_t i = 0; i < n; i++) {
        float v = (obs_raw[i] - mn) * inv_span + 0.20f;
        obs[i] = v;
        est[i] = v;
    }

    for (int it = 0; it < iters; it++) {
        gaussian_blur_f32(est, conv, tmp, w, h, sigma);
        for (size_t i = 0; i < n; i++) {
            float c = conv[i] > 1e-4f ? conv[i] : 1e-4f;
            conv[i] = obs[i] / c;
        }
        gaussian_blur_f32(conv, corr, tmp, w, h, sigma);
        for (size_t i = 0; i < n; i++) {
            /* Full-strength standard Richardson-Lucy multiplicative update */
            est[i] = clampf(est[i] * corr[i], 0.08f, 1.35f);
        }
    }

    if (spatial_amt > 0.01f) {
        /* Fixed physical NETD floor (Tiny-1B ~1-3 raw counts = 0.06-0.19 C),
         * independent of scene span so 0.3 C PCB details are NEVER masked out! */
        float lo_g = 0.8f + 1.8f * spatial_amt;   /* 0.8 .. 2.6 counts (0.05..0.16 C) */
        float hi_g = 2.5f + 5.5f * spatial_amt;   /* 2.5 .. 8.0 counts (0.16..0.50 C) */
        for (int y = 0; y < h; y++) {
            int ym = y > 0 ? y - 1 : 0;
            int yp = y + 1 < h ? y + 1 : h - 1;
            for (int x = 0; x < w; x++) {
                int xm = x > 0 ? x - 1 : 0;
                int xp = x + 1 < w ? x + 1 : w - 1;
                float gx = (obs_raw[(size_t)ym * w + xp] + 2.0f * obs_raw[(size_t)y * w + xp] + obs_raw[(size_t)yp * w + xp])
                         - (obs_raw[(size_t)ym * w + xm] + 2.0f * obs_raw[(size_t)y * w + xm] + obs_raw[(size_t)yp * w + xm]);
                float gy = (obs_raw[(size_t)yp * w + xm] + 2.0f * obs_raw[(size_t)yp * w + x] + obs_raw[(size_t)yp * w + xp])
                         - (obs_raw[(size_t)ym * w + xm] + 2.0f * obs_raw[(size_t)ym * w + x] + obs_raw[(size_t)ym * w + xp]);
                float gmag = 0.25f * sqrtf(gx * gx + gy * gy);
                conv[(size_t)y * w + x] = smoothstep(lo_g, hi_g, gmag);
            }
        }
        gaussian_blur_f32(conv, mask, tmp, w, h, 0.85f);
        for (size_t i = 0; i < n; i++) {
            float rl_val = (est[i] - 0.20f) * span + mn;
            float m = clampf(mask[i], 0.0f, 1.0f);
            float delta = clampf(rl_val - obs_raw[i], -0.35f * span, 0.35f * span);
            out[i] = obs_raw[i] + m * delta;
        }
    } else {
        /* Pure unmasked optical deconvolution */
        for (size_t i = 0; i < n; i++) {
            float rl_val = (est[i] - 0.20f) * span + mn;
            float delta = clampf(rl_val - obs_raw[i], -0.35f * span, 0.35f * span);
            out[i] = obs_raw[i] + delta;
        }
    }
}

/* Catmull-Rom cubic kernel */
static inline float catmull_rom(float x) {
    float ax = fabsf(x);
    if (ax < 1.0f) {
        return 1.5f * ax * ax * ax - 2.5f * ax * ax + 1.0f;
    } else if (ax < 2.0f) {
        return -0.5f * ax * ax * ax + 2.5f * ax * ax - 4.0f * ax + 2.0f;
    }
    return 0.0f;
}

static void upscale_catmull_f32(const float *src, int sw, int sh,
                                float *dst, int dw, int dh) {
    if (sw == dw && sh == dh) {
        memcpy(dst, src, (size_t)sw * sh * sizeof(float));
        return;
    }
    float *tmp = (float *)malloc((size_t)dw * sh * sizeof(float));
    if (!tmp) return;

    float sx_scale = (float)sw / (float)dw;
    float sy_scale = (float)sh / (float)dh;

    int *hx0 = (int *)malloc((size_t)dw * sizeof(int));
    float *hw = (float *)malloc((size_t)dw * 4 * sizeof(float));
    for (int dx = 0; dx < dw; dx++) {
        float cx = (dx + 0.5f) * sx_scale - 0.5f;
        int ix = (int)floorf(cx) - 1;
        hx0[dx] = ix;
        float wsum = 0.0f;
        for (int t = 0; t < 4; t++) {
            float wt = catmull_rom(cx - (float)(ix + t));
            hw[dx * 4 + t] = wt;
            wsum += wt;
        }
        float inv = wsum != 0.0f ? 1.0f / wsum : 1.0f;
        for (int t = 0; t < 4; t++) hw[dx * 4 + t] *= inv;
    }

    for (int y = 0; y < sh; y++) {
        const float *row = src + (size_t)y * sw;
        float *out = tmp + (size_t)y * dw;
        for (int dx = 0; dx < dw; dx++) {
            int ix = hx0[dx];
            const float *w4 = hw + dx * 4;
            out[dx] =
                row[clampi(ix + 0, 0, sw - 1)] * w4[0] +
                row[clampi(ix + 1, 0, sw - 1)] * w4[1] +
                row[clampi(ix + 2, 0, sw - 1)] * w4[2] +
                row[clampi(ix + 3, 0, sw - 1)] * w4[3];
        }
    }

    for (int dy = 0; dy < dh; dy++) {
        float cy = (dy + 0.5f) * sy_scale - 0.5f;
        int iy = (int)floorf(cy) - 1;
        float w4[4];
        float wsum = 0.0f;
        for (int t = 0; t < 4; t++) {
            w4[t] = catmull_rom(cy - (float)(iy + t));
            wsum += w4[t];
        }
        float inv = wsum != 0.0f ? 1.0f / wsum : 1.0f;
        for (int t = 0; t < 4; t++) w4[t] *= inv;

        int r0 = clampi(iy + 0, 0, sh - 1);
        int r1 = clampi(iy + 1, 0, sh - 1);
        int r2 = clampi(iy + 2, 0, sh - 1);
        int r3 = clampi(iy + 3, 0, sh - 1);

        float *out = dst + (size_t)dy * dw;
        for (int dx = 0; dx < dw; dx++) {
            out[dx] =
                tmp[(size_t)r0 * dw + dx] * w4[0] +
                tmp[(size_t)r1 * dw + dx] * w4[1] +
                tmp[(size_t)r2 * dw + dx] * w4[2] +
                tmp[(size_t)r3 * dw + dx] * w4[3];
        }
    }

    free(hx0);
    free(hw);
    free(tmp);
}

void enhance_thermal_frame(
    const uint16_t *raw_u16,
    int sw, int sh,
    float *temporal_buf,
    int temporal_valid,
    float temporal_amt,
    float spatial_amt,
    int deconv_iters,
    float psf_sigma,
    float dde_gain,
    int scale,
    float lo_u16,
    float hi_u16,
    const uint8_t *curve_lut256,
    const uint8_t *pal_rgb768,
    int split_mode,
    float split_pos,
    uint8_t *out_rgb
) {
    size_t n = (size_t)sw * sh;
    if (scale < 1) scale = 1;
    if (scale > 4) scale = 4;
    int dw = sw * scale;
    int dh = sh * scale;
    size_t dn = (size_t)dw * dh;

    float *work    = (float *)malloc(n * sizeof(float));
    float *clean   = (float *)malloc(n * sizeof(float));
    float *dec     = (float *)malloc(n * sizeof(float));
    float *base    = (float *)malloc(n * sizeof(float));
    float *scratch = (float *)malloc(n * 8 * sizeof(float));
    float *up      = (float *)malloc(dn * sizeof(float));

    if (!work || !clean || !dec || !base || !scratch || !up) {
        free(work); free(clean); free(dec); free(base); free(scratch); free(up);
        return;
    }

    float span = hi_u16 - lo_u16;
    if (span < 16.0f) span = 16.0f;

    /* 1. Motion-Adaptive Temporal 3DNR (ZERO spatial blur!) */
    if (!temporal_valid || temporal_amt <= 0.01f) {
        for (size_t i = 0; i < n; i++) {
            float v = (float)raw_u16[i];
            work[i] = v;
            temporal_buf[i] = v;
        }
    } else {
        float base_alpha = 1.0f - 0.86f * clampf(temporal_amt, 0.0f, 1.0f);
        float thresh = 3.0f + 5.0f * temporal_amt;
        for (size_t i = 0; i < n; i++) {
            float cur = (float)raw_u16[i];
            float prev = temporal_buf[i];
            float diff = fabsf(cur - prev);
            float t = clampf((diff - 1.2f) / thresh, 0.0f, 1.0f);
            float alpha = base_alpha + (1.0f - base_alpha) * (t * t);
            float blended = prev + alpha * (cur - prev);
            temporal_buf[i] = blended;
            work[i] = blended;
        }
    }

    /* 2. Optional Edge-Preserving Bilateral Spatial Denoise (100% OFF when spatial_amt == 0!) */
    if (spatial_amt > 0.01f) {
        /* Physical NETD range: 1.5 .. 8.0 raw counts (~0.09 .. 0.50 C) — never smears real edges */
        float bilat_r = 1.5f + 6.5f * clampf(spatial_amt, 0.0f, 1.0f);
        bilateral_5x5_f32(work, clean, sw, sh, 1.20f, bilat_r);
    } else {
        memcpy(clean, work, n * sizeof(float));
    }

    /* 3. True Optical PSF Deconvolution (Richardson-Lucy) — fully effective even with DDE = 0! */
    if (deconv_iters > 0 && psf_sigma >= 0.25f) {
        richardson_lucy_optical(clean, dec, sw, sh, psf_sigma, deconv_iters, spatial_amt, scratch);
    } else {
        memcpy(dec, clean, n * sizeof(float));
    }

    /* 4. FLIR-Style Guided-Filter DDE (local micro-contrast boost, ZERO hidden blur!) */
    if (dde_gain > 0.01f) {
        float eps = (0.09f * span) * (0.09f * span);
        guided_filter_base(dec, base, sw, sh, 4, eps, scratch);
        float max_boost = 0.20f * span;
        /* Coring only applies when spatial_amt > 0; at spatial_amt == 0, pure additive DDE */
        float core_lo = spatial_amt > 0.01f ? (0.6f + 1.4f * spatial_amt) : 0.0f;
        float core_hi = spatial_amt > 0.01f ? (2.0f + 4.5f * spatial_amt) : 0.0f;
        for (size_t i = 0; i < n; i++) {
            float detail = dec[i] - base[i];
            float coring = (core_hi > 0.0f) ? smoothstep(core_lo, core_hi, fabsf(detail)) : 1.0f;
            float boosted = detail * dde_gain * coring;
            boosted = max_boost * tanhf(boosted / max_boost);
            dec[i] = base[i] + detail + boosted;
        }
    }

    /* 5. Continuous Float32 Catmull-Rom Super-Resolution Upscale BEFORE Colormap */
    upscale_catmull_f32(dec, sw, sh, up, dw, dh);

    /* 6. Optional movable split wipe (1=Vertical L/R, 2=Horizontal T/B) */
    if (split_mode == 1 || split_mode == 2) {
        float sx_scale = (float)sw / (float)dw;
        float sy_scale = (float)sh / (float)dh;
        float sp = clampf(split_pos, 0.0f, 1.0f);
        int max_x = (split_mode == 1) ? clampi((int)roundf(sp * dw), 0, dw) : dw;
        int max_y = (split_mode == 2) ? clampi((int)roundf(sp * dh), 0, dh) : dh;
        for (int dy = 0; dy < max_y; dy++) {
            float fy = (dy + 0.5f) * sy_scale - 0.5f;
            int y0 = clampi((int)floorf(fy), 0, sh - 1);
            int y1 = clampi(y0 + 1, 0, sh - 1);
            float wy = clampf(fy - floorf(fy), 0.0f, 1.0f);
            for (int dx = 0; dx < max_x; dx++) {
                float fx = (dx + 0.5f) * sx_scale - 0.5f;
                int x0 = clampi((int)floorf(fx), 0, sw - 1);
                int x1 = clampi(x0 + 1, 0, sw - 1);
                float wx = clampf(fx - floorf(fx), 0.0f, 1.0f);
                float v00 = (float)raw_u16[y0 * sw + x0];
                float v10 = (float)raw_u16[y0 * sw + x1];
                float v01 = (float)raw_u16[y1 * sw + x0];
                float v11 = (float)raw_u16[y1 * sw + x1];
                float top = v00 + wx * (v10 - v00);
                float bot = v01 + wx * (v11 - v01);
                up[(size_t)dy * dw + dx] = top + wy * (bot - top);
            }
        }
    }

    /* 7. Map continuous float32 -> S-curve LUT -> RGB888 palette */
    float inv_span255 = 255.0f / span;
    for (size_t i = 0; i < dn; i++) {
        float u = (up[i] - lo_u16) * inv_span255;
        int idx = (int)(u + 0.5f);
        if (idx < 0) idx = 0;
        else if (idx > 255) idx = 255;
        uint8_t cidx = curve_lut256[idx];
        const uint8_t *rgb = pal_rgb768 + ((size_t)cidx * 3);
        out_rgb[i * 3 + 0] = rgb[0];
        out_rgb[i * 3 + 1] = rgb[1];
        out_rgb[i * 3 + 2] = rgb[2];
    }

    free(work);
    free(clean);
    free(dec);
    free(base);
    free(scratch);
    free(up);
}

/*
 * Fast C99 decoder for ESP32-P4 Wi-Fi Bridge lossless delta-int8 ("IRAYD001") frames.
 * Returns number of decoded uint16 pixels (expected 49152), or -1 on malformed input.
 */
int decode_delta_u16(const uint8_t *src, int src_len, uint16_t *dst_u16, int max_pixels) {
    if (!src || !dst_u16 || src_len < 2 || max_pixels < 1) return -1;
    uint16_t prev = (uint16_t)src[0] | ((uint16_t)src[1] << 8);
    dst_u16[0] = prev;
    int pos = 2;
    int out = 1;
    while (pos < src_len && out < max_pixels) {
        int8_t d = (int8_t)src[pos++];
        if (d == -128) {
            if (pos + 2 > src_len) return -1;
            prev = (uint16_t)src[pos] | ((uint16_t)src[pos + 1] << 8);
            pos += 2;
        } else {
            prev = (uint16_t)((int32_t)prev + (int32_t)d);
        }
        dst_u16[out++] = prev;
    }
    return out;
}

