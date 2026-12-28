/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C/C++ colorimetry helpers for Xiaomi Pad 6S Pro (sheng) STK3BCX RGB+ALS sensor.
 * Converts live 4-channel spectral floats [IR, R, G, B] using the factory
 * config/sm8550_stk3bcx_0.json .cct_mat_cal piecewise matrices into CIE 1931 (X, Y, Z)
 * and correlated color temperature (CCT, kelvin) for macOS CoreBrightness True Tone.
 *
 * NOTE: Uses IEEE-754 double precision. Never include from -mgeneral-regs-only C files;
 * keep confined to ShengAlsHidService.cpp and host tests. */
#ifndef SHENG_ALS_COLOR_CORE_H
#define SHENG_ALS_COLOR_CORE_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline int sheng_als_double_finite(double x)
{
    return __builtin_isfinite(x);
}

static inline double sheng_als_double_abs(double x)
{
    return x < 0.0 ? -x : x;
}

typedef struct {
    double lux;
    double cct;
    double xyz[3];
    uint32_t mat_idx;
    uint32_t ir_g_milli;
    uint8_t valid;
} ShengAlsColorSample;

/* Krystek (1985) CIE 1960 (u, v) fit for the Planckian locus -> CIE 1931 (X, Y, Z), Y = lux.
 * Matches OnePlus SensorsColour.h; kelvin clamped to [1000.0, 15000.0]. */
static inline void sheng_als_planckian_xyz(double kelvin, double lux, double xyz[3])
{
    const double t = kelvin < 1000.0 ? 1000.0 : (kelvin > 15000.0 ? 15000.0 : kelvin);
    const double t2 = t * t;
    const double u = (0.860117757 + 1.54118254e-4 * t + 1.28641212e-7 * t2) /
                     (1.0 + 8.42420235e-4 * t + 7.08145163e-7 * t2);
    const double v = (0.317398726 + 4.22806245e-5 * t + 4.20481691e-8 * t2) /
                     (1.0 - 2.89741816e-5 * t + 1.61456053e-7 * t2);
    xyz[0] = lux * 1.5 * u / v;
    xyz[1] = lux;
    xyz[2] = lux * (4.0 - u - 10.0 * v) / (2.0 * v);
}

static inline double sheng_als_f32_bits_to_double(uint32_t bits)
{
    float f = 0.0f;
    memcpy(&f, &bits, sizeof(f));
    return (double)f;
}

static inline int sheng_als_stk3bcx_compute(uint32_t mlux,
                                            uint32_t ir_bits,
                                            uint32_t r_bits,
                                            uint32_t g_bits,
                                            uint32_t b_bits,
                                            ShengAlsColorSample *out)
{
    if (!out) return 0;
    memset(out, 0, sizeof(*out));

    const double lux = (double)mlux / 1000.0;
    const double ir = sheng_als_f32_bits_to_double(ir_bits);
    const double r = sheng_als_f32_bits_to_double(r_bits);
    const double g = sheng_als_f32_bits_to_double(g_bits);
    const double b = sheng_als_f32_bits_to_double(b_bits);

    if (!sheng_als_double_finite(lux) || lux < 0.01) return 0;
    if (!sheng_als_double_finite(ir) || !sheng_als_double_finite(r) ||
        !sheng_als_double_finite(g) || !sheng_als_double_finite(b)) return 0;
    if (ir < 0.0 || r < 0.0 || g <= 1.0 || b < 0.0) return 0;

    typedef struct {
        double thresh;
        double offset;
        double m[3][4];
    } StkCctMat;

    /* Factory config/sm8550_stk3bcx_0.json .cct_mat_cal (mat_0..mat_4), descending IR/G threshold. */
    static const StkCctMat kMats[5] = {
        { 4.0, 200.0, {
            {  0.11015,  1.08377, -0.20721, -0.12083 },
            {  0.0,      1.0,      0.0,      0.0     },
            { -0.34546,  0.0062,   1.4137,   0.2496  },
        } },
        { 3.2, 62.0, {
            {  0.07856,  1.1987,  -0.5265,   0.108   },
            {  0.0,      1.0,      0.0,      0.0     },
            { -0.18,    -0.009,    1.25368,  0.1543  },
        } },
        { 1.2, 0.0, {
            {  0.10674,  1.10045, -0.26993, -0.03462 },
            {  0.0,      1.0,      0.0,      0.0     },
            { -0.04915, -0.13615,  1.5209,  -0.08937 },
        } },
        { 0.07, 0.0, {
            { -0.07937,  1.0729,  -0.0547,  -0.00143 },
            {  0.0,      1.0,      0.0,      0.0     },
            {  0.88914, -1.4297,   2.21081,  0.00859 },
        } },
        { 0.0, 70.0, {
            {  0.30384,  0.59285, -0.01976,  0.01005 },
            {  0.0,      1.0,      0.0,      0.0     },
            { -0.08324,  0.08843,  1.78043, -0.02256 },
        } },
    };

    const double ratio = ir / g;
    if (!sheng_als_double_finite(ratio) || ratio < 0.0) return 0;

    uint32_t mat_idx = 4u;
    for (uint32_t i = 0u; i < 5u; ++i) {
        if (ratio >= kMats[i].thresh) {
            mat_idx = i;
            break;
        }
    }

    const StkCctMat *mat = &kMats[mat_idx];
    const double raw_x = mat->m[0][0] * r + mat->m[0][1] * g + mat->m[0][2] * b + mat->m[0][3] * ir;
    const double raw_y = mat->m[1][0] * r + mat->m[1][1] * g + mat->m[1][2] * b + mat->m[1][3] * ir;
    const double raw_z = mat->m[2][0] * r + mat->m[2][1] * g + mat->m[2][2] * b + mat->m[2][3] * ir;

    if (!sheng_als_double_finite(raw_x) || !sheng_als_double_finite(raw_y) || !sheng_als_double_finite(raw_z)) return 0;
    if (raw_x <= 0.0 || raw_y <= 0.0 || raw_z <= 0.0) return 0;

    const double sum = raw_x + raw_y + raw_z;
    if (!sheng_als_double_finite(sum) || sum <= 0.0) return 0;

    const double cx = raw_x / sum;
    const double cy = raw_y / sum;
    const double denom = 0.1858 - cy;
    if (!sheng_als_double_finite(cx) || !sheng_als_double_finite(cy) || sheng_als_double_abs(denom) < 1e-4) return 0;

    const double n = (cx - 0.3320) / denom;
    double cct = 449.0 * n * n * n + 3525.0 * n * n + 6823.3 * n + 5520.33 + mat->offset;
    if (!sheng_als_double_finite(cct) || cct < 1000.0 || cct > 25000.0) return 0;

    if (cct < 1500.0) cct = 1500.0;
    if (cct > 15000.0) cct = 15000.0;

    const double scale = lux / raw_y;
    double sx = raw_x * scale;
    double sy = lux;
    double sz = raw_z * scale;
    if (!sheng_als_double_finite(sx) || !sheng_als_double_finite(sy) || !sheng_als_double_finite(sz) ||
        sx <= 0.0 || sy <= 0.0 || sz <= 0.0) {
        double pxyz[3];
        sheng_als_planckian_xyz(cct, lux, pxyz);
        sx = pxyz[0];
        sy = pxyz[1];
        sz = pxyz[2];
    }

    const double ir_g_milli = ratio * 1000.0;
    out->lux = lux;
    out->cct = cct;
    out->xyz[0] = sx;
    out->xyz[1] = sy;
    out->xyz[2] = sz;
    out->mat_idx = mat_idx;
    out->ir_g_milli = ir_g_milli > 100000.0 ? 100000u : (uint32_t)(ir_g_milli + 0.5);
    out->valid = 1u;
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* SHENG_ALS_COLOR_CORE_H */
