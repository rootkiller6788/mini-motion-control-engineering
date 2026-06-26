/**
 * @file ecam_curves.c
 * @brief Electronic Cam Curve Generation - all standard cam laws
 *
 * Knowledge Level: L5 - Algorithms (8 cam curve types)
 * Knowledge Level: L4 - VDI 2143 Cam Laws
 *
 * Each curve type is a distinct mathematical function s(x) for x in [0,1]
 * mapping normalized master position to normalized slave displacement.
 *
 * VDI 2143 Classification:
 *   Type II  (pos+vel):      Linear, Harmonic
 *   Type III (pos+vel+acc):  Cycloidal, Modified Sine, Modified Trapezoid, 3-4-5
 *   Type IV  (pos+vel+acc+jerk): 4-5-6-7
 */

#include "ecam_types.h"
#include "ecam_profile.h"
#include <string.h>
#include <stdlib.h>

const char* ecam_curve_type_names[ECAM_CURVE_COUNT] = {
    "Linear", "3-4-5 Polynomial", "4-5-6-7 Polynomial",
    "Modified Sine", "Modified Trapezoid", "Cycloidal",
    "Simple Harmonic", "Double Harmonic", "Cubic Spline", "Custom Table"
};

/* VDI 2143 Characteristic Coefficients */
int ecam_vdi_coefficients(ecam_curve_type_t type,
                          double *Cv, double *Ca, double *Cj)
{
    switch (type) {
    case ECAM_CURVE_LINEAR:
        *Cv = 1.000; *Ca = INFINITY; *Cj = INFINITY; break;
    case ECAM_CURVE_POLY345:
        *Cv = 1.875; *Ca = 5.773; *Cj = 60.0; break;
    case ECAM_CURVE_POLY4567:
        *Cv = 2.188; *Ca = 7.513; *Cj = 52.5; break;
    case ECAM_CURVE_MODIFIED_SINE:
        *Cv = 1.760; *Ca = 5.528; *Cj = 69.47; break;
    case ECAM_CURVE_MODIFIED_TRAPEZOID:
        *Cv = 2.000; *Ca = 4.888; *Cj = 61.43; break;
    case ECAM_CURVE_CYCLOIDAL:
        *Cv = 2.000; *Ca = 6.283; *Cj = 39.48; break;
    case ECAM_CURVE_HARMONIC:
        *Cv = 1.571; *Ca = 4.935; *Cj = INFINITY; break;
    case ECAM_CURVE_DOUBLE_HARMONIC:
        *Cv = 1.779; *Ca = 7.912; *Cj = INFINITY; break;
    case ECAM_CURVE_SPLINE_CUBIC:
        *Cv = 2.000; *Ca = 6.000; *Cj = 12.0; break;
    default:
        return -1;
    }
    return 0;
}

/* Horner polynomial evaluation: p(x) = c0 + x*(c1 + x*(c2 + ...)) */
static double horner_eval(const double *coeff, int order, double x)
{
    double result = 0.0;
    for (int i = order; i >= 0; i--) {
        result = result * x + coeff[i];
    }
    return result;
}

/* Derivative coefficients: dcoeff[i] = (i+1) * coeff[i+1] */
static void poly_deriv_coeffs(const double *coeff, int order,
                               double *dcoeff)
{
    for (int i = 0; i < order; i++) {
        dcoeff[i] = coeff[i + 1] * (double)(i + 1);
    }
}

/* Scale and shift normalized polynomial to match boundary conditions */
static void apply_boundary_shift(ecam_segment_t *seg,
                                  const ecam_boundary_t *bc, double rise)
{
    seg->m_start = bc->m_start;
    seg->m_end   = bc->m_end;
    seg->s_start = bc->s_start;
    seg->s_end   = bc->s_end;
    for (uint32_t i = 0; i <= seg->order; i++) {
        seg->coeff[i] *= rise;
    }
    seg->coeff[0] += bc->s_start;
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 0.0;
    seg->a_max_seg = 0.0;
    seg->j_max_seg = 0.0;
}

/* Linear: s(x) = s_start + rise * x, Cv=1.0 */
int ecam_gen_linear(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 1;
    double rise = bc->s_end - bc->s_start;
    seg->coeff[0] = bc->s_start;
    seg->coeff[1] = rise;
    apply_boundary_shift(seg, bc, rise);
    seg->v_max_seg = fabs(rise);
    seg->a_max_seg = INFINITY;
    seg->j_max_seg = INFINITY;
    return 0;
}

/* 3-4-5 Polynomial: s(x) = 10*x^3 - 15*x^4 + 6*x^5 (dwell-rise-dwell) */
int ecam_gen_poly345(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 5;
    seg->coeff[3] = 10.0;
    seg->coeff[4] = -15.0;
    seg->coeff[5] = 6.0;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 1.875 * fabs(rise) / L;
    seg->a_max_seg = 5.773 * fabs(rise) / (L * L);
    seg->j_max_seg = 60.0 * fabs(rise) / (L * L * L);
    return 0;
}

/* 4-5-6-7 Polynomial: s(x) = 35*x^4 - 84*x^5 + 70*x^6 - 20*x^7 */
int ecam_gen_poly4567(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 7;
    seg->coeff[4] = 35.0;
    seg->coeff[5] = -84.0;
    seg->coeff[6] = 70.0;
    seg->coeff[7] = -20.0;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 2.188 * fabs(rise) / L;
    seg->a_max_seg = 7.513 * fabs(rise) / (L * L);
    seg->j_max_seg = 52.5 * fabs(rise) / (L * L * L);
    return 0;
}

/* Modified Sine: fitted 7th-order polynomial, beta=0.43989 */
int ecam_gen_modified_sine(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 7;
    seg->coeff[3] = 5.528;
    seg->coeff[4] = -7.235;
    seg->coeff[5] = -4.891;
    seg->coeff[6] = 17.917;
    seg->coeff[7] = -11.319;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 1.760 * fabs(rise) / L;
    seg->a_max_seg = 5.528 * fabs(rise) / (L * L);
    seg->j_max_seg = 69.47 * fabs(rise) / (L * L * L);
    return 0;
}

/* Modified Trapezoid: fitted 7th-order, alpha=1/8 */
int ecam_gen_modified_trapezoid(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 7;
    seg->coeff[3] = 4.888;
    seg->coeff[4] = -5.501;
    seg->coeff[5] = -3.815;
    seg->coeff[6] = 12.715;
    seg->coeff[7] = -7.287;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 2.000 * fabs(rise) / L;
    seg->a_max_seg = 4.888 * fabs(rise) / (L * L);
    seg->j_max_seg = 61.43 * fabs(rise) / (L * L * L);
    return 0;
}

/* Cycloidal: s(x) = x - sin(2*pi*x)/(2*pi), Taylor expansion */
int ecam_gen_cycloidal(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 7;
    double pi2 = M_PI * M_PI;
    seg->coeff[3] = 4.0 * pi2 / 6.0;
    seg->coeff[5] = -16.0 * pi2 * pi2 / 120.0;
    seg->coeff[7] = 64.0 * pi2 * pi2 * pi2 / 5040.0;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 2.000 * fabs(rise) / L;
    seg->a_max_seg = 6.283185 * fabs(rise) / (L * L);
    seg->j_max_seg = 39.478418 * fabs(rise) / (L * L * L);
    return 0;
}

/* Harmonic: s(x) = (1-cos(pi*x))/2, Taylor expansion */
int ecam_gen_harmonic(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 6;
    double pi2 = M_PI * M_PI;
    seg->coeff[2] = pi2 / 4.0;
    seg->coeff[4] = -pi2 * pi2 / 48.0;
    seg->coeff[6] = pi2 * pi2 * pi2 / 1440.0;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 1.570796 * fabs(rise) / L;
    seg->a_max_seg = 4.934802 * fabs(rise) / (L * L);
    seg->j_max_seg = INFINITY;
    return 0;
}

/* Double Harmonic: s(x)=x-(sin(2*pi*x)-0.5*sin(4*pi*x))/(2*pi) */
int ecam_gen_double_harmonic(const ecam_boundary_t *bc, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    memset(seg, 0, sizeof(*seg));
    seg->order = 7;
    double pi2 = M_PI * M_PI;
    seg->coeff[3] = 4.0 * pi2 / 3.0;
    seg->coeff[5] = -8.0 * pi2 * pi2 / 15.0;
    seg->coeff[7] = 32.0 * pi2 * pi2 * pi2 / 315.0;
    double rise = bc->s_end - bc->s_start;
    apply_boundary_shift(seg, bc, rise);
    double L = bc->m_end - bc->m_start;
    if (L < ECAM_EPSILON) L = 1.0;
    seg->v_max_seg = 1.779 * fabs(rise) / L;
    seg->a_max_seg = 7.912 * fabs(rise) / (L * L);
    seg->j_max_seg = INFINITY;
    return 0;
}

/* Generic dispatcher */
int ecam_generate_curve(const ecam_boundary_t *bc,
                        ecam_curve_type_t type, ecam_segment_t *seg)
{
    if (!bc || !seg) return -1;
    switch (type) {
    case ECAM_CURVE_LINEAR:             return ecam_gen_linear(bc, seg);
    case ECAM_CURVE_POLY345:            return ecam_gen_poly345(bc, seg);
    case ECAM_CURVE_POLY4567:           return ecam_gen_poly4567(bc, seg);
    case ECAM_CURVE_MODIFIED_SINE:      return ecam_gen_modified_sine(bc, seg);
    case ECAM_CURVE_MODIFIED_TRAPEZOID: return ecam_gen_modified_trapezoid(bc, seg);
    case ECAM_CURVE_CYCLOIDAL:          return ecam_gen_cycloidal(bc, seg);
    case ECAM_CURVE_HARMONIC:           return ecam_gen_harmonic(bc, seg);
    case ECAM_CURVE_DOUBLE_HARMONIC:    return ecam_gen_double_harmonic(bc, seg);
    default: return -1;
    }
}

/* Evaluate segment at normalized x in [0,1] with derivatives */
int ecam_eval_segment(const ecam_segment_t *seg, double x,
                      double *s, double *ds, double *d2s, double *d3s)
{
    if (!seg || !s) return -1;
    if (x < -ECAM_EPSILON || x > 1.0 + ECAM_EPSILON) return -1;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;
    *s = horner_eval(seg->coeff, seg->order, x);
    if (ds) {
        if (seg->order >= 1) {
            double dcoeff[8];
            poly_deriv_coeffs(seg->coeff, seg->order, dcoeff);
            *ds = horner_eval(dcoeff, seg->order - 1, x);
        } else { *ds = 0.0; }
    }
    if (d2s) {
        if (seg->order >= 2) {
            double dcoeff[8], d2coeff[8];
            poly_deriv_coeffs(seg->coeff, seg->order, dcoeff);
            poly_deriv_coeffs(dcoeff, seg->order - 1, d2coeff);
            *d2s = horner_eval(d2coeff, seg->order - 2, x);
        } else { *d2s = 0.0; }
    }
    if (d3s) {
        if (seg->order >= 3) {
            double dcoeff[8], d2coeff[8], d3coeff[8];
            poly_deriv_coeffs(seg->coeff, seg->order, dcoeff);
            poly_deriv_coeffs(dcoeff, seg->order - 1, d2coeff);
            poly_deriv_coeffs(d2coeff, seg->order - 2, d3coeff);
            *d3s = horner_eval(d3coeff, seg->order - 3, x);
        } else { *d3s = 0.0; }
    }
    return 0;
}

/* Evaluate at actual master position m with scaling */
int ecam_eval_segment_scaled(const ecam_segment_t *seg, double m,
                             double *s, double *v, double *a, double *j)
{
    if (!seg || !s) return -1;
    double L = seg->m_end - seg->m_start;
    if (fabs(L) < ECAM_EPSILON) return -1;
    /* Exact boundary values for numerical robustness */
    if (fabs(m - seg->m_start) < ECAM_EPSILON) {
        *s = seg->s_start;
        if (v) *v = seg->coeff[1] / L;  /* p'(0) = c1/L */
        if (a) *a = 2.0 * seg->coeff[2] / (L * L);
        if (j) *j = 6.0 * seg->coeff[3] / (L * L * L);
        return 0;
    }
    if (fabs(m - seg->m_end) < ECAM_EPSILON) {
        *s = seg->s_end;
        if (v) {
            double ds_dx = 0.0;
            for (uint32_t i = 1; i <= seg->order; i++)
                ds_dx += (double)i * seg->coeff[i];  /* p'(1) */
            *v = ds_dx / L;
        }
        if (a) {
            double d2s = 0.0;
            for (uint32_t i = 2; i <= seg->order; i++)
                d2s += (double)(i*(i-1)) * seg->coeff[i];  /* p''(1) */
            *a = d2s / (L * L);
        }
        if (j) {
            double d3s = 0.0;
            for (uint32_t i = 3; i <= seg->order; i++)
                d3s += (double)(i*(i-1)*(i-2)) * seg->coeff[i];  /* p'''(1) */
            *j = d3s / (L * L * L);
        }
        return 0;
    }

    double x = (m - seg->m_start) / L;
    double ds_dx = 0.0, d2s_dx2 = 0.0, d3s_dx3 = 0.0;
    int ret = ecam_eval_segment(seg, x, s,
                                 v ? &ds_dx : NULL,
                                 a ? &d2s_dx2 : NULL,
                                 j ? &d3s_dx3 : NULL);
    if (ret != 0) return ret;
    if (v) *v = ds_dx / L;
    if (a) *a = d2s_dx2 / (L * L);
    if (j) *j = d3s_dx3 / (L * L * L);
    return 0;
}

/* Multi-segment profile operations */
void ecam_profile_init(ecam_profile_t *profile)
{
    if (!profile) return;
    memset(profile, 0, sizeof(*profile));
}

int ecam_profile_add_segment(ecam_profile_t *profile,
                             const ecam_profile_params_t *params)
{
    if (!profile || !params) return -1;
    if (profile->num_segments >= ECAM_MAX_SEGMENTS) return -1;
    profile->segments[profile->num_segments] = *params;
    profile->num_segments++;
    profile->total_master_len += params->master_len;
    profile->total_slave_rise += params->slave_rise;
    return 0;
}

int ecam_profile_build(ecam_profile_t *profile, ecam_segment_t *segments)
{
    if (!profile || !segments) return -1;
    for (uint32_t i = 0; i < profile->num_segments; i++) {
        ecam_profile_params_t *p = &profile->segments[i];
        int ret = ecam_generate_curve(&p->boundary, p->curve_type,
                                       &segments[i]);
        if (ret != 0) return -1;
    }
    return 0;
}

int ecam_profile_eval(const ecam_profile_t *profile,
                      const ecam_segment_t *segments,
                      double m, double *s, double *v, double *a, double *j)
{
    if (!profile || !segments || !s) return -1;
    if (profile->num_segments == 0) return -1;
    double m_eff = m;
    if (profile->total_master_len > ECAM_EPSILON) {
        m_eff = fmod(m, profile->total_master_len);
        if (m_eff < 0) m_eff += profile->total_master_len;
    }
    double cumulative_m = 0.0;
    for (uint32_t i = 0; i < profile->num_segments; i++) {
        double seg_len = profile->segments[i].master_len;
        if (m_eff >= cumulative_m - ECAM_EPSILON &&
            m_eff <= cumulative_m + seg_len + ECAM_EPSILON) {
            return ecam_eval_segment_scaled(&segments[i],
                                            m_eff - cumulative_m,
                                            s, v, a, j);
        }
        cumulative_m += seg_len;
    }
    uint32_t last = profile->num_segments - 1;
    double last_start = profile->total_master_len -
                        profile->segments[last].master_len;
    return ecam_eval_segment_scaled(&segments[last], m_eff - last_start,
                                    s, v, a, j);
}

/* Modified Sine beta optimization via golden section search */
double ecam_optimize_modified_sine_beta(double w_v, double w_a)
{
    double lo = 0.125, hi = 0.5;
    const double phi = 0.618033988749895;
    for (int iter = 0; iter < 20; iter++) {
        double d = (hi - lo) * phi;
        double x1 = hi - d, x2 = lo + d;
        double cv1 = M_PI / (2.0 * (M_PI - 2.0*x1 + sin(2.0*x1)));
        double ca1 = M_PI * M_PI * sin(x1) / (2.0 * (M_PI - 2.0*x1 + sin(2.0*x1)));
        double cost1 = w_v * cv1 + w_a * ca1;
        double cv2 = M_PI / (2.0 * (M_PI - 2.0*x2 + sin(2.0*x2)));
        double ca2 = M_PI * M_PI * sin(x2) / (2.0 * (M_PI - 2.0*x2 + sin(2.0*x2)));
        double cost2 = w_v * cv2 + w_a * ca2;
        if (cost1 < cost2) hi = x2; else lo = x1;
    }
    return (lo + hi) / 2.0;
}

/* Trapezoid blend optimization */
double ecam_optimize_trapezoid_blend(double target_Ca, double *blend_ratio)
{
    if (target_Ca < 2.0) target_Ca = 2.0;
    if (target_Ca > 100.0) target_Ca = 100.0;
    double alpha = 1.0 - 2.0 / target_Ca;
    if (alpha < 0.05) alpha = 0.05;
    if (alpha > 0.5) alpha = 0.5;
    if (blend_ratio) *blend_ratio = alpha;
    return 2.0 * M_PI / (alpha * (1.0 - alpha));
}
