/**
 * @file maxis_interpolation.c
 * @brief Path Interpolation Algorithms -- Linear, Circular, Spline
 *
 * Knowledge Coverage:
 *   L5: Linear interpolation (G01), Circular interpolation (G02/G03)
 *   L5: Circle center from 3 points, 3D arc interpolation
 *   L5: Catmull-Rom spline, B-spline basis functions
 *
 * Reference:
 *   ISO 6983 (G-code / RS-274)
 *   Piegl & Tiller (1997). The NURBS Book.
 */

#include "maxis_interpolation.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Enumeration to String
 * ========================================================================= */

const char* maxis_interp_type_name(maxis_interp_type_t it) {
    switch (it) {
        case MAXIS_INTERP_LINEAR:         return "Linear (G01)";
        case MAXIS_INTERP_CIRCULAR_CW:    return "Circular CW (G02)";
        case MAXIS_INTERP_CIRCULAR_CCW:   return "Circular CCW (G03)";
        case MAXIS_INTERP_HELICAL_CW:     return "Helical CW";
        case MAXIS_INTERP_HELICAL_CCW:    return "Helical CCW";
        case MAXIS_INTERP_SPLINE_CATMULL: return "Catmull-Rom Spline";
        case MAXIS_INTERP_SPLINE_B:       return "B-Spline";
        case MAXIS_INTERP_POLYNOMIAL:     return "Polynomial";
        default:                          return "Unknown";
    }
}

/* =========================================================================
 * L5 -- Linear Interpolation (G01)
 * ========================================================================= */

void maxis_linear_interpolate(const double *p0, const double *p1,
                               uint32_t dim, double lambda, double *out) {
    if (p0 == NULL || p1 == NULL || out == NULL || dim == 0) return;

    /* Clamp lambda to [0, 1] */
    if (lambda < 0.0) lambda = 0.0;
    if (lambda > 1.0) lambda = 1.0;

    for (uint32_t i = 0; i < dim; i++) {
        out[i] = p0[i] + lambda * (p1[i] - p0[i]);
    }
}

double maxis_linear_segment_length(const double *p0, const double *p1, uint32_t dim) {
    if (p0 == NULL || p1 == NULL || dim == 0) return 0.0;

    double sum = 0.0;
    for (uint32_t i = 0; i < dim; i++) {
        double d = p1[i] - p0[i];
        sum += d * d;
    }
    return sqrt(sum);
}

/* =========================================================================
 * L5 -- Circle Center from 3 Points (2D)
 * ========================================================================= */

int maxis_circle_from_3points(const double p0[2], const double p1[2],
                               const double p2[2],
                               double center[2], double *radius) {
    if (p0 == NULL || p1 == NULL || p2 == NULL
        || center == NULL || radius == NULL) return -1;

    /* Perpendicular bisector method:
     *
     * Midpoint of P0-P1: M01 = (P0 + P1)/2
     * Direction vector P1-P0: d01 = P1 - P0
     * Perpendicular: n01 = rotate_90_ccw(d01) = (-d01.y, d01.x)
     *
     * Midpoint of P1-P2: M12 = (P1 + P2)/2
     * Direction P2-P1: d12 = P2 - P1
     * Perpendicular: n12 = (-d12.y, d12.x)
     *
     * Center = intersection of lines L01(t) = M01 + t*n01
     *                              and L12(s) = M12 + s*n12
     */

    double mx01 = (p0[0] + p1[0]) / 2.0;
    double my01 = (p0[1] + p1[1]) / 2.0;
    double nx01 = -(p1[1] - p0[1]);
    double ny01 =  (p1[0] - p0[0]);

    double mx12 = (p1[0] + p2[0]) / 2.0;
    double my12 = (p1[1] + p2[1]) / 2.0;
    double nx12 = -(p2[1] - p1[1]);
    double ny12 =  (p2[0] - p1[0]);

    /* Solve: M01 + t*n01 = M12 + s*n12
     *   t*n01 - s*n12 = M12 - M01
     *   [nx01  -nx12] [t]   [mx12 - mx01]
     *   [ny01  -ny12] [s] = [my12 - my01]
     */
    double a = nx01;
    double b = -nx12;
    double c = ny01;
    double d = -ny12;

    double det = a * d - b * c;

    if (fabs(det) < 1e-15) {
        /* Points are collinear */
        return -1;
    }

    double dx = mx12 - mx01;
    double dy = my12 - my01;

    double t = (d * dx - b * dy) / det;

    center[0] = mx01 + t * nx01;
    center[1] = my01 + t * ny01;

    double rad2 = (p0[0] - center[0]) * (p0[0] - center[0])
                + (p0[1] - center[1]) * (p0[1] - center[1]);
    *radius = sqrt(rad2);

    return 0;
}

/* =========================================================================
 * L5 -- Circular Interpolation (2D)
 * ========================================================================= */

void maxis_circular_interpolate_2d(const double center[2], double radius,
                                    double theta_start, double delta_theta,
                                    int clockwise, double lambda, double out[2]) {
    if (center == NULL || out == NULL) return;
    if (radius <= 0.0) return;

    if (lambda < 0.0) lambda = 0.0;
    if (lambda > 1.0) lambda = 1.0;

    /* Current angle on the arc */
    double dir = clockwise ? -1.0 : 1.0;
    double theta = theta_start + dir * lambda * delta_theta;

    out[0] = center[0] + radius * cos(theta);
    out[1] = center[1] + radius * sin(theta);
}

/* =========================================================================
 * L5 -- Circular Interpolation (3D)
 * ========================================================================= */

/**
 * Build orthonormal basis vectors (u, v) for the arc plane.
 *
 * Given the arc normal vector n (unit length) and a reference point
 * (start position relative to center), we construct:
 *   u = (start - center) / |start - center|        (radial direction)
 *   v = (n x u) / |n x u|                           (orthogonal, in plane)
 *
 * Then any point on the arc is:
 *   P(lambda) = center + radius * (cos(theta) * u + sin(theta) * v)
 */
static void build_arc_basis(const double center[3],
                             const double normal[3],
                             const double start[3],
                             double u[3], double v[3]) {
    /* u = (start - center) / radius */
    double dx = start[0] - center[0];
    double dy = start[1] - center[1];
    double dz = start[2] - center[2];
    double r = sqrt(dx * dx + dy * dy + dz * dz);

    if (r < 1e-12) {
        u[0] = 1; u[1] = 0; u[2] = 0;
        v[0] = 0; v[1] = 1; v[2] = 0;
        return;
    }

    u[0] = dx / r;
    u[1] = dy / r;
    u[2] = dz / r;

    /* v = normal x u (cross product) */
    v[0] = normal[1] * u[2] - normal[2] * u[1];
    v[1] = normal[2] * u[0] - normal[0] * u[2];
    v[2] = normal[0] * u[1] - normal[1] * u[0];

    /* Normalize v */
    double v_len = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (v_len > 1e-12) {
        v[0] /= v_len;
        v[1] /= v_len;
        v[2] /= v_len;
    }
}

void maxis_circular_interpolate_3d(const double center[3],
                                    const double normal[3],
                                    const double start[3],
                                    double angle, int clockwise,
                                    double lambda, double out[3]) {
    if (center == NULL || normal == NULL || start == NULL || out == NULL) return;

    if (lambda < 0.0) lambda = 0.0;
    if (lambda > 1.0) lambda = 1.0;

    double u[3], v[3];
    build_arc_basis(center, normal, start, u, v);

    double dir = clockwise ? -1.0 : 1.0;
    double theta = dir * lambda * angle;

    double r = sqrt((start[0] - center[0]) * (start[0] - center[0])
                  + (start[1] - center[1]) * (start[1] - center[1])
                  + (start[2] - center[2]) * (start[2] - center[2]));

    double c = cos(theta);
    double s = sin(theta);

    out[0] = center[0] + r * (c * u[0] + s * v[0]);
    out[1] = center[1] + r * (c * u[1] + s * v[1]);
    out[2] = center[2] + r * (c * u[2] + s * v[2]);
}

double maxis_arc_length(double radius, double angle_rad) {
    if (radius <= 0.0 || angle_rad <= 0.0) return 0.0;
    return radius * angle_rad;
}

/* =========================================================================
 * L5 -- Catmull-Rom Spline Interpolation
 * ========================================================================= */

void maxis_catmull_rom_interpolate(const double *p0, const double *p1,
                                    const double *p2, const double *p3,
                                    uint32_t dim, double t, double *out) {
    if (p0 == NULL || p1 == NULL || p2 == NULL || p3 == NULL
        || out == NULL || dim == 0) return;

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double t2 = t * t;
    double t3 = t2 * t;

    /* Catmull-Rom basis matrix coefficients:
     *
     *   P(t) = 0.5 * ( (  -p0 + 3*p1 - 3*p2 + p3) * t^3
     *                 + ( 2*p0 - 5*p1 + 4*p2 - p3) * t^2
     *                 + (  -p0          + p2      ) * t
     *                 + (         2*p1             )       )
     */

    for (uint32_t i = 0; i < dim; i++) {
        double c3 = -p0[i] + 3.0 * p1[i] - 3.0 * p2[i] + p3[i];
        double c2 =  2.0 * p0[i] - 5.0 * p1[i] + 4.0 * p2[i] - p3[i];
        double c1 = -p0[i] + p2[i];
        double c0 =  2.0 * p1[i];

        out[i] = 0.5 * (c3 * t3 + c2 * t2 + c1 * t + c0);
    }
}

void maxis_catmull_rom_derivative(const double *p0, const double *p1,
                                   const double *p2, const double *p3,
                                   uint32_t dim, double t, double *out) {
    if (p0 == NULL || p1 == NULL || p2 == NULL || p3 == NULL
        || out == NULL || dim == 0) return;

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double t2 = t * t;

    /* dP/dt = 0.5 * ( 3*(-p0+3p1-3p2+p3)*t^2
     *               + 2*(2p0-5p1+4p2-p3)*t
     *               + (-p0+p2) )
     */

    for (uint32_t i = 0; i < dim; i++) {
        double c3 = -p0[i] + 3.0 * p1[i] - 3.0 * p2[i] + p3[i];
        double c2 =  2.0 * p0[i] - 5.0 * p1[i] + 4.0 * p2[i] - p3[i];
        double c1 = -p0[i] + p2[i];

        out[i] = 0.5 * (3.0 * c3 * t2 + 2.0 * c2 * t + c1);
    }
}

double maxis_catmull_rom_length(const double *p0, const double *p1,
                                 const double *p2, const double *p3,
                                 uint32_t dim, uint32_t num_samples) {
    if (p0 == NULL || p1 == NULL || p2 == NULL || p3 == NULL
        || dim == 0) return 0.0;

    if (num_samples < 2) num_samples = 2;
    if (num_samples > 1000) num_samples = 1000;

    double length = 0.0;
    double *prev = (double*)malloc(dim * sizeof(double));
    double *curr = (double*)malloc(dim * sizeof(double));

    if (prev == NULL || curr == NULL) {
        free(prev);
        free(curr);
        return 0.0;
    }

    /* Sample first point */
    maxis_catmull_rom_interpolate(p0, p1, p2, p3, dim, 0.0, prev);

    for (uint32_t step = 1; step <= num_samples; step++) {
        double t = (double)step / (double)num_samples;
        if (t > 1.0) t = 1.0;

        maxis_catmull_rom_interpolate(p0, p1, p2, p3, dim, t, curr);

        double seg_len = 0.0;
        for (uint32_t i = 0; i < dim; i++) {
            double d = curr[i] - prev[i];
            seg_len += d * d;
        }
        length += sqrt(seg_len);

        /* Swap pointers */
        {
            double *tmp = prev;
            prev = curr;
            curr = tmp;
        }
    }

    free(prev);
    free(curr);
    return length;
}

/* =========================================================================
 * L5 -- B-Spline Basis Functions
 * ========================================================================= */

void maxis_bspline_basis(double t, double N[4]) {
    if (N == NULL) return;

    /* Uniform cubic B-spline basis functions (normalized):
     *   N0(t) = (1-t)^3 / 6
     *   N1(t) = (3t^3 - 6t^2 + 4) / 6
     *   N2(t) = (-3t^3 + 3t^2 + 3t + 1) / 6
     *   N3(t) = t^3 / 6
     */
    double t2 = t * t;
    double t3 = t2 * t;
    double one_minus_t = 1.0 - t;
    double one_minus_t3 = one_minus_t * one_minus_t * one_minus_t;

    N[0] = one_minus_t3 / 6.0;
    N[1] = (3.0 * t3 - 6.0 * t2 + 4.0) / 6.0;
    N[2] = (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0) / 6.0;
    N[3] = t3 / 6.0;
}

void maxis_bspline_interpolate(const double *c0, const double *c1,
                                const double *c2, const double *c3,
                                uint32_t dim, double t, double *out) {
    if (c0 == NULL || c1 == NULL || c2 == NULL || c3 == NULL
        || out == NULL || dim == 0) return;

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double N[4];
    maxis_bspline_basis(t, N);

    for (uint32_t i = 0; i < dim; i++) {
        out[i] = N[0] * c0[i] + N[1] * c1[i] + N[2] * c2[i] + N[3] * c3[i];
    }
}