/**
 * @file maxis_interpolation.h
 * @brief Multi-Axis Path Interpolation -- Linear, Circular, Spline Algorithms
 *
 * Reference:
 *   ISO 6983-1:2009 -- Numerical control of machines -- Program format
 *     and definition of address words (G-code, RS-274)
 *   Koren, Y. (1980). "Cross-Coupled Biaxial Computer Control for
 *     Manufacturing Systems." ASME J. Dyn. Sys. Meas. Control.
 *   Piegl & Tiller (1997). The NURBS Book. Springer.
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: interpolation types, chordal error, feed rate
 *   L2 -- Core Concepts: linear (G01), circular (G02/G03), spline (G05)
 *   L3 -- Engineering Structures: interpolation cycle, fine interpolation
 *   L5 -- Algorithms: Catmull-Rom spline, B-spline, circle center-finding
 *
 * Course Alignment:
 *   CMU 24-677: Advanced Mechatronics -- CNC interpolation
 *   RWTH Aachen: Industrial Control Systems -- Numerical control
 *   Tsinghua: Motion Control -- Path interpolation algorithms
 */

#ifndef MAXIS_INTERPOLATION_H
#define MAXIS_INTERPOLATION_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Interpolation Types
 * ========================================================================= */

typedef enum {
    MAXIS_INTERP_LINEAR        = 0,
    MAXIS_INTERP_CIRCULAR_CW   = 1,
    MAXIS_INTERP_CIRCULAR_CCW  = 2,
    MAXIS_INTERP_HELICAL_CW    = 3,
    MAXIS_INTERP_HELICAL_CCW   = 4,
    MAXIS_INTERP_SPLINE_CATMULL= 5,
    MAXIS_INTERP_SPLINE_B      = 6,
    MAXIS_INTERP_POLYNOMIAL    = 7,
    MAXIS_INTERP_COUNT         = 8
} maxis_interp_type_t;

/* =========================================================================
 * L1 -- Path Segment Definition
 * ========================================================================= */

/**
 * A single path segment, which can be linear, circular, or spline-based.
 *
 * Linear: start --> end (straight line in N-D space)
 * Circular: start --> end via center (arc in 2D or 3D)
 * Spline: start --> end via control_points
 */
typedef struct {
    maxis_interp_type_t type;
    double              start[9];        /**< Start position (max 9D) */
    double              end[9];          /**< End position (max 9D) */
    double              center[3];       /**< Circle/helix center (3D) */
    double              normal[3];       /**< Circle plane normal vector */
    double              radius;          /**< Circle radius [mm] */
    double              angle;           /**< Arc angle [rad] */
    double              helix_pitch;     /**< Helix pitch per revolution [mm] */
    double              length;          /**< Path segment length [mm] */
    uint32_t            dimension;       /**< Working dimension (2, 3, etc.) */
    double              *control_points; /**< Spline control points array */
    uint32_t            num_control;    /**< Number of control points */
    double              knot_vector[16]; /**< B-spline knot vector */
    uint32_t            num_knots;
    int                 order;           /**< B-spline order (degree + 1) */
} maxis_path_segment_t;

/* =========================================================================
 * L2 -- Interpolation State
 * ========================================================================= */

typedef struct {
    maxis_interp_type_t active_type;
    double              path_velocity;
    double              path_accel;
    double              path_jerk;
    double              path_param;      /**< Current path parameter lambda [0,1] */
    double              distance_traveled;
    double              segment_length;
    double              chordal_error;   /**< Current chordal error [mm] */
    double              max_chordal_error;
    double              feed_override;
} maxis_interp_state_t;

/* =========================================================================
 * L5 -- Linear Interpolation (G01)
 * ========================================================================= */

/**
 * Linear interpolation: P(t) = P0 + lambda * (P1 - P0), lambda in [0,1].
 *
 * For each dimension k: p[k] = p0[k] + lambda * (p1[k] - p0[k])
 *
 * Complexity: O(dim).
 */
void maxis_linear_interpolate(const double *p0, const double *p1,
                               uint32_t dim, double lambda, double *out);

/** Compute Euclidean distance of a linear segment */
double maxis_linear_segment_length(const double *p0, const double *p1, uint32_t dim);

/* =========================================================================
 * L5 -- Circular Interpolation (G02/G03)
 * ========================================================================= */

/**
 * Compute circle center from 3 points (P0, P1, P2) in 2D.
 *
 * Uses perpendicular bisector intersection method:
 *   mid01 = (P0+P1)/2, direction01 = perpendicular(P1-P0)
 *   mid12 = (P1+P2)/2, direction12 = perpendicular(P2-P1)
 *   center = intersection of lines through mid01 and mid12
 *
 * Complexity: O(1).
 *
 * @return 0 on success, -1 if points are collinear.
 */
int maxis_circle_from_3points(const double p0[2], const double p1[2],
                               const double p2[2],
                               double center[2], double *radius);

/**
 * Evaluate a point on a 2D circular arc.
 *
 * Parameterization: P(lambda) = C + R*( cos(theta0 + lambda*dTheta)*u
 *                                       + sin(theta0 + lambda*dTheta)*v )
 * where u = (P0 - C)/R, v = normal x u (for CCW), -normal x u (for CW).
 *
 * Complexity: O(1).
 */
void maxis_circular_interpolate_2d(const double center[2], double radius,
                                    double theta_start, double delta_theta,
                                    int clockwise, double lambda, double out[2]);

/**
 * Evaluate a point on a 3D circular arc (arc lying in a plane defined
 * by center and normal vector).
 *
 * Creates local 2D coordinate system (u,v) on the arc plane, then
 * uses 2D circular interpolation in that plane.
 *
 * Complexity: O(1).
 */
void maxis_circular_interpolate_3d(const double center[3],
                                    const double normal[3],
                                    const double start[3],
                                    double angle, int clockwise,
                                    double lambda, double out[3]);

/** Compute arc length for a given radius and angle */
double maxis_arc_length(double radius, double angle_rad);

/* =========================================================================
 * L5 -- Spline Interpolation
 * ========================================================================= */

/**
 * Catmull-Rom spline interpolation through a sequence of waypoints.
 *
 * Given 4 consecutive points P_{i-1}, P_i, P_{i+1}, P_{i+2}, the
 * segment between P_i and P_{i+1} at parameter t in [0,1] is:
 *
 *   P(t) = 0.5 * ( (2*P_i)
 *                 + (-P_{i-1} + P_{i+1}) * t
 *                 + (2*P_{i-1} - 5*P_i + 4*P_{i+1} - P_{i+2}) * t^2
 *                 + (-P_{i-1} + 3*P_i - 3*P_{i+1} + P_{i+2}) * t^3 )
 *
 * The spline passes exactly through all control points.
 * C1 continuity is guaranteed.
 *
 * Complexity: O(dim).
 *
 * @param p0  Previous point P_{i-1}
 * @param p1  Start point P_i
 * @param p2  End point P_{i+1}
 * @param p3  Next point P_{i+2}
 * @param dim  Dimension
 * @param t    Parameter [0,1]
 * @param out  Output point
 */
void maxis_catmull_rom_interpolate(const double *p0, const double *p1,
                                    const double *p2, const double *p3,
                                    uint32_t dim, double t, double *out);

/**
 * Compute Catmull-Rom first derivative (velocity direction).
 *
 * dP/dt = 0.5 * ( (-P_{i-1} + P_{i+1})
 *                + 2*(2*P_{i-1} - 5*P_i + 4*P_{i+1} - P_{i+2}) * t
 *                + 3*(-P_{i-1} + 3*P_i - 3*P_{i+1} + P_{i+2}) * t^2 )
 *
 * Complexity: O(dim).
 */
void maxis_catmull_rom_derivative(const double *p0, const double *p1,
                                   const double *p2, const double *p3,
                                   uint32_t dim, double t, double *out);

/** Compute approximate length of a Catmull-Rom spline segment by sampling */
double maxis_catmull_rom_length(const double *p0, const double *p1,
                                 const double *p2, const double *p3,
                                 uint32_t dim, uint32_t num_samples);

/**
 * Uniform cubic B-spline basis functions evaluated at parameter t in [0,1].
 *
 * N_{0,3}(t) = (1-t)^3 / 6
 * N_{1,3}(t) = (3t^3 - 6t^2 + 4) / 6
 * N_{2,3}(t) = (-3t^3 + 3t^2 + 3t + 1) / 6
 * N_{3,3}(t) = t^3 / 6
 *
 * P(t) = sum_{j=0}^{3} N_{j,3}(t) * C_{i+j-1}
 *
 * Complexity: O(dim).
 */
void maxis_bspline_basis(double t, double N[4]);

void maxis_bspline_interpolate(const double *c0, const double *c1,
                                const double *c2, const double *c3,
                                uint32_t dim, double t, double *out);

const char* maxis_interp_type_name(maxis_interp_type_t it);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_INTERPOLATION_H */