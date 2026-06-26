/**
 * @file maxis_trajectory.h
 * @brief Trajectory Generation -- Motion Profiles and Path Parameterization
 *
 * Reference:
 *   Biagiotti & Melchiorri (2008). Trajectory Planning for Automatic
 *     Machines and Robots. Springer.
 *   VDI 2143: Motion Design for Cam Mechanisms
 *   Erkorkmaz & Altintas (2001). "High speed CNC system design."
 *     Int. J. Machine Tools and Manufacture.
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: motion profile types, jerk, snap, path parameter
 *   L2 -- Core Concepts: trapezoidal vs S-curve, time-optimal vs smooth
 *   L3 -- Engineering Structures: 7-segment jerk-limited profile
 *   L5 -- Algorithms: S-curve generation, velocity planning, time parameterization
 *
 * Course Alignment:
 *   Georgia Tech ECE 6550: Nonlinear Control -- Trajectory optimization
 *   RWTH Aachen: Motion Control -- Jerk-limited profiles per VDI 2143
 *   Tsinghua: Motion Control -- S-curve acceleration/deceleration
 */

#ifndef MAXIS_TRAJECTORY_H
#define MAXIS_TRAJECTORY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Motion Profile Types
 * ========================================================================= */

typedef enum {
    MAXIS_PROFILE_TRAPEZOIDAL   = 0,
    MAXIS_PROFILE_SCURVE        = 1,
    MAXIS_PROFILE_SIN2          = 2,
    MAXIS_PROFILE_CUBIC_SPLINE  = 3,
    MAXIS_PROFILE_QUINTIC       = 4,
    MAXIS_PROFILE_COUNT         = 5
} maxis_profile_type_t;

/* =========================================================================
 * L1 -- S-Curve Profile Parameters (VDI 2143)
 * ========================================================================= */

/**
 * 7-segment jerk-limited acceleration profile.
 *
 * Segment I:   +Jmax (jerk up to +Amax)
 * Segment II:  0 jerk (constant acceleration at +Amax)
 * Segment III: -Jmax (jerk down to 0 accel, reach Vmax)
 * Segment IV:  0 jerk (constant velocity at Vmax)
 * Segment V:   -Jmax (jerk down to -Amax)
 * Segment VI:  0 jerk (constant deceleration at -Amax)
 * Segment VII: +Jmax (jerk up to 0 accel, reach target)
 */
typedef struct {
    double j_max;
    double a_max;
    double d_max;
    double v_max;
    double v_start;
    double v_end;
    double distance;
    double t[7];
    double j[7];
    double a_start[7];
    double v_start_seg[7];
    double s_start[7];
    int    num_segments;
    int    valid;
} maxis_scurve_profile_t;

/* =========================================================================
 * L2 -- Trajectory Point in Time
 * ========================================================================= */

typedef struct {
    double position;
    double velocity;
    double acceleration;
    double jerk;
    double time;
} maxis_traj_point_1d_t;

typedef struct {
    double *position;
    double *velocity;
    double *acceleration;
    uint32_t dimension;
    double   time;
} maxis_traj_point_nd_t;

/* =========================================================================
 * L5 -- S-Curve Profile Computation
 * ========================================================================= */

/**
 * Compute a 7-segment jerk-limited S-curve profile.
 *
 * Algorithm per VDI 2143:
 * 1. Compute required distance for accel phase (I-III) to reach Vmax.
 * 2. Compute required distance for decel phase (V-VII) from Vmax.
 * 3. If total >= accel_dist + decel_dist: constant velocity phase exists.
 * 4. Else: compute reduced peak velocity, resolve numerically.
 * 5. Fill segment durations, starting accelerations/velocities/positions.
 *
 * Complexity: O(1).
 *
 * @param prof  Input: j_max, a_max, d_max, v_max, v_start, v_end, distance.
 *              Output: t[], j[], a_start[], v_start_seg[], s_start[].
 * @return 0 on success, -1 if constraints cannot be satisfied.
 */
int maxis_scurve_compute(maxis_scurve_profile_t *prof);

/**
 * Evaluate S-curve at time t (0 <= t <= total_time).
 *
 * Piecewise integration:
 *   a(t) = a_i + j * dt
 *   v(t) = v_i + a_i*dt + 0.5*j*dt^2
 *   s(t) = s_i + v_i*dt + 0.5*a_i*dt^2 + (1/6)*j*dt^3
 *
 * Complexity: O(num_segments) for segment search, O(1) for evaluation.
 *
 * @return 0 on success, -1 if t out of range or profile invalid.
 */
int maxis_scurve_evaluate(const maxis_scurve_profile_t *prof,
                           double t,
                           maxis_traj_point_1d_t *point);

double maxis_scurve_total_time(const maxis_scurve_profile_t *prof);
double maxis_scurve_final_position(const maxis_scurve_profile_t *prof);

/* =========================================================================
 * L5 -- Trapezoidal Profile
 * ========================================================================= */

typedef struct {
    double a_max;
    double d_max;
    double v_max;
    double v_start;
    double v_end;
    double distance;
    double t_accel;
    double t_const;
    double t_decel;
    double position_accel_end;
    double position_const_end;
    int    valid;
} maxis_trapezoidal_profile_t;

int maxis_trapezoidal_compute(maxis_trapezoidal_profile_t *prof);
int maxis_trapezoidal_evaluate(const maxis_trapezoidal_profile_t *prof,
                                double t,
                                double *position,
                                double *velocity,
                                double *acceleration);

/* =========================================================================
 * L5 -- Quintic Polynomial Profile (Smooth Jerk)
 * ========================================================================= */

/**
 * Quintic (5th-order) polynomial trajectory from (p0, v0, a0) to (p1, v1, a1).
 *
 * s(t) = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5
 *
 * 6 boundary conditions fully determine the 6 coefficients.
 * Used for point-to-point moves where continuity up to acceleration is
 * required (e.g., robot joint space moves).
 */
typedef struct {
    double p0, v0, a0;
    double p1, v1, a1;
    double T;
    double c[6];
    int    valid;
} maxis_quintic_profile_t;

int maxis_quintic_compute(maxis_quintic_profile_t *prof);
int maxis_quintic_evaluate(const maxis_quintic_profile_t *prof,
                            double t,
                            double *position,
                            double *velocity,
                            double *acceleration);

/* =========================================================================
 * L2 -- Path Parameterization Utilities
 * ========================================================================= */

double maxis_distance_nd(const double *p1, const double *p2, uint32_t dim);
double maxis_path_length(const double *waypoints, uint32_t num_points, uint32_t dim);
double maxis_path_parameter(double distance_traveled, double total_length);
void maxis_linear_path_point(const double *start, const double *end,
                              double lambda, uint32_t dim, double *out);

const char* maxis_profile_type_name(maxis_profile_type_t pt);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_TRAJECTORY_H */