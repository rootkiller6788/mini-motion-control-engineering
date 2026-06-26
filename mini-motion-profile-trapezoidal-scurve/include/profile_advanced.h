/**
 * @file profile_advanced.h
 * @brief Advanced Motion Profiles — Polynomial, Spline, and Blending
 *
 * Extends basic trapezoidal and S-curve profiles with:
 *   - Polynomial profiles (quintic, septic) for ultra-smooth motion
 *   - Linear segment blending with polynomial transitions
 *   - Velocity matching for conveyor tracking
 *   - Feed-forward optimization for minimum tracking error
 *
 * Reference:
 *   Biagiotti, L. & Melchiorri, C. (2008). Trajectory Planning, Ch. 2-4.
 *   Spong, M.W. et al. (2006). Robot Modeling and Control, Ch. 6.
 *   Siciliano, B. & Khatib, O. (2016). Springer Handbook of Robotics, Ch. 8.
 *
 * Knowledge Coverage:
 *   L5 — Polynomial interpolation, spline-based profiles
 *   L6 — Point-to-point with via points, velocity matching
 *   L7 — Industrial CNC/robot applications
 *   L8 — Online trajectory modification, snap-limited profiles
 *
 * Course Alignment:
 *   Stanford ENGR205: Process Control; CMU 24-677: Advanced Control
 *   Georgia Tech ECE 6550: Nonlinear Control; 清华: 运动控制
 */

#ifndef PROFILE_ADVANCED_H
#define PROFILE_ADVANCED_H

#include "profile_types.h"
#include "motion_constraints.h"
#include "trapezoidal_profile.h"
#include "scurve_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L5 — Polynomial Motion Profiles (Quintic and Septic)
 * ========================================================================= */

/**
 * Quintic (5th-order) polynomial profile.
 *
 * Position: p(t) = a₀ + a₁t + a₂t² + a₃t³ + a₄t⁴ + a₅t⁵
 *
 * Boundary conditions (6 constraints → 6 coefficients):
 *   p(0) = p₀,  v(0) = v₀,  a(0) = a₀
 *   p(T) = pf,  v(T) = vf,  a(T) = af
 *
 * Advantage: C² continuity at boundaries (continuous acceleration).
 * Disadvantage: No jerk limits — may exceed actuator capabilities.
 */
typedef struct {
    double a0, a1, a2, a3, a4, a5;  /**< Polynomial coefficients */
    double duration;                 /**< Move duration [s] */
    double p_start, p_end;           /**< Start and end positions */
    double v_start, v_end;           /**< Start and end velocities */
    double a_start, a_end;           /**< Start and end accelerations */
    int is_computed;
} mp_quintic_profile_t;

/**
 * Compute quintic polynomial coefficients from boundary conditions.
 *
 * Given: p(0), v(0), a(0), p(T), v(T), a(T)
 * Solve the 6×6 linear system for a₀..a₅:
 *
 *   a₀ = p₀
 *   a₁ = v₀
 *   a₂ = a₀ / 2
 *   a₃ = [20·Δp - (8·vf + 12·v₀)·T - (3·a₀ - af)·T²] / (2·T³)
 *   a₄ = [−30·Δp + (14·vf + 16·v₀)·T + (3·a₀ - 2·af)·T²] / (2·T⁴)
 *   a₅ = [12·Δp - 6·(vf + v₀)·T - (a₀ - af)·T²] / (2·T⁵)
 *
 * where Δp = pf - p₀
 */
mp_result_code_t mp_quintic_compute(mp_quintic_profile_t *profile);

/**
 * Evaluate quintic profile at time t.
 */
mp_trajectory_point_t mp_quintic_evaluate(const mp_quintic_profile_t *profile, double t);

/**
 * Initialize quintic profile.
 */
void mp_quintic_init(mp_quintic_profile_t *profile);

/* =========================================================================
 * L5 — Septic (7th-order) Polynomial — Snap-Limited Motion
 * ========================================================================= */

/**
 * Septic polynomial profile (7th order).
 *
 * p(t) = a₀ + a₁t + a₂t² + a₃t³ + a₄t⁴ + a₅t⁵ + a₆t⁶ + a₇t⁷
 *
 * 8 boundary conditions: p, v, a, j at t=0 and t=T.
 * Provides C³ continuity — continuous jerk — for ultra-smooth motion.
 * Used in high-precision applications (semiconductor manufacturing, optics).
 */
typedef struct {
    double a0, a1, a2, a3, a4, a5, a6, a7;
    double duration;
    double p_start, p_end;
    double v_start, v_end;
    double a_start, a_end;
    double j_start, j_end;   /**< Jerk boundary conditions [units/s³] */
    int is_computed;
} mp_septic_profile_t;

/**
 * Compute septic polynomial from 8 boundary conditions.
 */
mp_result_code_t mp_septic_compute(mp_septic_profile_t *profile);

/**
 * Evaluate septic profile at time t.
 */
mp_trajectory_point_t mp_septic_evaluate(const mp_septic_profile_t *profile, double t);

/**
 * Initialize septic profile.
 */
void mp_septic_init(mp_septic_profile_t *profile);

/* =========================================================================
 * L6 — Linear Segment with Polynomial Blends
 * ========================================================================= */

/**
 * Via-point waypoint for multi-segment path planning.
 * Complex paths are decomposed into linear segments connected
 * by polynomial blend zones.
 */
typedef struct {
    double position;          /**< Waypoint position [units] */
    double velocity;          /**< Through-velocity at waypoint (0 = stop) [units/s] */
    double blend_radius;      /**< Distance before waypoint to start blending [units] */
} mp_via_point_t;

/**
 * A single linear segment with polynomial blend at entry and exit.
 *
 * Blend types:
 *   - Parabolic blend (constant acceleration)
 *   - Quintic blend (C² continuous)
 */
typedef enum {
    MP_BLEND_PARABOLIC = 0,
    MP_BLEND_QUINTIC   = 1,
    MP_BLEND_SCURVE    = 2
} mp_blend_type_t;

/**
 * Linear segment with entry/exit blends.
 */
typedef struct {
    double p_start, p_end;          /**< Segment start and end positions [units] */
    double v_desired;               /**< Desired constant velocity in linear segment [units/s] */
    double a_blend;                 /**< Constant acceleration for parabolic blend [units/s²] */
    double j_blend;                 /**< Jerk for S-curve blend [units/s³] */
    double t_blend_entry;           /**< Entry blend duration [s] */
    double t_blend_exit;            /**< Exit blend duration [s] */
    double t_linear;                /**< Linear segment duration [s] */
    double t_total;                 /**< Total segment duration [s] */
    mp_blend_type_t blend_type;
    mp_quintic_profile_t entry_blend;  /**< Entry blend (if quintic) */
    mp_quintic_profile_t exit_blend;   /**< Exit blend (if quintic) */
    int is_computed;
} mp_linear_blend_segment_t;

/**
 * Through-point path: chain of linear segments with blends.
 */
typedef struct {
    mp_linear_blend_segment_t *segments;
    int num_segments;
    mp_via_point_t *via_points;  /**< Via points (num_segments+1) */
    double total_time;
    int is_computed;
} mp_blended_path_t;

/**
 * Compute a blended path through via points.
 *
 * Algorithm:
 *   1. For each segment, determine the linear velocity
 *   2. At each via point, compute the blend region duration
 *   3. For parabolic blends: t_blend = v_desired / a_blend
 *   4. For quintic blends: solve for polynomial coefficients
 *   5. Assemble segments into continuous path
 */
mp_result_code_t mp_blended_path_compute(mp_blended_path_t *path, int num_segments);

/**
 * Evaluate blended path at time t.
 */
mp_trajectory_point_t mp_blended_path_evaluate(const mp_blended_path_t *path, double t);

/* =========================================================================
 * L8 — Online Trajectory Modification
 * ========================================================================= */

/**
 * Online trajectory modifier — allows on-the-fly target changes.
 *
 * When a new target arrives during motion, the modifier computes
 * a smooth transition from the current state to the new target,
 * respecting velocity, acceleration, and jerk limits.
 */
typedef struct {
    double current_position;
    double current_velocity;
    double current_acceleration;
    double current_jerk;
    double target_position;
    double target_velocity;
    mp_constraint_set_t constraints;
    mp_scurve_profile_t transition_profile;
    double transition_elapsed;  /**< Elapsed time in current transition [s] */
    mp_profile_status_t status;
    int transition_active;
} mp_online_modifier_t;

/**
 * Initialize online trajectory modifier.
 */
void mp_online_modifier_init(mp_online_modifier_t *mod,
                               const mp_constraint_set_t *constraints);

/**
 * Set a new target during motion.
 * The modifier computes a smooth S-curve transition from current state
 * to the new target.
 *
 * Returns MP_OK if the transition was successfully computed.
 */
mp_result_code_t mp_online_modifier_set_target(mp_online_modifier_t *mod,
                                                  double new_target,
                                                  double new_target_vel);

/**
 * Update the modifier state (call each control cycle).
 * Returns the current trajectory setpoint for the transition.
 */
mp_trajectory_point_t mp_online_modifier_update(mp_online_modifier_t *mod, double dt);

/**
 * Check if the transition is complete.
 */
int mp_online_modifier_is_done(const mp_online_modifier_t *mod);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_ADVANCED_H */
