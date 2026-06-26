/**
 * @file trapezoidal_profile.h
 * @brief Trapezoidal Velocity Profile — Complete Lifecycle Management
 *
 * A trapezoidal velocity profile consists of three phases:
 *   1. ACCELERATION — constant positive acceleration until v_max is reached
 *   2. CONSTANT VELOCITY — cruising at v_max
 *   3. DECELERATION — constant negative acceleration to target position
 *
 * If the distance is too short to reach v_max, the profile degenerates
 * to a triangular profile (accel directly transitions to decel).
 *
 * Reference:
 *   Biagiotti, L. & Melchiorri, C. (2008). Trajectory Planning, Ch. 3.
 *   Lynch, K.M. & Park, F.C. (2017). Modern Robotics, Ch. 9.
 *   Hughes, A. & Drury, B. (2013). Electric Motors and Drives, Ch. 10.
 *
 * Knowledge Coverage:
 *   L1 — Trapezoidal profile struct, state machine, phases
 *   L2 — Acceleration-limited motion, triangular degeneration
 *   L3 — Segment switching logic, real-time evaluation
 *   L4 — Kinematics integration laws (p = p0 + v*t + 0.5*a*t²)
 *   L5 — Profile computation, on-the-fly parameter change
 *
 * Course Alignment:
 *   Berkeley ME233: Advanced Control; MIT 2.171: Digital Control
 *   CMU 24-677: Advanced Ctrl Systems; 清华: 运动控制
 */

#ifndef TRAPEZOIDAL_PROFILE_H
#define TRAPEZOIDAL_PROFILE_H

#include "profile_types.h"
#include "motion_constraints.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 — Trapezoidal Profile Descriptor
 * ========================================================================= */

/**
 * Complete descriptor for a trapezoidal velocity profile.
 *
 * Implements the canonical trapezoidal velocity profile:
 *   Phase 1 (0 → t₁): v(t) = v₀ + a_max·t,        p(t) = p₀ + v₀·t + ½·a_max·t²
 *   Phase 2 (t₁ → t₂): v(t) = v_peak,              p(t) = p₁ + v_peak·(t-t₁)
 *   Phase 3 (t₂ → t₃): v(t) = v_peak - a_max·(t-t₂), p(t) = p₂ + v_peak·(t-t₂) - ½·a_max·(t-t₂)²
 *
 * where t₁ = t_accel, t₂ = t_accel + t_cruise, t₃ = t_total.
 */
/* Named struct to allow forward declarations (e.g., in scurve_profile.h) */
typedef struct mp_trap_profile_s {
    /* --- Motion specification --- */
    double start_position;     /**< Initial position [units] */
    double target_position;    /**< Final target position [units] */
    double distance;           /**< Signed distance = target - start [units] */
    double start_velocity;     /**< Initial velocity [units/s] */
    double end_velocity;       /**< Final velocity [units/s] */

    /* --- Kinematic limits --- */
    double velocity_max;       /**< Maximum allowed velocity [units/s] */
    double acceleration;       /**< Acceleration magnitude [units/s²] */
    double deceleration;       /**< Deceleration magnitude [units/s²] */

    /* --- Computed timing --- */
    double t_accel;            /**< Acceleration phase duration [s] */
    double t_cruise;           /**< Constant velocity phase duration [s] */
    double t_decel;            /**< Deceleration phase duration [s] */
    double t_total;            /**< Total duration [s] */

    /* --- Computed kinematics --- */
    double v_peak;             /**< Peak velocity actually achieved [units/s] */
    double p_accel_end;        /**< Position at end of acceleration [units] */
    double p_cruise_end;       /**< Position at end of cruise [units] */
    double dist_accel;         /**< Distance covered in acceleration [units] */
    double dist_cruise;        /**< Distance covered in cruise [units] */
    double dist_decel;         /**< Distance covered in deceleration [units] */

    /* --- State --- */
    mp_profile_status_t status;
    int is_triangular;         /**< 1 if profile degenerated to triangular */
    int is_computed;           /**< 1 if profile has been fully computed */
} mp_trap_profile_t;

/* =========================================================================
 * L1 — Trapezoidal Profile API
 * ========================================================================= */

/**
 * Initialize a trapezoidal profile descriptor with safe defaults.
 * All timing fields set to 0, status set to IDLE.
 */
void mp_trap_init(mp_trap_profile_t *profile);

/**
 * Compute the complete trapezoidal profile parameters.
 *
 * This function determines whether the profile should be trapezoidal or
 * triangular based on whether the distance is long enough to reach v_max.
 *
 * Constraints:
 *   - distance must be non-zero
 *   - acceleration > 0
 *   - v_max > 0
 *   - initial_velocity >= 0, final_velocity >= 0
 *
 * Returns: MP_OK on success, error code otherwise.
 */
mp_result_code_t mp_trap_compute(mp_trap_profile_t *profile);

/**
 * Set the motion parameters for the profile.
 * Must call mp_trap_compute() after setting parameters.
 */
void mp_trap_set_motion(mp_trap_profile_t *profile,
                         double start_pos, double target_pos,
                         double start_vel, double end_vel,
                         double v_max, double accel, double decel);

/**
 * Evaluate the profile at a given time t.
 * Returns the trajectory point (position, velocity, acceleration) at time t.
 *
 * If t < 0, returns the start point.
 * If t > t_total, returns the end point.
 */
mp_trajectory_point_t mp_trap_evaluate(const mp_trap_profile_t *profile, double t);

/**
 * Get the current phase for a given time t.
 */
mp_segment_type_t mp_trap_current_phase(const mp_trap_profile_t *profile, double t);

/**
 * Compute the time required to reach a specified position.
 * Uses kinematic inverse: solves quadratic for the time given position.
 *
 * Returns -1.0 if the position is unreachable.
 */
double mp_trap_time_at_position(const mp_trap_profile_t *profile, double position);

/**
 * Reset the profile to IDLE state, clearing all computed values.
 */
void mp_trap_reset(mp_trap_profile_t *profile);

/* =========================================================================
 * L2 — Asymmetric Trapezoidal Profile
 * ========================================================================= */

/**
 * Asymmetric trapezoidal profile where acceleration and deceleration rates
 * differ. Common in vertical axes where gravity assists deceleration.
 */
typedef struct {
    mp_trap_profile_t base;
    double accel_rate;      /**< Acceleration rate [units/s²] (may differ from decel) */
    double decel_rate;      /**< Deceleration rate [units/s²] */
    double accel_time;      /**< Computed acceleration time [s] */
    double decel_time;      /**< Computed deceleration time [s] */
} mp_trap_asymmetric_t;

/**
 * Compute an asymmetric trapezoidal profile.
 * Acceleration and deceleration times may differ.
 */
mp_result_code_t mp_trap_asym_compute(mp_trap_asymmetric_t *profile);

/**
 * Evaluate asymmetric profile at time t.
 */
mp_trajectory_point_t mp_trap_asym_evaluate(const mp_trap_asymmetric_t *profile, double t);

/* =========================================================================
 * L5 — Profile Comparison and Diagnostics
 * ========================================================================= */

/**
 * Compute the total distance traveled by a trapezoidal profile.
 * Performs analytic integration of the velocity profile.
 *
 * Verify: distance = ∫₀^{t_total} v(t) dt
 */
double mp_trap_total_distance(const mp_trap_profile_t *profile);

/**
 * Compute the RMS velocity of the profile.
 * Useful for thermal/motor sizing calculations.
 *
 * v_rms = sqrt( (1/t_total) * ∫₀^{t_total} v²(t) dt )
 */
double mp_trap_rms_velocity(const mp_trap_profile_t *profile);

/**
 * Compute the peak power required (proportional to peak force × velocity).
 * Assuming F = m*a profile, P_peak = m * a_max * v_peak.
 * Returns the normalized value a_max * v_peak (multiply by mass for actual power).
 */
double mp_trap_peak_power_factor(const mp_trap_profile_t *profile);

/**
 * Debug dump of trapezoidal profile to a human-readable string.
 */
void mp_trap_dump(const mp_trap_profile_t *profile, char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif

#endif /* TRAPEZOIDAL_PROFILE_H */
