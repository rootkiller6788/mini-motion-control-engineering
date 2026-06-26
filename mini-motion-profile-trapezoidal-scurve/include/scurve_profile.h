/**
 * @file scurve_profile.h
 * @brief S-Curve (Jerk-Limited) Velocity Profile — Complete Implementation
 *
 * The S-curve profile eliminates the discontinuous acceleration of the trapezoidal
 * profile by limiting jerk (the derivative of acceleration). This produces smoother
 * motion with less mechanical vibration and wear.
 *
 * A full S-curve has 7 phases:
 *   1. ACCELERATION JERK-UP:   jerk = +j_max,  a: 0 → a_max,  j: +j_max
 *   2. ACCELERATION CONSTANT:  jerk = 0,       a: a_max,      j: 0
 *   3. ACCELERATION JERK-DOWN: jerk = -j_max,  a: a_max → 0,  j: -j_max
 *   4. CONSTANT VELOCITY:      jerk = 0,       a: 0,          j: 0  (cruise)
 *   5. DECELERATION JERK-UP:   jerk = -j_max,  a: 0 → -a_max, j: -j_max
 *   6. DECELERATION CONSTANT:  jerk = 0,       a: -a_max,     j: 0
 *   7. DECELERATION JERK-DOWN: jerk = +j_max,  a: -a_max → 0, j: +j_max
 *
 * For short moves, some phases collapse (5-phase, 4-phase, or even 3-phase).
 *
 * Reference:
 *   Biagiotti, L. & Melchiorri, C. (2008). Trajectory Planning, Ch. 3.3.
 *   Siciliano, B. et al. (2009). Robotics, Ch. 4.
 *   Nguyen, K.D. et al. (2008). "On Algorithms for Planning S-Curve Motion Profiles."
 *     International Journal of Advanced Robotic Systems.
 *
 * Knowledge Coverage:
 *   L1 — S-curve profile struct, 7-phase taxonomy, jerk definition
 *   L2 — Jerk-limited motion, smoothness vs. productivity tradeoff
 *   L3 — Phase state machine, segment switching logic
 *   L4 — Jerk integration laws: a(t)=∫j dt, v(t)=∫a dt, p(t)=∫v dt
 *   L5 — Phase time computation, multi-case handling
 *
 * Course Alignment:
 *   Stanford ENGR205: Process Control; Berkeley ME233: Advanced Control
 *   Purdue ME 575: Industrial Control; 清华: 运动控制
 */

#ifndef SCURVE_PROFILE_H
#define SCURVE_PROFILE_H

#include "profile_types.h"
#include "motion_constraints.h"

/* Forward declaration: struct mp_trap_profile_s is defined in trapezoidal_profile.h */
struct mp_trap_profile_s;
typedef struct mp_trap_profile_s mp_trap_profile_t;

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 — S-Curve Profile Descriptor
 * ========================================================================= */

/**
 * Complete descriptor for an S-curve (jerk-limited) velocity profile.
 *
 * The S-curve guarantees continuous acceleration (C1 continuity of velocity,
 * C0 continuity of acceleration), significantly reducing mechanical resonance
 * excitation compared to trapezoidal profiles.
 *
 * Key kinematic relationships:
 *   j(t) = piecewise constant (±j_max or 0)
 *   a(t) = a(t₀) + ∫_{t₀}^t j(τ) dτ
 *   v(t) = v(t₀) + ∫_{t₀}^t a(τ) dτ
 *   p(t) = p(t₀) + ∫_{t₀}^t v(τ) dτ
 */
typedef struct {
    /* --- Motion specification --- */
    double start_position;
    double target_position;
    double distance;
    double start_velocity;
    double end_velocity;

    /* --- Kinematic limits --- */
    double velocity_max;
    double acceleration_max;
    double deceleration_max;
    double jerk_max;           /**< Maximum jerk magnitude [units/s³] */

    /* --- Phase times (7-phase model) --- */
    double Tj1;  /**< Phase 1: accel jerk-up [s] */
    double Ta;   /**< Phase 2: const accel [s] */
    double Tj2;  /**< Phase 3: accel jerk-down [s] */
    double Tv;   /**< Phase 4: const velocity [s] */
    double Tj3;  /**< Phase 5: decel jerk-up [s] */
    double Td;   /**< Phase 6: const decel [s] */
    double Tj4;  /**< Phase 7: decel jerk-down [s] */
    double t_total;

    /* --- Phase boundary times (cumulative, for fast lookups) --- */
    double t_phase[9]; /**< Phase start times t_phase[0]=0, ..., t_phase[8]=t_total */

    /* --- Computed kinematics --- */
    double v_peak;
    double a_peak;
    mp_profile_shape_t shape;
    int active_phases;  /**< Number of phases with non-zero duration (3..7) */

    /* --- State --- */
    mp_profile_status_t status;
    int is_computed;
} mp_scurve_profile_t;

/* =========================================================================
 * L1 — S-Curve Profile API
 * ========================================================================= */

/**
 * Initialize an S-curve profile descriptor.
 */
void mp_scurve_init(mp_scurve_profile_t *profile);

/**
 * Set motion parameters for the S-curve profile.
 */
void mp_scurve_set_motion(mp_scurve_profile_t *profile,
                           double start_pos, double target_pos,
                           double start_vel, double end_vel,
                           double v_max, double a_max, double d_max,
                           double j_max);

/**
 * Compute the complete S-curve profile parameters.
 *
 * Algorithm (from Biagiotti & Melchiorri, 2008, Sec. 3.3.2):
 *   1. Determine if v_max can be reached (check distance vs. accel distance).
 *   2. If yes: compute 7-phase profile with Tv > 0.
 *   3. If no: reduce peak velocity until phases fit, possibly remove phases.
 *   4. If still infeasible: reduce peak acceleration (jerk-limited triangular).
 *   5. Verify all phase times are non-negative.
 *
 * Returns MP_OK on success.
 */
mp_result_code_t mp_scurve_compute(mp_scurve_profile_t *profile);

/**
 * Evaluate the S-curve profile at time t, returning full trajectory point.
 *
 * Performs analytic integration of jerk piece by piece through the phases.
 * Phase identification is O(1) via binary search on phase boundary times.
 */
mp_trajectory_point_t mp_scurve_evaluate(const mp_scurve_profile_t *profile, double t);

/**
 * Get the current phase type at time t.
 */
mp_segment_type_t mp_scurve_current_phase(const mp_scurve_profile_t *profile, double t);

/**
 * Reset the S-curve profile to initial state.
 */
void mp_scurve_reset(mp_scurve_profile_t *profile);

/* =========================================================================
 * L2 — S-Curve Variant: Double-S (7-segment with symmetric jerk)
 * ========================================================================= */

/**
 * Symmetric S-curve where acceleration jerk phases are equal in duration
 * and magnitude. This is the most common industrial implementation.
 *
 * Tj1 = Tj2 = Tj3 = Tj4 = Tj  (all jerk transitions take equal time)
 * Ta = Td (symmetric accel/decel)
 */
typedef struct {
    mp_scurve_profile_t base;
    double Tj;           /**< Common jerk transition time [s] */
    double Tacc;         /**< Common accel/decel constant time [s] */
    int is_symmetric;
} mp_scurve_symmetric_t;

/**
 * Compute a symmetric S-curve profile (simplified, common in industry).
 * This is the S-curve typically implemented in servo drives.
 *
 * The symmetric constraint Tj1=Tj2=Tj3=Tj4 simplifies the computation from
 * 7 degrees of freedom to just 3: Tj, Tacc, Tv.
 */
mp_result_code_t mp_scurve_sym_compute(mp_scurve_symmetric_t *profile);

/**
 * Evaluate symmetric S-curve at time t.
 */
mp_trajectory_point_t mp_scurve_sym_evaluate(const mp_scurve_symmetric_t *profile, double t);

/* =========================================================================
 * L3 — Phase Boundary Array — Precomputed for O(1) Phase Lookup
 * ========================================================================= */

/**
 * Build the phase boundary time array after profile computation.
 * Called internally by mp_scurve_compute(), exposed for testing.
 *
 * t_phase[0] = 0
 * t_phase[1] = Tj1
 * t_phase[2] = Tj1 + Ta
 * t_phase[3] = Tj1 + Ta + Tj2
 * t_phase[4] = Tj1 + Ta + Tj2 + Tv
 * t_phase[5] = Tj1 + Ta + Tj2 + Tv + Tj3
 * t_phase[6] = Tj1 + Ta + Tj2 + Tv + Tj3 + Td
 * t_phase[7] = Tj1 + Ta + Tj2 + Tv + Tj3 + Td + Tj4 = t_total
 */
void mp_scurve_build_phase_boundaries(mp_scurve_profile_t *profile);

/* =========================================================================
 * L5 — Advanced S-Curve Utilities
 * ========================================================================= */

/**
 * Compute total distance from S-curve kinematics.
 * Verifies that the profile covers the correct distance.
 */
double mp_scurve_total_distance(const mp_scurve_profile_t *profile);

/**
 * Compute RMS jerk of the profile (measure of motion smoothness).
 * Lower RMS jerk → smoother motion → less vibration excitation.
 *
 * j_rms = sqrt((1/t_total) * sum(∫_{phase} j²(t) dt))
 *
 * For S-curve: j_rms = j_max * sqrt(4*Tj / t_total) (when all Tj equal)
 */
double mp_scurve_rms_jerk(const mp_scurve_profile_t *profile);

/**
 * Compute the jerk energy (integral of squared jerk) — a smoothness metric.
 * Jerk energy E_j = ∫₀^{t_total} j²(t) dt = j_max² * (4 * Tj) for symmetric case.
 */
double mp_scurve_jerk_energy(const mp_scurve_profile_t *profile);

/**
 * Compare S-curve vs. trapezoidal profile for the same distance/constraints.
 * Returns the ratio of total times: t_scurve / t_trap.
 * Typically 1.0 < ratio < 1.5 for reasonable configurations.
 */
double mp_scurve_time_penalty_vs_trap(const mp_scurve_profile_t *scurve,
                                        const mp_trap_profile_t *trap);

/**
 * Debug dump of S-curve profile.
 */
void mp_scurve_dump(const mp_scurve_profile_t *profile, char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif

#endif /* SCURVE_PROFILE_H */
