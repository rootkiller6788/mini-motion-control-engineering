/**
 * @file motion_constraints.h
 * @brief Motion Constraints — Velocity, Acceleration, Jerk Limits and Feasibility
 *
 * Reference:
 *   Siciliano, B. et al. (2009). Robotics: Modelling, Planning and Control.
 *   Craig, J.J. (2005). Introduction to Robotics, 3rd Ed. — Ch. 7 Trajectory Generation
 *   Hughes, A. & Drury, B. (2013). Electric Motors and Drives, 4th Ed. — Ch. 10 Motion Control
 *
 * Knowledge Coverage:
 *   L1 — Constraint set definitions (v_max, a_max, j_max)
 *   L2 — Feasibility conditions for trapezoidal and S-curve profiles
 *   L3 — Phase timing computation under constraints
 *   L4 — Minimum-time path planning with bounds
 *
 * Course Alignment:
 *   MIT 2.171: Digital Control; Georgia Tech ECE 6550: Nonlinear Control
 *   RWTH Aachen: Industrial Control Systems; 清华: 运动控制
 */

#ifndef MOTION_CONSTRAINTS_H
#define MOTION_CONSTRAINTS_H

#include "profile_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 — Motion Constraint Structure
 * ========================================================================= */

/**
 * Complete set of kinematic constraints for a single axis.
 *
 * All limits are expressed in absolute value (symmetric).
 * For asymmetric applications, use mp_asymmetric_constraints_t.
 */
typedef struct {
    double velocity_max;       /**< Maximum velocity magnitude [units/s] */
    double velocity_min;       /**< Minimum velocity (for asymmetric, typically -|v_min|) [units/s] */
    double acceleration_max;   /**< Maximum acceleration magnitude [units/s²] */
    double acceleration_min;   /**< Minimum acceleration (asymmetric) [units/s²] */
    double deceleration_max;   /**< Maximum deceleration magnitude (may differ from accel) [units/s²] */
    double jerk_max;           /**< Maximum jerk magnitude [units/s³] */
    double position_max;       /**< Upper position limit [units] */
    double position_min;       /**< Lower position limit [units] */
    double sample_time;        /**< Recommended sampling/update interval [s] */
} mp_constraint_set_t;

/**
 * Asymmetric constraint set — for axes where acceleration and deceleration
 * limits differ (e.g., vertical axis with gravity assist/resist).
 */
typedef struct {
    mp_constraint_set_t base;
    double accel_positive_max;  /**< Positive direction max acceleration [units/s²] */
    double accel_negative_max;  /**< Negative direction max acceleration [units/s²] */
    double jerk_positive_max;   /**< Positive direction max jerk [units/s³] */
    double jerk_negative_max;   /**< Negative direction max jerk [units/s³] */
} mp_asymmetric_constraints_t;

/* =========================================================================
 * L1 — Motion Target Specification
 * ========================================================================= */

/**
 * Desired motion for profile generation.
 * Specifies target distance, boundary velocities, and end condition.
 */
typedef struct {
    double target_position;       /**< Absolute target position [units] */
    double target_distance;       /**< Relative distance to move [units] (alternative to target_position) */
    double initial_velocity;      /**< Starting velocity [units/s] (typically 0) */
    double final_velocity;        /**< Desired ending velocity [units/s] (typically 0 for stop) */
    mp_end_condition_t end_cond;  /**< How to treat the end condition */
} mp_motion_params_t;

/* =========================================================================
 * L1 — Feasibility Diagnostic Structure
 * ========================================================================= */

/** Result of checking whether a profile is feasible under constraints */
typedef struct {
    int feasible;                  /**< 1 if reachable, 0 otherwise */
    mp_result_code_t failure_code; /**< If not feasible, why */
    double min_time_possible;      /**< Absolute minimum time given constraints [s] */
    double required_acceleration;  /**< Acceleration needed if v_max limiting [units/s²] */
    double required_velocity;      /**< Velocity needed if a_max limiting [units/s] */
    double required_jerk;          /**< Jerk needed for S-curve [units/s³] */
    char diagnostic[256];          /**< Human-readable explanation */
} mp_feasibility_result_t;

/* =========================================================================
 * L2 — Profile Shape Classification
 * ========================================================================= */

/**
 * Classifies whether a trapezoidal profile under given constraints
 * will be triangular (no constant velocity phase) or trapezoidal.
 */
typedef enum {
    MP_SHAPE_TRIANGULAR     = 0,
    MP_SHAPE_TRAPEZOIDAL    = 1,
    MP_SHAPE_SCURVE_FULL    = 2,
    MP_SHAPE_SCURVE_PARTIAL = 3,
    MP_SHAPE_INFEASIBLE     = 4
} mp_profile_shape_t;

/* =========================================================================
 * L2 — Phase Time Computation Results
 * ========================================================================= */

/**
 * Computed phase times for a trapezoidal velocity profile.
 *
 * Phase diagram:
 *   Phase 1 (accel): 0 → t1,   constant acceleration +a_max
 *   Phase 2 (cruise): t1 → t2, constant velocity v_max
 *   Phase 3 (decel): t2 → t3,  constant deceleration -a_max
 */
typedef struct {
    double t_accel;         /**< Acceleration phase duration [s] */
    double t_cruise;        /**< Constant velocity phase duration [s] */
    double t_decel;         /**< Deceleration phase duration [s] */
    double t_total;         /**< Total profile time [s] = t_accel + t_cruise + t_decel */
    double v_peak;          /**< Peak velocity actually reached [units/s] */
    double dist_accel;      /**< Distance covered during acceleration [units] */
    double dist_cruise;     /**< Distance covered during constant velocity [units] */
    double dist_decel;      /**< Distance covered during deceleration [units] */
    mp_profile_shape_t shape;
} mp_trap_phase_times_t;

/**
 * Computed phase times for an S-curve (jerk-limited) velocity profile.
 *
 * Full 7-phase S-curve:
 *   1. Jerk-up   (+j_max):   a goes 0 → a_max
 *   2. Const-accel (+a_max):  v increases linearly
 *   3. Jerk-down (-j_max):   a goes a_max → 0
 *   4. Const-vel  (v_max):   cruise
 *   5. Jerk-up   (-j_max):   a goes 0 → -a_max (decel jerk-up)
 *   6. Const-decel (-a_max): v decreases linearly
 *   7. Jerk-down (+j_max):   a goes -a_max → 0
 */
typedef struct {
    double Tj1;  /**< Phase 1: acceleration jerk-up time [s] */
    double Ta;   /**< Phase 2: constant acceleration time [s] */
    double Tj2;  /**< Phase 3: acceleration jerk-down time [s] */
    double Tv;   /**< Phase 4: constant velocity time [s] */
    double Tj3;  /**< Phase 5: deceleration jerk-up time [s] */
    double Td;   /**< Phase 6: constant deceleration time [s] */
    double Tj4;  /**< Phase 7: deceleration jerk-down time [s] */
    double Ttotal; /**< Total profile time [s] */
    double v_peak; /**< Peak velocity reached [units/s] */
    double a_peak; /**< Peak acceleration reached [units/s²] */
    mp_profile_shape_t shape;
    int active_phases; /**< Number of non-zero-duration phases (3..7) */
} mp_scurve_phase_times_t;

/* =========================================================================
 * L3 & L4 — Constraint Checking and Feasibility Functions
 * ========================================================================= */

/**
 * Initialize a constraint set with safe defaults.
 * All limits are set to conservative values.
 */
void mp_constraints_init(mp_constraint_set_t *c);

/**
 * Validate that a constraint set is self-consistent and physically meaningful.
 * Returns 1 if valid, 0 otherwise.
 */
int mp_constraints_is_valid(const mp_constraint_set_t *c);

/**
 * Check feasibility — can this motion be executed under these constraints?
 * Computes required velocities, accelerations, and minimum time.
 *
 * Theorem (Minimum Motion Time):
 *   For trapezoidal profile, t_min = 2*sqrt(distance/a_max) when triangular,
 *   or t_min = distance/v_max + v_max/a_max for trapezoidal.
 *
 * Theorem (S-curve Lower Bound):
 *   For S-curve with jerk limit j_max, the minimum transition time from
 *   v_initial to v_final under acceleration a_max is:
 *     t_transition >= (v_final - v_initial)/a_max + a_max/j_max
 */
mp_feasibility_result_t mp_check_feasibility_trap(
    const mp_motion_params_t *motion,
    const mp_constraint_set_t *constraints);

mp_feasibility_result_t mp_check_feasibility_scurve(
    const mp_motion_params_t *motion,
    const mp_constraint_set_t *constraints);

/**
 * Compute phase times for a trapezoidal profile given distance and constraints.
 * Handles both triangular and trapezoidal cases automatically.
 *
 * Mathematical derivation:
 *   d = v0*t_accel + 0.5*a_max*t_accel² + v_peak*t_cruise + v_peak*t_decel - 0.5*a_max*t_decel²
 *   where v_peak = min(v_max, v0 + a_max*t_accel) and t_accel = t_decel in symmetric case.
 */
mp_trap_phase_times_t mp_compute_trap_phase_times(
    double distance, double v0, double vf,
    const mp_constraint_set_t *constraints);

/**
 * Compute phase times for an S-curve (jerk-limited) profile.
 *
 * Key formula (Phase time with jerk limit):
 *   Time to ramp acceleration from 0 to a_max with j_max: Tj = a_max / j_max
 *   The full acceleration phase (including jerk-up/down) delivers velocity change:
 *     delta_v = a_max * (Tj + Ta)  where Tj = a_max/j_max
 *   Total acceleration distance:
 *     dist_accel = 0.5 * delta_v * (Tj + Ta + Tj/2)
 *
 * The algorithm handles 5 cases:
 *   Case A: distance > 2*dist_accel_min → full 7-phase S-curve with cruise
 *   Case B: distance = 2*dist_accel_min → 6-phase (no cruise)
 *   Case C: distance < 2*dist_accel_min → reduced accel (no const-accel phases)
 *   Case D: distance very short → reduced jerk phases only
 *   Case E: infeasible → distance too short for given constraints
 */
mp_scurve_phase_times_t mp_compute_scurve_phase_times(
    double distance, double v0, double vf,
    const mp_constraint_set_t *constraints);

/**
 * Classify the shape of a trapezoidal profile (triangular vs trapezoidal).
 */
mp_profile_shape_t mp_classify_trap_shape(
    double distance, double v0, double vf,
    const mp_constraint_set_t *constraints);

/**
 * Classify the shape of an S-curve profile.
 */
mp_profile_shape_t mp_classify_scurve_shape(
    double distance, double v0, double vf,
    const mp_constraint_set_t *constraints);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_CONSTRAINTS_H */
