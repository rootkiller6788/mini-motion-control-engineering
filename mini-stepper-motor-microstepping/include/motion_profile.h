/**
 * @file motion_profile.h
 * @brief Motion Profile Generation - Trapezoidal, S-Curve, Jerk-Limited
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L3 Engineering Structures, L5 Algorithms, L6 Canonical Problems
 *
 * Provides trajectory planning for stepper motors:
 *  - Trapezoidal profile (constant accel/velocity/decel)
 *  - S-curve profile (jerk-limited, smoother motion)
 *  - Continuous velocity profiling
 *
 * Position profile equations:
 *   Trapezoidal: a(t) = +/- a_max, v(t) = v0 +/- a_max*t, s(t) = v0*t +/- a_max*t^2/2
 *   S-curve: j(t) = +/- j_max, a(t) = a0 +/- j_max*t, v(t) = integral of a, s(t) = integral of v
 *
 * Reference: Biagiotti & Melchiorri, Trajectory Planning for Automatic Machines (2008)
 *            Khalil & Dombre, Modeling, Identification and Control of Robots (2002)
 * Curriculum: MIT 2.171, Stanford ENGR205, CMU 24-677, Georgia Tech AE 6530
 */

#ifndef MOTION_PROFILE_H
#define MOTION_PROFILE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * L3: Motion Profile Types
 * ======================================================================== */

typedef enum {
    PROFILE_TYPE_TRAPEZOIDAL = 0,
    PROFILE_TYPE_SCURVE = 1,
    PROFILE_TYPE_SCURVE_SMOOTH = 2,
    PROFILE_TYPE_CUSTOM = 3
} motion_profile_type_t;

typedef enum {
    PROFILE_PHASE_IDLE = 0,
    PROFILE_PHASE_ACCEL = 1,
    PROFILE_PHASE_CONST_VEL = 2,
    PROFILE_PHASE_DECEL = 3,
    PROFILE_PHASE_COMPLETE = 4
} motion_profile_phase_t;

/* ========================================================================
 * L3: Motion Constraints
 * ======================================================================== */

typedef struct {
    double max_velocity;
    double max_acceleration;
    double max_deceleration;
    double max_jerk;
    double start_velocity;
    double end_velocity;
    double target_position;
    int    use_jerk_limit;
} motion_constraints_t;

/* ========================================================================
 * L3: Trapezoidal Profile Definition
 * ======================================================================== */

typedef struct {
    double accel_time;
    double const_vel_time;
    double decel_time;
    double total_time;
    double accel_distance;
    double const_vel_distance;
    double decel_distance;
    double total_distance;
    double peak_velocity;
    double accel_jerk;
    double decel_jerk;
} trapezoidal_params_t;

/* ========================================================================
 * L5: S-Curve Profile Definition
 * ======================================================================== */

typedef struct {
    double t_j1;
    double t_a;
    double t_j2;
    double t_v;
    double t_j3;
    double t_d;
    double t_j4;
    double total_time;
    double distance_j1;
    double distance_a;
    double distance_j2;
    double distance_v;
    double distance_j3;
    double distance_d;
    double distance_j4;
    double total_distance;
    double peak_velocity;
    double peak_acceleration;
} scurve_params_t;

/* ========================================================================
 * L5: Motion Profile State (Runtime)
 * ======================================================================== */

typedef struct {
    motion_profile_type_t  profile_type;
    motion_profile_phase_t phase;
    motion_constraints_t   constraints;

    double elapsed_time;
    double current_position;
    double current_velocity;
    double current_acceleration;
    double current_jerk;

    int profile_complete;
    int profile_error;

    union {
        trapezoidal_params_t trap;
        scurve_params_t      scurve;
    } params;
} motion_profile_state_t;

/* ========================================================================
 * L5: Motion Profile API
 * ======================================================================== */

int motion_profile_plan_trapezoidal(motion_profile_state_t *profile,
                                     const motion_constraints_t *constraints);

int motion_profile_plan_scurve(motion_profile_state_t *profile,
                                const motion_constraints_t *constraints);

int motion_profile_evaluate(motion_profile_state_t *profile,
                             double dt_s,
                             double *position,
                             double *velocity,
                             double *acceleration);

int motion_profile_reset(motion_profile_state_t *profile,
                          const motion_constraints_t *constraints);

double motion_profile_total_time(const motion_profile_state_t *profile);

double motion_profile_position_at_time(const motion_profile_state_t *profile,
                                        double t);

double motion_profile_velocity_at_time(const motion_profile_state_t *profile,
                                        double t);

double motion_profile_acceleration_at_time(const motion_profile_state_t *profile,
                                            double t);

int motion_profile_is_complete(const motion_profile_state_t *profile);

double motion_profile_remaining_distance(const motion_profile_state_t *profile);

double motion_profile_remaining_time(const motion_profile_state_t *profile);

int motion_profile_validate_constraints(const motion_constraints_t *constraints);

double motion_profile_compute_min_time(double distance,
                                        const motion_constraints_t *constraints);

int motion_profile_plan_trapezoidal_hard(motion_profile_state_t *profile,
                                          double target_pos, double max_vel,
                                          double max_accel, double start_vel,
                                          double end_vel);

int motion_profile_to_microstep_sequence(const motion_profile_state_t *profile,
                                          double steps_per_unit,
                                          uint32_t *step_sequence,
                                          uint32_t max_steps,
                                          uint32_t *num_steps);

double motion_profile_interpolate_scurve_position(double t,
                                                   const scurve_params_t *params);

double motion_profile_interpolate_scurve_velocity(double t,
                                                   const scurve_params_t *params);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_PROFILE_H */