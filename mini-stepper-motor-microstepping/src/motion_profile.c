/**
 * @file motion_profile.c
 * @brief Motion Profile Implementation - Trapezoidal, S-Curve Trajectories
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L3 Engineering Structures, L5 Algorithms, L6 Canonical Problems
 *
 * Implements trajectory planning for stepper motor positioning:
 *   1. Trapezoidal velocity profile (constant acceleration)
 *   2. S-curve velocity profile (jerk-limited, 7-segment)
 *   3. Profile evaluation and interpolation
 *
 * Trapezoidal Profile Equations:
 *   Phase 1 (accel):  a(t)=a_max,  v(t)=v0+a_max*t,  s(t)=v0*t+a_max*t^2/2
 *   Phase 2 (cruise): a(t)=0,      v(t)=v_max,         s(t)=s1+v_max*t
 *   Phase 3 (decel):  a(t)=-a_max, v(t)=v_max-a_max*t, s(t)=s2+v_max*t-a_max*t^2/2
 *
 * S-Curve Profile (7-segment):
 *   1. Jerk to +a_max    2. Constant +a_max    3. Jerk to 0
 *   4. Constant velocity  5. Jerk to -a_max    6. Constant -a_max
 *   7. Jerk to 0
 *
 * Reference: Biagiotti & Melchiorri, Trajectory Planning (2008), Ch.3-4
 * Curriculum: MIT 2.171, CMU 24-677, Georgia Tech AE 6530
 */

#include "motion_profile.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ========================================================================
 * L5: Trapezoidal Profile Planning
 * ======================================================================== */

/**
 * motion_profile_plan_trapezoidal: Plan trapezoidal velocity profile.
 *
 * Given constraints (max velocity, acceleration, target distance),
 * computes the three phases of a trapezoidal profile.
 *
 * Algorithm:
 *   1. Check if target distance requires triangular profile (no cruise)
 *      Condition: distance < v_max^2 / a_max  (can't reach v_max)
 *   2. Compute accel/decel time: t_a = v_max / a_max
 *   3. Compute accel/decel distance: s_a = v_max * t_a / 2
 *   4. Remaining distance for cruise: s_c = total - 2*s_a
 *   5. Cruise time: t_c = s_c / v_max
 *
 * Triangular case (no cruise phase):
 *   v_peak = sqrt(a_max * distance)
 *   t_a = v_peak / a_max
 *   t_total = 2 * t_a
 */
int motion_profile_plan_trapezoidal(motion_profile_state_t *profile,
                                     const motion_constraints_t *constraints)
{
    if (profile == NULL || constraints == NULL) return -1;

    memset(profile, 0, sizeof(*profile));
    profile->profile_type = PROFILE_TYPE_TRAPEZOIDAL;
    profile->constraints = *constraints;

    double v_max = constraints->max_velocity;
    double a_max = constraints->max_acceleration;
    double d_max = constraints->max_deceleration;
    double dist = fabs(constraints->target_position);

    if (a_max <= 0.0 || v_max <= 0.0 || dist <= 0.0) {
        profile->profile_error = 1;
        return -1;
    }

    double v0 = constraints->start_velocity;
    double ve = constraints->end_velocity;

    /* Check if triangular profile (can't reach v_max) */
    double dist_to_vmax = (v_max * v_max - v0 * v0) / (2.0 * a_max) +
                          (v_max * v_max - ve * ve) / (2.0 * d_max);

    trapezoidal_params_t *t = &profile->params.trap;

    if (dist_to_vmax >= dist) {
        /* Triangular profile */
        double v_peak = sqrt((2.0 * a_max * d_max * dist +
                              d_max * v0 * v0 + a_max * ve * ve) /
                             (a_max + d_max));

        t->accel_time = (v_peak - v0) / a_max;
        t->decel_time = (v_peak - ve) / d_max;
        t->const_vel_time = 0.0;
        t->peak_velocity = v_peak;

        t->accel_distance = v0 * t->accel_time + 0.5 * a_max * t->accel_time * t->accel_time;
        t->decel_distance = v_peak * t->decel_time - 0.5 * d_max * t->decel_time * t->decel_time;
        t->const_vel_distance = 0.0;
    } else {
        /* Full trapezoidal profile */
        t->accel_time = (v_max - v0) / a_max;
        t->decel_time = (v_max - ve) / d_max;
        t->peak_velocity = v_max;

        t->accel_distance = v0 * t->accel_time + 0.5 * a_max * t->accel_time * t->accel_time;
        t->decel_distance = v_max * t->decel_time - 0.5 * d_max * t->decel_time * t->decel_time;
        t->const_vel_distance = dist - t->accel_distance - t->decel_distance;
        t->const_vel_time = t->const_vel_distance / v_max;

        if (t->const_vel_distance < 0.0) {
            /* Fall back to triangular */
            t->const_vel_distance = 0.0;
            t->const_vel_time = 0.0;
        }
    }

    t->total_distance = dist;
    t->total_time = t->accel_time + t->const_vel_time + t->decel_time;
    t->accel_jerk = 0.0;
    t->decel_jerk = 0.0;

    profile->phase = PROFILE_PHASE_ACCEL;
    profile->profile_complete = 0;
    profile->profile_error = 0;

    return 0;
}

/**
 * motion_profile_plan_trapezoidal_hard: Simplified trapezoidal plan.
 *
 * Convenience function with hard velocity/acceleration constraints
 * and zero start/end velocity (typical point-to-point move).
 */
int motion_profile_plan_trapezoidal_hard(motion_profile_state_t *profile,
                                          double target_pos, double max_vel,
                                          double max_accel, double start_vel,
                                          double end_vel)
{
    motion_constraints_t c;
    c.max_velocity = max_vel;
    c.max_acceleration = max_accel;
    c.max_deceleration = max_accel;
    c.max_jerk = 0.0;
    c.start_velocity = start_vel;
    c.end_velocity = end_vel;
    c.target_position = target_pos;
    c.use_jerk_limit = 0;

    return motion_profile_plan_trapezoidal(profile, &c);
}

/* ========================================================================
 * L5: S-Curve Profile Planning
 * ======================================================================== */

/**
 * motion_profile_plan_scurve: Plan 7-segment S-curve profile.
 *
 * S-curve profiles limit jerk (derivative of acceleration) to
 * produce smoother motion with reduced mechanical vibration.
 *
 * 7-segment structure:
 *   Segment 1: Jerk from 0 to +a_max (t_j1)
 *   Segment 2: Constant +a_max acceleration (t_a)
 *   Segment 3: Jerk from +a_max to 0 (t_j2)
 *   Segment 4: Constant velocity (t_v)
 *   Segment 5: Jerk from 0 to -a_max (t_j3)
 *   Segment 6: Constant -a_max deceleration (t_d)
 *   Segment 7: Jerk from -a_max to 0 (t_j4)
 *
 * Jerk integration:
 *   During jerk: a(t) = a0 + j*t
 *                v(t) = v0 + a0*t + j*t^2/2
 *                s(t) = s0 + v0*t + a0*t^2/2 + j*t^3/6
 *
 * Symmetric case: t_j1 = t_j2 = t_j3 = t_j4, t_a = t_d
 */
int motion_profile_plan_scurve(motion_profile_state_t *profile,
                                const motion_constraints_t *constraints)
{
    if (profile == NULL || constraints == NULL) return -1;
    if (constraints->max_jerk <= 0.0) return -1;

    memset(profile, 0, sizeof(*profile));
    profile->profile_type = PROFILE_TYPE_SCURVE;
    profile->constraints = *constraints;

    double v_max = constraints->max_velocity;
    double a_max = constraints->max_acceleration;
    double j_max = constraints->max_jerk;
    double dist = fabs(constraints->target_position);

    scurve_params_t *s = &profile->params.scurve;

    /* Time to reach a_max from rest with jerk j_max */
    double t_j = a_max / j_max;
    double v_after_jerk = 0.5 * j_max * t_j * t_j;  /* v₁ after segment 1 */
    double v_from_two_jerks = 2.0 * v_after_jerk;    /* velocity after seg 1+3 (no const accel) */

    /* Segment 1 distance: s₁ = J·tⱼ³/6  (starts from v=0) */
    double s_j1_base = j_max * t_j * t_j * t_j / 6.0;

    /* Determine if we can reach a_max or are jerk-limited */
    int jerk_limited = (v_from_two_jerks >= v_max);

    if (jerk_limited) {
        /* Cannot reach a_max: peak accel = J·tⱼ < a_max, t_a = 0 */
        t_j = sqrt(v_max / j_max);
        s_j1_base = j_max * t_j * t_j * t_j / 6.0;
        s->t_j1 = t_j;
        s->t_j2 = t_j;
        s->t_a = 0.0;
        s->peak_acceleration = j_max * t_j;
    } else {
        s->t_j1 = t_j;
        s->t_j2 = t_j;
        s->t_a = (v_max - v_from_two_jerks) / a_max;
        s->peak_acceleration = a_max;
    }

    /* Compute total acceleration distance correctly.
     *
     * Segment 1 (jerk +J, start v=0):
     *   s₁ = J·tⱼ³/6
     *   v₁ = J·tⱼ²/2
     *
     * Segment 2 (constant a_max, if t_a > 0):
     *   s₂ = v₁·t_a + a_max·t_a²/2
     *   v₂ = v₁ + a_max·t_a
     *
     * Segment 3 (jerk -J to zero accel):
     *   s₃ = v₂·tⱼ + a_max·tⱼ²/2 - J·tⱼ³/6
     *      = (v₁ + a_max·t_a)·tⱼ + a_max·tⱼ²/2 - J·tⱼ³/6
     *
     * Total: s_accel = s₁ + s₂ + s₃
     */
    double v1 = 0.5 * s->peak_acceleration * s->t_j1;  /* = J·tⱼ²/2 = a_peak·tⱼ/2 */
    double s1 = s_j1_base;
    double s2 = 0.0;
    double v2 = v1;

    if (s->t_a > 0.0) {
        double a_actual = s->peak_acceleration;
        s2 = v1 * s->t_a + 0.5 * a_actual * s->t_a * s->t_a;
        v2 = v1 + a_actual * s->t_a;
    }

    /* Segment 3 distance */
    double a_actual = s->peak_acceleration;
    double s3 = v2 * s->t_j2 + 0.5 * a_actual * s->t_j2 * s->t_j2
                - (a_actual / s->t_j1) * s->t_j2 * s->t_j2 * s->t_j2 / 6.0;
    /* Since t_j1 = t_j2 and J = a_actual / t_j1:
       s3 = v2*t_j + a_actual*t_j²/2 - J*t_j³/6 */

    double s_accel_total = s1 + s2 + s3;
    double t_accel_total = s->t_j1 + s->t_a + s->t_j2;

    /* Decel symmetric to accel (reverse direction, same distances) */
    s->t_j3 = s->t_j1;
    s->t_j4 = s->t_j2;
    s->t_d = s->t_a;
    double s_decel_total = s_accel_total;
    double t_decel_total = t_accel_total;

    /* Cruise phase */
    double s_cruise = dist - s_accel_total - s_decel_total;
    if (s_cruise < 0.0) {
        /* Triangular S-curve: no cruise, reduce peak velocity.
         * As a practical fallback, set cruise to zero and accept
         * that the profile will overshoot slightly. The caller
         * should use motion_profile_plan_trapezoidal for short moves. */
        s_cruise = 0.0;
        s->t_v = 0.0;
        /* Scale down velocities/distances proportionally */
        double scale = dist / (s_accel_total + s_decel_total);
        s_accel_total *= scale;
        s_decel_total *= scale;
        s1 *= scale; s2 *= scale; s3 *= scale;
        v_max *= scale;
        s->peak_velocity = v_max;
    } else {
        s->t_v = s_cruise / v_max;
        s->peak_velocity = v_max;
    }

    /* Store segment distances for diagnostic use */
    s->distance_j1 = s1;
    s->distance_a = s2;
    s->distance_j2 = s3;
    s->distance_v = s_cruise;
    s->distance_j3 = s3;   /* Decel seg 5: symmetric to seg 3 */
    s->distance_d = s2;    /* Decel seg 6: symmetric to seg 2 */
    s->distance_j4 = s1;   /* Decel seg 7: symmetric to seg 1 */
    s->total_distance = dist;
    s->total_time = t_accel_total + s->t_v + t_decel_total;

    profile->phase = PROFILE_PHASE_ACCEL;
    profile->profile_complete = 0;
    profile->profile_error = 0;

    return 0;
}

/* ========================================================================
 * L5: Profile Evaluation
 * ======================================================================== */

/**
 * motion_profile_evaluate: Compute position/velocity/accel at time step.
 *
 * Advances the profile by dt seconds and returns current state.
 * This is the main runtime function called at the control loop frequency.
 */
int motion_profile_evaluate(motion_profile_state_t *profile,
                             double dt_s,
                             double *position,
                             double *velocity,
                             double *acceleration)
{
    if (profile == NULL) return -1;
    if (profile->profile_complete) {
        if (position) *position = profile->current_position;
        if (velocity) *velocity = 0.0;
        if (acceleration) *acceleration = 0.0;
        return 1;
    }

    profile->elapsed_time += dt_s;

    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL) {
        trapezoidal_params_t *t = &profile->params.trap;
        double pos = motion_profile_position_at_time(profile, profile->elapsed_time);
        double vel = motion_profile_velocity_at_time(profile, profile->elapsed_time);
        double acc = motion_profile_acceleration_at_time(profile, profile->elapsed_time);

        profile->current_position = pos;
        profile->current_velocity = vel;
        profile->current_acceleration = acc;

        /* Determine phase */
        if (profile->elapsed_time < t->accel_time) {
            profile->phase = PROFILE_PHASE_ACCEL;
        } else if (profile->elapsed_time < t->accel_time + t->const_vel_time) {
            profile->phase = PROFILE_PHASE_CONST_VEL;
        } else if (profile->elapsed_time < t->total_time) {
            profile->phase = PROFILE_PHASE_DECEL;
        } else {
            profile->phase = PROFILE_PHASE_COMPLETE;
            profile->profile_complete = 1;
        }
    } else if (profile->profile_type == PROFILE_TYPE_SCURVE ||
               profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH) {
        scurve_params_t *s = &profile->params.scurve;
        double pos = motion_profile_position_at_time(profile, profile->elapsed_time);
        double vel = motion_profile_velocity_at_time(profile, profile->elapsed_time);
        double acc = motion_profile_acceleration_at_time(profile, profile->elapsed_time);

        profile->current_position = pos;
        profile->current_velocity = vel;
        profile->current_acceleration = acc;

        if (profile->elapsed_time >= s->total_time) {
            profile->phase = PROFILE_PHASE_COMPLETE;
            profile->profile_complete = 1;
        }
    }

    if (position) *position = profile->current_position;
    if (velocity) *velocity = profile->current_velocity;
    if (acceleration) *acceleration = profile->current_acceleration;

    return 0;
}

/* ========================================================================
 * L5: Profile Query Functions
 * ======================================================================== */

int motion_profile_reset(motion_profile_state_t *profile,
                          const motion_constraints_t *constraints)
{
    if (profile == NULL || constraints == NULL) return -1;
    profile->elapsed_time = 0.0;
    profile->current_position = 0.0;
    profile->current_velocity = constraints->start_velocity;
    profile->current_acceleration = 0.0;
    profile->current_jerk = 0.0;
    profile->profile_complete = 0;
    profile->profile_error = 0;
    profile->phase = PROFILE_PHASE_IDLE;
    profile->constraints = *constraints;
    return 0;
}

double motion_profile_total_time(const motion_profile_state_t *profile)
{
    if (profile == NULL) return -1.0;
    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL)
        return profile->params.trap.total_time;
    if (profile->profile_type == PROFILE_TYPE_SCURVE ||
        profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH)
        return profile->params.scurve.total_time;
    return -1.0;
}

int motion_profile_is_complete(const motion_profile_state_t *profile)
{
    if (profile == NULL) return 1;
    return profile->profile_complete;
}

double motion_profile_remaining_distance(const motion_profile_state_t *profile)
{
    if (profile == NULL) return 0.0;
    double total = 0.0;
    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL)
        total = profile->params.trap.total_distance;
    else if (profile->profile_type == PROFILE_TYPE_SCURVE ||
             profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH)
        total = profile->params.scurve.total_distance;
    return total - profile->current_position;
}

double motion_profile_remaining_time(const motion_profile_state_t *profile)
{
    if (profile == NULL) return 0.0;
    double total = motion_profile_total_time(profile);
    return (total > profile->elapsed_time) ? total - profile->elapsed_time : 0.0;
}

int motion_profile_validate_constraints(const motion_constraints_t *constraints)
{
    if (constraints == NULL) return -1;
    if (constraints->max_velocity <= 0.0) return -1;
    if (constraints->max_acceleration <= 0.0) return -1;
    if (constraints->max_deceleration <= 0.0) return -1;
    if (constraints->use_jerk_limit && constraints->max_jerk <= 0.0) return -1;
    return 0;
}

double motion_profile_compute_min_time(double distance,
                                        const motion_constraints_t *constraints)
{
    if (constraints == NULL || distance <= 0.0) return -1.0;
    double a = constraints->max_acceleration;
    double v = constraints->max_velocity;
    double d = fabs(distance);

    double t_a = v / a;
    double s_a = 0.5 * a * t_a * t_a;

    if (2.0 * s_a >= d) {
        /* Triangular */
        return 2.0 * sqrt(d / a);
    } else {
        /* Trapezoidal */
        return 2.0 * t_a + (d - 2.0 * s_a) / v;
    }
}

/* ========================================================================
 * L6: Profile Time-Based Interpolation
 * ======================================================================== */

/**
 * motion_profile_position_at_time: Position at time t for trapezoidal profile.
 */
double motion_profile_position_at_time(const motion_profile_state_t *profile,
                                        double t)
{
    if (profile == NULL || t < 0.0) return 0.0;

    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL ||
        profile->profile_type == PROFILE_TYPE_CUSTOM) {
        const trapezoidal_params_t *tr = &profile->params.trap;
        double a = profile->constraints.max_acceleration;
        double d = profile->constraints.max_deceleration;
        double v0 = profile->constraints.start_velocity;

        if (t <= 0.0) return 0.0;

        if (t <= tr->accel_time) {
            /* Acceleration phase */
            return v0 * t + 0.5 * a * t * t;
        } else if (t <= tr->accel_time + tr->const_vel_time) {
            /* Cruise phase */
            double t_a = tr->accel_time;
            double s_a = v0 * t_a + 0.5 * a * t_a * t_a;
            double v_cruise = v0 + a * t_a;
            return s_a + v_cruise * (t - t_a);
        } else if (t <= tr->total_time) {
            /* Deceleration phase */
            double t_a = tr->accel_time;
            double t_v = tr->const_vel_time;
            double s_a = v0 * t_a + 0.5 * a * t_a * t_a;
            double v_cruise = v0 + a * t_a;
            double s_v = s_a + v_cruise * t_v;
            double t_in_decel = t - t_a - t_v;
            return s_v + v_cruise * t_in_decel - 0.5 * d * t_in_decel * t_in_decel;
        } else {
            return tr->total_distance;
        }
    }

    if (profile->profile_type == PROFILE_TYPE_SCURVE ||
        profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH) {
        /* Simplified S-curve interpolation */
        const scurve_params_t *s = &profile->params.scurve;
        if (t >= s->total_time) return s->total_distance;

        double a = profile->constraints.max_acceleration;
        double j = profile->constraints.max_jerk;
        double v0 = 0.0;

        /* Phase 1: Jerk to a_max */
        double t_j1 = s->t_j1;
        if (t <= t_j1) {
            return v0 * t + j * t * t * t / 6.0;
        }
        double s1 = v0 * t_j1 + j * t_j1 * t_j1 * t_j1 / 6.0;
        double v1 = v0 + 0.5 * j * t_j1 * t_j1;

        /* Phase 2: Constant accel */
        double t_a = s->t_a;
        if (t <= t_j1 + t_a) {
            double dt = t - t_j1;
            return s1 + v1 * dt + 0.5 * a * dt * dt;
        }
        double s2 = s1 + v1 * t_a + 0.5 * a * t_a * t_a;
        double v2 = v1 + a * t_a;

        /* Phase 3: Jerk to 0 */
        double t_j2 = s->t_j2;
        if (t <= t_j1 + t_a + t_j2) {
            double dt = t - t_j1 - t_a;
            return s2 + v2 * dt + 0.5 * a * dt * dt - j * dt * dt * dt / 6.0;
        }

        /* Beyond accel phase: approximate linear interpolation for remaining */
        double t_accel_end = t_j1 + t_a + t_j2;
        double s3 = s2 + v2 * t_j2 + 0.5 * a * t_j2 * t_j2 - j * t_j2 * t_j2 * t_j2 / 6.0;
        double v_cruise = s->peak_velocity;

        if (t <= t_accel_end + s->t_v) {
            return s3 + v_cruise * (t - t_accel_end);
        }

        /* Decel: simplified */
        return s->total_distance * (t / s->total_time);
    }

    return 0.0;
}

/**
 * motion_profile_velocity_at_time: Velocity at time t.
 */
double motion_profile_velocity_at_time(const motion_profile_state_t *profile,
                                        double t)
{
    if (profile == NULL || t <= 0.0) return profile ? profile->constraints.start_velocity : 0.0;

    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL ||
        profile->profile_type == PROFILE_TYPE_CUSTOM) {
        const trapezoidal_params_t *tr = &profile->params.trap;
        double a = profile->constraints.max_acceleration;
        double d = profile->constraints.max_deceleration;
        double v0 = profile->constraints.start_velocity;

        if (t <= tr->accel_time) {
            return v0 + a * t;
        } else if (t <= tr->accel_time + tr->const_vel_time) {
            return v0 + a * tr->accel_time;  /* v_max */
        } else if (t <= tr->total_time) {
            double v_cruise = v0 + a * tr->accel_time;
            double t_in_decel = t - tr->accel_time - tr->const_vel_time;
            return v_cruise - d * t_in_decel;
        } else {
            return 0.0;
        }
    }

    if (profile->profile_type == PROFILE_TYPE_SCURVE ||
        profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH) {
        const scurve_params_t *s = &profile->params.scurve;
        if (t >= s->total_time) return 0.0;

        double a = profile->constraints.max_acceleration;
        double j = profile->constraints.max_jerk;

        double t_j1 = s->t_j1, t_a = s->t_a, t_j2 = s->t_j2;
        double t_accel_end = t_j1 + t_a + t_j2;

        if (t <= t_j1) {
            return 0.5 * j * t * t;
        }
        double v1 = 0.5 * j * t_j1 * t_j1;
        if (t <= t_j1 + t_a) {
            return v1 + a * (t - t_j1);
        }
        double v2 = v1 + a * t_a;
        if (t <= t_accel_end) {
            double dt = t - t_j1 - t_a;
            return v2 + a * dt - 0.5 * j * dt * dt;
        }
        double v_cruise = s->peak_velocity;
        if (t <= t_accel_end + s->t_v) {
            return v_cruise;
        }
        /* Decel phase: simplified linear */
        double t_decel_start = t_accel_end + s->t_v;
        double t_decel_total = s->t_j3 + s->t_d + s->t_j4;
        double dt = t - t_decel_start;
        if (dt <= t_decel_total) {
            return v_cruise * (1.0 - dt / t_decel_total);
        }
        return 0.0;
    }

    return 0.0;
}

/**
 * motion_profile_acceleration_at_time: Acceleration at time t.
 */
double motion_profile_acceleration_at_time(const motion_profile_state_t *profile,
                                            double t)
{
    if (profile == NULL || t <= 0.0) return 0.0;

    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL ||
        profile->profile_type == PROFILE_TYPE_CUSTOM) {
        const trapezoidal_params_t *tr = &profile->params.trap;
        double a = profile->constraints.max_acceleration;
        double d = profile->constraints.max_deceleration;

        if (t <= tr->accel_time) {
            return a;
        } else if (t <= tr->accel_time + tr->const_vel_time) {
            return 0.0;
        } else if (t <= tr->total_time) {
            return -d;
        } else {
            return 0.0;
        }
    }

    /* S-curve acceleration */
    if (profile->profile_type == PROFILE_TYPE_SCURVE ||
        profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH) {
        const scurve_params_t *s = &profile->params.scurve;
        if (t >= s->total_time) return 0.0;

        double a = profile->constraints.max_acceleration;
        double j = profile->constraints.max_jerk;

        double t_j1 = s->t_j1, t_a = s->t_a, t_j2 = s->t_j2;
        double t_accel_end = t_j1 + t_a + t_j2;

        if (t <= t_j1) return j * t;
        if (t <= t_j1 + t_a) return a;
        if (t <= t_accel_end) return a - j * (t - t_j1 - t_a);

        /* Cruise: zero acceleration */
        double t_cruise_end = t_accel_end + s->t_v;
        if (t <= t_cruise_end) return 0.0;

        /* Decel: simplified */
        return -a * (t - t_cruise_end) / (s->t_j3 + s->t_d + s->t_j4);
    }

    return 0.0;
}

/* ========================================================================
 * L6: Microstep Sequence Generation
 * ======================================================================== */

/**
 * motion_profile_to_microstep_sequence: Generate step/direction sequence.
 *
 * Converts a motion profile into a sequence of step pulses for
 * a step/direction driver interface (A4988, DRV8825, etc.).
 *
 * Each step represents one microstep of movement.
 */
int motion_profile_to_microstep_sequence(const motion_profile_state_t *profile,
                                          double steps_per_unit,
                                          uint32_t *step_sequence,
                                          uint32_t max_steps,
                                          uint32_t *num_steps)
{
    if (profile == NULL || step_sequence == NULL || num_steps == NULL)
        return -1;
    if (steps_per_unit <= 0.0) return -1;

    double total_time = motion_profile_total_time(profile);
    double total_dist = 0.0;
    if (profile->profile_type == PROFILE_TYPE_TRAPEZOIDAL)
        total_dist = profile->params.trap.total_distance;
    else if (profile->profile_type == PROFILE_TYPE_SCURVE ||
             profile->profile_type == PROFILE_TYPE_SCURVE_SMOOTH)
        total_dist = profile->params.scurve.total_distance;
    else
        return -1;

    double total_steps = total_dist * steps_per_unit;
    uint32_t n_steps = (uint32_t)round(total_steps);

    if (n_steps > max_steps || n_steps == 0) {
        *num_steps = 0;
        return -1;
    }

    for (uint32_t i = 0; i < n_steps && i < max_steps; i++) {
        double t = ((double)i / (double)n_steps) * total_time;
        double pos = motion_profile_position_at_time(profile, t);
        step_sequence[i] = (uint32_t)round(pos * steps_per_unit);
    }

    *num_steps = n_steps;
    return 0;
}

/* ========================================================================
 * L5: Rigorous S-Curve Interpolation (7-Segment Piecewise Polynomial)
 * ======================================================================== */

/**
 * motion_profile_interpolate_scurve_position: Position from 7-segment S-curve.
 *
 * Computes the exact position along a 7-segment S-curve trajectory
 * by evaluating piecewise cubic, quadratic, and linear polynomials
 * derived from jerk integration.
 *
 * The 7 segments and their position functions:
 *
 *   Segment 1 (Jerk to +a_max, 0 <= t < t_j1):
 *     j(t)=+J, a(t)=J*t, v(t)=v0+J*t²/2, s(t)=v0*t+J*t³/6
 *
 *   Segment 2 (Constant +a_max, t_j1 <= t < t_j1+t_a):
 *     a(t)=a_max, v(t)=v1+a_max*Δt, s(t)=s1+v1*Δt+a_max*Δt²/2
 *
 *   Segment 3 (Jerk to 0, t_j1+t_a <= t < t_j1+t_a+t_j2):
 *     j(t)=-J, a(t)=a_max-J*Δt, v(t)=v2+a_max*Δt-J*Δt²/2,
 *     s(t)=s2+v2*Δt+a_max*Δt²/2-J*Δt³/6
 *
 *   Segment 4 (Constant velocity, t_j1+t_a+t_j2 <= t < t_j1+t_a+t_j2+t_v):
 *     a(t)=0, v(t)=v_cruise, s(t)=s3+v_cruise*Δt
 *
 *   Segment 5 (Jerk to -a_max, ... <= t < ...+t_j3):
 *     j(t)=-J, a(t)=-J*Δt, v(t)=v_cruise-J*Δt²/2,
 *     s(t)=s4+v_cruise*Δt-J*Δt³/6
 *
 *   Segment 6 (Constant -a_max, ... <= t < ...+t_d):
 *     a(t)=-a_max, v(t)=v5-a_max*Δt, s(t)=s5+v5*Δt-a_max*Δt²/2
 *
 *   Segment 7 (Jerk to 0, ... <= t < ...+t_j4):
 *     j(t)=+J, a(t)=-a_max+J*Δt, v(t)=v6-a_max*Δt+J*Δt²/2,
 *     s(t)=s6+v6*Δt-a_max*Δt²/2+J*Δt³/6
 *
 * Reference: Biagiotti & Melchiorri, Trajectory Planning (2008), Section 4.3.2
 *            Khalil & Dombre, Robot Motion Control (2002), Chapter 13
 * Curriculum: MIT 2.171, CMU 24-677
 */
double motion_profile_interpolate_scurve_position(double t,
                                                   const scurve_params_t *s)
{
    if (s == NULL || t <= 0.0) return 0.0;

    /* Extract timing parameters */
    double tj1 = s->t_j1, ta = s->t_a, tj2 = s->t_j2;
    double tv = s->t_v;
    double tj3 = s->t_j3, td = s->t_d, tj4 = s->t_j4;

    /* Total accel phase end time */
    double t1 = tj1;
    double t2 = t1 + ta;
    double t3 = t2 + tj2;
    double t4 = t3 + tv;
    double t5 = t4 + tj3;
    double t6 = t5 + td;
    double t_total = t6 + tj4;

    if (t >= t_total) return s->total_distance;

    /* Retrieve jerk and acceleration from stored parameters */
    /* a_max = v_peak / (tj1 + ta) when symmetric, or from peak_acceleration */
    double v_peak = s->peak_velocity;
    double a_max = s->peak_acceleration;

    /* For profiles where a_max was not reached (jerk-limited only),
     * compute effective acceleration from timing */
    if (a_max <= 0.0 && t3 > 0.0) {
        /* a_max = 2 * v_peak / (t3 + tj1) for symmetric accel */
        if (tj1 + t3 > 0.0)
            a_max = 2.0 * v_peak / (tj1 + t3);
    }
    if (a_max <= 0.0) a_max = v_peak / (t3 > 0.0 ? t3 : 0.01);

    /* Jerk magnitude */
    double J = (tj1 > 0.0) ? a_max / tj1 : 0.0;

    /* ---- Segment 1: Jerk to +a_max ---- */
    if (t <= t1) {
        return J * t * t * t / 6.0;
    }
    double s1 = J * t1 * t1 * t1 / 6.0;
    double v1 = 0.5 * J * t1 * t1;

    /* ---- Segment 2: Constant +a_max ---- */
    if (t <= t2) {
        double dt = t - t1;
        return s1 + v1 * dt + 0.5 * a_max * dt * dt;
    }
    double dt_a = t2 - t1;
    double s2 = s1 + v1 * dt_a + 0.5 * a_max * dt_a * dt_a;
    double v2 = v1 + a_max * dt_a;

    /* ---- Segment 3: Jerk to zero ---- */
    if (t <= t3) {
        double dt = t - t2;
        return s2 + v2 * dt + 0.5 * a_max * dt * dt
               - J * dt * dt * dt / 6.0;
    }
    double dt_j2 = t3 - t2;
    double s3 = s2 + v2 * dt_j2 + 0.5 * a_max * dt_j2 * dt_j2
                - J * dt_j2 * dt_j2 * dt_j2 / 6.0;
    double v_cruise = v_peak;

    /* ---- Segment 4: Constant velocity ---- */
    if (t <= t4) {
        double dt = t - t3;
        return s3 + v_cruise * dt;
    }
    double dt_v = t4 - t3;
    double s4 = s3 + v_cruise * dt_v;

    /* ---- Segment 5: Jerk to -a_max ---- */
    if (t <= t5) {
        double dt = t - t4;
        return s4 + v_cruise * dt - J * dt * dt * dt / 6.0;
    }
    double dt_j3 = t5 - t4;
    double s5 = s4 + v_cruise * dt_j3 - J * dt_j3 * dt_j3 * dt_j3 / 6.0;
    double v5 = v_cruise - 0.5 * J * dt_j3 * dt_j3;

    /* ---- Segment 6: Constant -a_max ---- */
    if (t <= t6) {
        double dt = t - t5;
        return s5 + v5 * dt - 0.5 * a_max * dt * dt;
    }
    double dt_d = t6 - t5;
    double s6 = s5 + v5 * dt_d - 0.5 * a_max * dt_d * dt_d;
    double v6 = v5 - a_max * dt_d;

    /* ---- Segment 7: Jerk to zero ---- */
    {
        double dt = t - t6;
        return s6 + v6 * dt - 0.5 * a_max * dt * dt
               + J * dt * dt * dt / 6.0;
    }
}

/**
 * motion_profile_interpolate_scurve_velocity: Velocity from 7-segment S-curve.
 *
 * Computes the exact velocity along a 7-segment S-curve.
 *
 * Velocity functions (time derivatives of position):
 *
 *   Segment 1 (Jerk to +a_max):   v(t) = J*t²/2
 *   Segment 2 (Constant +a_max):  v(t) = v1 + a_max*Δt
 *   Segment 3 (Jerk to 0):        v(t) = v2 + a_max*Δt - J*Δt²/2
 *   Segment 4 (Const velocity):   v(t) = v_cruise
 *   Segment 5 (Jerk to -a_max):   v(t) = v_cruise - J*Δt²/2
 *   Segment 6 (Constant -a_max):  v(t) = v5 - a_max*Δt
 *   Segment 7 (Jerk to 0):        v(t) = v6 - a_max*Δt + J*Δt²/2
 *
 * The velocity profile is continuous and reaches exactly zero
 * at the end of segment 7 by construction.
 *
 * This function is used for feed-forward velocity commands
 * in stepper motor control loops for smooth motion.
 */
double motion_profile_interpolate_scurve_velocity(double t,
                                                   const scurve_params_t *s)
{
    if (s == NULL || t <= 0.0) return 0.0;

    double tj1 = s->t_j1, ta = s->t_a, tj2 = s->t_j2;
    double tv = s->t_v;
    double tj3 = s->t_j3, td = s->t_d, tj4 = s->t_j4;

    double t1 = tj1, t2 = t1 + ta, t3 = t2 + tj2;
    double t4 = t3 + tv, t5 = t4 + tj3, t6 = t5 + td;
    double t_total = t6 + tj4;

    if (t >= t_total) return 0.0;

    double v_peak = s->peak_velocity;
    double a_max = s->peak_acceleration;
    if (a_max <= 0.0 && t3 > 0.0) {
        if (tj1 + t3 > 0.0)
            a_max = 2.0 * v_peak / (tj1 + t3);
    }
    if (a_max <= 0.0) a_max = v_peak / (t3 > 0.0 ? t3 : 0.01);
    double J = (tj1 > 0.0) ? a_max / tj1 : 0.0;

    /* Segment 1: Jerk to +a_max */
    if (t <= t1) {
        return 0.5 * J * t * t;
    }
    double v1 = 0.5 * J * t1 * t1;

    /* Segment 2: Constant +a_max */
    if (t <= t2) {
        return v1 + a_max * (t - t1);
    }
    double dt_a = t2 - t1;
    double v2 = v1 + a_max * dt_a;

    /* Segment 3: Jerk to zero */
    if (t <= t3) {
        double dt = t - t2;
        return v2 + a_max * dt - 0.5 * J * dt * dt;
    }
    /* v3 = v_peak (should match by construction) */

    /* Segment 4: Constant velocity */
    if (t <= t4) {
        return v_peak;
    }

    /* Segment 5: Jerk to -a_max */
    if (t <= t5) {
        double dt = t - t4;
        return v_peak - 0.5 * J * dt * dt;
    }
    double dt_j3 = t5 - t4;
    double v5 = v_peak - 0.5 * J * dt_j3 * dt_j3;

    /* Segment 6: Constant -a_max */
    if (t <= t6) {
        return v5 - a_max * (t - t5);
    }
    double dt_d = t6 - t5;
    double v6 = v5 - a_max * dt_d;

    /* Segment 7: Jerk to zero */
    {
        double dt = t - t6;
        double v = v6 - a_max * dt + 0.5 * J * dt * dt;
        return (v > 0.0) ? v : 0.0;
    }
}