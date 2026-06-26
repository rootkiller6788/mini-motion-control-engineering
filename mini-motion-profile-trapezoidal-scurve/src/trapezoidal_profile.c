/**
 * @file trapezoidal_profile.c
 * @brief Trapezoidal Velocity Profile — Full Implementation
 *
 * Provides complete lifecycle: init, set_motion, compute, evaluate,
 * phase identification, distance verification, and diagnostics.
 *
 * Knowledge Coverage:
 *   L1 — Trapezoidal profile descriptor initialization and validation
 *   L2 — Triangular degeneration logic
 *   L3 — Phase-by-phase kinematic evaluation
 *   L4 — Kinematic integration laws (constant acceleration motion)
 *   L5 — Profile parameter computation algorithm
 */

#include "trapezoidal_profile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 — Initialization
 * ========================================================================= */

void mp_trap_init(mp_trap_profile_t *profile) {
    if (profile == NULL) return;
    memset(profile, 0, sizeof(*profile));
    profile->status = MP_STATUS_IDLE;
    profile->is_computed = 0;
    profile->is_triangular = 1;  /* Default to triangular until proven otherwise */
    profile->acceleration = 1.0;
    profile->deceleration = 1.0;
    profile->velocity_max = 1.0;
}

/* =========================================================================
 * L1 — Parameter Setting
 * ========================================================================= */

void mp_trap_set_motion(mp_trap_profile_t *profile,
                         double start_pos, double target_pos,
                         double start_vel, double end_vel,
                         double v_max, double accel, double decel) {
    if (profile == NULL) return;
    profile->start_position  = start_pos;
    profile->target_position = target_pos;
    profile->distance        = target_pos - start_pos;
    profile->start_velocity  = start_vel;
    profile->end_velocity    = end_vel;
    profile->velocity_max    = fabs(v_max);
    profile->acceleration    = fabs(accel);
    profile->deceleration    = fabs(decel);
    profile->is_computed     = 0;
    profile->status          = MP_STATUS_IDLE;
}

/* =========================================================================
 * L5 — Profile Computation Algorithm
 * ========================================================================= */

mp_result_code_t mp_trap_compute(mp_trap_profile_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;

    double d = profile->distance;
    double v0 = profile->start_velocity;
    double vf = profile->end_velocity;
    double a = profile->acceleration;
    double d_neg = profile->deceleration;  /* deceleration magnitude */
    double v_max = profile->velocity_max;

    /* Validate inputs */
    if (fabs(d) < 1e-12) {
        return MP_ERR_INVALID_DISTANCE;
    }
    if (a <= 0.0 || d_neg <= 0.0) {
        return MP_ERR_ACCEL_UNSATISFIABLE;
    }
    if (v_max <= 0.0) {
        return MP_ERR_VELOCITY_UNREACHABLE;
    }

    /* Determine direction sign */
    int dir = (d >= 0) ? 1 : -1;
    double abs_d = fabs(d);

    /*
     * Velocity profile planning:
     *
     * For a trapezoidal profile with possibly different accel/decel rates:
     *
     *   Phase 1 (accel): v goes v0 → v_peak, a = +a (in direction of motion)
     *                    t1 = (v_peak - v0) / a
     *                    d1 = (v0 + v_peak) * t1 / 2
     *
     *   Phase 2 (cruise): v = v_peak
     *                    d2 = abs_d - d1 - d3
     *                    t2 = d2 / v_peak
     *
     *   Phase 3 (decel): v goes v_peak → vf, a = -d_neg
     *                    t3 = (v_peak - vf) / d_neg
     *                    d3 = (v_peak + vf) * t3 / 2
     *
     * The critical question: can we reach v_max?
     */

    double d_to_vmax_accel = (v_max * v_max - v0 * v0) / (2.0 * a);
    double d_to_vmax_decel = (v_max * v_max - vf * vf) / (2.0 * d_neg);
    double d_needed_for_vmax = d_to_vmax_accel + d_to_vmax_decel;

    if (abs_d >= d_needed_for_vmax) {
        /* ============================================================
         * CASE A: Trapezoidal — can reach v_max (cruise phase exists)
         * ============================================================ */
        profile->is_triangular = 0;
        profile->v_peak = v_max;

        profile->t_accel = (v_max - v0) / a;
        profile->t_decel = (v_max - vf) / d_neg;

        profile->dist_accel = (v0 + v_max) * profile->t_accel / 2.0;
        profile->dist_decel = (v_max + vf) * profile->t_decel / 2.0;
        profile->dist_cruise = abs_d - profile->dist_accel - profile->dist_decel;

        if (profile->dist_cruise < 0.0) {
            /* Numerical rounding — clamp to zero */
            profile->dist_cruise = 0.0;
        }

        profile->t_cruise = profile->dist_cruise / v_max;
        profile->t_total = profile->t_accel + profile->t_cruise + profile->t_decel;

        profile->p_accel_end = profile->start_position
                               + dir * profile->dist_accel;
        profile->p_cruise_end = profile->p_accel_end
                                + dir * profile->dist_cruise;

    } else {
        /* ============================================================
         * CASE B: Triangular — v_max not reachable, peak v < v_max
         * ============================================================
         *
         * Solve for v_peak:
         *   abs_d = (v_peak² - v0²)/(2a) + (v_peak² - vf²)/(2*d_neg)
         *
         * With asymmetric accel/decel:
         *   abs_d = (v_peak² - v0²)/(2a) + (v_peak² - vf²)/(2*d_neg)
         *   2*abs_d = (v_peak² - v0²)/a + (v_peak² - vf²)/d_neg
         *   2*abs_d = v_peak²*(1/a + 1/d_neg) - v0²/a - vf²/d_neg
         *   v_peak² = (2*abs_d + v0²/a + vf²/d_neg) / (1/a + 1/d_neg)
         */
        profile->is_triangular = 1;

        double denom = (1.0 / a) + (1.0 / d_neg);
        double numer = 2.0 * abs_d + (v0 * v0) / a + (vf * vf) / d_neg;
        double vp_sq = numer / denom;

        if (vp_sq < 0.0) {
            /* Should not happen if distance >= 0, but protect */
            profile->status = MP_STATUS_ERROR;
            return MP_ERR_CONSTRAINT_VIOLATION;
        }

        profile->v_peak = sqrt(vp_sq);

        /* Sanity check: peak should not exceed v_max */
        if (profile->v_peak > v_max + 1e-9) {
            profile->v_peak = v_max;
        }

        profile->t_accel = (profile->v_peak - v0) / a;
        profile->t_decel = (profile->v_peak - vf) / d_neg;
        profile->t_cruise = 0.0;
        profile->dist_cruise = 0.0;

        profile->dist_accel = (v0 + profile->v_peak) * profile->t_accel / 2.0;
        profile->dist_decel = (profile->v_peak + vf) * profile->t_decel / 2.0;

        profile->t_total = profile->t_accel + profile->t_decel;

        profile->p_accel_end = profile->start_position
                               + dir * profile->dist_accel;
        profile->p_cruise_end = profile->p_accel_end;  /* No cruise in triangular */
    }

    /* Set status */
    profile->is_computed = 1;
    profile->status = MP_STATUS_ACCEL;

    /* Set target_position consistently (in case start + distance was used) */
    profile->target_position = profile->start_position + profile->distance;

    return MP_OK;
}

/* =========================================================================
 * L3 — Profile Evaluation at Time t
 * ========================================================================= */

/**
 * Evaluate trapezoidal profile at time t.
 *
 * Phase detection is O(1) — direct comparison against phase boundary times.
 * Kinematic formulas are analytic (constant acceleration motion equations).
 */
mp_trajectory_point_t mp_trap_evaluate(const mp_trap_profile_t *profile, double t) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.time = t;

    if (profile == NULL || !profile->is_computed) {
        return pt;
    }

    double d     = profile->distance;
    int dir      = (d >= 0) ? 1 : -1;
    double p0    = profile->start_position;
    double v0    = profile->start_velocity;
    double vf    = profile->end_velocity;
    double a     = profile->acceleration;
    double d_neg = profile->deceleration;
    double t1    = profile->t_accel;
    double t2    = profile->t_accel + profile->t_cruise;  /* Start of decel */
    double tt    = profile->t_total;
    double vp    = profile->v_peak;

    /* Clamp t to valid range */
    if (t <= 0.0) {
        pt.position     = p0;
        pt.velocity     = v0;
        pt.acceleration = 0.0;
        pt.jerk         = 0.0;
        return pt;
    }
    if (t >= tt) {
        pt.position     = profile->target_position;
        pt.velocity     = vf;
        pt.acceleration = 0.0;
        pt.jerk         = 0.0;
        return pt;
    }

    if (t < t1) {
        /* ============================================================
         * Phase 1: Acceleration
         *   v(t) = v0 + dir * a * t
         *   p(t) = p0 + dir * (v0*t + 0.5*a*t²)
         * ============================================================ */
        double dt = t;  /* Time from phase start */
        pt.velocity     = v0 + dir * a * dt;
        pt.acceleration = dir * a;
        pt.jerk         = 0.0;
        pt.position     = p0 + dir * (v0 * dt + 0.5 * a * dt * dt);

    } else if (t < t2) {
        /* ============================================================
         * Phase 2: Constant Velocity (Cruise)
         *   v(t) = v_peak
         *   p(t) = p_accel_end + dir * v_peak * (t - t1)
         * ============================================================ */
        double dt = t - t1;
        pt.velocity     = dir * vp;
        pt.acceleration = 0.0;
        pt.jerk         = 0.0;
        pt.position     = profile->p_accel_end + dir * vp * dt;

    } else {
        /* ============================================================
         * Phase 3: Deceleration
         *   v(t) = v_peak - dir * d_neg * (t - t2)
         *   p(t) = p_cruise_end + dir * [v_peak*(t-t2) - 0.5*d_neg*(t-t2)²]
         *
         * Note: deceleration magnitude is d_neg, applied opposite to
         * direction of motion.
         * ============================================================ */
        double dt = t - t2;
        pt.velocity     = dir * (vp - d_neg * dt);
        pt.acceleration = -dir * d_neg;
        pt.jerk         = 0.0;
        pt.position     = profile->p_cruise_end
                          + dir * (vp * dt - 0.5 * d_neg * dt * dt);
    }

    /* Prevent numerical overshoot beyond target */
    if (dir > 0 && pt.position > profile->target_position) {
        pt.position = profile->target_position;
    } else if (dir < 0 && pt.position < profile->target_position) {
        pt.position = profile->target_position;
    }

    return pt;
}

/* =========================================================================
 * L3 — Current Phase Determination
 * ========================================================================= */

mp_segment_type_t mp_trap_current_phase(const mp_trap_profile_t *profile, double t) {
    if (profile == NULL || !profile->is_computed) {
        return MP_SEGMENT_NONE;
    }
    if (t < 0.0) return MP_SEGMENT_NONE;
    if (t >= profile->t_total) return MP_SEGMENT_NONE;

    double t1 = profile->t_accel;
    double t2 = profile->t_accel + profile->t_cruise;

    if (t < t1) {
        return MP_SEGMENT_ACCEL_CONSTANT;
    } else if (t < t2) {
        return MP_SEGMENT_VEL_CONSTANT;
    } else {
        return MP_SEGMENT_DECEL_CONSTANT;
    }
}

/* =========================================================================
 * L5 — Inverse Kinematics: Time at Position
 * ========================================================================= */

double mp_trap_time_at_position(const mp_trap_profile_t *profile, double position) {
    if (profile == NULL || !profile->is_computed) {
        return -1.0;
    }

    double d     = profile->distance;
    int dir      = (d >= 0) ? 1 : -1;
    double p0    = profile->start_position;
    double v0    = profile->start_velocity;
    double a     = profile->acceleration;
    double vp    = profile->v_peak;
    double p_acc = profile->p_accel_end;
    double p_cru = profile->p_cruise_end;
    double t1    = profile->t_accel;
    double t2    = profile->t_accel + profile->t_cruise;

    /* Normalize position relative to start, in direction of motion */
    double p_rel = dir * (position - p0);

    if (p_rel < 0.0 || p_rel > fabs(d) + 1e-9) {
        return -1.0;  /* Outside profile range */
    }

    /* Check which phase this position falls in */
    double d_acc = fabs(profile->dist_accel);
    double d_cru = profile->dist_cruise;

    if (p_rel <= d_acc) {
        /* Acceleration phase — solve quadratic:
         * p_rel = v0*t + 0.5*a*t²
         * 0.5*a*t² + v0*t - p_rel = 0
         * t = [-v0 + sqrt(v0² + 2*a*p_rel)] / a
         */
        double disc = v0 * v0 + 2.0 * a * p_rel;
        if (disc < 0.0) return -1.0;
        double t = (-v0 + sqrt(disc)) / a;
        if (t < 0.0 || t > t1) return -1.0;
        return t;

    } else if (p_rel <= d_acc + d_cru) {
        /* Cruise phase */
        double p_in_cruise = p_rel - d_acc;
        double t = t1 + p_in_cruise / vp;
        if (t > t2) return -1.0;
        return t;

    } else {
        /* Deceleration phase
         * p_rel - d_acc - d_cru = vp*(t-t2) - 0.5*d_neg*(t-t2)²
         * Solve: 0.5*d_neg*dt² - vp*dt + p_remaining = 0
         */
        double p_rem = p_rel - d_acc - d_cru;
        double d_neg = profile->deceleration;
        double a_coef = 0.5 * d_neg;
        double b_coef = -vp;
        double c_coef = p_rem;
        double disc = b_coef * b_coef - 4.0 * a_coef * c_coef;
        if (disc < 0.0) return -1.0;
        double dt = (-b_coef - sqrt(disc)) / (2.0 * a_coef);
        double t = t2 + dt;
        if (t < t2 || t > profile->t_total) return -1.0;
        return t;
    }
}

/* =========================================================================
 * L1 — Reset
 * ========================================================================= */

void mp_trap_reset(mp_trap_profile_t *profile) {
    if (profile == NULL) return;
    mp_trap_init(profile);
}

/* =========================================================================
 * L5 — Profile Verification: Total Distance
 * ========================================================================= */

/**
 * Verify total distance by analytic integration of velocity.
 *
 * Integrates v(t) piecewise across all 3 phases and checks against
 * declared distance.
 */
double mp_trap_total_distance(const mp_trap_profile_t *profile) {
    if (profile == NULL || !profile->is_computed) return 0.0;

    double t1 = profile->t_accel;
    double t2 = profile->t_cruise;
    double t3 = profile->t_decel;
    double v0 = profile->start_velocity;
    double vp = profile->v_peak;
    double vf = profile->end_velocity;
    double a  = profile->acceleration;
    double d_neg = profile->deceleration;

    /* Phase 1: ∫₀^{t1} (v0 + a*τ) dτ = v0*t1 + 0.5*a*t1² */
    double d1 = v0 * t1 + 0.5 * a * t1 * t1;

    /* Phase 2: ∫₀^{t2} vp dτ = vp * t2 */
    double d2 = vp * t2;

    /* Phase 3: ∫₀^{t3} (vp - d_neg*τ) dτ = vp*t3 - 0.5*d_neg*t3² */
    double d3 = vp * t3 - 0.5 * d_neg * t3 * t3;

    return d1 + d2 + d3;
}

/* =========================================================================
 * L5 — RMS Velocity (Thermal/Motor Sizing)
 * ========================================================================= */

/**
 * Compute RMS velocity for motor thermal analysis.
 *
 * v_rms = sqrt( (1/t_total) * ∫₀^{t_total} v²(t) dt )
 *
 * Integral of v²(t):
 *   Phase 1: ∫ (v0 + a*t)² dt = v0²*t1 + v0*a*t1² + (1/3)*a²*t1³
 *   Phase 2: ∫ vp² dt = vp² * t2
 *   Phase 3: ∫ (vp - d*t)² dt = vp²*t3 - vp*d*t3² + (1/3)*d²*t3³
 */
double mp_trap_rms_velocity(const mp_trap_profile_t *profile) {
    if (profile == NULL || !profile->is_computed || profile->t_total <= 0.0) {
        return 0.0;
    }

    double t1 = profile->t_accel;
    double t2 = profile->t_cruise;
    double t3 = profile->t_decel;
    double v0 = profile->start_velocity;
    double vp = profile->v_peak;
    double a  = profile->acceleration;
    double d_neg = profile->deceleration;

    /* Phase 1 integral of v² */
    double i1 = v0 * v0 * t1 + v0 * a * t1 * t1 + (1.0/3.0) * a * a * t1 * t1 * t1;

    /* Phase 2 integral of v² */
    double i2 = vp * vp * t2;

    /* Phase 3 integral of v² */
    double i3 = vp * vp * t3 - vp * d_neg * t3 * t3 + (1.0/3.0) * d_neg * d_neg * t3 * t3 * t3;

    double total_integral = i1 + i2 + i3;
    double rms = sqrt(total_integral / profile->t_total);
    return rms;
}

/* =========================================================================
 * L5 — Peak Power Factor (Motor Sizing)
 * ========================================================================= */

/**
 * Peak mechanical power normalized by mass:
 *   P_peak/m = a_max * v_peak
 *
 * Motor must be sized for: P_motor >= m * P_peak_factor
 * where m is the total reflected inertia (motor + load).
 */
double mp_trap_peak_power_factor(const mp_trap_profile_t *profile) {
    if (profile == NULL || !profile->is_computed) return 0.0;
    return profile->acceleration * profile->v_peak;
}

/* =========================================================================
 * L2 — Asymmetric Trapezoidal Profile
 * ========================================================================= */

mp_result_code_t mp_trap_asym_compute(mp_trap_asymmetric_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;

    double d = profile->base.distance;
    double v0 = profile->base.start_velocity;
    double vf = profile->base.end_velocity;
    double v_max = profile->base.velocity_max;
    double a_accel = profile->accel_rate;
    double a_decel = profile->decel_rate;

    if (fabs(d) < 1e-12) return MP_ERR_INVALID_DISTANCE;
    if (a_accel <= 0.0 || a_decel <= 0.0) return MP_ERR_ACCEL_UNSATISFIABLE;

    double abs_d = fabs(d);
    double d_to_vmax = (v_max*v_max - v0*v0) / (2.0*a_accel)
                     + (v_max*v_max - vf*vf) / (2.0*a_decel);

    if (abs_d >= d_to_vmax) {
        /* Trapezoidal — reaches v_max */
        profile->base.v_peak = v_max;
        profile->base.t_accel = (v_max - v0) / a_accel;
        profile->base.t_decel = (v_max - vf) / a_decel;
        profile->base.dist_accel = (v0 + v_max) * profile->base.t_accel / 2.0;
        profile->base.dist_decel = (v_max + vf) * profile->base.t_decel / 2.0;
        profile->base.dist_cruise = abs_d - profile->base.dist_accel - profile->base.dist_decel;
        profile->base.t_cruise = profile->base.dist_cruise / v_max;
        profile->base.is_triangular = 0;
    } else {
        /* Triangular */
        double denom = (1.0/a_accel) + (1.0/a_decel);
        double numer = 2.0 * abs_d + (v0*v0)/a_accel + (vf*vf)/a_decel;
        double vp_sq = numer / denom;
        if (vp_sq < 0.0) return MP_ERR_CONSTRAINT_VIOLATION;
        double vp = sqrt(vp_sq);

        profile->base.v_peak = vp;
        profile->base.t_accel = (vp - v0) / a_accel;
        profile->base.t_decel = (vp - vf) / a_decel;
        profile->base.t_cruise = 0.0;
        profile->base.dist_accel = (v0 + vp) * profile->base.t_accel / 2.0;
        profile->base.dist_decel = (vp + vf) * profile->base.t_decel / 2.0;
        profile->base.dist_cruise = 0.0;
        profile->base.is_triangular = 1;
    }

    profile->base.t_total = profile->base.t_accel + profile->base.t_cruise + profile->base.t_decel;
    profile->base.is_computed = 1;
    profile->base.status = MP_STATUS_ACCEL;
    profile->accel_time = profile->base.t_accel;
    profile->decel_time = profile->base.t_decel;

    return MP_OK;
}

mp_trajectory_point_t mp_trap_asym_evaluate(const mp_trap_asymmetric_t *profile, double t) {
    /* Delegate to base evaluator — the base profile structure is compatible */
    return mp_trap_evaluate(&profile->base, t);
}

/* =========================================================================
 * L3 — Diagnostic Dump
 * ========================================================================= */

void mp_trap_dump(const mp_trap_profile_t *profile, char *buf, size_t buf_size) {
    if (profile == NULL || buf == NULL) return;
    snprintf(buf, buf_size,
             "Trapezoidal Profile:\n"
             "  distance=%.4f  v0=%.4f  vf=%.4f\n"
             "  v_max=%.4f  a=%.4f  d=%.4f\n"
             "  shape=%s  v_peak=%.4f\n"
             "  t_accel=%.4f  t_cruise=%.4f  t_decel=%.4f  t_total=%.4f\n"
             "  d_accel=%.4f  d_cruise=%.4f  d_decel=%.4f\n"
             "  status=%s  computed=%d\n",
             profile->distance, profile->start_velocity, profile->end_velocity,
             profile->velocity_max, profile->acceleration, profile->deceleration,
             profile->is_triangular ? "Triangular" : "Trapezoidal",
             profile->v_peak,
             profile->t_accel, profile->t_cruise, profile->t_decel, profile->t_total,
             profile->dist_accel, profile->dist_cruise, profile->dist_decel,
             mp_status_name(profile->status), profile->is_computed);
}
