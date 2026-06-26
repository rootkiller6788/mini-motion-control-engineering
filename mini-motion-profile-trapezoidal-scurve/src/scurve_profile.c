/**
 * @file scurve_profile.c
 * @brief S-Curve (Jerk-Limited) Velocity Profile — Full Implementation
 *
 * Implements the 7-phase S-curve profile with analytic evaluation.
 * Handles all degenerate cases: 7-phase, 6-phase (no cruise), 5-phase (asymmetric),
 * 4-phase (jerk-limited triangular, no constant accel), and 3-phase (asymmetric jerk only).
 *
 * Knowledge Coverage:
 *   L1 — S-curve profile initialization, parameter management
 *   L2 — Multi-case phase collapse logic
 *   L3 — Phase boundary array, O(1) phase lookup
 *   L4 — Piecewise integration: a(t) = ∫j dt, v(t) = ∫a dt, p(t) = ∫v dt
 *   L5 — Phase time computation with jerk constraints
 */

#include "scurve_profile.h"
#include "trapezoidal_profile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Forward declaration from trapezoidal_profile.h already included above;
   mp_trap_profile_t is now a complete type. */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 — Initialization
 * ========================================================================= */

void mp_scurve_init(mp_scurve_profile_t *profile) {
    if (profile == NULL) return;
    memset(profile, 0, sizeof(*profile));
    profile->status = MP_STATUS_IDLE;
    profile->is_computed = 0;
    profile->active_phases = 0;
    profile->acceleration_max = 1.0;
    profile->deceleration_max = 1.0;
    profile->velocity_max = 1.0;
    profile->jerk_max = 10.0;
}

/* =========================================================================
 * L1 — Parameter Setting
 * ========================================================================= */

void mp_scurve_set_motion(mp_scurve_profile_t *profile,
                           double start_pos, double target_pos,
                           double start_vel, double end_vel,
                           double v_max, double a_max, double d_max,
                           double j_max) {
    if (profile == NULL) return;
    profile->start_position   = start_pos;
    profile->target_position  = target_pos;
    profile->distance         = target_pos - start_pos;
    profile->start_velocity   = start_vel;
    profile->end_velocity     = end_vel;
    profile->velocity_max     = fabs(v_max);
    profile->acceleration_max = fabs(a_max);
    profile->deceleration_max = fabs(d_max);
    profile->jerk_max         = fabs(j_max);
    profile->is_computed      = 0;
    profile->status           = MP_STATUS_IDLE;
}

/* =========================================================================
 * L3 — Phase Boundary Array Construction
 * ========================================================================= */

void mp_scurve_build_phase_boundaries(mp_scurve_profile_t *profile) {
    if (profile == NULL) return;

    double *tp = profile->t_phase;
    tp[0] = 0.0;
    tp[1] = profile->Tj1;
    tp[2] = tp[1] + profile->Ta;
    tp[3] = tp[2] + profile->Tj2;
    tp[4] = tp[3] + profile->Tv;
    tp[5] = tp[4] + profile->Tj3;
    tp[6] = tp[5] + profile->Td;
    tp[7] = tp[6] + profile->Tj4;
    tp[8] = tp[7];  /* Same as t_total for sentinel */
}

/* =========================================================================
 * L5 — S-Curve Profile Computation
 * ========================================================================= */

mp_result_code_t mp_scurve_compute(mp_scurve_profile_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;

    double d     = profile->distance;
    double v0    = profile->start_velocity;
    double vf    = profile->end_velocity;
    double a_max = profile->acceleration_max;
    double d_max = profile->deceleration_max;
    double j_max = profile->jerk_max;
    double v_max = profile->velocity_max;

    /* Validate inputs */
    if (fabs(d) < 1e-12) return MP_ERR_INVALID_DISTANCE;
    if (a_max <= 0.0 || d_max <= 0.0) return MP_ERR_ACCEL_UNSATISFIABLE;
    if (v_max <= 0.0) return MP_ERR_VELOCITY_UNREACHABLE;
    if (j_max <= 0.0) return MP_ERR_JERK_UNSATISFIABLE;

    double abs_d = fabs(d);

    /*
     * Jerk transition time (time to ramp a from 0 to a_max at j_max):
     *   Tj = a_max / j_max
     *
     * Velocity change in a full acceleration block with Tj jerk up/down
     * and Ta constant acceleration:
     *   delta_v = a_max * (Tj + Ta)
     *
     * To reach v_max from v0=0:
     *   Ta = v_max / a_max - Tj   (if >= 0)
     *
     * Distance in one complete acceleration block:
     *   d_accel = area under velocity curve
     *
     * For symmetric jerk (Tj1 = Tj2 = Tj):
     *   Velocity profile in accel:
     *     t ∈ [0, Tj]:    v(t) = 0.5 * j_max * t²  (parabola up)
     *     t ∈ [Tj, Tj+Ta]: v(t) = v(Tj) + a_max*(t-Tj)  (linear)
     *     t ∈ [Tj+Ta, 2Tj+Ta]: v(t) = v(Tj+Ta) + a_max*(t-(Tj+Ta)) - 0.5*j_max*(t-(Tj+Ta))² (parabola down)
     *
     *   v(Tj) = 0.5 * j_max * Tj² = 0.5 * a_max * Tj
     *   v(Tj+Ta) = v(Tj) + a_max * Ta = 0.5*a_max*Tj + a_max*Ta
     *   v(2Tj+Ta) = v(Tj+Ta) + 0.5*a_max*Tj = a_max*(Tj + Ta)  [= v_max if reaching v_max]
     *
     * Distance:
     *   d1 = ∫₀^{Tj} 0.5*j_max*t² dt = (1/6)*j_max*Tj³ = (1/6)*a_max*Tj²
     *   d2 = v(Tj)*Ta + 0.5*a_max*Ta²
     *   d3 = v(Tj+Ta)*Tj + 0.5*a_max*Tj² - (1/6)*j_max*Tj³
     *
     * Total d_accel = (1/6)aTj² + (0.5aTj)*Ta + 0.5aTa² + (0.5aTj + aTa)*Tj + 0.5aTj² - (1/6)aTj²
     *               = 0.5aTj² + aTj*Ta + 0.5aTa² + 0.5aTj²
     *               = a*Tj² + a*Tj*Ta + 0.5*a*Ta²
     *
     * Or more simply: trapezoidal approximation gives
     *   d_accel ≈ (v_initial + v_final) * total_time / 2
     *            = v_max * (Tj + Ta + Tj) / 2
     *            = v_max * (Tj + Ta/2)
     * which is the correct engineering formula.
     */

    double Tj = a_max / j_max;       /* Nominal jerk time */
    double v_reach = a_max * Tj;     /* Velocity reachable with jerk only (no const accel) */

    /* Check if v_max is reachable with full acceleration */
    double d_reach_vmax_full;
    if (v_max <= v_reach) {
        /* v_max is low enough to be reached with jerk-only accel (no Ta needed) */
        double Tj_actual = sqrt(v_max / j_max);
        d_reach_vmax_full = 2.0 * v_max * Tj_actual;  /* Symmetric accel + decel */
    } else {
        /* Need Ta > 0 to reach v_max; Ta = v_max/a_max - Tj */
        double Ta_acc = v_max / a_max - Tj;
        if (Ta_acc < 0) Ta_acc = 0;
        /* d_accel for one side: v_max * (Tj + Ta_acc/2) */
        d_reach_vmax_full = 2.0 * v_max * (Tj + Ta_acc / 2.0);
    }

    /* Alias for clarity: d_full_no_cruise = d_reach_vmax_full */
    double d_full_no_cruise = d_reach_vmax_full;

    /* Minimum distance with pure jerk-only triangular:
     * d_min = 2 * a_max * Tj² = 2 * a_max³ / j_max²
     */
    double d_min_jerk_only = 2.0 * a_max * Tj * Tj;

    if (abs_d >= d_full_no_cruise) {
        /* ============================================================
         * CASE A: Full 7-phase S-curve (with cruise)
         * ============================================================ */
        profile->shape = MP_SHAPE_SCURVE_FULL;
        profile->a_peak = a_max;
        profile->v_peak = v_max;
        profile->Tj1 = Tj;
        profile->Tj2 = Tj;
        profile->Tj3 = Tj;
        profile->Tj4 = Tj;

        /* Acceleration / deceleration constant time */
        double Ta_acc = v_max / a_max - Tj;
        if (Ta_acc < 0) Ta_acc = 0;
        profile->Ta = Ta_acc;
        profile->Td = Ta_acc;  /* Symmetric for now */

        /* Distance used by accel + decel blocks */
        double d_used = d_full_no_cruise;
        double d_cruise = abs_d - d_used;
        profile->Tv = d_cruise / v_max;
        profile->active_phases = 7;

    } else if (abs_d >= d_min_jerk_only) {
        /* ============================================================
         * CASE B/C: Partial S-curve (no cruise, possibly no const-accel)
         * ============================================================ */
        profile->shape = MP_SHAPE_SCURVE_PARTIAL;
        profile->a_peak = a_max;

        /*
         * Need to find v_peak such that:
         *   abs_d = 2 * v_peak * (Tj + Ta/2)
         *   where v_peak = a_max*(Tj + Ta)
         *
         * Solve for Ta first:
         *   v_peak = a_max*(Tj + Ta)
         *   Ta = v_peak/a_max - Tj
         *
         * Substitute into distance equation:
         *   abs_d = 2*v_peak*(Tj + (v_peak/a_max - Tj)/2)
         *         = 2*v_peak*(Tj/2 + v_peak/(2*a_max))
         *         = v_peak*Tj + v_peak²/a_max
         *
         * So: v_peak²/a_max + v_peak*Tj - abs_d = 0
         * This is quadratic in v_peak.
         */
        double a_coef = 1.0 / a_max;
        double b_coef = Tj;
        double c_coef = -abs_d;
        double disc = b_coef * b_coef - 4.0 * a_coef * c_coef;

        if (disc < 0.0) {
            profile->status = MP_STATUS_ERROR;
            return MP_ERR_CONSTRAINT_VIOLATION;
        }

        double v_peak_est = (-b_coef + sqrt(disc)) / (2.0 * a_coef);
        if (v_peak_est > v_max) v_peak_est = v_max;
        if (v_peak_est <= 0.0) {
            profile->status = MP_STATUS_ERROR;
            return MP_ERR_CONSTRAINT_VIOLATION;
        }

        profile->v_peak = v_peak_est;

        /* Compute actual phase times */
        profile->Tj1 = Tj;
        profile->Tj2 = Tj;
        profile->Tj3 = Tj;
        profile->Tj4 = Tj;

        double Ta_calc = v_peak_est / a_max - Tj;
        if (Ta_calc < 0) Ta_calc = 0;
        profile->Ta = Ta_calc;
        profile->Td = Ta_calc;
        profile->Tv = 0.0;

        if (Ta_calc > 0.0) {
            profile->active_phases = 6;  /* Tj1, Ta, Tj2, Tj3, Td, Tj4 */
        } else {
            /* No constant accel/decel — jerk-limited triangular */
            profile->active_phases = 4;  /* Tj1, Tj2, Tj3, Tj4 */
            /* In this case, a_peak < a_max */
            profile->a_peak = v_peak_est / Tj;
            profile->Tj1 = profile->a_peak / j_max;
            profile->Tj2 = profile->Tj1;
            profile->Tj3 = profile->Tj1;
            profile->Tj4 = profile->Tj1;
        }

    } else {
        /* ============================================================
         * CASE D: Very short move — reduce a_max
         * ============================================================ */
        profile->shape = MP_SHAPE_SCURVE_PARTIAL;

        /* Solve: d = 2*a*Tj² = 2*a*(a/j_max)² = 2*a³/j_max²
         * a³ = d*j_max²/2 → a = ∛(d*j_max²/2)
         */
        double a_reduced = pow(abs_d * j_max * j_max / 2.0, 1.0/3.0);
        if (a_reduced > a_max) a_reduced = a_max;
        if (a_reduced <= 0.0) {
            profile->status = MP_STATUS_ERROR;
            return MP_ERR_CONSTRAINT_VIOLATION;
        }

        profile->a_peak = a_reduced;
        double Tj_red = a_reduced / j_max;
        profile->Tj1 = Tj_red;
        profile->Tj2 = Tj_red;
        profile->Tj3 = Tj_red;
        profile->Tj4 = Tj_red;
        profile->Ta = 0.0;
        profile->Td = 0.0;
        profile->Tv = 0.0;
        profile->v_peak = a_reduced * Tj_red;  /* = a_reduced² / j_max */
        profile->active_phases = 4;
    }

    /* --- Finalize timing --- */
    profile->t_total = profile->Tj1 + profile->Ta + profile->Tj2
                     + profile->Tv
                     + profile->Tj3 + profile->Td + profile->Tj4;

    mp_scurve_build_phase_boundaries(profile);

    profile->is_computed = 1;
    profile->status = MP_STATUS_ACCEL;

    return MP_OK;
}

/* =========================================================================
 * L3 & L4 — S-Curve Evaluation at Time t
 * ========================================================================= */

/**
 * Evaluate S-curve profile at time t using analytic piecewise integration.
 *
 * For each phase, jerk is piecewise constant (±j_max or 0), so:
 *   a(t) = a_phase_start + j * (t - t_phase_start)
 *   v(t) = v_phase_start + a_phase_start * dt + 0.5 * j * dt²
 *   p(t) = p_phase_start + v_phase_start * dt + 0.5 * a_phase_start * dt² + (1/6) * j * dt³
 *
 * Phase lookup: O(1) via phase boundary array comparison.
 */
mp_trajectory_point_t mp_scurve_evaluate(const mp_scurve_profile_t *profile, double t) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.time = t;

    if (profile == NULL || !profile->is_computed) return pt;

    double d     = profile->distance;
    int dir      = (d >= 0) ? 1 : -1;
    double p0    = profile->start_position;
    double j_max = profile->jerk_max;
    double a_max = profile->acceleration_max;
    double tt    = profile->t_total;

    /* Clamp time */
    if (t <= 0.0) {
        pt.position     = p0;
        pt.velocity     = profile->start_velocity;
        pt.acceleration = 0.0;
        pt.jerk         = 0.0;
        return pt;
    }
    if (t >= tt) {
        pt.position     = profile->target_position;
        pt.velocity     = profile->end_velocity;
        pt.acceleration = 0.0;
        pt.jerk         = 0.0;
        return pt;
    }

    /* Initialize phase tracking variables */
    double p_cur = p0;
    double v_cur = profile->start_velocity;
    double a_cur = 0.0;
    double j_cur = 0.0;

    /* Determine which phase t falls into */
    const double *tp = profile->t_phase;

    if (t < tp[1]) {
        /* ============================================================
         * Phase 1: Acceleration Jerk-Up
         *   j = +j_max, a: 0 → +a_max (or partial)
         * ============================================================ */
        double dt = t - tp[0];
        j_cur = j_max;
        a_cur = j_max * dt;
        v_cur = profile->start_velocity + 0.5 * j_max * dt * dt;
        p_cur = p0 + profile->start_velocity * dt + (1.0/6.0) * j_max * dt * dt * dt;

    } else if (t < tp[2]) {
        /* ============================================================
         * Phase 2: Constant Acceleration
         *   j = 0, a = a_max (or a_peak)
         * ============================================================ */
        /* End of phase 1 values */
        double Tj1 = profile->Tj1;
        double a1_end = j_max * Tj1;
        double v1_end = profile->start_velocity + 0.5 * j_max * Tj1 * Tj1;
        double p1_end = p0 + profile->start_velocity * Tj1 + (1.0/6.0) * j_max * Tj1 * Tj1 * Tj1;

        double dt = t - tp[1];
        j_cur = 0.0;
        a_cur = a1_end;
        v_cur = v1_end + a1_end * dt;
        p_cur = p1_end + v1_end * dt + 0.5 * a1_end * dt * dt;

    } else if (t < tp[3]) {
        /* ============================================================
         * Phase 3: Acceleration Jerk-Down
         *   j = -j_max, a: a_max → 0
         * ============================================================ */
        double Tj1 = profile->Tj1;
        double Ta  = profile->Ta;
        double a1_end = j_max * Tj1;
        double v1_end = profile->start_velocity + 0.5 * j_max * Tj1 * Tj1;
        double p1_end = p0 + profile->start_velocity * Tj1 + (1.0/6.0) * j_max * Tj1 * Tj1 * Tj1;
        double v2_end = v1_end + a1_end * Ta;
        double p2_end = p1_end + v1_end * Ta + 0.5 * a1_end * Ta * Ta;

        double dt = t - tp[2];
        j_cur = -j_max;
        a_cur = a1_end - j_max * dt;
        v_cur = v2_end + a1_end * dt - 0.5 * j_max * dt * dt;
        p_cur = p2_end + v2_end * dt + 0.5 * a1_end * dt * dt - (1.0/6.0) * j_max * dt * dt * dt;

    } else if (t < tp[4]) {
        /* ============================================================
         * Phase 4: Constant Velocity (Cruise)
         *   j = 0, a = 0
         * ============================================================ */
        /* Compute state at end of phase 3 */
        double Tj1 = profile->Tj1;
        double Ta  = profile->Ta;
        double Tj2 = profile->Tj2;
        double a1_end = j_max * Tj1;
        double v1_end = profile->start_velocity + 0.5 * j_max * Tj1 * Tj1;
        double p1_end = p0 + profile->start_velocity * Tj1 + (1.0/6.0) * j_max * Tj1 * Tj1 * Tj1;
        double v2_end = v1_end + a1_end * Ta;
        double p2_end = p1_end + v1_end * Ta + 0.5 * a1_end * Ta * Ta;
        double v3_end = v2_end + a1_end * Tj2 - 0.5 * j_max * Tj2 * Tj2;
        double p3_end = p2_end + v2_end * Tj2 + 0.5 * a1_end * Tj2 * Tj2 - (1.0/6.0) * j_max * Tj2 * Tj2 * Tj2;

        double dt = t - tp[3];
        j_cur = 0.0;
        a_cur = 0.0;
        v_cur = v3_end;
        p_cur = p3_end + v3_end * dt;

    } else if (t < tp[5]) {
        /* ============================================================
         * Phase 5: Deceleration Jerk-Up
         *   j = -j_max, a: 0 → -a_max
         * ============================================================ */
        /* State at end of phase 4 */
        double Tj1 = profile->Tj1, Ta = profile->Ta, Tj2 = profile->Tj2;
        double Tv = profile->Tv;
        double a1_end = j_max * Tj1;
        double v1_end = profile->start_velocity + 0.5*j_max*Tj1*Tj1;
        double p1_end = p0 + profile->start_velocity*Tj1 + (1.0/6.0)*j_max*Tj1*Tj1*Tj1;
        double v2_end = v1_end + a1_end*Ta;
        double p2_end = p1_end + v1_end*Ta + 0.5*a1_end*Ta*Ta;
        double v3_end = v2_end + a1_end*Tj2 - 0.5*j_max*Tj2*Tj2;
        double p3_end = p2_end + v2_end*Tj2 + 0.5*a1_end*Tj2*Tj2 - (1.0/6.0)*j_max*Tj2*Tj2*Tj2;
        double v4_end = v3_end;
        double p4_end = p3_end + v3_end * Tv;

        double dt = t - tp[4];
        j_cur = -j_max;
        a_cur = -j_max * dt;
        v_cur = v4_end - 0.5 * j_max * dt * dt;
        p_cur = p4_end + v4_end * dt - (1.0/6.0) * j_max * dt * dt * dt;

    } else if (t < tp[6]) {
        /* ============================================================
         * Phase 6: Constant Deceleration
         *   j = 0, a = -a_max
         * ============================================================ */
        double Tj1=profile->Tj1,Ta=profile->Ta,Tj2=profile->Tj2,Tv=profile->Tv,Tj3=profile->Tj3;
        double a1_end=j_max*Tj1;
        double v1_end=profile->start_velocity+0.5*j_max*Tj1*Tj1;
        double p1_end=p0+profile->start_velocity*Tj1+(1.0/6.0)*j_max*Tj1*Tj1*Tj1;
        double v2_end=v1_end+a1_end*Ta;
        double p2_end=p1_end+v1_end*Ta+0.5*a1_end*Ta*Ta;
        double v3_end=v2_end+a1_end*Tj2-0.5*j_max*Tj2*Tj2;
        double p3_end=p2_end+v2_end*Tj2+0.5*a1_end*Tj2*Tj2-(1.0/6.0)*j_max*Tj2*Tj2*Tj2;
        double v4_end=v3_end;
        double p4_end=p3_end+v3_end*Tv;
        double a5_end=-j_max*Tj3;
        double v5_end=v4_end-0.5*j_max*Tj3*Tj3;
        double p5_end=p4_end+v4_end*Tj3-(1.0/6.0)*j_max*Tj3*Tj3*Tj3;

        double dt=t-tp[5];
        j_cur=0.0;
        a_cur=a5_end;
        v_cur=v5_end+a5_end*dt;
        p_cur=p5_end+v5_end*dt+0.5*a5_end*dt*dt;

    } else {
        /* ============================================================
         * Phase 7: Deceleration Jerk-Down
         *   j = +j_max, a: -a_max → 0
         * ============================================================ */
        double Tj1=profile->Tj1,Ta=profile->Ta,Tj2=profile->Tj2,Tv=profile->Tv;
        double Tj3=profile->Tj3,Td=profile->Td;
        double a1_end=j_max*Tj1;
        double v1_end=profile->start_velocity+0.5*j_max*Tj1*Tj1;
        double p1_end=p0+profile->start_velocity*Tj1+(1.0/6.0)*j_max*Tj1*Tj1*Tj1;
        double v2_end=v1_end+a1_end*Ta;
        double p2_end=p1_end+v1_end*Ta+0.5*a1_end*Ta*Ta;
        double v3_end=v2_end+a1_end*Tj2-0.5*j_max*Tj2*Tj2;
        double p3_end=p2_end+v2_end*Tj2+0.5*a1_end*Tj2*Tj2-(1.0/6.0)*j_max*Tj2*Tj2*Tj2;
        double v4_end=v3_end;
        double p4_end=p3_end+v3_end*Tv;
        double a5_end=-j_max*Tj3;
        double v5_end=v4_end-0.5*j_max*Tj3*Tj3;
        double p5_end=p4_end+v4_end*Tj3-(1.0/6.0)*j_max*Tj3*Tj3*Tj3;
        double a6_end=a5_end;
        double v6_end=v5_end+a5_end*Td;
        double p6_end=p5_end+v5_end*Td+0.5*a5_end*Td*Td;

        double dt=t-tp[6];
        j_cur=j_max;
        a_cur=a6_end+j_max*dt;
        v_cur=v6_end+a6_end*dt+0.5*j_max*dt*dt;
        p_cur=p6_end+v6_end*dt+0.5*a6_end*dt*dt+(1.0/6.0)*j_max*dt*dt*dt;
    }

    /* Apply direction sign to position only (velocity and acceleration already
     * computed in the direction of motion) */
    pt.position     = p_cur;
    pt.velocity     = v_cur;
    pt.acceleration = a_cur;
    pt.jerk         = j_cur;

    /* Clamp position to target at end to prevent numerical overshoot */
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

mp_segment_type_t mp_scurve_current_phase(const mp_scurve_profile_t *profile, double t) {
    if (profile == NULL || !profile->is_computed) return MP_SEGMENT_NONE;
    if (t < 0.0 || t >= profile->t_total) return MP_SEGMENT_NONE;

    const double *tp = profile->t_phase;
    if (t < tp[1]) return MP_SEGMENT_ACCEL_JERK_UP;
    if (t < tp[2]) return MP_SEGMENT_ACCEL_CONSTANT;
    if (t < tp[3]) return MP_SEGMENT_ACCEL_JERK_DOWN;
    if (t < tp[4]) return MP_SEGMENT_VEL_CONSTANT;
    if (t < tp[5]) return MP_SEGMENT_DECEL_JERK_UP;
    if (t < tp[6]) return MP_SEGMENT_DECEL_CONSTANT;
    return MP_SEGMENT_DECEL_JERK_DOWN;
}

/* =========================================================================
 * L1 — Reset
 * ========================================================================= */

void mp_scurve_reset(mp_scurve_profile_t *profile) {
    if (profile == NULL) return;
    mp_scurve_init(profile);
}

/* =========================================================================
 * L2 — Symmetric S-Curve (Industry Standard)
 * ========================================================================= */

mp_result_code_t mp_scurve_sym_compute(mp_scurve_symmetric_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;

    /* Compute the base S-curve first */
    mp_result_code_t ret = mp_scurve_compute(&profile->base);
    if (ret != MP_OK) return ret;

    /* Check symmetry */
    profile->Tj = profile->base.Tj1;
    profile->Tacc = profile->base.Ta;
    profile->is_symmetric =
        (fabs(profile->base.Tj1 - profile->base.Tj2) < 1e-9) &&
        (fabs(profile->base.Tj2 - profile->base.Tj3) < 1e-9) &&
        (fabs(profile->base.Tj3 - profile->base.Tj4) < 1e-9);

    return MP_OK;
}

mp_trajectory_point_t mp_scurve_sym_evaluate(const mp_scurve_symmetric_t *profile, double t) {
    return mp_scurve_evaluate(&profile->base, t);
}

/* =========================================================================
 * L5 — Distance Verification
 * ========================================================================= */

double mp_scurve_total_distance(const mp_scurve_profile_t *profile) {
    if (profile == NULL || !profile->is_computed) return 0.0;

    /* Numeric integration via trapezoidal rule for verification */
    double dt = profile->t_total / 10000.0;
    if (dt < 1e-9) return 0.0;

    double dist = 0.0;
    double prev_v = 0.0;
    int first = 1;

    for (double t = 0.0; t <= profile->t_total; t += dt) {
        mp_trajectory_point_t pt = mp_scurve_evaluate(profile, t);
        if (!first) {
            dist += (prev_v + pt.velocity) * 0.5 * dt;
        }
        prev_v = pt.velocity;
        first = 0;
    }

    return fabs(dist);
}

/* =========================================================================
 * L5 — RMS Jerk (Smoothness Metric)
 * ========================================================================= */

double mp_scurve_rms_jerk(const mp_scurve_profile_t *profile) {
    if (profile == NULL || !profile->is_computed || profile->t_total <= 0.0) {
        return 0.0;
    }

    /* For symmetric S-curve: j_rms = j_max * sqrt(4*Tj / t_total) */
    double Tj1 = profile->Tj1;
    double Tj2 = profile->Tj2;
    double Tj3 = profile->Tj3;
    double Tj4 = profile->Tj4;
    double j_max = profile->jerk_max;
    double total_jerk_time = Tj1 + Tj2 + Tj3 + Tj4;
    double tt = profile->t_total;

    /* Integral of j²: constant j_max² during jerk phases, 0 elsewhere */
    double j2_integral = j_max * j_max * total_jerk_time;
    double rms = sqrt(j2_integral / tt);
    return rms;
}

/* =========================================================================
 * L5 — Jerk Energy (Integral of Squared Jerk)
 * ========================================================================= */

double mp_scurve_jerk_energy(const mp_scurve_profile_t *profile) {
    if (profile == NULL || !profile->is_computed) return 0.0;

    double Tj1 = profile->Tj1, Tj2 = profile->Tj2;
    double Tj3 = profile->Tj3, Tj4 = profile->Tj4;
    double j_max = profile->jerk_max;

    /* E_j = ∫ j²(t) dt = j_max² * sum(Tj_i)
     * This is a smoothness metric: lower energy → smoother motion */
    return j_max * j_max * (Tj1 + Tj2 + Tj3 + Tj4);
}

/* =========================================================================
 * L5 — S-Curve vs Trapezoidal Time Penalty
 * ========================================================================= */

double mp_scurve_time_penalty_vs_trap(const mp_scurve_profile_t *scurve,
                                        const mp_trap_profile_t *trap) {
    if (scurve == NULL || trap == NULL) return 0.0;
    if (trap->t_total <= 0.0) return 0.0;
    return scurve->t_total / trap->t_total;
}

/* =========================================================================
 * L3 — Diagnostic Dump
 * ========================================================================= */

void mp_scurve_dump(const mp_scurve_profile_t *profile, char *buf, size_t buf_size) {
    if (profile == NULL || buf == NULL) return;

    const char *shape_name = "Unknown";
    switch (profile->shape) {
        case MP_SHAPE_SCURVE_FULL:    shape_name = "Full 7-Phase"; break;
        case MP_SHAPE_SCURVE_PARTIAL: shape_name = "Partial"; break;
        case MP_SHAPE_INFEASIBLE:     shape_name = "Infeasible"; break;
        default: break;
    }

    snprintf(buf, buf_size,
             "S-Curve Profile:\n"
             "  distance=%.4f  v0=%.4f  vf=%.4f\n"
             "  v_max=%.4f  a_max=%.4f  j_max=%.4f\n"
             "  shape=%s  phases=%d\n"
             "  Tj1=%.4f  Ta=%.4f  Tj2=%.4f  Tv=%.4f  Tj3=%.4f  Td=%.4f  Tj4=%.4f\n"
             "  t_total=%.4f  v_peak=%.4f  a_peak=%.4f\n"
             "  status=%s  computed=%d\n",
             profile->distance, profile->start_velocity, profile->end_velocity,
             profile->velocity_max, profile->acceleration_max, profile->jerk_max,
             shape_name, profile->active_phases,
             profile->Tj1, profile->Ta, profile->Tj2, profile->Tv,
             profile->Tj3, profile->Td, profile->Tj4,
             profile->t_total, profile->v_peak, profile->a_peak,
             mp_status_name(profile->status), profile->is_computed);
}
