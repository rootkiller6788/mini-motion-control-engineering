/**
 * @file profile_advanced.c
 * @brief Advanced Motion Profiles — Polynomial, Spline, Blend, Online Modification
 *
 * Implements polynomial (quintic, septic) profiles, linear segments with
 * polynomial blends, and online trajectory modification for on-the-fly
 * target changes.
 *
 * Knowledge Coverage:
 *   L5 — Quintic and septic polynomial trajectory planning
 *   L6 — Waypoint-to-waypoint linear segment with blend zones
 *   L7 — Conveyor tracking, pick-and-place, CNC path planning
 *   L8 — Online trajectory modification, snap-limited profiles
 */

#include "profile_advanced.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* =========================================================================
 * L5 — Quintic Polynomial Profile
 * ========================================================================= */

void mp_quintic_init(mp_quintic_profile_t *profile) {
    if (profile == NULL) return;
    memset(profile, 0, sizeof(*profile));
}

mp_result_code_t mp_quintic_compute(mp_quintic_profile_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;
    if (profile->duration <= 0.0) return MP_ERR_TIME_NEGATIVE;

    double T  = profile->duration;
    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T3 * T;
    double T5 = T4 * T;

    double p0 = profile->p_start;
    double v0 = profile->v_start;
    double a0 = profile->a_start;
    double pf = profile->p_end;
    double vf = profile->v_end;
    double af = profile->a_end;

    double dp = pf - p0;

    /*
     * Solve for coefficients a0..a5 from boundary conditions:
     *
     * p(0) = a0                         = p0
     * v(0) = a1                         = v0
     * a(0) = 2*a2                       = a0 → a2 = a0/2
     * p(T) = a0 + a1*T + a2*T² + a3*T³ + a4*T⁴ + a5*T⁵ = pf
     * v(T) = a1 + 2*a2*T + 3*a3*T² + 4*a4*T³ + 5*a5*T⁴ = vf
     * a(T) = 2*a2 + 6*a3*T + 12*a4*T² + 20*a5*T³ = af
     *
     * Solve the 3×3 system for a3, a4, a5:
     *
     * Let B = [pf - p0 - v0*T - (a0/2)*T²]
     *         [vf - v0 - a0*T]
     *         [af - a0]
     *
     * [ T³   T⁴   T⁵  ] [a3]   [B0]
     * [ 3T²  4T³  5T⁴ ] [a4] = [B1]
     * [ 6T   12T² 20T³ ] [a5]   [B2]
     *
     * Solve via Cramer's rule or closed-form.
     */

    profile->a0 = p0;
    profile->a1 = v0;
    profile->a2 = a0 / 2.0;

    double B0 = dp - v0 * T - profile->a2 * T2;
    double B1 = vf - v0 - a0 * T;
    double B2 = af - a0;

    /*
     * Determinant of the 3×3 matrix M:
     *   M = [ T³    T⁴    T⁵  ]
     *       [ 3T²   4T³   5T⁴ ]
     *       [ 6T    12T²  20T³ ]
     *
     * det(M) = T³ * (4T³*20T³ - 5T⁴*12T²) - T⁴*(3T²*20T³ - 5T⁴*6T) + T⁵*(3T²*12T² - 4T³*6T)
     *        = T³*(80T⁶ - 60T⁶) - T⁴*(60T⁵ - 30T⁵) + T⁵*(36T⁴ - 24T⁴)
     *        = T³*20T⁶ - T⁴*30T⁵ + T⁵*12T⁴
     *        = 20T⁹ - 30T⁹ + 12T⁹
     *        = 2T⁹
     *
     * Determinant for a3 (replace column 0 with B):
     *   det3 = B0*(4T³*20T³ - 5T⁴*12T²) - T⁴*(B1*20T³ - 5T⁴*B2) + T⁵*(B1*12T² - 4T³*B2)
     *        = B0*(80T⁶-60T⁶) - T⁴*(20B1*T³ - 5B2*T⁴) + T⁵*(12B1*T² - 4B2*T³)
     *        = 20B0*T⁶ - 20B1*T⁷ + 5B2*T⁸ + 12B1*T⁷ - 4B2*T⁸
     *        = 20B0*T⁶ - 8B1*T⁷ + B2*T⁸
     *        = T⁶*(20B0 - 8B1*T + B2*T²)
     *
     * a3 = det3 / det(M) = (20*B0 - 8*B1*T + B2*T²) / (2*T³)
     *
     * Similarly:
     *   a4 = (-30*B0 + 14*B1*T - 2*B2*T²) / (2*T⁴)
     *   a5 = (12*B0 - 6*B1*T + B2*T²) / (2*T⁵)
     */

    profile->a3 = (20.0 * B0 - 8.0 * B1 * T + B2 * T2) / (2.0 * T3);
    profile->a4 = (-30.0 * B0 + 14.0 * B1 * T - 2.0 * B2 * T2) / (2.0 * T4);
    profile->a5 = (12.0 * B0 - 6.0 * B1 * T + B2 * T2) / (2.0 * T5);

    profile->is_computed = 1;
    return MP_OK;
}

mp_trajectory_point_t mp_quintic_evaluate(const mp_quintic_profile_t *profile, double t) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.time = t;

    if (profile == NULL || !profile->is_computed) return pt;

    /* Clamp t */
    if (t < 0.0) t = 0.0;
    if (t > profile->duration) t = profile->duration;

    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    /* Position */
    pt.position = profile->a0 + profile->a1 * t + profile->a2 * t2
                + profile->a3 * t3 + profile->a4 * t4 + profile->a5 * t5;

    /* Velocity (1st derivative) */
    pt.velocity = profile->a1 + 2.0 * profile->a2 * t
                + 3.0 * profile->a3 * t2 + 4.0 * profile->a4 * t3
                + 5.0 * profile->a5 * t4;

    /* Acceleration (2nd derivative) */
    pt.acceleration = 2.0 * profile->a2
                    + 6.0 * profile->a3 * t + 12.0 * profile->a4 * t2
                    + 20.0 * profile->a5 * t3;

    /* Jerk (3rd derivative) */
    pt.jerk = 6.0 * profile->a3 + 24.0 * profile->a4 * t + 60.0 * profile->a5 * t2;

    return pt;
}

/* =========================================================================
 * L5 — Septic (7th-Order) Polynomial Profile
 * ========================================================================= */

void mp_septic_init(mp_septic_profile_t *profile) {
    if (profile == NULL) return;
    memset(profile, 0, sizeof(*profile));
}

mp_result_code_t mp_septic_compute(mp_septic_profile_t *profile) {
    if (profile == NULL) return MP_ERR_NULL_POINTER;
    if (profile->duration <= 0.0) return MP_ERR_TIME_NEGATIVE;

    double T = profile->duration;

    /*
     * Septic polynomial: p(t) = a0 + a1*t + a2*t² + ... + a7*t⁷
     *
     * Boundary conditions (8):
     *   p(0)=p0, v(0)=v0, a(0)=a0, j(0)=j0
     *   p(T)=pf, v(T)=vf, a(T)=af, j(T)=jf
     *
     * Lower coefficients from initial conditions:
     *   a0 = p0
     *   a1 = v0
     *   a2 = a0/2
     *   a3 = j0/6
     *
     * Upper 4 coefficients from final conditions:
     *   Solve 4×4 linear system.
     *
     * For brevity, implement the closed-form solution derived from
     * the boundary constraints. The approach mirrors the quintic with
     * one additional derivative (jerk boundary conditions).
     */

    double p0 = profile->p_start, v0 = profile->v_start;
    double a0 = profile->a_start, j0 = profile->j_start;
    double pf = profile->p_end, vf = profile->v_end;
    double af = profile->a_end, jf = profile->j_end;

    profile->a0 = p0;
    profile->a1 = v0;
    profile->a2 = a0 / 2.0;
    profile->a3 = j0 / 6.0;

    /* Build the 4×4 system for a4,a5,a6,a7:
     *
     * Let C0 = pf - (a0 + a1*T + a2*T² + a3*T³)
     *     C1 = vf - (a1 + 2*a2*T + 3*a3*T²)
     *     C2 = af - (2*a2 + 6*a3*T)
     *     C3 = jf - (6*a3)
     *
     * Then:
     *   a4*T⁴ + a5*T⁵ + a6*T⁶ + a7*T⁷ = C0
     *   4*a4*T³ + 5*a5*T⁴ + 6*a6*T⁵ + 7*a7*T⁶ = C1
     *   12*a4*T² + 20*a5*T³ + 30*a6*T⁴ + 42*a7*T⁵ = C2
     *   24*a4*T + 60*a5*T² + 120*a6*T³ + 210*a7*T⁴ = C3
     *
     * Solve using Gaussian elimination with pivoting.
     */

    double T2 = T * T, T3 = T2 * T, T4 = T3 * T;
    double T5 = T4 * T, T6 = T5 * T, T7 = T6 * T;

    double C0 = pf - (profile->a0 + profile->a1 * T + profile->a2 * T2 + profile->a3 * T3);
    double C1 = vf - (profile->a1 + 2.0 * profile->a2 * T + 3.0 * profile->a3 * T2);
    double C2 = af - (2.0 * profile->a2 + 6.0 * profile->a3 * T);
    double C3 = jf - (6.0 * profile->a3);

    /* Augmented matrix [A|C] */
    double A[4][5] = {
        {T4,     T5,     T6,     T7,     C0},
        {4.0*T3, 5.0*T4, 6.0*T5, 7.0*T6, C1},
        {12.0*T2,20.0*T3,30.0*T4,42.0*T5,C2},
        {24.0*T, 60.0*T2,120.0*T3,210.0*T4,C3}
    };

    /* Gaussian elimination */
    for (int col = 0; col < 4; col++) {
        /* Partial pivoting */
        int max_row = col;
        double max_val = fabs(A[col][col]);
        for (int row = col + 1; row < 4; row++) {
            if (fabs(A[row][col]) > max_val) {
                max_val = fabs(A[row][col]);
                max_row = row;
            }
        }
        /* Swap rows */
        if (max_row != col) {
            for (int j = col; j < 5; j++) {
                double tmp = A[col][j];
                A[col][j] = A[max_row][j];
                A[max_row][j] = tmp;
            }
        }

        /* Eliminate below */
        for (int row = col + 1; row < 4; row++) {
            double factor = A[row][col] / A[col][col];
            for (int j = col; j < 5; j++) {
                A[row][j] -= factor * A[col][j];
            }
        }
    }

    /* Back substitution */
    double x[4] = {0, 0, 0, 0};
    for (int i = 3; i >= 0; i--) {
        double sum = A[i][4];
        for (int j = i + 1; j < 4; j++) {
            sum -= A[i][j] * x[j];
        }
        /* Check for singular matrix */
        if (fabs(A[i][i]) < 1e-30) {
            return MP_ERR_CONSTRAINT_VIOLATION;
        }
        x[i] = sum / A[i][i];
    }

    profile->a4 = x[0];
    profile->a5 = x[1];
    profile->a6 = x[2];
    profile->a7 = x[3];

    profile->is_computed = 1;
    return MP_OK;
}

mp_trajectory_point_t mp_septic_evaluate(const mp_septic_profile_t *profile, double t) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.time = t;

    if (profile == NULL || !profile->is_computed) return pt;

    if (t < 0.0) t = 0.0;
    if (t > profile->duration) t = profile->duration;

    double t2 = t * t, t3 = t2 * t, t4 = t3 * t;
    double t5 = t4 * t, t6 = t5 * t, t7 = t6 * t;

    double a[8] = {profile->a0, profile->a1, profile->a2, profile->a3,
                   profile->a4, profile->a5, profile->a6, profile->a7};

    /* Horner's method for p(t) */
    pt.position = a[0] + t*(a[1] + t*(a[2] + t*(a[3] + t*(a[4] + t*(a[5] + t*(a[6] + t*a[7]))))));

    /* v(t) = a1 + 2*a2*t + 3*a3*t² + 4*a4*t³ + 5*a5*t⁴ + 6*a6*t⁵ + 7*a7*t⁶ */
    pt.velocity = a[1] + t*(2.0*a[2] + t*(3.0*a[3] + t*(4.0*a[4] + t*(5.0*a[5] + t*(6.0*a[6] + 7.0*a[7]*t)))));

    /* a(t) = 2*a2 + 6*a3*t + 12*a4*t² + 20*a5*t³ + 30*a6*t⁴ + 42*a7*t⁵ */
    pt.acceleration = 2.0*a[2] + t*(6.0*a[3] + t*(12.0*a[4] + t*(20.0*a[5] + t*(30.0*a[6] + 42.0*a[7]*t))));

    /* j(t) = 6*a3 + 24*a4*t + 60*a5*t² + 120*a6*t³ + 210*a7*t⁴ */
    pt.jerk = 6.0*a[3] + t*(24.0*a[4] + t*(60.0*a[5] + t*(120.0*a[6] + 210.0*a[7]*t)));

    return pt;
}

/* =========================================================================
 * L6 — Linear Segment with Blends
 * ========================================================================= */

mp_result_code_t mp_blended_path_compute(mp_blended_path_t *path, int num_segments) {
    if (path == NULL || num_segments <= 0) return MP_ERR_NULL_POINTER;

    /* A blended path consists of:
     *   - Entry blend zone (polynomial transition from prev segment)
     *   - Linear segment (constant velocity)
     *   - Exit blend zone (polynomial transition to next segment)
     *
     * This is simplified: each segment is computed independently.
     * For a full path, the blend zones overlap across via points.
     *
     * In practice, CNC controllers compute:
     *   1. Blend radius at each via point
     *   2. Entry/exit transition times
     *   3. Linear velocity in the segment
     */

    for (int i = 0; i < num_segments; i++) {
        mp_linear_blend_segment_t *seg = &path->segments[i];

        if (seg->v_desired <= 0.0 || seg->a_blend <= 0.0) {
            return MP_ERR_ACCEL_UNSATISFIABLE;
        }

        double abs_d = fabs(seg->p_end - seg->p_start);
        if (abs_d < 1e-9) return MP_ERR_INVALID_DISTANCE;

        seg->t_blend_entry = seg->v_desired / seg->a_blend;
        seg->t_blend_exit  = seg->v_desired / seg->a_blend;

        /* Distance during blends (parabolic approximation):
         *   d_blend = 0.5 * a * t_blend²
         */
        double d_entry = 0.5 * seg->a_blend * seg->t_blend_entry * seg->t_blend_entry;
        double d_exit  = 0.5 * seg->a_blend * seg->t_blend_exit * seg->t_blend_exit;

        double d_linear_available = abs_d - d_entry - d_exit;
        if (d_linear_available < 0.0) {
            /* Blends overlap — reduce velocity */
            double t_blend_max = sqrt(abs_d / seg->a_blend);
            seg->t_blend_entry = t_blend_max;
            seg->t_blend_exit  = t_blend_max;
            seg->v_desired = seg->a_blend * t_blend_max;
            d_linear_available = 0.0;
        }

        seg->t_linear = d_linear_available / seg->v_desired;
        seg->t_total = seg->t_blend_entry + seg->t_linear + seg->t_blend_exit;
        seg->is_computed = 1;
    }

    path->num_segments = num_segments;
    path->total_time = 0.0;
    for (int i = 0; i < num_segments; i++) {
        path->total_time += path->segments[i].t_total;
    }
    path->is_computed = 1;

    return MP_OK;
}

mp_trajectory_point_t mp_blended_path_evaluate(const mp_blended_path_t *path, double t) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));
    pt.time = t;

    if (path == NULL || !path->is_computed || path->num_segments <= 0) return pt;

    /* Find which segment t falls into */
    double t_accum = 0.0;
    for (int i = 0; i < path->num_segments; i++) {
        double seg_start = t_accum;
        double seg_end = t_accum + path->segments[i].t_total;

        if (t >= seg_start && t < seg_end) {
            /* Inside segment i */
            double dt = t - seg_start;
            mp_linear_blend_segment_t *seg = &path->segments[i];
            double dir = (seg->p_end >= seg->p_start) ? 1.0 : -1.0;

            /* Simple linear interpolation with parabolic blends */
            if (dt < seg->t_blend_entry) {
                /* Entry blend: v(t) = a * dt */
                double a = seg->a_blend;
                pt.velocity = dir * a * dt;
                pt.acceleration = dir * a;
                pt.position = seg->p_start + dir * 0.5 * a * dt * dt;
            } else if (dt < seg->t_blend_entry + seg->t_linear) {
                /* Linear segment */
                double dt_lin = dt - seg->t_blend_entry;
                double p_entry = seg->p_start + dir * 0.5 * seg->a_blend
                               * seg->t_blend_entry * seg->t_blend_entry;
                pt.velocity = dir * seg->v_desired;
                pt.acceleration = 0.0;
                pt.position = p_entry + dir * seg->v_desired * dt_lin;
            } else {
                /* Exit blend: v(t) = v_desired - a * (dt - t_lin_start) */
                double dt_exit = dt - seg->t_blend_entry - seg->t_linear;
                double a = seg->a_blend;
                double p_exit_start = seg->p_start + dir * (
                    0.5 * a * seg->t_blend_entry * seg->t_blend_entry
                    + seg->v_desired * seg->t_linear);
                double v0 = seg->v_desired;
                pt.velocity = dir * (v0 - a * dt_exit);
                pt.acceleration = -dir * a;
                pt.position = p_exit_start + dir * (v0 * dt_exit - 0.5 * a * dt_exit * dt_exit);
                if (pt.velocity < 0) pt.velocity = 0.0;
            }
            pt.jerk = 0.0;  /* Parabolic blend has step changes in accel */
            return pt;
        }
        t_accum = seg_end;
    }

    /* Past end — hold at final position */
    if (t >= t_accum && path->num_segments > 0) {
        pt.position = path->segments[path->num_segments - 1].p_end;
        pt.velocity = 0.0;
        pt.acceleration = 0.0;
        pt.jerk = 0.0;
    }

    return pt;
}

/* =========================================================================
 * L8 — Online Trajectory Modification
 * ========================================================================= */

void mp_online_modifier_init(mp_online_modifier_t *mod,
                               const mp_constraint_set_t *constraints) {
    if (mod == NULL) return;
    memset(mod, 0, sizeof(*mod));
    if (constraints != NULL) {
        mod->constraints = *constraints;
    }
    mod->status = MP_STATUS_IDLE;
    mod->transition_active = 0;
}

mp_result_code_t mp_online_modifier_set_target(mp_online_modifier_t *mod,
                                                  double new_target,
                                                  double new_target_vel) {
    if (mod == NULL) return MP_ERR_NULL_POINTER;

    /* Set up a transition S-curve from current state to new target */
    mp_scurve_profile_t *tp = &mod->transition_profile;
    mp_scurve_init(tp);

    double distance = new_target - mod->current_position;

    mp_scurve_set_motion(tp,
                          mod->current_position, new_target,
                          fabs(mod->current_velocity), fabs(new_target_vel),
                          mod->constraints.velocity_max,
                          mod->constraints.acceleration_max,
                          mod->constraints.deceleration_max,
                          mod->constraints.jerk_max);

    mp_result_code_t ret = mp_scurve_compute(tp);
    if (ret != MP_OK) return ret;

    mod->target_position = new_target;
    mod->target_velocity = new_target_vel;
    mod->transition_elapsed = 0.0;  /* Reset transition time */
    mod->transition_active = 1;
    mod->status = MP_STATUS_ACCEL;

    return MP_OK;
}

mp_trajectory_point_t mp_online_modifier_update(mp_online_modifier_t *mod, double dt) {
    mp_trajectory_point_t pt;
    memset(&pt, 0, sizeof(pt));

    if (mod == NULL || !mod->transition_active) return pt;

    mp_scurve_profile_t *tp = &mod->transition_profile;
    pt = mp_scurve_evaluate(tp, mod->transition_elapsed);
    mod->transition_elapsed += dt;

    mod->current_position = pt.position;
    mod->current_velocity = pt.velocity;
    mod->current_acceleration = pt.acceleration;
    mod->current_jerk = pt.jerk;

    if (mod->transition_elapsed >= tp->t_total) {
        mod->transition_active = 0;
        mod->status = MP_STATUS_COMPLETE;
    }

    return pt;
}

int mp_online_modifier_is_done(const mp_online_modifier_t *mod) {
    if (mod == NULL) return 1;
    return !mod->transition_active;
}
