/**
 * @file maxis_trajectory.c
 * @brief Trajectory Generation -- S-Curve, Trapezoidal, and Quintic Profiles
 *
 * Knowledge Coverage:
 *   L5: 7-segment jerk-limited S-curve computation per VDI 2143
 *   L5: Trapezoidal velocity profile
 *   L5: Quintic polynomial trajectory
 *   L2: Path parameterization and time-parameter mapping
 *
 * Reference:
 *   Biagiotti & Melchiorri (2008). Trajectory Planning. Springer.
 *   VDI 2143: Motion Design for Cam Mechanisms.
 */

#include "maxis_trajectory.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Enumeration to String
 * ========================================================================= */

const char* maxis_profile_type_name(maxis_profile_type_t pt) {
    switch (pt) {
        case MAXIS_PROFILE_TRAPEZOIDAL:  return "Trapezoidal";
        case MAXIS_PROFILE_SCURVE:       return "S-Curve (7-segment jerk-limited)";
        case MAXIS_PROFILE_SIN2:         return "Sine-Squared";
        case MAXIS_PROFILE_CUBIC_SPLINE: return "Cubic Spline";
        case MAXIS_PROFILE_QUINTIC:      return "Quintic Polynomial";
        default:                         return "Unknown";
    }
}

/* =========================================================================
 * L5 -- 7-Segment Jerk-Limited S-Curve Profile (VDI 2143)
 * ========================================================================= */

static double min3(double a, double b, double c) {
    double m = (a < b) ? a : b;
    return (m < c) ? m : c;
}

static double max2(double a, double b) {
    return (a > b) ? a : b;
}

int maxis_scurve_compute(maxis_scurve_profile_t *prof) {
    if (prof == NULL) return -1;
    if (prof->j_max <= 0.0) return -1;
    if (prof->a_max <= 0.0) return -1;
    if (prof->d_max <= 0.0) return -1;
    if (prof->v_max <= 0.0) return -1;
    if (prof->distance <= 0.0) return -1;
    if (prof->v_start < 0.0 || prof->v_end < 0.0) return -1;

    memset(prof->t, 0, sizeof(prof->t));
    memset(prof->j, 0, sizeof(prof->j));
    memset(prof->a_start, 0, sizeof(prof->a_start));
    memset(prof->v_start_seg, 0, sizeof(prof->v_start_seg));
    memset(prof->s_start, 0, sizeof(prof->s_start));
    prof->num_segments = 0;
    prof->valid = 0;

    double J = prof->j_max;
    double A = prof->a_max;
    double D = prof->d_max;
    double V = prof->v_max;
    double vs = prof->v_start;
    double ve = prof->v_end;
    double S = prof->distance;

    /* Normalize: clamp start/end velocities to V */
    if (vs > V) vs = V;
    if (ve > V) ve = V;

    /* Time to reach A with jerk J: t_j = A / J */
    double tj = A / J;
    double td = D / J;  /* Time to reach D with jerk J (decel) */

    /* Distance covered during acceleration phase to reach V from vs:
     * If vs can reach V with full profile:
     *   t1 = t3 = tj (if A is reached)
     *   t2 = (V - vs) / A - tj (if V is reached)
     *
     * Case 1: vs to V via full accel profile
     * Case 2: vs to V without reaching A (triangular jerk)
     */
    double dV_accel = V - vs;
    double t_accel_ramp = dV_accel / A;

    double t1, t2, t3;
    if (t_accel_ramp >= 2.0 * tj) {
        /* Full profile: reach A_max */
        t1 = tj;
        t3 = tj;
        t2 = t_accel_ramp - 2.0 * tj;
    } else {
        /* Triangular: don't reach A_max, peak accel = sqrt(J * dV) */
        t1 = sqrt(dV_accel / J);
        t3 = t1;
        t2 = 0.0;
    }

    /* Distance covered in acceleration phase */
    double s_accel = 0.0;
    {
        /* s(t1) = vs*t1 + J*t1^3/6
         * v(t1) = vs + J*t1^2/2 */
        double v1 = vs + 0.5 * J * t1 * t1;
        double s1 = vs * t1 + J * t1 * t1 * t1 / 6.0;

        /* s(t1+t2) = s1 + v1*t2 + A*t2^2/2 */
        double v2 = v1 + A * t2;
        double s2 = s1 + v1 * t2 + 0.5 * A * t2 * t2;

        /* s(t1+t2+t3) = s2 + v2*t3 + A*t3^2/2 - J*t3^3/6 */
        s_accel = s2 + v2 * t3 + 0.5 * A * t3 * t3 - J * t3 * t3 * t3 / 6.0;
    }

    /* Deceleration phase: from V to ve */
    double dV_decel = V - ve;
    double t_decel_ramp = dV_decel / D;

    double t5, t6, t7;
    if (t_decel_ramp >= 2.0 * td) {
        t5 = td;
        t7 = td;
        t6 = t_decel_ramp - 2.0 * td;
    } else {
        t5 = sqrt(dV_decel / J);
        t7 = t5;
        t6 = 0.0;
    }

    double s_decel = 0.0;
    {
        double v5 = V;
        double s5 = 0.0;

        double v6 = v5 - 0.5 * J * t5 * t5;
        double s6 = v5 * t5 - J * t5 * t5 * t5 / 6.0;

        double v7 = v6 - D * t6;
        double s7 = s6 + v6 * t6 - 0.5 * D * t6 * t6;

        s_decel = s7 + v7 * t7 - 0.5 * D * t7 * t7 + J * t7 * t7 * t7 / 6.0;
    }

    /* Check if distance is sufficient for full V profile */
    double s_total_no_const = s_accel + s_decel;
    double t4 = 0.0;

    if (s_total_no_const > S) {
        /* Cannot reach V -- need to compute reduced peak velocity */
        /* Use bisection to find V_peak such that distance matches */
        double v_low = max2(vs, ve);
        double v_high = V;
        int found = 0;

        for (int iter = 0; iter < 50; iter++) {
            double v_mid = (v_low + v_high) / 2.0;
            double da = v_mid - vs;
            double dd = v_mid - ve;

            double ta1, ta2, ta3;
            if (da / A >= 2.0 * tj) {
                ta1 = tj; ta3 = tj; ta2 = da / A - 2.0 * tj;
            } else {
                ta1 = sqrt(da / J); ta3 = ta1; ta2 = 0.0;
            }
            double sa = 0.0;
            {
                double v1 = vs + 0.5 * J * ta1 * ta1;
                double s1 = vs * ta1 + J * ta1 * ta1 * ta1 / 6.0;
                double v2 = v1 + A * ta2;
                double s2 = s1 + v1 * ta2 + 0.5 * A * ta2 * ta2;
                sa = s2 + v2 * ta3 + 0.5 * A * ta3 * ta3 - J * ta3 * ta3 * ta3 / 6.0;
            }

            double td1, td2, td3;
            if (dd / D >= 2.0 * td) {
                td1 = td; td3 = td; td2 = dd / D - 2.0 * td;
            } else {
                td1 = sqrt(dd / J); td3 = td1; td2 = 0.0;
            }
            double sd = 0.0;
            {
                double v1 = v_mid;
                double s1 = 0.0;
                double v2 = v1 - 0.5 * J * td1 * td1;
                double s2 = v1 * td1 - J * td1 * td1 * td1 / 6.0;
                double v3 = v2 - D * td2;
                double s3 = s2 + v2 * td2 - 0.5 * D * td2 * td2;
                sd = s3 + v3 * td3 - 0.5 * D * td3 * td3 + J * td3 * td3 * td3 / 6.0;
            }

            if (fabs(sa + sd - S) < 1e-9 * S) {
                /* Converged */
                t1 = ta1; t2 = ta2; t3 = ta3;
                t5 = td1; t6 = td2; t7 = td3;
                t4 = 0.0;
                V = v_mid;
                s_accel = sa;
                s_decel = sd;
                found = 1;
                break;
            } else if (sa + sd > S) {
                v_high = v_mid;
            } else {
                v_low = v_mid;
            }
        }
        if (!found) {
            return -1;  /* Could not converge */
        }
    } else {
        /* Constant velocity phase exists */
        t4 = (S - s_total_no_const) / V;
    }

    /* Now populate the profile structure */
    prof->t[0] = t1;
    prof->t[1] = t2;
    prof->t[2] = t3;
    prof->t[3] = t4;
    prof->t[4] = t5;
    prof->t[5] = t6;
    prof->t[6] = t7;

    prof->j[0] =  J;   /* Segment I:   +jerk */
    prof->j[1] =  0.0; /* Segment II:  0 jerk */
    prof->j[2] = -J;   /* Segment III: -jerk */
    prof->j[3] =  0.0; /* Segment IV:  0 jerk */
    prof->j[4] = -J;   /* Segment V:   -jerk */
    prof->j[5] =  0.0; /* Segment VI:  0 jerk */
    prof->j[6] =  J;   /* Segment VII: +jerk */

    /* Starting state for each segment */
    prof->a_start[0] = 0.0;
    prof->v_start_seg[0] = vs;
    prof->s_start[0] = 0.0;

    /* Accumulate through segments */
    for (int i = 1; i < 7; i++) {
        double dt = prof->t[i - 1];
        double jj = prof->j[i - 1];
        double aa = prof->a_start[i - 1];
        double vv = prof->v_start_seg[i - 1];
        double ss = prof->s_start[i - 1];

        prof->a_start[i] = aa + jj * dt;
        prof->v_start_seg[i] = vv + aa * dt + 0.5 * jj * dt * dt;
        prof->s_start[i] = ss + vv * dt + 0.5 * aa * dt * dt
                           + jj * dt * dt * dt / 6.0;
    }

    /* Count active segments */
    prof->num_segments = 0;
    for (int i = 0; i < 7; i++) {
        if (prof->t[i] > 1e-12) {
            prof->num_segments = i + 1;
        }
    }
    if (prof->num_segments == 0) prof->num_segments = 7;

    prof->valid = 1;
    return 0;
}

int maxis_scurve_evaluate(const maxis_scurve_profile_t *prof,
                           double t,
                           maxis_traj_point_1d_t *point) {
    if (prof == NULL || point == NULL) return -1;
    if (!prof->valid) return -1;

    double total_time = 0.0;
    for (int i = 0; i < prof->num_segments; i++) {
        total_time += prof->t[i];
    }

    if (t < 0.0 || t > total_time + 1e-12) return -1;
    if (t > total_time) t = total_time;

    /* Find which segment t falls in */
    double t_accum = 0.0;
    int seg = 0;
    for (int i = 0; i < prof->num_segments; i++) {
        if (t <= t_accum + prof->t[i] + 1e-12) {
            seg = i;
            break;
        }
        t_accum += prof->t[i];
        seg = i;
    }

    double dt = t - t_accum;
    double jj = prof->j[seg];
    double aa = prof->a_start[seg];
    double vv = prof->v_start_seg[seg];
    double ss = prof->s_start[seg];

    point->time = t;
    point->position = ss + vv * dt + 0.5 * aa * dt * dt
                      + jj * dt * dt * dt / 6.0;
    point->velocity = vv + aa * dt + 0.5 * jj * dt * dt;
    point->acceleration = aa + jj * dt;
    point->jerk = jj;

    return 0;
}

double maxis_scurve_total_time(const maxis_scurve_profile_t *prof) {
    if (prof == NULL || !prof->valid) return 0.0;
    double total = 0.0;
    for (int i = 0; i < prof->num_segments; i++) {
        total += prof->t[i];
    }
    return total;
}

double maxis_scurve_final_position(const maxis_scurve_profile_t *prof) {
    if (prof == NULL || !prof->valid) return 0.0;
    int last = prof->num_segments - 1;
    if (last < 0) return 0.0;
    double dt = prof->t[last];
    double jj = prof->j[last];
    double aa = prof->a_start[last];
    double vv = prof->v_start_seg[last];
    double ss = prof->s_start[last];
    return ss + vv * dt + 0.5 * aa * dt * dt + jj * dt * dt * dt / 6.0;
}

/* =========================================================================
 * L5 -- Trapezoidal Velocity Profile
 * ========================================================================= */

int maxis_trapezoidal_compute(maxis_trapezoidal_profile_t *prof) {
    if (prof == NULL) return -1;
    if (prof->a_max <= 0.0 || prof->d_max <= 0.0) return -1;
    if (prof->v_max <= 0.0) return -1;
    if (prof->distance <= 0.0) return -1;

    double A = prof->a_max;
    double D = prof->d_max;
    double V = prof->v_max;
    double vs = prof->v_start;
    double ve = prof->v_end;
    double S = prof->distance;

    /* Acceleration time to reach V from vs */
    double ta = (V - vs) / A;
    double sa = vs * ta + 0.5 * A * ta * ta;

    /* Deceleration time from V to ve */
    double td = (V - ve) / D;
    double sd = V * td - 0.5 * D * td * td;

    double sc = S - sa - sd;

    if (sc < 0.0) {
        /* Cannot reach V_max. Solve for V_peak:
         * S = (Vp^2 - vs^2)/(2A) + (Vp^2 - ve^2)/(2D) */
        double Vp = sqrt((2.0 * A * D * S + D * vs * vs + A * ve * ve)
                          / (A + D));
        ta = (Vp - vs) / A;
        td = (Vp - ve) / D;
        sc = 0.0;
        V = Vp;
    }

    prof->t_accel = ta;
    prof->t_const = sc / V;
    prof->t_decel = td;
    prof->position_accel_end = sa;
    prof->position_const_end = sa + sc;
    prof->valid = 1;

    return 0;
}

int maxis_trapezoidal_evaluate(const maxis_trapezoidal_profile_t *prof,
                                double t,
                                double *position,
                                double *velocity,
                                double *acceleration) {
    if (prof == NULL || position == NULL || velocity == NULL
        || acceleration == NULL) return -1;
    if (!prof->valid) return -1;

    double ta = prof->t_accel;
    double tc = prof->t_const;
    double td = prof->t_decel;
    double A = prof->a_max;
    double D = prof->d_max;
    double vs = prof->v_start;

    if (t <= ta) {
        /* Acceleration phase */
        *acceleration = A;
        *velocity = vs + A * t;
        *position = vs * t + 0.5 * A * t * t;
    } else if (t <= ta + tc) {
        /* Constant velocity phase */
        double dt = t - ta;
        double v_const = vs + A * ta;
        *acceleration = 0.0;
        *velocity = v_const;
        *position = prof->position_accel_end + v_const * dt;
    } else if (t <= ta + tc + td) {
        /* Deceleration phase */
        double dt = t - ta - tc;
        double v_const = vs + A * ta;
        *acceleration = -D;
        *velocity = v_const - D * dt;
        *position = prof->position_const_end
                    + v_const * dt - 0.5 * D * dt * dt;
    } else {
        /* After profile completion */
        double total_t = ta + tc + td;
        double dt = total_t - ta - tc;
        double v_const = vs + A * ta;
        *acceleration = 0.0;
        *velocity = prof->v_end;
        *position = prof->position_const_end
                    + v_const * dt - 0.5 * D * dt * dt;
    }

    return 0;
}

/* =========================================================================
 * L5 -- Quintic Polynomial Profile
 * ========================================================================= */

int maxis_quintic_compute(maxis_quintic_profile_t *prof) {
    if (prof == NULL) return -1;
    if (prof->T <= 0.0) return -1;

    double T = prof->T;
    double p0 = prof->p0, p1 = prof->p1;
    double v0 = prof->v0, v1 = prof->v1;
    double a0 = prof->a0, a1 = prof->a1;

    /* s(t) = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5
     *
     * Boundary conditions:
     *   s(0) = p0  => c0 = p0
     *   s'(0) = v0 => c1 = v0
     *   s''(0) = a0 => 2*c2 = a0 => c2 = a0/2
     *
     *   s(T) = p1
     *   s'(T) = v1
     *   s''(T) = a1
     *
     * Solve for c3, c4, c5:
     *   dp = p1 - p0 - v0*T - (a0/2)*T^2
     *   dv = v1 - v0 - a0*T
     *   da = a1 - a0
     *
     *   [ T^3   T^4    T^5  ] [c3]   [dp]
     *   [ 3T^2  4T^3   5T^4 ] [c4] = [dv]
     *   [ 6T    12T^2  20T^3 ] [c5]   [da]
     */

    prof->c[0] = p0;
    prof->c[1] = v0;
    prof->c[2] = a0 / 2.0;

    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T3 * T;
    double T5 = T4 * T;

    double dp = p1 - p0 - v0 * T - (a0 / 2.0) * T2;
    double dv = v1 - v0 - a0 * T;
    double da = a1 - a0;

    /* Solve the 3x3 system using Cramer's rule */
    double det = T3 * (4.0 * T3 * 20.0 * T3 - 5.0 * T4 * 12.0 * T2)
                - T4 * (3.0 * T2 * 20.0 * T3 - 5.0 * T4 * 6.0 * T)
                + T5 * (3.0 * T2 * 12.0 * T2 - 4.0 * T3 * 6.0 * T);

    if (fabs(det) < 1e-30) {
        prof->valid = 0;
        return -1;
    }

    double det_c3 = dp * (4.0 * T3 * 20.0 * T3 - 5.0 * T4 * 12.0 * T2)
                   - T4 * (dv * 20.0 * T3 - 5.0 * T4 * da)
                   + T5 * (dv * 12.0 * T2 - 4.0 * T3 * da);

    double det_c4 = T3 * (dv * 20.0 * T3 - 5.0 * T4 * da)
                   - dp * (3.0 * T2 * 20.0 * T3 - 5.0 * T4 * 6.0 * T)
                   + T5 * (3.0 * T2 * da - dv * 6.0 * T);

    double det_c5 = T3 * (4.0 * T3 * da - dv * 12.0 * T2)
                   - T4 * (3.0 * T2 * da - dv * 6.0 * T)
                   + dp * (3.0 * T2 * 12.0 * T2 - 4.0 * T3 * 6.0 * T);

    prof->c[3] = det_c3 / det;
    prof->c[4] = det_c4 / det;
    prof->c[5] = det_c5 / det;
    prof->valid = 1;

    return 0;
}

int maxis_quintic_evaluate(const maxis_quintic_profile_t *prof,
                            double t,
                            double *position,
                            double *velocity,
                            double *acceleration) {
    if (prof == NULL || position == NULL || velocity == NULL
        || acceleration == NULL) return -1;
    if (!prof->valid) return -1;
    if (t < 0.0 || t > prof->T) return -1;

    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    *position = prof->c[0] + prof->c[1] * t + prof->c[2] * t2
                + prof->c[3] * t3 + prof->c[4] * t4 + prof->c[5] * t5;

    *velocity = prof->c[1] + 2.0 * prof->c[2] * t
                + 3.0 * prof->c[3] * t2
                + 4.0 * prof->c[4] * t3
                + 5.0 * prof->c[5] * t4;

    *acceleration = 2.0 * prof->c[2]
                    + 6.0 * prof->c[3] * t
                    + 12.0 * prof->c[4] * t2
                    + 20.0 * prof->c[5] * t3;

    return 0;
}

/* =========================================================================
 * L2 -- Path Parameterization Utilities
 * ========================================================================= */

double maxis_distance_nd(const double *p1, const double *p2, uint32_t dim) {
    if (p1 == NULL || p2 == NULL || dim == 0) return 0.0;

    double sum = 0.0;
    for (uint32_t i = 0; i < dim; i++) {
        double d = p2[i] - p1[i];
        sum += d * d;
    }
    return sqrt(sum);
}

double maxis_path_length(const double *waypoints, uint32_t num_points, uint32_t dim) {
    if (waypoints == NULL || num_points < 2 || dim == 0) return 0.0;

    double total = 0.0;
    for (uint32_t i = 0; i < num_points - 1; i++) {
        total += maxis_distance_nd(&waypoints[i * dim],
                                    &waypoints[(i + 1) * dim], dim);
    }
    return total;
}

double maxis_path_parameter(double distance_traveled, double total_length) {
    if (total_length <= 0.0) return 0.0;
    double lambda = distance_traveled / total_length;
    if (lambda > 1.0) lambda = 1.0;
    if (lambda < 0.0) lambda = 0.0;
    return lambda;
}

void maxis_linear_path_point(const double *start, const double *end,
                              double lambda, uint32_t dim, double *out) {
    if (start == NULL || end == NULL || out == NULL || dim == 0) return;

    for (uint32_t i = 0; i < dim; i++) {
        out[i] = start[i] + lambda * (end[i] - start[i]);
    }
}