/**
 * @file    motion_profile.c
 * @brief   Motion Profile Computation -- L3/L5 Implementation
 *
 * Implements trapezoidal, S-curve, and triangular velocity profile
 * generation, RMS velocity/acceleration computation, and duty cycle
 * assembly for motor sizing.
 *
 * Knowledge Points (one per function):
 *   1. Trapezoidal profile kinematic solution
 *   2. S-curve 7-segment jerk-limited trajectory
 *   3. Instantaneous state evaluation along profile
 *   4. RMS velocity: analytical integration of v(t)^2
 *   5. RMS acceleration: analytical integration of a(t)^2
 *   6. Duty cycle assembly from multiple moves
 *   7. Profile constraint verification
 *   8. Minimum distance for velocity reachability
 *   9. Peak power estimation during motion
 *   10. Production throughput to cycle time conversion
 *
 * References:
 *   "Trajectory Planning for Automatic Machines and Robots" -- Biagiotti & Melchiorri
 *   "Theory and Design of CNC Systems" -- Suh et al., Ch. 4
 */

#include "motion_profile.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>

/* =========================================================================
 * Helper: Compute minimum distance needed to reach vmax given constant a
 * ========================================================================= */

double motion_min_distance_for_velocity(double v_target, double accel)
{
    assert(accel > 0.0);
    return (v_target * v_target) / (2.0 * accel) * 1000.0;
}

/* =========================================================================
 * L5.1: Trapezoidal Profile Computation
 *
 * Given distance d, vmax, amax: compute accel/cruise/decel segment times.
 *
 * Derivation:
 *   d_accel = 0.5 * a * t_accel^2 = vmax^2 / (2a)
 *   d_decel = vmax^2 / (2dmax)
 *   If d < d_accel + d_decel -> triangular (v_peak < vmax):
 *     v_peak = sqrt(d * a) for symmetric
 *   Else -> trapezoidal (vmax reachable)
 * ========================================================================= */

void motion_profile_compute_trapezoidal(const motion_profile_params_t *params,
                                         trapezoidal_profile_t *result)
{
    assert(params != NULL);
    assert(result != NULL);
    assert(params->total_distance_mm > 0.0);
    assert(params->amax_mps2 > 0.0);
    assert(params->vmax_mps > 0.0);

    double d = params->total_distance_mm / 1000.0;
    double a = params->amax_mps2;
    double dmax_dec = (params->dmax_mps2 > 0) ? params->dmax_mps2 : a;
    double vmax = params->vmax_mps;
    double v0 = params->initial_velocity_mps;
    double vf = params->final_velocity_mps;

    double d_accel_to_vmax = (vmax * vmax - v0 * v0) / (2.0 * a);
    double d_decel_from_vmax = (vmax * vmax - vf * vf) / (2.0 * dmax_dec);
    double d_min_for_vmax = d_accel_to_vmax + d_decel_from_vmax;

    memset(result, 0, sizeof(*result));

    if (d < d_min_for_vmax) {
        /* Triangular profile: cannot reach vmax */
        if (fabs(v0) < 1e-9 && fabs(vf) < 1e-9) {
            double a_eff = (a + dmax_dec) / 2.0;
            result->v_peak_mps = sqrt(a_eff * d);
            result->t_accel_sec = result->v_peak_mps / a;
            result->t_decel_sec = result->v_peak_mps / dmax_dec;
        } else {
            double A = 1.0/(2.0*a) + 1.0/(2.0*dmax_dec);
            double B = -(v0*v0)/(2.0*a) - (vf*vf)/(2.0*dmax_dec);
            double vp_sq = (d - B) / A;
            if (vp_sq < 1e-12) vp_sq = 1e-12;
            result->v_peak_mps = sqrt(vp_sq);
            result->t_accel_sec = (result->v_peak_mps - v0) / a;
            result->t_decel_sec = (result->v_peak_mps - vf) / dmax_dec;
            if (result->t_decel_sec < 0) result->t_decel_sec = 0;
        }
        result->t_cruise_sec = 0.0;
        result->is_triangular = true;
    } else {
        /* Trapezoidal: vmax is reachable */
        result->v_peak_mps = vmax;
        result->t_accel_sec = (vmax - v0) / a;
        result->t_decel_sec = (vmax - vf) / dmax_dec;

        double d_a = (vmax * vmax - v0 * v0) / (2.0 * a);
        double d_d = (vmax * vmax - vf * vf) / (2.0 * dmax_dec);
        double d_c = d - d_a - d_d;
        if (d_c < 0) d_c = 0;
        result->t_cruise_sec = d_c / vmax;
        result->is_triangular = false;
    }

    /* Compute distances */
    result->d_accel_mm = (v0 * result->t_accel_sec
                          + 0.5 * a * result->t_accel_sec * result->t_accel_sec) * 1000.0;
    result->d_decel_mm = (result->v_peak_mps * result->t_decel_sec
                          - 0.5 * dmax_dec * result->t_decel_sec * result->t_decel_sec) * 1000.0;
    result->d_cruise_mm = result->v_peak_mps * result->t_cruise_sec * 1000.0;
    result->t_total_sec = result->t_accel_sec + result->t_cruise_sec + result->t_decel_sec;

    /* Compute RMS velocity */
    result->rms_velocity_mps = motion_rms_velocity_trap(result);
    result->avg_velocity_mps = (result->d_accel_mm + result->d_cruise_mm + result->d_decel_mm)
                                / 1000.0 / result->t_total_sec;
}

/* =========================================================================
 * L5.2: S-Curve Profile Computation
 *
 * Jerk-limited 7-segment profile. Jerk time Tj = amax / jmax.
 * ========================================================================= */

void motion_profile_compute_scurve(const motion_profile_params_t *params,
                                    scurve_profile_t *result)
{
    assert(params != NULL);
    assert(result != NULL);
    assert(params->jmax_mps3 > 0.0);
    assert(params->amax_mps2 > 0.0);

    memset(result, 0, sizeof(*result));

    double d = params->total_distance_mm / 1000.0;
    double am = params->amax_mps2;
    double jm = params->jmax_mps3;
    double vm = params->vmax_mps;

    double Tj = am / jm;
    double d_min_for_amax = am * Tj;

    double d_a_full = vm * Tj;
    double d_d_full = vm * Tj;
    double T_ta, T_td, T_v, v_peak;

    if (d >= d_a_full + d_d_full) {
        v_peak = vm;
        T_ta = vm / am + Tj;
        T_td = vm / am + Tj;
        double d_a = vm * T_ta - am * Tj * Tj;
        double d_d = vm * T_td - am * Tj * Tj;
        double d_c = d - d_a - d_d;
        if (d_c < 0) d_c = 0;
        T_v = d_c / vm;
    } else if (d >= 2.0 * d_min_for_amax) {
        double discriminant = am*am*Tj*Tj + 2.0*am*(d/2.0);
        if (discriminant < 0) discriminant = 0;
        v_peak = -am*Tj + sqrt(discriminant);
        if (v_peak > vm) v_peak = vm;
        T_ta = v_peak / am + Tj;
        if (T_ta < 2.0 * Tj) T_ta = 2.0 * Tj + 1e-6;
        T_td = T_ta;
        T_v = 0;
    } else {
        double Tj_red = cbrt(d / (2.0 * jm));
        if (Tj_red > Tj) Tj_red = Tj;
        v_peak = jm * Tj_red * Tj_red;
        T_ta = 2.0 * Tj_red;
        T_td = 2.0 * Tj_red;
        T_v = 0;
    }

    result->tj_sec = Tj;
    result->ta_sec = T_ta;
    result->tv_sec = T_v;
    result->td_sec = T_td;
    result->t_total_sec = T_ta + T_v + T_td;
    result->v_peak_mps = v_peak;

    /* Compute distances */
    double d_accel, d_decel;
    if (T_ta > 2.0 * Tj) {
        d_accel = am * Tj * (T_ta - Tj/2.0);
    } else {
        d_accel = jm * T_ta * T_ta * T_ta / 6.0;
    }
    if (T_td > 2.0 * Tj) {
        d_decel = am * Tj * (T_td - Tj/2.0);
    } else {
        d_decel = jm * T_td * T_td * T_td / 6.0;
    }
    double d_cruise = v_peak * T_v;

    result->d_accel_mm = d_accel * 1000.0;
    result->d_cruise_mm = d_cruise * 1000.0;
    result->d_decel_mm = d_decel * 1000.0;
    result->rms_velocity_mps = motion_rms_velocity_scurve(result, params);

    /* RMS acceleration for S-curve */
    result->rms_acceleration_mps2 = 0.0;
    if (result->t_total_sec > 0) {
        double T_ja = Tj;
        if (T_ta < 2.0 * T_ja) T_ja = T_ta / 2.0;
        double T_ca = T_ta - 2.0 * T_ja;
        if (T_ca < 0) T_ca = 0;
        double sum_a2_dt = 0.0;
        sum_a2_dt += (jm * jm * T_ja * T_ja * T_ja) / 3.0;
        sum_a2_dt += am * am * T_ca;
        sum_a2_dt += (jm * jm * T_ja * T_ja * T_ja) / 3.0;

        double T_jd = Tj;
        if (T_td < 2.0 * T_jd) T_jd = T_td / 2.0;
        double T_cd = T_td - 2.0 * T_jd;
        if (T_cd < 0) T_cd = 0;
        sum_a2_dt += (jm * jm * T_jd * T_jd * T_jd) / 3.0;
        sum_a2_dt += am * am * T_cd;
        sum_a2_dt += (jm * jm * T_jd * T_jd * T_jd) / 3.0;

        result->rms_acceleration_mps2 = sqrt(sum_a2_dt / result->t_total_sec);
    }
}

/* =========================================================================
 * L5.3: Instantaneous State at Time t — Trapezoidal
 * ========================================================================= */

void motion_profile_state_at_time_trap(double t_sec,
                                        const trapezoidal_profile_t *profile,
                                        motion_state_t *state)
{
    assert(profile != NULL);
    assert(state != NULL);
    memset(state, 0, sizeof(*state));

    state->total_time_sec = profile->t_total_sec;

    if (t_sec <= 0.0) {
        state->current_phase = PROFILE_PHASE_IDLE;
        return;
    }
    if (t_sec >= profile->t_total_sec) {
        state->position_mm = profile->d_accel_mm + profile->d_cruise_mm + profile->d_decel_mm;
        state->velocity_mps = 0.0;
        state->acceleration_mps2 = 0.0;
        state->current_phase = PROFILE_PHASE_IDLE;
        return;
    }

    double Ta = profile->t_accel_sec;
    double Tc = profile->t_cruise_sec;
    double Td = profile->t_decel_sec;
    double vp = profile->v_peak_mps;

    if (t_sec <= Ta) {
        state->current_phase = PROFILE_PHASE_CONST_ACCEL;
        double a = vp / Ta;
        state->acceleration_mps2 = a;
        state->velocity_mps = a * t_sec;
        state->position_mm = 0.5 * a * t_sec * t_sec * 1000.0;
        state->jerk_mps3 = 0.0;
    } else if (t_sec <= Ta + Tc) {
        state->current_phase = PROFILE_PHASE_CONST_VEL;
        double t_in = t_sec - Ta;
        state->acceleration_mps2 = 0.0;
        state->velocity_mps = vp;
        state->position_mm = (profile->d_accel_mm + vp * t_in * 1000.0);
        state->jerk_mps3 = 0.0;
    } else {
        state->current_phase = PROFILE_PHASE_CONST_DECEL;
        double t_in = t_sec - Ta - Tc;
        double a_dec = vp / Td;
        state->acceleration_mps2 = -a_dec;
        state->velocity_mps = vp - a_dec * t_in;
        state->position_mm = (profile->d_accel_mm + profile->d_cruise_mm
                              + (vp * t_in - 0.5 * a_dec * t_in * t_in) * 1000.0);
        state->jerk_mps3 = 0.0;
    }
}

/* =========================================================================
 * L5.4: Instantaneous State at Time t — S-Curve
 *
 * Evaluates the 7-segment jerk-limited trajectory at time t.
 * Phase breakdown:
 *   [0, Tj):          +jerk, a = j*t
 *   [Tj, Ta-Tj):      const a = amax
 *   [Ta-Tj, Ta):      -jerk, a = amax - j*(t-(Ta-Tj))
 *   [Ta, Ta+Tv):      cruise, a = 0
 *   [Ta+Tv, Ta+Tv+Tj): -jerk (decel)
 *   [Ta+Tv+Tj, Ttot-Tj): const -amax
 *   [Ttot-Tj, Ttot):  +jerk to zero
 * ========================================================================= */

void motion_profile_state_at_time_scurve(double t_sec,
                                          const scurve_profile_t *profile,
                                          const motion_profile_params_t *params,
                                          motion_state_t *state)
{
    assert(profile != NULL);
    assert(params != NULL);
    assert(state != NULL);
    memset(state, 0, sizeof(*state));

    double Tj = profile->tj_sec;
    double Ta = profile->ta_sec;
    double Tv = profile->tv_sec;
    double Td = profile->td_sec;
    double Ttot = profile->t_total_sec;
    double am = params->amax_mps2;
    double jm = params->jmax_mps3;

    state->total_time_sec = Ttot;

    if (t_sec <= 0.0) {
        state->current_phase = PROFILE_PHASE_IDLE;
        return;
    }
    if (t_sec >= Ttot) {
        state->position_mm = profile->d_accel_mm + profile->d_cruise_mm
                             + profile->d_decel_mm;
        state->velocity_mps = 0.0;
        state->acceleration_mps2 = 0.0;
        state->current_phase = PROFILE_PHASE_IDLE;
        return;
    }

    /* Phase 1: Jerk-up */
    if (t_sec < Tj) {
        double t = t_sec;
        state->acceleration_mps2 = jm * t;
        state->velocity_mps = 0.5 * jm * t * t;
        state->position_mm = (1.0/6.0) * jm * t * t * t * 1000.0;
        state->jerk_mps3 = jm;
        state->current_phase = PROFILE_PHASE_JERK_UP;
        return;
    }

    /* After phase 1 state */
    double v0 = 0.5 * jm * Tj * Tj;
    double s0 = (1.0/6.0) * jm * Tj * Tj * Tj;

    /* Phase 2: Const acceleration */
    double Ta_const = Ta - 2.0 * Tj;
    if (Ta_const > 0 && t_sec < Ta - Tj) {
        double t = t_sec - Tj;
        state->acceleration_mps2 = am;
        state->velocity_mps = v0 + am * t;
        state->position_mm = (s0 + v0 * t + 0.5 * am * t * t) * 1000.0;
        state->jerk_mps3 = 0.0;
        state->current_phase = PROFILE_PHASE_CONST_ACCEL;
        return;
    }

    /* After phase 2 */
    if (Ta_const > 0) {
        v0 = v0 + am * Ta_const;
        s0 = s0 + v0 * Ta_const + 0.5 * am * Ta_const * Ta_const;
    }

    /* Phase 3: Jerk-down */
    if (t_sec < Ta) {
        double t = t_sec - (Ta - Tj);
        state->acceleration_mps2 = am - jm * t;
        state->velocity_mps = v0 + am * t - 0.5 * jm * t * t;
        state->position_mm = (s0 + v0 * t + 0.5 * am * t * t
                               - (1.0/6.0) * jm * t * t * t) * 1000.0;
        state->jerk_mps3 = -jm;
        state->current_phase = PROFILE_PHASE_JERK_DOWN;
        return;
    }

    /* After phase 3 */
    v0 = v0 + am * Tj - 0.5 * jm * Tj * Tj;
    s0 = s0 + v0 * Tj + 0.5 * am * Tj * Tj - (1.0/6.0) * jm * Tj * Tj * Tj;

    /* Phase 4: Cruise */
    if (t_sec < Ta + Tv) {
        double t = t_sec - Ta;
        state->acceleration_mps2 = 0.0;
        state->velocity_mps = profile->v_peak_mps;
        state->position_mm = (s0 + profile->v_peak_mps * t) * 1000.0;
        state->jerk_mps3 = 0.0;
        state->current_phase = PROFILE_PHASE_CONST_VEL;
        return;
    }

    /* After cruise */
    s0 = s0 + profile->v_peak_mps * Tv;
    v0 = profile->v_peak_mps;
    double s_base = s0;

    /* Phase 5: Jerk-down decel */
    double t5_start = Ta + Tv;
    if (t_sec < t5_start + Tj) {
        double t = t_sec - t5_start;
        state->acceleration_mps2 = -jm * t;
        state->velocity_mps = v0 - 0.5 * jm * t * t;
        state->position_mm = (s_base + v0 * t - (1.0/6.0) * jm * t * t * t) * 1000.0;
        state->jerk_mps3 = -jm;
        state->current_phase = PROFILE_PHASE_JERK_DOWN_DECEL;
        return;
    }

    /* After phase 5 */
    v0 = v0 - 0.5 * jm * Tj * Tj;
    s0 = s_base + v0 * Tj - (1.0/6.0) * jm * Tj * Tj * Tj;

    /* Phase 6: Const deceleration */
    double Td_const = Td - 2.0 * Tj;
    double t6_start = t5_start + Tj;
    if (Td_const > 0 && t_sec < t6_start + Td_const) {
        double t = t_sec - t6_start;
        state->acceleration_mps2 = -am;
        state->velocity_mps = v0 - am * t;
        state->position_mm = (s0 + v0 * t - 0.5 * am * t * t) * 1000.0;
        state->jerk_mps3 = 0.0;
        state->current_phase = PROFILE_PHASE_CONST_DECEL;
        return;
    }

    /* After phase 6 */
    if (Td_const > 0) {
        v0 = v0 - am * Td_const;
        s0 = s0 + v0 * Td_const - 0.5 * am * Td_const * Td_const;
    }

    /* Phase 7: Jerk-up to stop */
    double t7_start = Ttot - Tj;
    double t = t_sec - t7_start;
    if (t < 0) t = 0;
    state->acceleration_mps2 = -am + jm * t;
    state->velocity_mps = v0 - am * t + 0.5 * jm * t * t;
    state->position_mm = (s0 + v0 * t - 0.5 * am * t * t
                           + (1.0/6.0) * jm * t * t * t) * 1000.0;
    state->jerk_mps3 = jm;
    state->current_phase = PROFILE_PHASE_JERK_UP_DECEL;
}

/* =========================================================================
 * L5.5: RMS Velocity — Trapezoidal
 *
 * v_rms² = (1/T) * integral_of_v(t)²_dt
 *
 * For trapezoidal:
 *   accel:  v(t) = a*t           => int(v²) = vp²*Ta/3
 *   cruise: v(t) = vp            => int(v²) = vp²*Tc
 *   decel:  v(t) = vp - d*t      => int(v²) = vp²*Td/3
 * ========================================================================= */

double motion_rms_velocity_trap(const trapezoidal_profile_t *profile)
{
    assert(profile != NULL);

    double Ta = profile->t_accel_sec;
    double Tc = profile->t_cruise_sec;
    double Td = profile->t_decel_sec;
    double T = profile->t_total_sec;
    double vp = profile->v_peak_mps;

    if (T <= 0.0) return 0.0;

    double sum_v2_dt = 0.0;

    if (Ta > 0.0) {
        sum_v2_dt += vp * vp * Ta / 3.0;
    }
    if (Tc > 0.0) {
        sum_v2_dt += vp * vp * Tc;
    }
    if (Td > 0.0) {
        sum_v2_dt += vp * vp * Td / 3.0;
    }

    return sqrt(sum_v2_dt / T);
}

/* =========================================================================
 * L5.6: RMS Velocity — S-Curve
 *
 * Integrates v(t)² over all 7 jerk-limited phases.
 * Uses analytic integrals for each constant-jerk segment.
 * ========================================================================= */

double motion_rms_velocity_scurve(const scurve_profile_t *profile,
                                   const motion_profile_params_t *params)
{
    assert(profile != NULL);
    assert(params != NULL);

    double Ttot = profile->t_total_sec;
    if (Ttot <= 0.0) return 0.0;

    double Tj = profile->tj_sec;
    double Ta = profile->ta_sec;
    double Tv = profile->tv_sec;
    double Td = profile->td_sec;
    double vp = profile->v_peak_mps;
    double am = params->amax_mps2;
    double jm = params->jmax_mps3;
    double sum_v2_dt = 0.0;

    /* Phase 1 (jerk-up): v = 0.5*j*t² */
    double v1_end = 0.5 * jm * Tj * Tj;
    sum_v2_dt += jm * jm * pow(Tj, 5.0) / 20.0;

    /* Phase 2 (const accel) */
    double T_const_accel = Ta - 2.0 * Tj;
    if (T_const_accel > 0) {
        double v1 = v1_end;
        double t = T_const_accel;
        sum_v2_dt += v1*v1*t + v1*am*t*t + am*am*t*t*t/3.0;
    }

    /* Phase 3 (jerk-down accel) */
    double v2 = v1_end + am * T_const_accel;
    double t = Tj;
    sum_v2_dt += v2*v2*t + v2*am*t*t - v2*jm*t*t*t/3.0
                 + am*am*t*t*t/3.0 - am*jm*t*t*t*t/4.0 + jm*jm*pow(t,5.0)/20.0;

    /* Phase 4 (cruise) */
    sum_v2_dt += vp * vp * Tv;

    /* Phase 5 (jerk-down decel, symmetric to phase 1) */
    sum_v2_dt += jm * jm * pow(Tj, 5.0) / 20.0;

    /* Phase 6 (const decel) */
    double T_const_decel = Td - 2.0 * Tj;
    if (T_const_decel > 0) {
        double v6 = vp - v1_end;
        double tc = T_const_decel;
        sum_v2_dt += v6*v6*tc - v6*am*tc*tc + am*am*tc*tc*tc/3.0;
    }

    /* Phase 7 (jerk-up to stop) */
    double v7 = am * Tj;
    t = Tj;
    sum_v2_dt += v7*v7*t - v7*am*t*t + v7*jm*t*t*t/3.0
                 + am*am*t*t*t/3.0 - am*jm*t*t*t*t/4.0 + jm*jm*pow(t,5.0)/20.0;

    double v_rms_sq = sum_v2_dt / Ttot;
    if (v_rms_sq < 0) v_rms_sq = 0;
    return sqrt(v_rms_sq);
}

/* =========================================================================
 * L5.7: RMS Acceleration — Trapezoidal
 * ========================================================================= */

double motion_rms_acceleration_trap(const trapezoidal_profile_t *profile,
                                     const motion_profile_params_t *params)
{
    assert(profile != NULL);
    assert(params != NULL);

    double Ta = profile->t_accel_sec;
    double Td = profile->t_decel_sec;
    double T = profile->t_total_sec;
    double a = params->amax_mps2;
    double d_dec = (params->dmax_mps2 > 0) ? params->dmax_mps2 : a;

    if (T <= 0.0) return 0.0;

    double sum_a2_dt = 0.0;
    if (Ta > 0.0) sum_a2_dt += a * a * Ta;
    if (Td > 0.0) sum_a2_dt += d_dec * d_dec * Td;

    return sqrt(sum_a2_dt / T);
}

/* =========================================================================
 * L5.8: Build Duty Cycle from Multiple Motion Profiles
 * ========================================================================= */

void motion_build_duty_cycle(const trapezoidal_profile_t *profiles,
                              uint8_t num_profiles,
                              double dwell_time_sec,
                              duty_cycle_profile_t *duty)
{
    assert(profiles != NULL);
    assert(duty != NULL);
    assert(num_profiles > 0 && num_profiles <= 10);

    memset(duty, 0, sizeof(*duty));

    uint8_t seg_idx = 0;
    double total_time = 0.0;

    for (uint8_t p = 0; p < num_profiles && seg_idx < 18; p++) {
        const trapezoidal_profile_t *prof = &profiles[p];

        if (prof->t_accel_sec > 1e-6) {
            duty->segment_time_sec[seg_idx] = prof->t_accel_sec;
            duty->segment_velocity_mps[seg_idx] = prof->v_peak_mps / 2.0;
            duty->segment_acceleration_mps2[seg_idx] = prof->v_peak_mps / prof->t_accel_sec;
            duty->segment_position_mm[seg_idx] = prof->d_accel_mm;
            total_time += prof->t_accel_sec;
            seg_idx++;
        }

        if (prof->t_cruise_sec > 1e-6) {
            duty->segment_time_sec[seg_idx] = prof->t_cruise_sec;
            duty->segment_velocity_mps[seg_idx] = prof->v_peak_mps;
            duty->segment_acceleration_mps2[seg_idx] = 0.0;
            duty->segment_position_mm[seg_idx] = prof->d_cruise_mm;
            total_time += prof->t_cruise_sec;
            seg_idx++;
        }

        if (prof->t_decel_sec > 1e-6) {
            duty->segment_time_sec[seg_idx] = prof->t_decel_sec;
            duty->segment_velocity_mps[seg_idx] = prof->v_peak_mps / 2.0;
            duty->segment_acceleration_mps2[seg_idx] = -prof->v_peak_mps / prof->t_decel_sec;
            duty->segment_position_mm[seg_idx] = prof->d_decel_mm;
            total_time += prof->t_decel_sec;
            seg_idx++;
        }

        if (dwell_time_sec > 1e-6 && seg_idx < 19) {
            duty->segment_time_sec[seg_idx] = dwell_time_sec;
            duty->segment_velocity_mps[seg_idx] = 0.0;
            duty->segment_acceleration_mps2[seg_idx] = 0.0;
            duty->segment_position_mm[seg_idx] = 0.0;
            total_time += dwell_time_sec;
            seg_idx++;
        }
    }

    duty->num_segments = seg_idx;
    duty->total_cycle_time_sec = total_time;

    /* Compute RMS values */
    double sum_v2_dt = 0.0, sum_a2_dt = 0.0;
    for (uint8_t i = 0; i < seg_idx; i++) {
        double dt = duty->segment_time_sec[i];
        sum_v2_dt += duty->segment_velocity_mps[i] * duty->segment_velocity_mps[i] * dt;
        sum_a2_dt += duty->segment_acceleration_mps2[i] * duty->segment_acceleration_mps2[i] * dt;
    }
    if (total_time > 0) {
        duty->rms_velocity_mps = sqrt(sum_v2_dt / total_time);
        duty->rms_acceleration_mps2 = sqrt(sum_a2_dt / total_time);
    }
}

/* =========================================================================
 * L5.9: Profile Constraint Verification
 * ========================================================================= */

bool motion_verify_profile(const trapezoidal_profile_t *profile,
                           const motion_profile_params_t *params)
{
    assert(profile != NULL);
    assert(params != NULL);

    const double tol = 1e-6;

    if (profile->v_peak_mps > params->vmax_mps * (1.0 + tol)) return false;

    if (profile->t_accel_sec > 0) {
        double a_actual = profile->v_peak_mps / profile->t_accel_sec;
        if (a_actual > params->amax_mps2 * (1.0 + tol)) return false;
    }

    double d_computed = profile->d_accel_mm + profile->d_cruise_mm + profile->d_decel_mm;
    double d_target = params->total_distance_mm;
    double dist_error = fabs(d_computed - d_target) / d_target;
    if (dist_error > 0.01) return false;

    if (profile->t_total_sec <= 0) return false;
    return true;
}

/* =========================================================================
 * L5.10: Peak Mechanical Power During Trapezoidal Motion
 *
 * P_peak = max( (m*a + F_f) * v_peak , F_f * v_peak )
 * ========================================================================= */

double motion_peak_power_trap(const trapezoidal_profile_t *profile_trap,
                               const motion_profile_params_t *params,
                               double moving_mass_kg,
                               double friction_force_N)
{
    assert(profile_trap != NULL);
    assert(params != NULL);

    double a = params->amax_mps2;
    double m = moving_mass_kg;
    double vp = profile_trap->v_peak_mps;

    double force_accel = m * a + friction_force_N;
    double power_accel = force_accel * vp;
    double power_cruise = friction_force_N * vp;

    return (power_accel > power_cruise) ? power_accel : power_cruise;
}

/* =========================================================================
 * L5.11: Cycle Time from Production Throughput
 *
 * Throughput (PPM) to available motion time conversion.
 * ========================================================================= */

double motion_cycle_time_from_throughput(double parts_per_minute,
                                          uint8_t moves_per_part)
{
    assert(parts_per_minute > 0.0);
    assert(moves_per_part > 0);

    double sec_per_part = 60.0 / parts_per_minute;
    return sec_per_part / (double)moves_per_part;
}
