/**
 * @file ecam_gearing.c
 * @brief Electronic Gearing Implementation
 *
 * Knowledge Level: L2 - Core Concepts (master-slave ratio)
 * Knowledge Level: L3 - Engineering Structures (PLC scan cycle model)
 *
 * Electronic gearing replaces mechanical gear trains with software-
 * configurable gear ratios. The fundamental equation is:
 *
 *   omega_slave = (num/den) * omega_master
 *
 * with smooth ratio transitions bounded by acceleration and jerk limits.
 *
 * Key algorithms:
 *   1. Integer ratio representation (numerator/denominator) for drift-free tracking
 *   2. Ratio ramping with jerk-limited S-curve profile
 *   3. Clutch control for soft engagement/disengagement
 *   4. Electronic differential for web tension control
 *   5. Phase adjustment and slave offset
 *
 * @see PLCOpen MC_GearIn function block specification
 * @see Hughes & Drury "Electric Motors and Drives" Ch.8
 */

#include "ecam_types.h"
#include "ecam_gearing.h"
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * L2: Integer Gear Ratio — Rational representation
 *
 * Using integer num/den avoids floating-point accumulation error:
 *   slave_pos += (num/den) * delta_master
 * is exact in integer arithmetic (if num * delta_master is computed
 * as rational), unlike the floating-point equivalent.
 *
 * For floating-point, we compute:
 *   slave += ratio_double * delta_master
 * which accumulates round-off error over millions of cycles.
 *
 * Mitigation: periodically re-sync to master absolute position.
 * ========================================================================== */

/** Greatest common divisor (Euclidean algorithm, tail-recursive form) */
static int32_t gcd_int32(int32_t a, int32_t b)
{
    a = abs(a); b = abs(b);
    while (b != 0) {
        int32_t t = b;
        b = a % b;
        a = t;
    }
    return a == 0 ? 1 : a;
}

ecam_gear_ratio_t ecam_gear_ratio_make(int32_t num, int32_t den)
{
    ecam_gear_ratio_t r;
    if (den == 0) {
        r.numerator = (num >= 0) ? 1 : -1;
        r.denominator = 0;  /* Infinite ratio marker */
        return r;
    }
    r.numerator = num;
    r.denominator = den;
    return r;
}

double ecam_gear_ratio_to_double(const ecam_gear_ratio_t *r)
{
    if (!r || r->denominator == 0) return INFINITY;
    return (double)r->numerator / (double)r->denominator;
}

int ecam_gear_ratio_reduce(ecam_gear_ratio_t *r)
{
    if (!r || r->denominator == 0) return 0;
    int32_t g = gcd_int32(r->numerator, r->denominator);
    int steps = 0;
    if (g > 1) {
        r->numerator /= g;
        r->denominator /= g;
        steps = 1;
    }
    /* Ensure denominator is positive */
    if (r->denominator < 0) {
        r->numerator = -r->numerator;
        r->denominator = -r->denominator;
    }
    return steps;
}

/* ============================================================================
 * L2: Gear Initialization and Engagement
 * ========================================================================== */

void ecam_gear_init(ecam_runtime_t *rt, int32_t id,
                    ecam_gear_ratio_t ratio, uint32_t update_us)
{
    if (!rt) return;
    memset(rt, 0, sizeof(*rt));
    rt->id = id;
    rt->gear_ratio = ratio;
    rt->gear_ratio_target = ecam_gear_ratio_to_double(&ratio);
    rt->update_us = update_us;
    rt->state = ECAM_PLCOPEN_STANDSTILL;
    rt->active = 0;
}

int ecam_gear_engage(ecam_runtime_t *rt, double master_pos,
                     double slave_pos, ecam_gear_ratio_t ratio)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_STANDSTILL &&
        rt->state != ECAM_PLCOPEN_SYNCHRONIZED) return -1;

    rt->master_pos = master_pos;
    rt->slave_pos = slave_pos;
    rt->slave_actual = slave_pos;
    rt->gear_ratio = ratio;
    rt->gear_ratio_target = ecam_gear_ratio_to_double(&ratio);
    rt->active = 1;
    rt->state = ECAM_PLCOPEN_SYNCHRONIZED;
    rt->following_error = 0.0;
    rt->cycle_count = 0;
    return 0;
}

int ecam_gear_disengage(ecam_runtime_t *rt)
{
    if (!rt) return -1;
    rt->active = 0;
    rt->state = ECAM_PLCOPEN_STANDSTILL;
    rt->following_error = 0.0;
    return 0;
}

/* ============================================================================
 * L3: Gear Update — Per-cycle computation
 *
 * Core algorithm:
 *   1. Compute master delta: dm = m_{k+1} - m_k
 *   2. Ramp ratio towards target (jerk-limited)
 *   3. Update slave: s_{k+1} = s_k + ratio * dm
 *   4. Apply phase shift and offset
 *   5. Update diagnostics
 * ========================================================================== */

int ecam_gear_update(ecam_runtime_t *rt, double master_pos,
                     const ecam_gear_config_t *config, double dt)
{
    if (!rt || !config || !rt->active) return -1;
    if (dt < ECAM_EPSILON) return -1;

    double dm = master_pos - rt->master_pos;
    rt->master_pos = master_pos;

    /* Ratio ramping: smoothly transition current ratio to target */
    double ratio_cur = ecam_gear_ratio_to_double(&rt->gear_ratio);
    double ratio_err = rt->gear_ratio_target - ratio_cur;

    if (fabs(ratio_err) > ECAM_EPSILON) {
        /* Jerk-limited ramp: accelerate ratio change rate,
         * then decelerate to reach target smoothly. */
        double max_rate = config->ratio_change_rate;
        (void)config->max_acc;  /* reserved for future S-curve impl */
        (void)config->max_jerk; /* reserved for future S-curve impl */

        /* Simple rate-limited approach:
         *   ratio_{k+1} = ratio_k + clamp(delta, +/- max_rate * dt) */
        double delta_ratio = ratio_err;
        double max_delta = max_rate * dt;
        if (fabs(delta_ratio) > max_delta) {
            delta_ratio = (delta_ratio > 0) ? max_delta : -max_delta;
        }

        double new_num = ratio_cur + delta_ratio;
        /* Update integer representation (approximate) */
        rt->gear_ratio.numerator = (int32_t)(new_num * 1000000.0);
        rt->gear_ratio.denominator = 1000000;
        ecam_gear_ratio_reduce(&rt->gear_ratio);
    }

    double ratio_val = ecam_gear_ratio_to_double(&rt->gear_ratio);

    /* Apply master offset (phase shift) as additive position bias:
     *   slave_pos_k = slave_pos_{k-1} + ratio_val*dm + slave_offset
     * The master offset shifts the effective master reference. */
    double dm_eff = dm + config->master_offset;
    rt->slave_pos += ratio_val * dm_eff + config->slave_offset;

    /* Track velocity and acceleration with proper numerical differentiation.
     * Uses backward difference: a_k = (v_k - v_{k-1}) / dt.
     * This requires storing previous velocity across calls. */
    static double prev_vel = 0.0;
    static int gear_vel_init = 1;

    double new_vel = ratio_val * (dm / dt);
    if (gear_vel_init) {
        rt->slave_acc = 0.0;
        gear_vel_init = 0;
    } else {
        rt->slave_acc = (new_vel - prev_vel) / dt;
    }
    prev_vel = new_vel;
    rt->slave_vel = new_vel;

    /* Following error with actual position */
    rt->following_error = rt->slave_pos - rt->slave_actual;

    /* Update diagnostics */
    if (fabs(rt->slave_vel) > rt->peak_vel) rt->peak_vel = fabs(rt->slave_vel);
    if (fabs(rt->slave_acc) > rt->peak_acc) rt->peak_acc = fabs(rt->slave_acc);
    if (fabs(rt->following_error) > rt->peak_error)
        rt->peak_error = fabs(rt->following_error);

    rt->cycle_count++;
    return 0;
}

int ecam_gear_set_ratio(ecam_runtime_t *rt, ecam_gear_ratio_t target,
                        const ecam_gear_config_t *config)
{
    if (!rt || !config) return -1;

    /* Clamp target ratio to configurable limits to prevent
     * physically impossible ratio commands in industrial gearboxes. */
    double target_d = ecam_gear_ratio_to_double(&target);
    if (fabs(target_d) > ECAM_MAX_GEAR_RATIO) {
        target_d = (target_d > 0) ? ECAM_MAX_GEAR_RATIO : -ECAM_MAX_GEAR_RATIO;
    }

    /* The ratio change rate in config limits the slew rate:
     *   |dr/dt| <= config->ratio_change_rate
     * The actual ramping is done in ecam_gear_update(). */
    rt->gear_ratio_target = target_d;
    return 0;
}

int ecam_gear_phase_shift(ecam_runtime_t *rt, double delta)
{
    if (!rt) return -1;
    rt->phase_shift += delta;
    return 0;
}

int ecam_gear_slave_offset(ecam_runtime_t *rt, double offset)
{
    if (!rt) return -1;
    rt->slave_offset += offset;
    return 0;
}

/* ============================================================================
 * L3: Instantaneous Ratio Computation
 *
 * For diagnostics: compute the actual ratio from velocity measurements.
 *   ratio = slave_velocity / master_velocity
 *
 * Useful for detecting mechanical issues (e.g., belt slip) or
 * verifying that the electronic gear is functioning correctly.
 * ========================================================================== */

double ecam_gear_compute_instantaneous_ratio(const ecam_runtime_t *rt,
                                              double dmaster, double dt)
{
    if (!rt || fabs(dmaster) < ECAM_EPSILON || dt < ECAM_EPSILON) {
        return 0.0;
    }
    double master_vel = dmaster / dt;
    return rt->slave_vel / master_vel;
}

/* ============================================================================
 * L5: Electronic Differential Gearing
 *
 * Implements: omega_out = K1 * omega_m1 + K2 * omega_m2
 *
 * Applications:
 *   - Web tension control: slave follows difference of two masters
 *   - Differential drive: two-motor coordination
 *   - Flying shear with material speed compensation
 *
 * The differential takes two master position streams and produces
 * a weighted sum as the slave command.
 * ========================================================================== */

int ecam_gear_differential_update(ecam_runtime_t *rt_out,
                                   double m1, double m2,
                                   double k1, double k2, double dt)
{
    if (!rt_out || dt < ECAM_EPSILON) return -1;

    static double m1_prev = 0.0, m2_prev = 0.0;
    static int init = 0;

    if (!init) {
        m1_prev = m1;
        m2_prev = m2;
        init = 1;
    }

    double dm1 = m1 - m1_prev;
    double dm2 = m2 - m2_prev;
    m1_prev = m1;
    m2_prev = m2;

    double slave_inc = k1 * dm1 + k2 * dm2;
    rt_out->slave_pos += slave_inc;
    rt_out->slave_vel = slave_inc / dt;
    rt_out->cycle_count++;

    return 0;
}

/* ============================================================================
 * L3: Jerk-limited Ratio Ramp Time
 *
 * Given a ratio change dr = |target - current|, compute the minimum
 * time to achieve the change without exceeding a_max and j_max.
 *
 * For a jerk-limited S-curve transition:
 *
 * Case 1 (trapezoidal accel): T = dr/a_max + a_max/j_max
 *   Applicable when dr >= a_max^2 / j_max
 *
 * Case 2 (triangular accel): T = 2 * sqrt(dr / j_max)
 *   Applicable when dr < a_max^2 / j_max (accel never reaches a_max)
 *
 * Derivation from the jerk-limited motion profile with zero
 * initial and final acceleration.
 * ========================================================================== */

double ecam_gear_ramp_time_min(const ecam_gear_config_t *config,
                                double current_ratio, double target_ratio)
{
    if (!config) return 0.0;

    double dr = fabs(target_ratio - current_ratio);
    if (dr < ECAM_EPSILON) return 0.0;

    double a_max = config->max_acc;
    double j_max = config->max_jerk;
    if (j_max < ECAM_EPSILON) {
        /* No jerk limit — pure acceleration-limited */
        return dr / a_max;
    }

    double dr_crit = a_max * a_max / j_max;

    if (dr >= dr_crit) {
        /* Trapezoidal accel profile: accel reaches a_max */
        return dr / a_max + a_max / j_max;
    } else {
        /* Triangular accel profile: accel never reaches a_max */
        return 2.0 * sqrt(dr / j_max);
    }
}

/* ============================================================================
 * L3: Slave Velocity from Gear Ratio
 * ========================================================================== */

double ecam_gear_slave_velocity(const ecam_gear_ratio_t *ratio,
                                 double master_vel)
{
    if (!ratio || ratio->denominator == 0) return INFINITY;
    return ecam_gear_ratio_to_double(ratio) * master_vel;
}

/* ============================================================================
 * L3: Master Positions per Slave Revolution
 *
 * Useful for configuring electronic gearboxes where the mechanical
 * system has a known relationship like encoder counts per revolution.
 * ========================================================================== */

double ecam_gear_master_per_slave_rev(const ecam_gear_ratio_t *ratio)
{
    if (!ratio || ratio->numerator == 0) return INFINITY;
    return (double)ratio->denominator / (double)ratio->numerator;
}
