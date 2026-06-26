/**
 * @file ecam_sync.c
 * @brief Cam Synchronization and Phase Control
 *
 * Knowledge Level: L2 - Core Concepts (phase lock, registration)
 * Knowledge Level: L5 - Algorithms (phase correction, registration)
 *
 * Synchronization primitives for electronic camming systems.
 * Implements phase detection, correction, registration, virtual
 * master generation, and clutch control.
 *
 * @see PLCOpen MC_TouchProbe function block
 */

#include "ecam_types.h"
#include "ecam_sync.h"
#include "ecam_camming.h"
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * L5: Phase Error Computation
 *
 * For a periodic cam table with period P:
 *   The cam table defines slave = f(master) for master in [0, P).
 *   Given observed slave position s_obs, the expected master is f^{-1}(s_obs).
 *   Phase error = (master_actual - f^{-1}(s_obs)) mod P
 *
 * Since f is not necessarily invertible analytically, we use
 * nearest-point lookup: find the table point whose slave position
 * is closest to s_obs, and use its master position as f^{-1}(s_obs).
 * ========================================================================== */

double ecam_sync_phase_error(const ecam_table_t *table,
                              double master_pos, double slave_pos)
{
    if (!table || table->num_points < 2) return 0.0;

    /* Find nearest table point to slave_pos */
    double best_dist = INFINITY;
    double best_master = 0.0;

    for (uint32_t i = 0; i < table->num_points; i++) {
        double dist = fabs(table->points[i].slave_pos - slave_pos);
        if (dist < best_dist) {
            best_dist = dist;
            best_master = table->points[i].master_pos;
        }
    }

    double error = master_pos - best_master;

    /* Wrap to [-period/2, period/2] for periodic tables */
    if (table->is_periodic && table->master_cycle > ECAM_EPSILON) {
        double half = table->master_cycle / 2.0;
        error = fmod(error + half, table->master_cycle);
        if (error < 0) error += table->master_cycle;
        error -= half;
    }

    return error;
}

/* ============================================================================
 * L5: Phase Correction — Proportional velocity trim
 *
 * To correct a phase error e over time T without exceeding max velocity:
 *   v_correction = clamp(e / T, -v_max, v_max)
 *
 * The correction accumulates: phase_error -= v_correction * dt
 * This drives the phase error to zero in approximately T seconds.
 *
 * For large phase errors, a smoother approach uses an S-curve correction
 * profile. Here we implement a simple proportional correction with
 * velocity limiting.
 * ========================================================================== */

double ecam_sync_phase_correction(double phase_error, double correction_time,
                                   double max_correction_vel, double dt)
{
    if (correction_time < ECAM_EPSILON) return 0.0;

    /* Proportional correction: v = e/T */
    double v_corr = phase_error / correction_time;

    /* Limit to max correction velocity */
    if (fabs(v_corr) > max_correction_vel) {
        v_corr = (v_corr > 0) ? max_correction_vel : -max_correction_vel;
    }

    /* Clamp to avoid overshoot in one step */
    double max_step = fabs(phase_error) / dt;
    if (fabs(v_corr) > max_step) {
        v_corr = (v_corr > 0) ? max_step : -max_step;
    }

    (void)dt;
    return v_corr;
}

/* ============================================================================
 * L2: Snap to Cam Profile
 *
 * Immediately forces slave to the correct position for the current
 * master position. Eliminates phase error instantly.
 *
 * WARNING: May cause a position discontinuity. Apply with caution,
 * typically only at zero speed or with a low-pass position filter.
 * ========================================================================== */

int ecam_sync_snap(ecam_runtime_t *rt, const ecam_table_t *table,
                   double master_pos)
{
    if (!rt || !table) return -1;

    double s_cmd = 0.0;
    int ret = ecam_table_eval(table, master_pos, &s_cmd, NULL, NULL);
    if (ret != 0) return -1;

    rt->slave_pos = s_cmd;
    rt->master_pos = master_pos;
    rt->phase_shift = 0.0;
    rt->following_error = 0.0;
    return 0;
}

/* ============================================================================
 * L5: Touch Probe Registration
 *
 * In printing, packaging, and converting machinery, a registration
 * mark sensor (touch probe) detects a feature on the material and
 * records the master encoder position at that instant.
 *
 * The difference between the expected and actual master position
 * is the registration error, which is corrected by shifting the
 * cam phase.
 * ========================================================================== */

static double probe_master_pos = 0.0;
static int probe_valid = 0;

int ecam_sync_register_probe(ecam_runtime_t *rt, double master_pos)
{
    if (!rt) return -1;
    (void)rt;
    probe_master_pos = master_pos;
    probe_valid = 1;
    return 0;
}

double ecam_sync_apply_registration(ecam_runtime_t *rt,
                                     double expected_master)
{
    if (!rt || !probe_valid) return 0.0;

    double error = probe_master_pos - expected_master;
    rt->phase_shift -= error;  /* Shift cam to align */
    probe_valid = 0;
    return error;
}

/* ============================================================================
 * L5: Virtual Master Generation
 *
 * Virtual master simulates a master axis in software, useful for:
 *   - Testing cam profiles without physical hardware
 *   - Coordinating multiple slave axes to a synthetic master
 *   - Simulating production line conditions
 *
 * Two modes:
 *   1. Constant velocity: m += v * dt
 *   2. Trapezoidal velocity profile: accelerate, cruise, decelerate
 * ========================================================================== */

void ecam_sync_virtual_master_update(double *master_pos, double velocity,
                                      double dt, double modulo)
{
    if (!master_pos) return;

    *master_pos += velocity * dt;

    if (modulo > ECAM_EPSILON) {
        *master_pos = fmod(*master_pos, modulo);
        if (*master_pos < 0) *master_pos += modulo;
    }
}

int ecam_sync_virtual_master_trapezoidal(double *master_pos, double *master_vel,
    double *t, double dt, double vel_target, double accel, double decel,
    double move_distance)
{
    if (!master_pos || !master_vel || !t) return -1;
    if (accel < ECAM_EPSILON || decel < ECAM_EPSILON) return -1;

    double pos = *master_pos;
    double vel = *master_vel;
    double time = *t;

    /* Compute phase times */
    double t_acc = vel_target / accel;
    double t_dec = vel_target / decel;
    double dist_acc = 0.5 * accel * t_acc * t_acc;
    double dist_dec = 0.5 * decel * t_dec * t_dec;

    double dist_total = move_distance;
    double dist_cruise = dist_total - dist_acc - dist_dec;

    if (dist_cruise < 0) {
        /* Triangular profile: never reaches vel_target */
        double v_peak = sqrt(2.0 * dist_total * accel * decel / (accel + decel));
        t_acc = v_peak / accel;
        t_dec = v_peak / decel;
        dist_cruise = 0.0;
    }

    double t_cruise = (vel_target > ECAM_EPSILON)
                      ? dist_cruise / vel_target : 0.0;
    double t_total = t_acc + t_cruise + t_dec;

    if (move_distance > 0 && time >= t_total) {
        *master_vel = 0.0;
        return 1;  /* Profile complete */
    }

    /* Determine phase */
    if (time < t_acc) {
        /* Acceleration phase */
        double a = vel_target / t_acc;
        vel = a * time;
        pos += vel * dt;
    } else if (time < t_acc + t_cruise) {
        /* Cruise phase */
        vel = vel_target;
        pos += vel * dt;
    } else if (time < t_total) {
        /* Deceleration phase */
        double t_in_dec = time - t_acc - t_cruise;
        double d = vel_target / t_dec;
        vel = vel_target - d * t_in_dec;
        if (vel < 0) vel = 0;
        pos += vel * dt;
    } else {
        vel = 0.0;
    }

    time += dt;

    *master_pos = pos;
    *master_vel = vel;
    *t = time;
    return 0;
}

/* ============================================================================
 * L5: Clutch Control — Soft engagement/disengagement
 *
 * Uses a sinusoidal ramp to smoothly engage or disengage a gear
 * or cam relationship. The ramp coefficient r(t) goes from 0 to 1
 * (engagement) or 1 to 0 (disengagement) over a specified distance
 * of master travel.
 *
 * r(x) = (1 - cos(pi * x)) / 2  where x = distance / ramp_dist
 *
 * Properties:
 *   r(0) = 0, r'(0) = 0, r''(0) = pi^2/2
 *   r(1) = 1, r'(1) = 0, r''(1) = -pi^2/2
 *
 * The sinusoidal ramp provides continuous velocity at the endpoints
 * but has small acceleration discontinuities.
 * ========================================================================== */

double ecam_sync_clutch_ramp(double distance_traveled, double ramp_distance)
{
    if (ramp_distance < ECAM_EPSILON) return 1.0;

    double x = distance_traveled / ramp_distance;
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;

    return (1.0 - cos(M_PI * x)) / 2.0;
}

double ecam_sync_clutch_ramp_out(double distance_traveled,
                                  double ramp_distance)
{
    return 1.0 - ecam_sync_clutch_ramp(distance_traveled, ramp_distance);
}

/* ============================================================================
 * L3: Speed Matching for Cam Engagement
 *
 * When engaging a cam, the slave velocity must match the instantaneous
 * cam velocity at the engagement point to avoid a jerk discontinuity.
 *
 * v_slave_target = (ds/dm) * v_master
 *
 * Where ds/dm is the slope of the cam profile at the engagement point.
 * ========================================================================== */

double ecam_sync_match_velocity(const ecam_table_t *table,
                                 double master_pos, double master_vel)
{
    if (!table) return 0.0;

    double s = 0.0, v_ratio = 0.0;
    ecam_table_eval(table, master_pos, &s, &v_ratio, NULL);

    return v_ratio * master_vel;
}
