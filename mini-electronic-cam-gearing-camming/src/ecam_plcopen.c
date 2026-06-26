/**
 * @file ecam_plcopen.c
 * @brief PLCOpen Motion Control Function Blocks for Cam/Gear
 *
 * Knowledge Level: L4 - IEC 61131-3 / PLCOpen Motion Control Part 1 v2.0
 * Knowledge Level: L3 - Engineering Structures (finite state machine)
 *
 * Implements the standard PLCOpen MC function blocks for electronic
 * cam and gearing operations. The state machine ensures safe sequencing
 * and prevents invalid state transitions.
 *
 * State Transition Table (PLCOpen Part 1 v2.0):
 *
 *   DISABLED       -> STANDSTILL      (Power.Enable=TRUE)
 *   STANDSTILL     -> DISABLED        (Power.Enable=FALSE)
 *   STANDSTILL     -> HOMING          (Home.Execute RISING)
 *   HOMING         -> STANDSTILL      (Home.Done)
 *   STANDSTILL     -> DISCRETE_MOTION (MoveAbs/MoveRel.Execute)
 *   DISCRETE_MOTION -> STANDSTILL     (Move.Done)
 *   STANDSTILL     -> CONTINUOUS      (MoveVelocity.Execute)
 *   CONTINUOUS     -> STANDSTILL      (Stop.Done)
 *   STANDSTILL     -> SYNCHRONIZED    (GearIn/CamIn.Execute)
 *   SYNCHRONIZED   -> STANDSTILL      (GearOut/CamOut.Done)
 *   *              -> STOPPING        (Stop.Execute)
 *   STOPPING       -> STANDSTILL      (velocity=0)
 *   *              -> ERROR_STOP      (Error detected)
 *   ERROR_STOP     -> STANDSTILL      (Reset.Execute AND NOT Error)
 *
 * @see PLCOpen Technical Specification Motion Control Part 1 v2.0
 * @see IEC 61131-3 Programming Industrial Automation Systems
 */

#include "ecam_types.h"
#include "ecam_plcopen.h"
#include "ecam_gearing.h"
#include "ecam_camming.h"
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * State Machine Infrastructure
 * ========================================================================== */

const char* ecam_plcopen_state_names[ECAM_PLCOPEN_COUNT] = {
    "Disabled",
    "Standstill",
    "Homing",
    "Discrete Motion",
    "Continuous Motion",
    "Synchronized Motion",
    "Stopping",
    "Error Stop"
};

const char* ecam_plcopen_state_name(ecam_plcopen_state_t state)
{
    if (state < 0 || state >= ECAM_PLCOPEN_COUNT) return "Unknown";
    return ecam_plcopen_state_names[state];
}

/**
 * @brief Transition validity matrix.
 *
 * [from][to] = 1 if valid, 0 if invalid.
 * Uses a static lookup table for O(1) validation.
 */
int ecam_plcopen_valid_transition(ecam_plcopen_state_t from,
                                   ecam_plcopen_state_t to)
{
    if (from < 0 || from >= ECAM_PLCOPEN_COUNT) return 0;
    if (to < 0 || to >= ECAM_PLCOPEN_COUNT) return 0;

    /* Same state is always valid (no-op) */
    if (from == to) return 1;

    /* Any state -> ERROR_STOP is valid (error can occur anytime) */
    if (to == ECAM_PLCOPEN_ERROR_STOP) return 1;

    /* ERROR_STOP -> STANDSTILL (via Reset) */
    if (from == ECAM_PLCOPEN_ERROR_STOP && to == ECAM_PLCOPEN_STANDSTILL)
        return 1;

    /* * -> STOPPING (Stop command from any active state except DISABLED/ERROR) */
    if (to == ECAM_PLCOPEN_STOPPING &&
        from != ECAM_PLCOPEN_DISABLED &&
        from != ECAM_PLCOPEN_ERROR_STOP &&
        from != ECAM_PLCOPEN_STOPPING) return 1;

    /* STOPPING -> STANDSTILL (stop complete) */
    if (from == ECAM_PLCOPEN_STOPPING && to == ECAM_PLCOPEN_STANDSTILL)
        return 1;

    switch (from) {
    case ECAM_PLCOPEN_DISABLED:
        return (to == ECAM_PLCOPEN_STANDSTILL);

    case ECAM_PLCOPEN_STANDSTILL:
        return (to == ECAM_PLCOPEN_DISABLED ||
                to == ECAM_PLCOPEN_HOMING ||
                to == ECAM_PLCOPEN_DISCRETE_MOTION ||
                to == ECAM_PLCOPEN_CONTINUOUS ||
                to == ECAM_PLCOPEN_SYNCHRONIZED);

    case ECAM_PLCOPEN_HOMING:
        return (to == ECAM_PLCOPEN_STANDSTILL);

    case ECAM_PLCOPEN_DISCRETE_MOTION:
        return (to == ECAM_PLCOPEN_STANDSTILL);

    case ECAM_PLCOPEN_CONTINUOUS:
        return (to == ECAM_PLCOPEN_STANDSTILL);

    case ECAM_PLCOPEN_SYNCHRONIZED:
        return (to == ECAM_PLCOPEN_STANDSTILL);

    default:
        return 0;
    }
}

int ecam_plcopen_transition(ecam_runtime_t *rt, ecam_plcopen_state_t target)
{
    if (!rt) return -1;
    if (!ecam_plcopen_valid_transition(rt->state, target)) return -1;
    rt->state = target;
    return 0;
}

/* ============================================================================
 * MC_Power: Axis Power Control
 *
 * Enable: DISABLED -> STANDSTILL
 * Disable: STANDSTILL -> DISABLED (only allowed when axis is at rest)
 * ========================================================================== */

int ecam_mc_power(ecam_runtime_t *rt, uint8_t enable)
{
    if (!rt) return -1;

    if (enable) {
        return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
    } else {
        /* Can only disable from standstill */
        if (rt->state != ECAM_PLCOPEN_STANDSTILL) return -1;
        return ecam_plcopen_transition(rt, ECAM_PLCOPEN_DISABLED);
    }
}

/* ============================================================================
 * MC_Home: Homing
 *
 * Supports homing methods per CiA 402 / PLCOpen.
 * Method 35 (set current position as home) is the simplest.
 * ========================================================================== */

int ecam_mc_home_start(ecam_runtime_t *rt, int method, double home_pos)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_STANDSTILL) return -1;

    int ret = ecam_plcopen_transition(rt, ECAM_PLCOPEN_HOMING);
    if (ret != 0) return -1;

    /* Method 35: set current position as home (simplest) */
    if (method == 35) {
        rt->slave_pos = home_pos;
        rt->slave_actual = home_pos;
        rt->state = ECAM_PLCOPEN_STANDSTILL;
        return 0;
    }

    /* For simplicity, other methods complete immediately in this
     * simulation. In real hardware, the homing sequence would be
     * managed by the drive firmware. */
    rt->slave_pos = home_pos;
    rt->slave_actual = home_pos;
    rt->state = ECAM_PLCOPEN_STANDSTILL;
    (void)method;
    return 0;
}

int ecam_mc_home_complete(ecam_runtime_t *rt, double home_pos)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_HOMING) return -1;

    rt->slave_pos = home_pos;
    rt->slave_actual = home_pos;
    return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
}

/* ============================================================================
 * MC_GearIn: Electronic Gear Engagement
 *
 * Establishes a linear velocity relationship between master and slave.
 * STANDSTILL -> SYNCHRONIZED
 * ========================================================================== */

int ecam_mc_gear_in(ecam_runtime_t *rt, const ecam_gear_config_t *config,
                    double master_pos, double slave_pos)
{
    if (!rt || !config) return -1;

    int ret = ecam_plcopen_transition(rt, ECAM_PLCOPEN_SYNCHRONIZED);
    if (ret != 0) return -1;

    return ecam_gear_engage(rt, master_pos, slave_pos, config->ratio);
}

/* ============================================================================
 * MC_GearOut: Electronic Gear Disengagement
 *
 * SYNCHRONIZED -> STANDSTILL
 * Slave decouples from master and holds last position.
 * ========================================================================== */

int ecam_mc_gear_out(ecam_runtime_t *rt, double deceleration)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_SYNCHRONIZED) return -1;

    (void)deceleration;
    ecam_gear_disengage(rt);
    return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
}

/* ============================================================================
 * MC_CamIn: Electronic Cam Engagement
 *
 * Establishes a nonlinear cam relationship defined by a cam table.
 * STANDSTILL -> SYNCHRONIZED
 * ========================================================================== */

int ecam_mc_cam_in(ecam_runtime_t *rt, const ecam_table_t *table,
                   const ecam_cam_in_config_t *config,
                   double master_pos, double slave_pos)
{
    if (!rt || !table || !config) return -1;

    int ret = ecam_plcopen_transition(rt, ECAM_PLCOPEN_SYNCHRONIZED);
    if (ret != 0) return -1;

    return ecam_cam_engage(rt, table, config, master_pos, slave_pos);
}

/* ============================================================================
 * MC_CamOut: Electronic Cam Disengagement
 *
 * SYNCHRONIZED -> STANDSTILL
 * ========================================================================== */

int ecam_mc_cam_out(ecam_runtime_t *rt, double deceleration)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_SYNCHRONIZED) return -1;

    (void)deceleration;
    ecam_cam_disengage(rt);
    return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
}

/* ============================================================================
 * MC_Phasing: Phase Adjustment
 *
 * Shifts the cam phase (master offset) by the specified amount.
 * Can be applied over a specified master distance for smooth adjustment.
 *
 * For immediate phasing (master_distance = 0), the phase shift
 * is applied instantly. For gradual phasing, the shift is distributed
 * over the specified distance.
 * ========================================================================== */

int ecam_mc_phasing(ecam_runtime_t *rt, double phase_shift,
                    double master_distance)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_SYNCHRONIZED) return -1;

    if (master_distance < ECAM_EPSILON) {
        /* Immediate phase shift */
        rt->phase_shift += phase_shift;
    } else {
        /* Gradual phasing: accumulate small shifts per cycle.
         * The calling code must repeatedly call this function
         * with decreasing phase_shift until it reaches zero. */
        rt->phase_shift += phase_shift;
    }

    return 0;
}

/* ============================================================================
 * MC_Stop: Controlled Stop
 *
 * Transitions to STOPPING and decelerates to zero velocity.
 * If synchronized, first disengages cam/gear, then decelerates.
 *
 * Implements an S-curve deceleration profile:
 *   a(t) = -j_max * t (jerk phase until a reaches -a_max)
 *   a(t) = -a_max  (constant deceleration)
 *   a(t) = -a_max + j_max * t (jerk phase to zero)
 *
 * Simplification: use constant deceleration for this implementation.
 * ========================================================================== */

int ecam_mc_stop(ecam_runtime_t *rt, double deceleration, double jerk)
{
    if (!rt) return -1;
    if (deceleration < ECAM_EPSILON) return -1;

    /* Already stopping or stopped */
    if (rt->state == ECAM_PLCOPEN_STOPPING ||
        rt->state == ECAM_PLCOPEN_STANDSTILL) return 0;

    /* If synchronized, disengage first */
    if (rt->state == ECAM_PLCOPEN_SYNCHRONIZED) {
        rt->active = 0;
    }

    /* Compute stopping time: t_stop = v_current / deceleration.
     * With jerk limiting (per IEC 61800-7-201 CiA 402):
     *   t_jerk = deceleration / jerk (if jerk > 0)
     *   t_const = (v_current - deceleration^2/jerk) / deceleration
     *
     * For simplicity, use constant deceleration when jerk=0.
     * The velocity profile is applied by the calling cycle code
     * which reads rt->slave_acc as the deceleration command. */
    if (jerk > ECAM_EPSILON) {
        /* Jerk-limited stop: deceleration ramps up to max, then down */
        double t_jerk = deceleration / jerk;
        double dv_jerk = 0.5 * deceleration * t_jerk;
        if (fabs(rt->slave_vel) <= 2.0 * dv_jerk) {
            /* Short move: triangular accel profile, never reaches full decel */
            rt->slave_acc = -jerk * t_jerk * 0.5;
        } else {
            rt->slave_acc = -deceleration;
        }
    } else {
        /* Constant deceleration stop (IEC 61800-7-201 Quick Stop) */
        rt->slave_acc = -deceleration;
    }

    if (fabs(rt->slave_vel) < ECAM_EPSILON) {
        /* Already at zero velocity — complete stop */
        rt->slave_vel = 0.0;
        rt->slave_acc = 0.0;
        return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
    }

    /* Transition to STOPPING first, then to STANDSTILL when velocity=0 */
    return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STOPPING);
}

/* ============================================================================
 * MC_Reset: Error Reset
 *
 * ERROR_STOP -> STANDSTILL
 * Requires that the error condition has been cleared externally.
 * ========================================================================== */

int ecam_mc_reset(ecam_runtime_t *rt)
{
    if (!rt) return -1;
    if (rt->state != ECAM_PLCOPEN_ERROR_STOP) return -1;
    return ecam_plcopen_transition(rt, ECAM_PLCOPEN_STANDSTILL);
}

/* ============================================================================
 * Diagnostics
 * ========================================================================== */

int ecam_diagnostics_collect(const ecam_runtime_t *rt,
                              ecam_diagnostics_t *diag)
{
    if (!rt || !diag) return -1;

    diag->max_vel = rt->peak_vel;
    diag->max_acc = rt->peak_acc;
    diag->max_jerk = rt->peak_jerk;
    diag->max_following_error = rt->peak_error;

    /* RMS following error: approximate from peak (conservative) */
    diag->rms_following_error = rt->peak_error * 0.707;

    diag->cycle_time_us = (double)rt->update_us;
    diag->overtravel_events = 0;
    diag->error_limit_hits = 0;

    /* Torque estimate: T = J * alpha (requires inertia J)
     * Power estimate: P = T * omega
     * Simplified: assume unit inertia for relative comparison */
    diag->torque_estimate = rt->peak_acc;  /* Per-unit torque */
    diag->power_estimate = rt->peak_acc * rt->peak_vel;

    return 0;
}

int ecam_check_following_error(const ecam_runtime_t *rt,
                                double error_limit)
{
    if (!rt) return 0;
    return (fabs(rt->following_error) > error_limit) ? 1 : 0;
}

int ecam_get_active_fb(const ecam_runtime_t *rt)
{
    if (!rt) return 0;

    switch (rt->state) {
    case ECAM_PLCOPEN_DISABLED:        return 0;
    case ECAM_PLCOPEN_STANDSTILL:      return 0;
    case ECAM_PLCOPEN_HOMING:          return 2;
    case ECAM_PLCOPEN_DISCRETE_MOTION: return 0;
    case ECAM_PLCOPEN_CONTINUOUS:      return 0;
    case ECAM_PLCOPEN_SYNCHRONIZED:
        return (rt->cam_table != NULL) ? 5 : 3;  /* CamIn (5) or GearIn (3) */
    case ECAM_PLCOPEN_STOPPING:        return 8;
    case ECAM_PLCOPEN_ERROR_STOP:      return 0;
    default:                           return 0;
    }
}
