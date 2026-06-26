/**
 * @file current_chopper.c
 * @brief PWM Current Chopping Implementation for Stepper Drivers
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L3 Engineering Structures, L5 Algorithms
 *
 * Implements current regulation strategies for stepper motor drivers:
 *   1. Hysteresis (bang-bang) current control
 *   2. Constant off-time chopping
 *   3. Mixed decay timing computation
 *   4. PID-based current regulation
 *   5. Current ripple estimation
 *
 * These algorithms are used in commercial stepper drivers such
 * as Trinamic TMC2209 (StealthChop2), TMC5160 (SpreadCycle),
 * Allegro A4988, and ST L6470.
 */

#include "current_chopper.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ========================================================================
 * L3: Current Chopper Initialization
 * ======================================================================== */

int current_chopper_init(current_chopper_state_t *state,
                          const current_chopper_config_t *config)
{
    if (state == NULL || config == NULL) return -1;

    memset(state, 0, sizeof(*state));
    state->config = *config;

    /* Default: coast (all FETs off) */
    state->bridge_a_state = H_BRIDGE_STATE_COAST;
    state->bridge_b_state = H_BRIDGE_STATE_COAST;

    return 0;
}

int current_chopper_set_target(current_chopper_state_t *state,
                                double current_a, double current_b)
{
    if (state == NULL) return -1;
    state->config.target_current_a = current_a;
    (void)current_b; /* Phase B target reserved for dual-phase setpoint */
    return 0;
}

/* ========================================================================
 * L5: Current Regulation Core
 * ======================================================================== */

/**
 * current_chopper_regulate: Main current regulation function.
 *
 * Called at the PWM frequency (typically 20-50 kHz). Compares
 * measured currents against targets and updates bridge state.
 *
 * For hysteresis control:
 *   - If I_measured < I_target - hysteresis: drive forward (increase current)
 *   - If I_measured > I_target + hysteresis: apply decay (decrease current)
 *   - Otherwise: hold current state
 *
 * Returns: Updated bridge state for phase A (low byte) and B (high byte).
 *   bit 0-3: phase A bridge state
 *   bit 4-7: phase B bridge state
 */
int current_chopper_regulate(current_chopper_state_t *state,
                              double measured_current_a,
                              double measured_current_b,
                              double dt_s)
{
    if (state == NULL) return -1;
    (void)dt_s; /* Reserved for future PID mode */

    state->measured_current_a = measured_current_a;
    state->measured_current_b = measured_current_b;

    double target_a = state->config.target_current_a;
    double target_b = 0.0; /* Phase B target from set_target or microstep */
    (void)target_b; /* Reserved for future dual-phase support */

    /* Phase A regulation */
    state->current_error_a = measured_current_a - target_a;
    current_chopper_hysteresis_control(state, target_a, measured_current_a, 0);

    /* Phase B regulation */
    state->current_error_b = measured_current_b - target_b;
    current_chopper_hysteresis_control(state, target_b, measured_current_b, 1);

    /* Compute ripple estimate */
    if (state->config.phase_inductance_h > 0) {
        double ripple_a = current_chopper_compute_ripple(
            state->config.supply_voltage_v,
            state->config.phase_inductance_h,
            state->config.off_time_us,
            target_a);
        state->ripple_current_a = ripple_a;
        state->ripple_current_b = ripple_a;
    }

    /* Update power loss estimate */
    state->power_loss_estimate_w = current_chopper_estimate_power_loss(
        state, 1.0); /* Placeholder resistance */

    return (state->bridge_a_state | (state->bridge_b_state << 4));
}

/* ========================================================================
 * L5: Current Ripple Computation
 * ======================================================================== */

/**
 * current_chopper_compute_ripple: Estimate peak-to-peak current ripple.
 *
 * During PWM on-time (current rising):
 *   di/dt_on = (V_supply - I*R - BEMF) / L  approx  V_supply / L
 *
 * During off-time (current falling via slow decay):
 *   di/dt_off = -(I*R + BEMF) / L  approx  -I*R / L  (slow decay)
 *   di/dt_off_fast = -(V_supply + I*R + BEMF) / L  (fast decay)
 *
 * Ripple (slow decay):
 *   delta_i = (V_supply / L) * t_off
 *
 * This is the steady-state current ripple amplitude.
 */
double current_chopper_compute_ripple(double supply_v, double inductance_h,
                                       double off_time_us, double target_current)
{
    if (inductance_h <= 0.0) return 0.0;
    if (supply_v <= 0.0) return 0.0;
    (void)target_current;

    double off_time_s = off_time_us * 1e-6;

    /* di/dt during on-time = V_supply / L */
    double di_dt_on = supply_v / inductance_h;

    /* Ripple = (di/dt_on) * off_time (approximate) */
    double ripple = di_dt_on * off_time_s;

    return ripple;
}

/* ========================================================================
 * L5: Decay Mode Selection
 * ======================================================================== */

/**
 * current_chopper_select_decay_mode: Choose optimal decay mode.
 *
 * Decision logic based on current error and derivative:
 *   - Large positive error (need to increase current):
 *     Fast decay to approach target quickly
 *   - Small error (near target):
 *     Mixed or slow decay for low ripple
 *   - Negative error (overshoot):
 *     Fast decay to reduce current quickly
 *   - Near zero-crossing of sinusoidal reference:
 *     Mixed decay for smooth transition
 *
 * This is a simplified model of Trinamic's SpreadCycle algorithm
 * which uses hysteresis-based decay selection.
 */
int current_chopper_select_decay_mode(current_chopper_state_t *state,
                                       double current_error,
                                       double current_derivative)
{
    if (state == NULL) return -1;
    (void)current_derivative;

    double hyst = state->config.hysteresis_a;

    if (current_error < -hyst) {
        /* Need to increase current - use fast decay to reduce off-time */
        state->config.decay_mode = DECAY_MODE_FAST;
        return DECAY_MODE_FAST;
    } else if (current_error > hyst) {
        /* Overshoot - use fast decay */
        state->config.decay_mode = DECAY_MODE_FAST;
        return DECAY_MODE_FAST;
    } else {
        /* Near target - use mixed decay for low ripple */
        state->config.decay_mode = DECAY_MODE_MIXED;
        return DECAY_MODE_MIXED;
    }
}

/* ========================================================================
 * L5: Power Loss Estimation
 * ======================================================================== */

/**
 * current_chopper_estimate_power_loss: Estimate driver+ motor power loss.
 *
 * Power losses include:
 *   1. Conduction losses: P_cond = I_rms^2 * R_dson (FETs) + I_rms^2 * R_phase
 *   2. Switching losses: P_sw = V_supply * I * f_pwm * (t_rise + t_fall)
 *   3. Core losses (motor): proportional to speed and current
 *
 * Simplified estimate: P_loss = I_rms^2 * (R_phase + 2*R_dson)
 *
 * For TMC2209: R_dson = 0.2 Ohm (HS+LS)
 */
double current_chopper_estimate_power_loss(current_chopper_state_t *state,
                                            double phase_resistance)
{
    if (state == NULL) return 0.0;

    double i_rms_a = fabs(state->measured_current_a);
    double i_rms_b = fabs(state->measured_current_b);
    double i_rms = sqrt((i_rms_a * i_rms_a + i_rms_b * i_rms_b) / 2.0);

    double r_dson = 0.2; /* Typical for integrated drivers */
    double r_total = phase_resistance + 2.0 * r_dson;

    double p_cond = i_rms * i_rms * r_total;

    /* Switching loss estimate */
    double p_sw = 0.0;
    if (state->config.pwm_frequency_hz > 0) {
        double switching_energy = state->config.supply_voltage_v *
                                  i_rms * 50e-9; /* 50 ns switching time */
        p_sw = switching_energy * state->config.pwm_frequency_hz * 2.0; /* 2 phases */
    }

    return p_cond + p_sw;
}

/* ========================================================================
 * L5: Optimal Off-Time
 * ======================================================================== */

/**
 * current_chopper_compute_optimal_offtime: Determine optimal off-time.
 *
 * The off-time must be long enough for the current to decay
 * below the hysteresis band, but short enough to maintain
 * good current regulation at high speeds.
 *
 * Off-time calculation:
 *   t_off = L * hysteresis / (V_supply + BEMF)   for fast decay
 *   t_off = L * hysteresis / (I*R + BEMF)         for slow decay
 *
 * For mixed decay: t_off_mixed = ratio * t_off_fast + (1-ratio) * t_off_slow
 *
 * Minimum practical off-time: ~1-2 us (FET switching limits)
 * Maximum practical off-time: ~50 us (audible noise at low PWM freq)
 */
double current_chopper_compute_optimal_offtime(double supply_v, double inductance_h,
                                                double target_current, double hysteresis)
{
    if (inductance_h <= 0.0) return 15.0; /* Default */

    /* Fast decay: V_reverse = -V_supply */
    double v_fast_decay = supply_v + 0.5; /* V_supply + diode drop */
    double t_off_fast = inductance_h * hysteresis / v_fast_decay * 1e6; /* to microseconds */

    /* Slow decay: V_reverse = I*R + V_diode, approximate as small */
    double v_slow_decay = 1.0; /* ~1V for body diodes */
    double t_off_slow = inductance_h * hysteresis / v_slow_decay * 1e6;

    /* Mixed decay: weighted average */
    double t_off_mixed = 0.3 * t_off_fast + 0.7 * t_off_slow;

    /* Clamp to practical range */
    if (t_off_mixed < 2.0) t_off_mixed = 2.0;
    if (t_off_mixed > 30.0) t_off_mixed = 30.0;

    (void)target_current;
    return t_off_mixed;
}

/* ========================================================================
 * L5: Hysteresis Current Control
 * ======================================================================== */

/**
 * current_chopper_hysteresis_control: Per-phase hysteresis regulation.
 *
 * Implements a bang-bang current controller with hysteresis band.
 *
 * States:
 *   COAST -> FORWARD when I_meas < I_target - hysteresis (energize)
 *   FORWARD -> COAST when I_meas > I_target + hysteresis (decay)
 *   COAST -> REVERSE when I_meas needs negative current
 *   REVERSE -> COAST when current magnitude exceeds target+hysteresis
 *
 * This is the simplest and most common chopper algorithm,
 * used in A4988, DRV8825, and as a fallback in TMC drivers.
 *
 * The hysteresis band trades off:
 *   - Narrow band: low ripple but high switching frequency -> more EMI
 *   - Wide band: lower switching frequency but more ripple -> more vibration
 */
int current_chopper_hysteresis_control(current_chopper_state_t *state,
                                        double target, double measured,
                                        uint8_t phase)
{
    if (state == NULL) return -1;

    double hyst = state->config.hysteresis_a;
    double upper = target + hyst;
    double lower = target - hyst;

    h_bridge_state_t *bridge = (phase == 0) ?
        &state->bridge_a_state : &state->bridge_b_state;

    if (target >= 0) {
        if (measured < lower) {
            *bridge = H_BRIDGE_STATE_FORWARD;
        } else if (measured > upper) {
            *bridge = H_BRIDGE_STATE_COAST;  /* Decay */
        }
        /* else: hold current state */
    } else {
        /* Negative target current */
        if (measured > -lower) {
            *bridge = H_BRIDGE_STATE_REVERSE;
        } else if (measured < -upper) {
            *bridge = H_BRIDGE_STATE_COAST;  /* Decay */
        }
    }

    return (int)*bridge;
}

/* ========================================================================
 * L5: PID Current Regulation
 * ======================================================================== */

/**
 * current_chopper_pid_regulate: PID-based current control.
 *
 * For drivers that support PWM duty cycle control (not just
 * bang-bang), a PID controller can provide smoother current
 * regulation with lower ripple.
 *
 * PID equation:
 *   error = setpoint - measured
 *   P = Kp * error
 *   I = integral += Ki * error * dt   (clamped)
 *   D = Kd * (error - prev_error) / dt
 *   output = P + I + D
 *
 * The prev_error parameter enables reentrant use for multi-phase
 * control. Each phase should maintain its own prev_error state.
 * Initialize *prev_error = 0.0 before the first call.
 *
 * Returns PWM duty cycle command in [0, 1].
 */
double current_chopper_pid_regulate(double setpoint, double measured,
                                     double kp, double ki, double kd,
                                     double dt, double *integral,
                                     double *prev_error)
{
    double error = setpoint - measured;

    /* Proportional */
    double p_term = kp * error;

    /* Integral with anti-windup */
    if (integral != NULL && dt > 0.0) {
        *integral += ki * error * dt;
        /* Clamp integral to +/- 100% of output range */
        if (*integral > 1.0) *integral = 1.0;
        if (*integral < -1.0) *integral = -1.0;
    }
    double i_term = (integral != NULL) ? *integral : 0.0;

    /* Derivative: backward difference on error signal */
    double d_term = 0.0;
    if (prev_error != NULL && dt > 0.0) {
        d_term = kd * (error - *prev_error) / dt;
    }

    /* Update prev_error for next call */
    if (prev_error != NULL) {
        *prev_error = error;
    }

    double output = p_term + i_term + d_term;

    /* Clamp to [0, 1] for duty cycle */
    if (output < 0.0) output = 0.0;
    if (output > 1.0) output = 1.0;

    return output;
}

/* ========================================================================
 * L5: Mixed Decay Timing
 * ======================================================================== */

/**
 * current_chopper_mixed_decay_timing: Compute fast/slow decay durations.
 *
 * Mixed decay combines the benefits of fast and slow decay:
 *   - Fast decay portion: quickly reduces current to prevent overshoot
 *   - Slow decay portion: maintains current with minimal ripple
 *
 * The ratio of fast to total decay time depends on:
 *   - Current error magnitude (larger error -> more fast decay)
 *   - Phase inductance (higher L -> slower current change -> more fast decay)
 *   - Supply voltage (higher V -> faster decay -> less fast decay time)
 *
 * Typical fast decay ratio: 20-40% during steady state
 * Increases to 60-80% during rapid current reduction (e.g., near zero-crossing).
 *
 * Returns fast and slow decay times in nanoseconds.
 */
int current_chopper_mixed_decay_timing(double current_error,
                                        double inductance_h, double supply_v,
                                        double *fast_decay_time_ns,
                                        double *slow_decay_time_ns)
{
    if (fast_decay_time_ns == NULL || slow_decay_time_ns == NULL) return -1;
    if (inductance_h <= 0.0 || supply_v <= 0.0) return -1;

    /* Base off-time: target ~15 us total */
    double total_off_ns = 15000.0;

    /* Fast decay ratio: proportional to error magnitude */
    double abs_error = fabs(current_error);
    double fast_ratio = 0.25; /* Base 25% */

    if (abs_error > 0.1) {
        fast_ratio = 0.25 + 0.5 * (abs_error - 0.1) / 0.5;
        if (fast_ratio > 0.80) fast_ratio = 0.80;
    }

    *fast_decay_time_ns = total_off_ns * fast_ratio;
    *slow_decay_time_ns = total_off_ns * (1.0 - fast_ratio);

    return 0;
}