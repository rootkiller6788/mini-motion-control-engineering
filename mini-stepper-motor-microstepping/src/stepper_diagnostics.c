/**
 * @file stepper_diagnostics.c
 * @brief Stepper Motor Diagnostics Implementation
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L5 Algorithms, L6 Canonical Problems, L8 Advanced Topics
 *
 * Implements diagnostic algorithms for stepper motors:
 *   1. StallGuard-style sensorless load detection via back-EMF
 *   2. Resonance detection via frequency analysis of phase current
 *   3. Step loss detection via commanded vs estimated position
 *   4. Thermal protection with current derating
 *
 * Reference: Trinamic StallGuard2, CoolStep Application Notes
 *            Derammelaere et al. (2014) - IEEE TIE Load Angle Estimation
 * Curriculum: MIT 2.171, Berkeley ME233, Georgia Tech AE 6530
 */

#include "stepper_diagnostics.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Copper temperature coefficient */
#define CU_RESISTIVITY_TEMPCO  0.00393

/* ========================================================================
 * L5: StallGuard-Style Load Detection
 * ======================================================================== */

/**
 * stallguard_compute: Compute StallGuard value from back-EMF.
 *
 * Principle: At constant velocity, motor load determines the
 * phase shift between current and back-EMF. Higher load increases
 * the load angle (up to 90 deg elec at stall).
 *
 * The back-EMF at current zero-crossing is proportional to load:
 *   BEMF_zc = K_e * omega * sin(delta)
 *
 * StallGuard value = (BEMF_zc * 1023) / (K_e * omega)
 *                  = 1023 * sin(delta)
 *
 * A low StallGuard value indicates high load (approaching stall).
 * At stall: delta = 90 deg, SG = 0.
 * No load: delta ~ 0 deg, SG = high value.
 *
 * Reference: TMC5160 Datasheet, Section 8.1 StallGuard2
 */
int stallguard_compute(double bemf_amplitude, double current_amplitude,
                        double velocity_rads, stall_detection_state_t *state)
{
    if (state == NULL) return -1;

    /* Avoid division by zero at standstill */
    if (fabs(velocity_rads) < 0.01) {
        state->stallguard_value = STALLGUARD_MAX_VALUE;
        state->load_angle_deg = 0.0;
        state->mechanical_load_pct = 0.0;
        return 0;
    }

    /* Estimate load angle from BEMF/current phase relationship */
    /* Simplified: load_angle = arcsin(BEMF / (K_e * omega)) */
    /* Since K_e is unknown here, use ratio method */
    double sin_delta = bemf_amplitude / (current_amplitude + 1e-9);
    if (sin_delta > 1.0) sin_delta = 1.0;
    if (sin_delta < -1.0) sin_delta = -1.0;

    double load_angle = asin(sin_delta);
    state->load_angle_deg = load_angle * 180.0 / M_PI;

    /* StallGuard: higher BEMF at ZC = less load */
    double sg_raw = (1.0 - sin_delta) * STALLGUARD_MAX_VALUE;
    int sg = (int)sg_raw;
    if (sg < STALLGUARD_MIN_VALUE) sg = STALLGUARD_MIN_VALUE;
    if (sg > STALLGUARD_MAX_VALUE) sg = STALLGUARD_MAX_VALUE;

    state->stallguard_value = sg;
    state->back_emf_amplitude_v = bemf_amplitude;
    state->current_amplitude_a = current_amplitude;
    state->mechanical_load_pct = sin_delta * 100.0;

    /* Update filtered value */
    stallguard_filter_update(state, sg);

    /* Stall detection */
    if (sg < STALLGUARD_STALL_THRESH) {
        state->consecutive_stall_count++;
        if (state->consecutive_stall_count > 5) {
            state->stall_detected = 1;
        }
    } else {
        state->consecutive_stall_count = 0;
        state->stall_detected = 0;
    }

    /* Warning threshold */
    state->stall_warning = (sg < STALLGUARD_STALL_THRESH * 2);

    return sg;
}

int stallguard_is_stall(const stall_detection_state_t *state)
{
    return (state != NULL) ? state->stall_detected : 0;
}

/**
 * stallguard_load_angle_estimate: Direct load angle from phase signals.
 *
 * Using the relationship between phase voltages and currents:
 *   V_a = R*i_a + L*di_a/dt + K_e*omega*sin(theta_elec)
 *   V_b = R*i_b + L*di_b/dt - K_e*omega*cos(theta_elec)
 *
 * The load angle delta is the phase difference between the
 * current vector and the back-EMF vector:
 *
 *   tan(delta) = (i_a*cos(theta) + i_b*sin(theta)) /
 *                (i_a*sin(theta) - i_b*cos(theta))
 *
 * Reference: Derammelaere et al., IEEE TIE 61(8), 2014
 */
double stallguard_load_angle_estimate(double bemf_a, double bemf_b,
                                       double i_a, double i_b,
                                       double ke, double velocity)
{
    /* At zero speed, load angle is undefined */
    if (fabs(velocity) < 0.01) return 0.0;

    /* Normalize BEMF by K_e*omega to get sin(theta), -cos(theta) */
    double ke_omega = ke * velocity;
    if (fabs(ke_omega) < 1e-12) return 0.0;

    double sin_theta = bemf_a / (-ke_omega);
    double cos_theta = bemf_b / ke_omega;

    /* Normalize */
    double mag = sqrt(sin_theta * sin_theta + cos_theta * cos_theta);
    if (mag < 1e-9) return 0.0;
    sin_theta /= mag;
    cos_theta /= mag;

    /* Compute load angle from dot and cross products */
    double i_mag = sqrt(i_a * i_a + i_b * i_b);
    if (i_mag < 1e-9) return 0.0;

    double cross = i_a * cos_theta - i_b * sin_theta;
    double dot = i_a * sin_theta + i_b * cos_theta;

    double load_angle = atan2(cross, dot);  /* radians */
    return load_angle * 180.0 / M_PI;      /* degrees */
}

double stallguard_compute_stall_margin(const stall_detection_state_t *state)
{
    if (state == NULL) return 0.0;
    double margin = ((double)state->stallguard_value - STALLGUARD_STALL_THRESH) /
                    (STALLGUARD_MAX_VALUE - STALLGUARD_STALL_THRESH) * 100.0;
    if (margin < 0.0) margin = 0.0;
    return margin;
}

/**
 * stallguard_filter_update: Exponential moving average filter.
 *
 * Reduces noise in successive StallGuard readings.
 * alpha = 0.25 for moderate smoothing.
 */
int stallguard_filter_update(stall_detection_state_t *state, int raw_value)
{
    if (state == NULL) return -1;
    double alpha = 0.25;
    state->filtered_stallguard_value = alpha * (double)raw_value +
        (1.0 - alpha) * state->filtered_stallguard_value;

    /* Update history buffer */
    state->stall_history[state->history_index] = (double)raw_value;
    state->history_index = (state->history_index + 1) % 16;

    return (int)state->filtered_stallguard_value;
}

/* ========================================================================
 * L6: Resonance Detection
 * ======================================================================== */

int resonance_detect_init(resonance_detection_t *res)
{
    if (res == NULL) return -1;
    memset(res, 0, sizeof(*res));
    return 0;
}

/**
 * resonance_detect_update: Feed phase current into resonance detector.
 *
 * Accumulates current samples in a circular buffer. When the buffer
 * is full, performs FFT-based frequency analysis to identify
 * resonance frequencies.
 *
 * Resonance in stepper motors occurs at the natural frequency:
 *   f_n = (1/(2*PI)) * sqrt(T_hold / (J_rotor * step_angle))
 *
 * For a typical NEMA 17: f_n ~ 50-150 Hz (mid-band resonance)
 */
int resonance_detect_update(resonance_detection_t *res,
                             double phase_current_a, double phase_current_b,
                             double dt_s)
{
    if (res == NULL) return -1;

    /* Compute current magnitude */
    double i_mag = sqrt(phase_current_a * phase_current_a +
                         phase_current_b * phase_current_b);

    /* Store in buffer */
    res->phase_current_buffer[res->buffer_index] = i_mag;
    res->buffer_index++;

    if (res->buffer_index >= RESONANCE_FFT_SIZE) {
        res->buffer_index = 0;
        res->buffer_full = 1;

        /* Estimate fundamental frequency when buffer is full */
        if (dt_s > 0.0) {
            double sample_rate = 1.0 / dt_s;
            double fund_freq = resonance_estimate_frequency(
                res->phase_current_buffer, RESONANCE_FFT_SIZE, sample_rate);
            res->fundamental_freq_hz = fund_freq;

            /* Detect harmonics */
            res->num_harmonics_detected = 0;
            for (int h = 1; h <= RESONANCE_MAX_HARMONICS && h * fund_freq < sample_rate / 2.0; h++) {
                res->harmonic_freqs[h - 1] = h * fund_freq;
                /* Magnitude estimation via simplified correlation */
                double mag = 0.0;
                for (int i = 0; i < RESONANCE_FFT_SIZE; i++) {
                    mag += res->phase_current_buffer[i] *
                           sin(2.0 * M_PI * h * fund_freq * i * dt_s);
                }
                res->harmonic_magnitudes[h - 1] = fabs(mag) / RESONANCE_FFT_SIZE;
                res->num_harmonics_detected++;
            }

            /* Resonance factor: ratio of harmonic energy to fundamental */
            double harm_energy = 0.0, fund_energy = 0.0;
            if (res->num_harmonics_detected > 1) {
                fund_energy = res->harmonic_magnitudes[0] * res->harmonic_magnitudes[0];
                for (int i = 1; i < res->num_harmonics_detected; i++) {
                    harm_energy += res->harmonic_magnitudes[i] * res->harmonic_magnitudes[i];
                }
                res->resonance_factor = harm_energy / (fund_energy + 1e-9);
                res->resonance_warning = (res->resonance_factor > 0.5);
            }
        }
    }

    return 0;
}

/**
 * resonance_estimate_frequency: Zero-crossing based frequency estimation.
 *
 * Simple frequency estimator: counts zero crossings and computes
 * the dominant frequency. For a sinusoidal signal, each cycle
 * has two zero crossings (positive-going and negative-going).
 *
 *   f = (N_crossings / 2) * (sample_rate / N_samples)
 */
double resonance_estimate_frequency(const double *buffer, uint16_t size,
                                     double sample_rate_hz)
{
    if (buffer == NULL || size < 4) return 0.0;

    int crossings = 0;
    for (uint16_t i = 1; i < size; i++) {
        if ((buffer[i-1] <= 0.0 && buffer[i] > 0.0) ||
            (buffer[i-1] >= 0.0 && buffer[i] < 0.0)) {
            crossings++;
        }
    }

    return (double)crossings * sample_rate_hz / (2.0 * (double)size);
}

int resonance_is_resonant(const resonance_detection_t *res)
{
    return (res != NULL) ? res->resonance_warning : 0;
}

double resonance_damping_recommendation(const resonance_detection_t *res)
{
    if (res == NULL || !res->resonance_warning) return 0.0;

    /* Damping factor recommendation based on resonance magnitude.
     * In Trinamic drivers, this maps to StealthChop PWM amplitude
     * or SpreadCycle hysteresis adjustment. */
    if (res->resonance_factor < 0.5) return 0.0;
    if (res->resonance_factor < 1.0) return 0.05;
    if (res->resonance_factor < 2.0) return 0.10;
    return 0.15; /* Strong resonance: recommend 15% additional damping */
}

/* ========================================================================
 * L6: Step Loss Detection
 * ======================================================================== */

int step_loss_init(step_loss_detection_t *sld, double threshold_steps)
{
    if (sld == NULL) return -1;
    memset(sld, 0, sizeof(*sld));
    sld->position_error_threshold = threshold_steps;
    return 0;
}

/**
 * step_loss_update: Track commanded vs estimated step position.
 *
 * Compares the commanded step delta (from motion profile) with
 * the estimated step delta (from encoder or sensorless estimation).
 *
 * Accumulated error beyond threshold triggers step loss detection.
 *
 * This is critical for open-loop stepper applications where
 * position feedback is unavailable (3D printers, CNC, etc.).
 */
int step_loss_update(step_loss_detection_t *sld,
                      int32_t commanded_delta, int32_t estimated_delta)
{
    if (sld == NULL) return -1;

    sld->commanded_steps += commanded_delta;
    sld->estimated_steps += estimated_delta;
    sld->total_steps_commanded += (commanded_delta > 0) ?
        (uint64_t)commanded_delta : 0;
    sld->total_steps_estimated += (estimated_delta > 0) ?
        (uint64_t)estimated_delta : 0;

    double error = (double)(sld->commanded_steps - sld->estimated_steps);
    sld->position_error_steps = error;
    sld->cumulative_position_error += error;

    if (fabs(error) > sld->position_error_threshold) {
        sld->step_loss_detected = 1;
        sld->step_loss_count++;
    }

    /* Error rate: moving average of recent errors */
    sld->error_rate = 0.9 * sld->error_rate + 0.1 * error;

    return sld->step_loss_detected;
}

double step_loss_error_rate(const step_loss_detection_t *sld)
{
    return (sld != NULL) ? sld->error_rate : 0.0;
}

/* ========================================================================
 * L6: Thermal Protection
 * ======================================================================== */

int thermal_protection_init(thermal_protection_t *thermal,
                             double max_temp_c, double ambient_c,
                             double r_cold)
{
    if (thermal == NULL) return -1;
    memset(thermal, 0, sizeof(*thermal));
    thermal->max_allowed_temp_c = max_temp_c;
    thermal->ambient_temp_c = ambient_c;
    thermal->copper_resistance_cold = r_cold;
    thermal->current_reduction_factor = 1.0;
    return 0;
}

/**
 * thermal_protection_update: Update thermal model and apply protection.
 *
 * Thermal model (first-order):
 *   P_loss = I_rms^2 * R(T)
 *   R(T) = R_cold * (1 + alpha * (T - T_ambient))
 *   T_dot = (P_loss - (T - T_ambient) / R_th) / C_th
 *
 * Current reduction (CoolStep equivalent):
 *   When T > T_warning: I_reduced = I_rated * (T_max - T) / (T_max - T_warning)
 *   When T > T_max: shutdown (I = 0)
 *
 * Reference: Trinamic CoolStep Application Note
 *            IEC 60034-1 Thermal Protection
 */
int thermal_protection_update(thermal_protection_t *thermal,
                               double phase_current_rms,
                               double dt_s, double measured_temp_c)
{
    if (thermal == NULL) return -1;

    thermal->winding_temp_measured_c = measured_temp_c;

    /* Estimate resistance at current temperature */
    thermal->copper_resistance_at_temp = thermal->copper_resistance_cold *
        (1.0 + CU_RESISTIVITY_TEMPCO * (measured_temp_c - thermal->ambient_temp_c));

    /* Temperature rise rate (simplified first-order model) */
    double p_loss = phase_current_rms * phase_current_rms *
                    thermal->copper_resistance_at_temp;
    /* Assume thermal resistance ~ 5 K/W and thermal capacitance ~ 100 J/K */
    double r_th = 5.0;
    double c_th = 100.0;
    double t_amb = thermal->ambient_temp_c;
    double t_est = measured_temp_c;

    double t_dot = (p_loss - (t_est - t_amb) / r_th) / c_th;
    thermal->temp_rise_rate_c_per_s = t_dot;

    /* Estimated temperature (first-order integration) */
    thermal->winding_temp_estimated_c = t_est + t_dot * dt_s;

    /* Thermal protection logic */
    double t_warn = thermal->max_allowed_temp_c * 0.85;
    double t_max = thermal->max_allowed_temp_c;

    if (measured_temp_c > t_max) {
        thermal->thermal_shutdown = 1;
        thermal->current_reduction_factor = 0.0;
        thermal->thermal_warning = 1;
    } else if (measured_temp_c > t_warn) {
        thermal->thermal_warning = 1;
        thermal->current_reduction_factor = (t_max - measured_temp_c) /
                                            (t_max - t_warn);
        if (thermal->current_reduction_factor < 0.1)
            thermal->current_reduction_factor = 0.1;
    } else {
        thermal->thermal_warning = 0;
        thermal->thermal_shutdown = 0;
        thermal->current_reduction_factor = 1.0;
    }

    /* Cooldown time estimate */
    if (thermal->thermal_shutdown) {
        double delta_t = measured_temp_c - t_warn;
        thermal->cooldown_time_remaining_s = delta_t / (fabs(t_dot) + 0.01);
    } else {
        thermal->cooldown_time_remaining_s = 0.0;
    }

    return thermal->thermal_shutdown ? 1 : (thermal->thermal_warning ? 2 : 0);
}

double thermal_current_limit(const thermal_protection_t *thermal,
                              double rated_current)
{
    if (thermal == NULL) return rated_current;
    return rated_current * thermal->current_reduction_factor;
}

double thermal_estimate_temp_rise(double i_rms, double r_thermal_cw,
                                   double ambient_c)
{
    /* Steady-state temperature rise: delta_T = I^2 * R * R_th */
    double r_copper = 2.0; /* Typical phase resistance */
    double p_loss = i_rms * i_rms * r_copper;
    return ambient_c + p_loss * r_thermal_cw;
}

/* ========================================================================
 * L8: Comprehensive Diagnostics Summary
 * ======================================================================== */

int stepper_diagnostics_summarize(const stepper_diagnostics_t *diag,
                                   char *summary, size_t summary_len)
{
    if (diag == NULL || summary == NULL || summary_len == 0) return -1;

    snprintf(summary, summary_len,
        "Health: %.0f%% | Stall: %s | Reson: %s | StepLoss: %s | "
        "Thermal: %s | Temp: %.0fC | Eff: %.1f%% | Hours: %u",
        diag->overall_health_pct,
        diag->stall.stall_detected ? "DETECT" : "OK",
        diag->resonance.resonance_warning ? "WARN" : "OK",
        diag->step_loss.step_loss_detected ? "LOSS" : "OK",
        diag->thermal.thermal_shutdown ? "SHUTDOWN" :
            (diag->thermal.thermal_warning ? "WARN" : "OK"),
        diag->thermal.winding_temp_measured_c,
        diag->efficiency_estimate_pct,
        diag->total_operating_hours);

    return 0;
}

void stepper_diagnostics_reset(stepper_diagnostics_t *diag)
{
    if (diag == NULL) return;
    memset(diag, 0, sizeof(*diag));
    diag->overall_health_pct = 100.0;
}

/**
 * stepper_detect_stall_from_current: Detect stall from instantaneous signals.
 *
 * When the load angle exceeds 90 electrical degrees, the motor stalls.
 * This function estimates the load angle from phase currents and back-EMF.
 *
 * Returns 1 if stall is detected (load angle > threshold).
 */
int stepper_detect_stall_from_current(double i_a, double i_b,
                                       double bemf_a, double bemf_b,
                                       double ke, double omega,
                                       double threshold_deg)
{
    if (fabs(omega) < 0.1) return 0;

    double load_angle = stallguard_load_angle_estimate(
        bemf_a, bemf_b, i_a, i_b, ke, omega);

    return (fabs(load_angle) > threshold_deg) ? 1 : 0;
}

/**
 * stepper_compute_efficiency: Motor efficiency estimate.
 *
 * Efficiency = P_mech / P_elec
 *   P_mech = T * omega (mechanical output)
 *   P_elec = V_a*I_a + V_b*I_b (electrical input)
 */
double stepper_compute_efficiency(double mechanical_power, double electrical_power)
{
    if (electrical_power <= 0.0) return 0.0;
    double eff = (mechanical_power / electrical_power) * 100.0;
    if (eff > 100.0) eff = 100.0;
    if (eff < 0.0) eff = 0.0;
    return eff;
}

/**
 * stepper_estimate_remaining_life: Estimate remaining bearing/insulation life.
 *
 * Uses the Arrhenius-based insulation aging model:
 *   Life = Life_rated * 2^((T_rated - T_operating) / 10)
 *
 * Every 10 deg C reduction in operating temperature doubles the
 * insulation life (Montsinger's rule for Class A insulation).
 *
 * For Class B/F insulation, the doubling interval is ~12-15 deg C.
 *
 * Reference: IEEE Std 1-2000, IEC 60034-18-1
 */
int stepper_estimate_remaining_life(uint32_t operating_hours,
                                     double temp_history_c,
                                     double rated_life_hours)
{
    if (rated_life_hours <= 0.0) return -1;

    /* Assume rated life at 130 deg C (Class B) */
    double rated_temp_c = 130.0;
    double doubling_interval = 12.0;

    /* Life acceleration factor */
    double temp_diff = rated_temp_c - temp_history_c;
    double accel_factor = pow(2.0, temp_diff / doubling_interval);

    double effective_hours = (double)operating_hours / accel_factor;
    int remaining = (int)(rated_life_hours - effective_hours);

    if (remaining < 0) remaining = 0;
    return remaining;
}