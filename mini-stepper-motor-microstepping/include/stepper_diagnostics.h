/**
 * @file stepper_diagnostics.h
 * @brief Stepper Motor Diagnostics - Stall Detection, Resonance, Thermal
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L5 Algorithms, L6 Canonical Problems, L8 Advanced Topics
 *
 * Key diagnostic techniques:
 *   1. StallGuard (Trinamic): Sensorless load measurement via back-EMF
 *   2. Resonance detection via FFT of phase current
 *   3. Thermal modeling and overload protection
 *   4. Step loss detection via position error estimation
 *
 * Stall Detection Principle:
 *   At constant velocity, motor load changes the phase angle between
 *   current and back-EMF. Higher load increases the load angle.
 *   Beyond 90 deg electrical, the motor stalls.
 *
 *   StallGuard value = f(back-EMF at zero-crossing of current)
 *   Low SG value = high load = approaching stall
 *
 * Reference: Trinamic StallGuard2 Application Note
 *            Derammelaere et al., IEEE TIE (2014) - Load angle estimation
 * Curriculum: MIT 2.171, Berkeley ME233, Georgia Tech AE 6530, RWTH Aachen
 */

#ifndef STEPPER_DIAGNOSTICS_H
#define STEPPER_DIAGNOSTICS_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * L5: Stall Detection
 * ======================================================================== */

#define STALLGUARD_MIN_VALUE     0
#define STALLGUARD_MAX_VALUE     1023
#define STALLGUARD_STALL_THRESH  100

typedef struct {
    int       stallguard_value;
    double    load_angle_deg;
    double    back_emf_amplitude_v;
    double    current_amplitude_a;
    double    mechanical_load_pct;
    int       stall_detected;
    int       stall_warning;
    double    stall_margin_pct;
    uint32_t  consecutive_stall_count;
    double    filtered_stallguard_value;
    double    stall_history[16];
    uint8_t   history_index;
} stall_detection_state_t;

/* ========================================================================
 * L6: Resonance Detection
 * ======================================================================== */

#define RESONANCE_FFT_SIZE      256
#define RESONANCE_MAX_HARMONICS 8

typedef struct {
    double   fundamental_freq_hz;
    double   harmonic_freqs[RESONANCE_MAX_HARMONICS];
    double   harmonic_magnitudes[RESONANCE_MAX_HARMONICS];
    uint8_t  num_harmonics_detected;
    double   resonance_factor;
    int      resonance_warning;
    double   phase_current_buffer[RESONANCE_FFT_SIZE];
    uint16_t buffer_index;
    int      buffer_full;
    double   last_fft_timestamp_s;
} resonance_detection_t;

/* ========================================================================
 * L6: Step Loss Detection
 * ======================================================================== */

typedef struct {
    int32_t  commanded_steps;
    int32_t  estimated_steps;
    int32_t  step_loss_count;
    double   position_error_steps;
    double   position_error_threshold;
    int      step_loss_detected;
    double   cumulative_position_error;
    double   error_rate;
    uint64_t total_steps_commanded;
    uint64_t total_steps_estimated;
} step_loss_detection_t;

/* ========================================================================
 * L6: Thermal Protection
 * ======================================================================== */

typedef struct {
    double   winding_temp_estimated_c;
    double   winding_temp_measured_c;
    double   ambient_temp_c;
    double   max_allowed_temp_c;
    double   current_reduction_factor;
    int      thermal_warning;
    int      thermal_shutdown;
    double   temp_rise_rate_c_per_s;
    double   cooldown_time_remaining_s;
    double   copper_resistance_at_temp;
    double   copper_resistance_cold;
} thermal_protection_t;

/* ========================================================================
 * L8: Advanced Diagnostics State
 * ======================================================================== */

typedef struct {
    stall_detection_state_t  stall;
    resonance_detection_t    resonance;
    step_loss_detection_t    step_loss;
    thermal_protection_t     thermal;
    double                   overall_health_pct;
    double                   efficiency_estimate_pct;
    double                   remaining_life_estimate_hours;
    uint32_t                 total_operating_hours;
    uint32_t                 fault_count;
    uint64_t                 total_revolutions;
} stepper_diagnostics_t;

/* ========================================================================
 * Diagnostics API
 * ======================================================================== */

int stallguard_compute(double bemf_amplitude, double current_amplitude,
                        double velocity_rads, stall_detection_state_t *state);

int stallguard_is_stall(const stall_detection_state_t *state);

double stallguard_load_angle_estimate(double bemf_a, double bemf_b,
                                       double i_a, double i_b,
                                       double ke, double velocity);

double stallguard_compute_stall_margin(const stall_detection_state_t *state);

int stallguard_filter_update(stall_detection_state_t *state, int raw_value);

int resonance_detect_init(resonance_detection_t *res);

int resonance_detect_update(resonance_detection_t *res,
                             double phase_current_a, double phase_current_b,
                             double dt_s);

double resonance_estimate_frequency(const double *buffer, uint16_t size,
                                     double sample_rate_hz);

int resonance_is_resonant(const resonance_detection_t *res);

double resonance_damping_recommendation(const resonance_detection_t *res);

int step_loss_init(step_loss_detection_t *sld, double threshold_steps);

int step_loss_update(step_loss_detection_t *sld,
                      int32_t commanded_delta, int32_t estimated_delta);

double step_loss_error_rate(const step_loss_detection_t *sld);

int thermal_protection_init(thermal_protection_t *thermal,
                             double max_temp_c, double ambient_c,
                             double r_cold);

int thermal_protection_update(thermal_protection_t *thermal,
                               double phase_current_rms,
                               double dt_s, double measured_temp_c);

double thermal_current_limit(const thermal_protection_t *thermal,
                              double rated_current);

double thermal_estimate_temp_rise(double i_rms, double r_thermal_cw,
                                   double ambient_c);

int stepper_diagnostics_summarize(const stepper_diagnostics_t *diag,
                                   char *summary, size_t summary_len);

void stepper_diagnostics_reset(stepper_diagnostics_t *diag);

int stepper_detect_stall_from_current(double i_a, double i_b,
                                       double bemf_a, double bemf_b,
                                       double ke, double omega,
                                       double threshold_deg);

double stepper_compute_efficiency(double mechanical_power, double electrical_power);

int stepper_estimate_remaining_life(uint32_t operating_hours,
                                     double temp_history_c,
                                     double rated_life_hours);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_DIAGNOSTICS_H */