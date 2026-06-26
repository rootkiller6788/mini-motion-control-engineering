/**
 * @file example_current_control.c
 * @brief Current chopper control demonstration
 * Module: mini-stepper-motor-microstepping
 *
 * Demonstrates PWM current chopping for stepper motor phase control:
 * 1. Set up hysteresis current chopper configuration
 * 2. Simulate current regulation for a sinusoidal current reference
 * 3. Compare different decay modes and their effects on ripple
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "stepper_motor.h"
#include "current_chopper.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== Current Chopper Control Demo ===\n\n");

    /* 1. Motor parameters */
    stepper_motor_params_t motor;
    stepper_motor_params_init_nema17(&motor);

    /* 2. Configure current chopper */
    current_chopper_config_t config;
    memset(&config, 0, sizeof(config));
    config.mode = CHOPPER_MODE_HYSTERESIS;
    config.decay_mode = DECAY_MODE_MIXED;
    config.hysteresis_a = 0.05;
    config.off_time_us = 15.0;
    config.mixed_decay_ratio = 0.3;
    config.supply_voltage_v = 24.0;
    config.sense_resistor_ohm = 0.1;
    config.sense_amplifier_gain = 10;
    config.pwm_frequency_hz = 25000.0;
    config.enable_current_regulation = 1;

    current_chopper_state_t state;
    current_chopper_init(&state, &config);

    printf("Chopper Configuration:\n");
    printf("  Mode: Hysteresis\n");
    printf("  Supply voltage: %.1f V\n", config.supply_voltage_v);
    printf("  Hysteresis band: %.3f A\n", config.hysteresis_a);
    printf("  Off-time: %.1f us\n", config.off_time_us);
    printf("  PWM frequency: %.1f kHz\n", config.pwm_frequency_hz / 1000.0);

    /* 3. Compute current ripple for this configuration */
    double ripple = current_chopper_compute_ripple(
        config.supply_voltage_v,
        motor.phase_inductance_h,
        config.off_time_us,
        1.0);
    printf("\nEstimated current ripple: %.4f A (%.1f%% of rated)\n",
           ripple, ripple / motor.rated_current_a * 100.0);

    /* 4. Compute optimal off-time */
    double opt_toff = current_chopper_compute_optimal_offtime(
        config.supply_voltage_v, motor.phase_inductance_h, 1.0, config.hysteresis_a);
    printf("Optimal off-time: %.1f us\n", opt_toff);

    /* 5. Simulate current regulation over one electrical cycle */
    printf("\nCurrent Regulation Simulation (one elec cycle):\n");
    printf("%6s %10s %10s %10s %10s\n",
           "Angle", "I_ref(A)", "I_meas(A)", "Error(A)", "Bridge");

    double integral = 0.0;
    for (int i = 0; i < 32; i++) {
        double theta = (2.0 * M_PI * i) / 32.0;
        double i_ref = motor.peak_current_a * cos(theta);
        double i_meas = i_ref + ((i % 3) - 1) * ripple; /* Simulated measurement w/ ripple */

        /* Hysteresis control */
        int bridge = current_chopper_hysteresis_control(&state, i_ref, i_meas, 0);

        /* Also compute PID duty for comparison */
        double prev_err = 0.0;
        (void)current_chopper_pid_regulate(i_ref, i_meas,
            0.5, 0.2, 0.01, 0.001, &integral, &prev_err);

        if (i % 8 == 0) {
            printf("%6.0f %10.4f %10.4f %10.4f %10s\n",
                   theta * 180.0 / M_PI, i_ref, i_meas,
                   i_ref - i_meas,
                   bridge == H_BRIDGE_STATE_FORWARD ? "FORWARD" :
                   bridge == H_BRIDGE_STATE_COAST ? "COAST" : "REVERSE");
        }
    }

    /* 6. Mixed decay timing analysis */
    printf("\nMixed Decay Timing Analysis:\n");
    printf("%10s %15s %15s\n", "Error(A)", "Fast(ns)", "Slow(ns)");

    double errors[] = {0.01, 0.05, 0.1, 0.2, 0.5};
    for (int i = 0; i < 5; i++) {
        double fast_ns, slow_ns;
        current_chopper_mixed_decay_timing(errors[i],
            motor.phase_inductance_h, config.supply_voltage_v,
            &fast_ns, &slow_ns);
        printf("%10.3f %15.1f %15.1f\n", errors[i], fast_ns, slow_ns);
    }

    /* 7. Power loss estimate */
    state.measured_current_a = motor.rated_current_a;
    state.measured_current_b = 0.0;
    double p_loss = current_chopper_estimate_power_loss(&state,
        motor.phase_resistance_ohm);
    printf("\nEstimated power loss at rated current: %.2f W\n", p_loss);
    printf("Efficiency estimate: %.1f%%\n",
           (1.0 - p_loss / (config.supply_voltage_v * motor.rated_current_a)) * 100.0);

    printf("\n=== Demo Complete ===\n");
    return 0;
}