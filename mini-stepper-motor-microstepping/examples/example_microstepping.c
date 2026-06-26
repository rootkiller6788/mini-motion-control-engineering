/**
 * @file example_microstepping.c
 * @brief End-to-end microstepping demonstration with NEMA 17 motor
 * Module: mini-stepper-motor-microstepping
 *
 * Demonstrates a complete microstepping sequence:
 * 1. Initialize a NEMA 17 stepper motor model
 * 2. Set up microstepping at 1/16 resolution
 * 3. Generate sine/cosine current waveforms
 * 4. Step through one full electrical cycle
 * 5. Display phase currents and torque at each microstep
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "stepper_motor.h"
#include "microstep_control.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== Stepper Motor Microstepping Demo ===\n\n");

    /* 1. Initialize motor parameters */
    stepper_motor_params_t motor;
    stepper_motor_params_init_nema17(&motor);
    printf("Motor: %s %s, %.1f deg, %d steps/rev\n",
           motor.manufacturer, motor.model_number,
           motor.step_angle_deg, motor.full_steps_per_rev);
    printf("Rated current: %.2f A, Holding torque: %.3f Nm\n",
           motor.rated_current_a, motor.holding_torque_nm);

    /* 2. Initialize microstepping controller at 1/16 */
    microstep_ctrl_t ctrl;
    if (microstep_ctrl_init(&ctrl, 16, motor.peak_current_a) != 0) {
        printf("ERROR: Failed to init microstep controller\n");
        return 1;
    }
    printf("\nMicrostep resolution: 1/%d (64 microsteps per elec cycle)\n",
           ctrl.microstep_resolution);

    /* 3. Initialize motor state */
    stepper_motor_state_t state;
    stepper_motor_state_init(&state, 16, motor.full_steps_per_rev);

    /* 4. Step through one full electrical cycle */
    printf("\nOne Electrical Cycle (360 deg elec):\n");
    printf("%6s %10s %10s %10s %10s %10s\n",
           "Index", "I_A(A)", "I_B(A)", "Angle(deg)", "I_mag(A)", "Torque(mNm)");

    for (int i = 0; i < 64; i++) {
        microstep_ctrl_step(&ctrl, 1);

        /* Compute torque at this position */
        state.phase_a_current_a = ctrl.current_a_target;
        state.phase_b_current_a = ctrl.current_b_target;
        state.rotor_angle_elec_rad = ctrl.electrical_angle_rad;

        double torque = stepper_compute_torque(
            ctrl.current_a_target, ctrl.current_b_target,
            ctrl.electrical_angle_rad, motor.torque_constant_nm_a);

        /* Show every 8th microstep for readability */
        if (i % 8 == 0) {
            printf("%6d %10.4f %10.4f %10.1f %10.4f %10.3f\n",
                   i,
                   ctrl.current_a_target,
                   ctrl.current_b_target,
                   ctrl.electrical_angle_rad * 180.0 / M_PI,
                   sqrt(ctrl.current_a_target * ctrl.current_a_target +
                        ctrl.current_b_target * ctrl.current_b_target),
                   torque * 1000.0);
        }
    }

    /* 5. Show key positions */
    printf("\nFull-Step Positions:\n");
    printf("%8s %12s %12s\n", "Step", "I_A (A)", "I_B (A)");

    for (int step = 0; step < 4; step++) {
        microstep_ctrl_set_position(&ctrl, step * 16);
        printf("%8d %12.4f %12.4f\n", step,
               ctrl.current_a_target, ctrl.current_b_target);
    }

    /* 6. Total microsteps per revolution */
    uint32_t total_steps = stepper_microsteps_per_revolution(
        motor.full_steps_per_rev, 16);
    printf("\nTotal microsteps per revolution at 1/16: %u\n", total_steps);
    printf("Positioning resolution: %.4f deg/microstep\n",
           360.0 / total_steps);

    /* Cleanup */
    if (ctrl.lut) {
        microstep_lut_free(ctrl.lut);
        free(ctrl.lut);
    }

    printf("\n=== Demo Complete ===\n");
    return 0;
}