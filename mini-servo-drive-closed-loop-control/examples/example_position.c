/**
 * @file example_position.c
 * @brief Point-to-point positioning with cascaded servo control
 *
 * Demonstrates a complete servo axis performing a profile position move:
 *   - CiA 402 state machine enabling sequence
 *   - Trapezoidal motion profile generation
 *   - Triple cascaded loop execution (position, velocity, current)
 *   - Following error monitoring
 *
 * This example simulates a 750W SPMSM servo motor (Siemens 1FK7-class)
 * performing a 1000-unit move at 500 units/s with 5000 units/s^2 accel.
 */

#include <stdio.h>
#include <math.h>
#include "../include/servo_core.h"
#include "../include/servo_control.h"
#include "../include/servo_foc.h"
#include "../include/servo_filter.h"
#include "../include/servo_drive.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== Point-to-Point Positioning Example ===\n\n");

    /* ---- 1. Initialize servo axis ---- */
    servo_axis_t axis;
    servo_axis_init(&axis, SERVO_MOTOR_PMSM_SPM, SERVO_FB_INCREMENTAL,
                    0.0000625, 0.00025, 0.001);

    printf("Motor: 750W SPMSM, 4 pole pairs\n");
    printf("Inertia: %.4f kg.cm2, Kt: %.3f Nm/A\n",
           axis.config.motor.rotor_inertia_kgcm2,
           axis.config.motor.torque_constant_kt_nm_a);

    /* ---- 2. CiA 402 enable sequence ---- */
    printf("\n--- CiA 402 Enable Sequence ---\n");
    uint16_t cw;

    cw = SERVO_CW_SWITCH_ON;
    servo_state_transition(&axis.config, cw);
    printf("  -> %s\n", servo_state_name(axis.config.state));

    cw = SERVO_CW_SWITCH_ON | SERVO_CW_ENABLE_VOLTAGE | SERVO_CW_QUICK_STOP;
    servo_state_transition(&axis.config, cw);
    printf("  -> %s\n", servo_state_name(axis.config.state));

    cw = SERVO_CW_SWITCH_ON | SERVO_CW_ENABLE_VOLTAGE |
         SERVO_CW_QUICK_STOP | SERVO_CW_ENABLE_OPERATION;
    servo_state_transition(&axis.config, cw);
    printf("  -> %s\n", servo_state_name(axis.config.state));

    /* ---- 3. Configure control loops ---- */
    cascaded_control_set_bandwidths(&axis.control, 1000.0, 200.0, 50.0);
    printf("\nBandwidths: Current=1000Hz, Velocity=200Hz, Position=50Hz\n");

    /* ---- 4. Execute position move ---- */
    double target_pos = 1000.0;
    double profile_vel = 500.0;
    double accel = 5000.0;

    printf("\n--- Motion: pos=0 to pos=%.0f ---\n", target_pos);
    printf("    Velocity: %.0f units/s, Accel: %.0f units/s^2\n",
           profile_vel, accel);

    profile_start_pos(&axis.motion.profile, 0.0, target_pos,
                      profile_vel, accel, accel, 0.0);

    /* Simulated feedback (ideal: feedback = reference for demo) */
    double pos_fb = 0.0;
    double sim_dt = 0.001; /* Position loop rate = 1 kHz */
    int steps = 0;
    double max_following_error = 0.0;

    printf("\n%8s %12s %12s %12s %12s\n",
           "Step", "Pos Ref", "Pos FB", "Vel Cmd", "Foll Err");

    while (axis.motion.profile.profile_active && steps < 5000) {
        /* Generate profile reference */
        double pos_ref = profile_step(&axis.motion.profile, sim_dt);

        /* Simulated plant (simplified: position tracks with 1st-order lag) */
        pos_fb = pos_fb + 0.95 * (pos_ref - pos_fb);

        /* Execute control cycle */
        double vel_cmd = position_loop_step(&axis.control.pos,
                                            pos_ref, pos_fb,
                                            axis.motion.profile.current_velocity);
        double foll_err = pos_ref - pos_fb;
        if (fabs(foll_err) > max_following_error)
            max_following_error = fabs(foll_err);

        if (steps % 200 == 0) {
            printf("%8d %12.1f %12.1f %12.1f %12.3f\n",
                   steps, pos_ref, pos_fb, vel_cmd, foll_err);
        }
        steps++;
    }

    printf("\n--- Move Complete ---\n");
    printf("Total steps: %d (%.3f s elapsed)\n", steps, steps * sim_dt);
    printf("Final position: %.3f (target: %.1f)\n", pos_fb, target_pos);
    printf("Max following error: %.3f units\n", max_following_error);
    printf("State: %s\n", servo_state_name(axis.config.state));

    return 0;
}
