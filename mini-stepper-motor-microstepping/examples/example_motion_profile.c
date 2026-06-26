/**
 * @file example_motion_profile.c
 * @brief Motion profile planning and execution demo
 * Module: mini-stepper-motor-microstepping
 *
 * Demonstrates trajectory planning for stepper motor positioning:
 * 1. Trapezoidal velocity profile for a point-to-point move
 * 2. S-curve profile for jerk-limited smooth motion
 * 3. Profile evaluation at control loop rate
 * 4. Comparison of both profile types
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "stepper_motor.h"
#include "motion_profile.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== Motion Profile Planning Demo ===\n\n");

    /* 1. Motor parameters */
    stepper_motor_params_t motor;
    stepper_motor_params_init_nema17(&motor);

    /* 2. Define motion constraints for a 180-degree rotation */
    motion_constraints_t constraints;
    memset(&constraints, 0, sizeof(constraints));
    constraints.max_velocity = 10.0 * M_PI;     /* ~300 RPM */
    constraints.max_acceleration = 50.0 * M_PI;  /* rad/s^2 */
    constraints.max_deceleration = 50.0 * M_PI;
    constraints.max_jerk = 500.0 * M_PI;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = M_PI;  /* 180 degrees */
    constraints.use_jerk_limit = 0;

    printf("Motion Constraints:\n");
    printf("  Max velocity: %.1f rad/s (%.0f RPM)\n",
           constraints.max_velocity, constraints.max_velocity * 60.0 / (2.0 * M_PI));
    printf("  Max acceleration: %.1f rad/s^2\n", constraints.max_acceleration);
    printf("  Target position: %.1f rad (%.0f deg)\n",
           constraints.target_position, constraints.target_position * 180.0 / M_PI);

    /* 3. Plan trapezoidal profile */
    motion_profile_state_t trap_profile;
    if (motion_profile_plan_trapezoidal(&trap_profile, &constraints) != 0) {
        printf("ERROR: Trapezoidal plan failed\n");
        return 1;
    }

    trapezoidal_params_t *t = &trap_profile.params.trap;
    printf("\n--- Trapezoidal Profile ---\n");
    printf("  Accel time: %.4f s, distance: %.4f rad\n",
           t->accel_time, t->accel_distance);
    printf("  Cruise time: %.4f s, distance: %.4f rad\n",
           t->const_vel_time, t->const_vel_distance);
    printf("  Decel time: %.4f s, distance: %.4f rad\n",
           t->decel_time, t->decel_distance);
    printf("  Total time: %.4f s, total distance: %.4f rad\n",
           t->total_time, t->total_distance);
    printf("  Peak velocity: %.2f rad/s\n", t->peak_velocity);

    /* 4. Simulate profile execution */
    printf("\n  Time(s) | Position(rad) | Velocity(rad/s) | Accel(rad/s2) | Phase\n");
    printf("  --------|---------------|-----------------|---------------|------\n");

    motion_profile_reset(&trap_profile, &constraints);
    motion_profile_plan_trapezoidal(&trap_profile, &constraints);

    double dt = t->total_time / 20.0;
    for (int i = 0; i <= 20; i++) {
        double pos, vel, acc;
        motion_profile_evaluate(&trap_profile, dt, &pos, &vel, &acc);

        const char *phase_str;
        switch (trap_profile.phase) {
        case PROFILE_PHASE_ACCEL: phase_str = "ACCEL"; break;
        case PROFILE_PHASE_CONST_VEL: phase_str = "CRUISE"; break;
        case PROFILE_PHASE_DECEL: phase_str = "DECEL"; break;
        case PROFILE_PHASE_COMPLETE: phase_str = "DONE"; break;
        default: phase_str = "IDLE"; break;
        }

        printf("  %7.4f | %13.4f | %15.3f | %13.3f | %s\n",
               i * dt, pos, vel, acc, phase_str);

        if (trap_profile.profile_complete) break;
    }

    /* 5. Plan S-curve profile */
    constraints.use_jerk_limit = 1;
    motion_profile_state_t scurve_profile;

    if (motion_profile_plan_scurve(&scurve_profile, &constraints) == 0) {
        scurve_params_t *s = &scurve_profile.params.scurve;

        printf("\n--- S-Curve Profile ---\n");
        printf("  7-segment S-curve with jerk limit: %.1f rad/s^3\n",
               constraints.max_jerk);
        printf("  Total time: %.4f s\n", s->total_time);
        printf("  Peak velocity: %.2f rad/s\n", s->peak_velocity);
        printf("  Peak acceleration: %.1f rad/s^2\n", s->peak_acceleration);
    } else {
        printf("\nS-Curve plan: requires higher jerk limit for this distance\n");
    }

    /* 6. Minimum time estimate */
    double t_min = motion_profile_compute_min_time(M_PI, &constraints);
    printf("\nTheoretical minimum time for %.1f rad: %.4f s\n", M_PI, t_min);

    printf("\n=== Demo Complete ===\n");
    return 0;
}