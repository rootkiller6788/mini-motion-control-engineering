/**
 * @example example_multi_axis_robot.c
 * @brief Multi-Axis Coordinated Motion — SCARA Robot Pick-and-Place
 *
 * Demonstrates time-coordinated multi-axis motion for a 4-axis SCARA robot
 * executing a pick-and-place cycle. Uses multi-axis time alignment to
 * synchronize all axes.
 *
 * L6 — Canonical Problem: Multi-Axis Coordinated Motion
 * L7 — Industrial Application: SCARA/Delta Robot Pick-and-Place
 *
 * Reference:
 *   Siciliano, B. et al. (2009). Robotics: Modelling, Planning and Control, Ch. 4.
 *   Epson RC+ 7.0 — Robot Controller Manual, Motion Commands.
 */

#include "profile_generator.h"
#include <stdio.h>
#include <math.h>

#define NUM_AXES 4

int main(void) {
    printf("==========================================================\n");
    printf("  Multi-Axis SCARA Robot Pick-and-Place Demo\n");
    printf("==========================================================\n\n");

    /*
     * SCARA robot axes:
     *   Axis 1: Shoulder rotation (J1) — ±135°
     *   Axis 2: Elbow rotation (J2) — ±145°
     *   Axis 3: Z-axis linear (J3) — 0-200 mm
     *   Axis 4: Wrist rotation (J4) — ±360°
     *
     * Pick-and-place cycle:
     *   1. Pick: Z down to 50 mm, J1/J2 rotate to pick position
     *   2. Place: Z up to 150 mm, J1/J2 rotate to place position, Z down
     *
     * All axes must start and finish simultaneously for smooth motion.
     */

    /* Define pick and place positions (in joint space degrees and mm) */
    double pick_positions[NUM_AXES] = {0.0, 0.0, 50.0, 0.0};   /* Home → pick */
    double place_positions[NUM_AXES] = {45.0, -30.0, 150.0, 90.0}; /* Pick → place */

    mp_trap_profile_t profiles[NUM_AXES];
    mp_constraint_set_t axis_limits[NUM_AXES];

    /* Set up axis constraints (different per axis for a real SCARA) */
    for (int i = 0; i < NUM_AXES; i++) {
        mp_constraints_init(&axis_limits[i]);
    }
    /* J1 — Shoulder: large inertia, slower */
    axis_limits[0].velocity_max = 360.0;    /* 360 °/s */
    axis_limits[0].acceleration_max = 1800.0; /* 1800 °/s² */
    /* J2 — Elbow: faster */
    axis_limits[1].velocity_max = 540.0;
    axis_limits[1].acceleration_max = 3600.0;
    /* J3 — Z-axis: linear */
    axis_limits[2].velocity_max = 500.0;    /* 500 mm/s */
    axis_limits[2].acceleration_max = 5000.0;
    /* J4 — Wrist: fastest */
    axis_limits[3].velocity_max = 720.0;
    axis_limits[3].acceleration_max = 7200.0;

    printf("Phase 1: Pick Motion (Home → Pick Position)\n");
    printf("  Axis  Target  v_max   a_max\n");
    for (int i = 0; i < NUM_AXES; i++) {
        mp_trap_init(&profiles[i]);
        mp_trap_set_motion(&profiles[i],
                           0.0, pick_positions[i],  /* Start from home */
                           0.0, 0.0,                /* Rest-to-rest */
                           axis_limits[i].velocity_max,
                           axis_limits[i].acceleration_max,
                           axis_limits[i].acceleration_max);
        mp_trap_compute(&profiles[i]);

        printf("  J%d    %6.1f  %6.1f  %6.1f  (t=%.3f s)\n",
               i+1, pick_positions[i],
               axis_limits[i].velocity_max,
               axis_limits[i].acceleration_max,
               profiles[i].t_total);
    }

    /* Time-align all axes */
    double aligned_time;
    mp_result_code_t ret = mp_multi_axis_time_align_trap(profiles, NUM_AXES, &aligned_time);
    if (ret != MP_OK) {
        printf("ERROR: Time alignment failed!\n");
        return 1;
    }

    printf("\n  After time alignment (common time = %.4f s):\n", aligned_time);
    for (int i = 0; i < NUM_AXES; i++) {
        printf("  J%d: t=%.4f, v=%.1f, a=%.1f\n",
               i+1, profiles[i].t_total, profiles[i].velocity_max,
               profiles[i].acceleration);
    }

    /* Execute coordinated motion */
    mp_profile_generator_t axis_gens[NUM_AXES];
    mp_multi_axis_generator_t mg;
    mp_multi_axis_init(&mg, axis_gens, NUM_AXES);
    mp_multi_axis_load_trap(&mg, profiles);

    mp_trajectory_point_t outputs[NUM_AXES];

    printf("\nPick Motion Execution (sample points):\n");
    printf("  Time[s]  J1_pos  J2_pos  J3_pos  J4_pos\n");

    int n_samples = 15;
    double dt_sample = aligned_time / n_samples;
    double sim_time = 0.0;

    for (int s = 0; s <= n_samples; s++) {
        mp_multi_axis_update(&mg, dt_sample, outputs);

        if (s <= 10 || s == n_samples) {
            printf("  %7.4f  %6.1f  %6.1f  %6.1f  %6.1f\n",
                   sim_time, outputs[0].position, outputs[1].position,
                   outputs[2].position, outputs[3].position);
        }
        sim_time += dt_sample;
    }

    printf("\n==========================================================\n");
    printf("  Multi-Axis Demo Complete\n");
    printf("==========================================================\n");

    return 0;
}
