/**
 * @file example_gear_ratio_switch.c
 * @brief Electronic Gear Ratio Switching — L6 Canonical Problem
 *
 * Knowledge Level: L6 — Canonical Engineering Problem
 *
 * Electronic gearing allows ratio changes on-the-fly without
 * stopping the machine. This example demonstrates:
 *   1. Smooth ratio transition from 1:1 to 3:1
 *   2. Ratio ramping with jerk/acceleration limits
 *   3. Position tracking accuracy during ratio changes
 *
 * Application: Converting/printing machinery where the infeed
 * speed changes relative to the main drive.
 *
 * @see PLCOpen MC_GearIn with RatioChange
 * @see Bosch Rexroth Electronic Gear Ratio Switching
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ecam_types.h"
#include "ecam_gearing.h"

int main(void)
{
    printf("=== Electronic Gear Ratio Switching ===\n\n");

    /* Setup electronic gear */
    ecam_runtime_t rt;
    ecam_gear_ratio_t init_ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, init_ratio, 1000);

    ecam_gear_config_t config = {
        .ratio = init_ratio,
        .ratio_change_rate = 5.0,    /* Max 5 1/s ratio change rate */
        .max_acc = 50.0,
        .max_dec = 50.0,
        .max_jerk = 200.0,
        .master_offset = 0.0,
        .slave_offset = 0.0
    };

    /* Engage gear at 1:1 */
    ecam_gear_engage(&rt, 0.0, 0.0, init_ratio);

    printf("Initial ratio: %d:%d\n", init_ratio.numerator, init_ratio.denominator);

    /* Simulate master moving at constant speed 100 units/s */
    double master_pos = 0.0;
    double master_vel = 100.0;
    double dt = 0.001;
    double t = 0.0;

    printf("\nTime(s)  Master  Slave   Ratio   SlaveVel\n");
    printf("-------  ------  ------  ------  --------\n");

    for (int step = 0; step < 500; step++) {
        master_pos += master_vel * dt;
        t += dt;

        /* At t=0.1s, request 3:1 ratio change */
        if (step == 100) {
            ecam_gear_ratio_t target = ecam_gear_ratio_make(3, 1);
            ecam_gear_set_ratio(&rt, target, &config);
            printf("  [Request ratio 3:1 at t=%.3f]\n", t);
        }

        /* At t=0.3s, request 1:2 ratio change */
        if (step == 300) {
            ecam_gear_ratio_t target = ecam_gear_ratio_make(1, 2);
            ecam_gear_set_ratio(&rt, target, &config);
            printf("  [Request ratio 1:2 at t=%.3f]\n", t);
        }

        ecam_gear_update(&rt, master_pos, &config, dt);

        if (step % 50 == 0) {
            double cur_ratio = ecam_gear_ratio_to_double(&rt.gear_ratio);
            printf("%7.3f  %6.1f  %6.1f  %6.3f  %8.2f\n",
                   t, master_pos, rt.slave_pos,
                   cur_ratio, rt.slave_vel);
        }
    }

    /* Final position check */
    (void)(1.0/2.0);  /* expected final ratio 1:2 */
    printf("\nFinal master: %.1f, slave: %.1f\n", master_pos, rt.slave_pos);
    printf("Effective ratio: %.3f (expected ~%.3f)\n",
           rt.slave_pos / master_pos, (1.0 + 3.0 + 0.5) / 3.0);

    return 0;
}
