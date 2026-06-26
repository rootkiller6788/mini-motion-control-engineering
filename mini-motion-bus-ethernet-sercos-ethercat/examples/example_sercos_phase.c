/**
 * @file example_sercos_phase.c
 * @brief L6 Example: SERCOS III drive commissioning through CP0→CP4.
 *
 * Demonstrates the complete SERCOS III initialization sequence:
 * phase transitions, parameter validation, and readiness tracking.
 */

#include "sercos_iii_phase.h"
#include "sercos_iii_frame.h"
#include "fieldbus_common.h"
#include <stdio.h>
#include <string.h>

int main(void)
{
    printf("\n");
    printf("================================================================\n");
    printf("  Example: SERCOS III Drive Commissioning (CP0 → CP4)\n");
    printf("================================================================\n\n");

    /* Initialize phase manager for a 3-axis servo system */
    const uint16_t num_axes = 3;
    sercos_phase_manager_t mgr;
    sercos_phase_mgr_init(&mgr, num_axes);

    printf("  Starting phase: %s\n\n", sercos_phase_name(mgr.global_phase));

    /* =========================================================================
     * CP0: Hardware Detection
     * =========================================================================
     * Master sends MST, each slave registers its presence.
     * After detection, mark each slave as topology-detected.
     */
    printf("  --- CP0: Hardware Detection ---\n");
    phase_transition_result_t res = sercos_phase_upgrade(&mgr);
    printf("  Entering CP0: %s\n", sercos_transition_result_name(res));

    /* Simulate discovering 3 drives */
    for (uint16_t i = 0; i < num_axes; i++) {
        printf("  Detected device %u at address %u\n", i, i);
        sercos_slave_set_ready(&mgr, i, 1);
    }

    /* =========================================================================
     * CP1: Basic Parameters
     * =========================================================================
     * Configure cycle time, MDT/AT lengths.
     */
    printf("\n  --- CP1: Basic Parameters ---\n");
    if (sercos_all_slaves_ready(&mgr)) {
        res = sercos_phase_upgrade(&mgr);
        printf("  Entering CP1: %s\n", sercos_transition_result_name(res));

        /* Set cycle timing */
        mgr.cycle_time_ns = 1000000;  /* 1 ms */

        uint16_t cyclic_lens[] = {40, 40, 40};  /* 40 bytes per axis */
        mgr.mdt_length = sercos_calc_mdt_length(num_axes, cyclic_lens);
        mgr.at_length  = sercos_calc_at_length(num_axes, cyclic_lens);
        printf("  Cycle time: %u us\n", mgr.cycle_time_ns / 1000);
        printf("  MDT length: %u bytes\n", mgr.mdt_length);
        printf("  AT length:  %u bytes\n", mgr.at_length);

        for (uint16_t i = 0; i < num_axes; i++) {
            sercos_slave_set_ready(&mgr, i, 1);
        }
    }

    /* =========================================================================
     * CP2: Protocol Parameters
     * =========================================================================
     * Assign device IDs, enable service channel.
     */
    printf("\n  --- CP2: Protocol Parameters ---\n");
    if (sercos_all_slaves_ready(&mgr)) {
        res = sercos_phase_upgrade(&mgr);
        printf("  Entering CP2: %s\n", sercos_transition_result_name(res));

        for (uint16_t i = 0; i < num_axes; i++) {
            sercos_slave_set_ready(&mgr, i, 1);
        }
    }

    /* =========================================================================
     * CP3: Parameter Configuration (Drive Commissioning)
     * =========================================================================
     * Write all IDN parameters: motor data, limits, tuning gains.
     */
    printf("\n  --- CP3: Parameter Configuration ---\n");
    if (sercos_all_slaves_ready(&mgr)) {
        res = sercos_phase_upgrade(&mgr);
        printf("  Entering CP3: %s\n", sercos_transition_result_name(res));

        /* Configure each axis with safe defaults */
        for (uint16_t i = 0; i < num_axes; i++) {
            sercos_drive_params_t params;
            sercos_params_init_default(&params, 5000, 131072);

            int valid = sercos_params_validate(&params);
            printf("  Axis %u: rated=%u mA, resolution=%u cts/rev, "
                   "pos_limit=±%d, Kp=%u, Tn=%u [%s]\n",
                   i, params.idn_rated_current_mA,
                   params.idn_feedback_resolution,
                   params.idn_pos_limit_pos,
                   params.idn_kp, params.idn_tn,
                   (valid == 0) ? "VALID" : "INVALID");

            sercos_slave_set_ready(&mgr, i, 1);
        }
    }

    /* =========================================================================
     * CP4: Cyclic Operation
     * =========================================================================
     * Normal operation — real-time data exchange active.
     */
    printf("\n  --- CP4: Cyclic Operation ---\n");
    if (sercos_all_slaves_ready(&mgr)) {
        res = sercos_phase_upgrade(&mgr);
        printf("  Entering CP4: %s\n", sercos_transition_result_name(res));

        for (uint16_t i = 0; i < num_axes; i++) {
            sercos_slave_set_ready(&mgr, i, 1);
        }
        /* In CP4, drives are operational and exchanging real-time data */
        printf("  ALL AXES OPERATIONAL — cyclic data exchange active\n");
    }

    /* Dump final status */
    printf("\n  --- Final Phase Status ---\n");
    sercos_phase_status_dump(&mgr);

    printf("\n================================================================\n");
    printf("  Commissioning Complete: %s\n",
           sercos_phase_name(mgr.global_phase));
    printf("================================================================\n\n");

    sercos_phase_mgr_cleanup(&mgr);
    return 0;
}