/**
 * @file example_dc_sync.c
 * @brief L5 Example: Distributed Clocks synchronization algorithm.
 *
 * Demonstrates the DC propagation delay measurement and offset
 * compensation algorithm with a 4-slave EtherCAT network.
 */

#include "ethercat_dc.h"
#include "fieldbus_timing.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

int main(void)
{
    printf("\n");
    printf("================================================================\n");
    printf("  Example: Distributed Clocks Synchronization\n");
    printf("================================================================\n\n");

    const uint8_t N = 5;
    dc_slave_t dc_slaves[N];
    dc_delay_measurement_t meas;

    /* Initialize all slaves as DC-capable */
    for (uint8_t i = 0; i < N; i++) {
        dc_slave_init(&dc_slaves[i], 1);
        printf("  Slave %u: DC supported, free-running\n", i);
    }

    printf("\n  --- Step 1: Set Initial System Time ---\n");
    dc_system_time_t base_time = { .seconds = 1000, .nanoseconds = 0 };
    for (uint8_t i = 0; i < N; i++) {
        dc_set_system_time(&dc_slaves[i], base_time);
    }
    printf("  All slaves set to %u s + %u ns\n",
           base_time.seconds, base_time.nanoseconds);

    /* =========================================================================
     * Step 2: Measure Propagation Delays
     * Simulate timestamps from broadcast write to 0x0900.
     * Each slave latches its local time when the frame arrives.
     * Slave 0 is the reference clock.
     */
    printf("\n  --- Step 2: Propagation Delay Measurement ---\n");

    dc_delay_measure_init(&meas, N);

    /* Simulated receive timestamps (ns) for each slave */
    /* Frame propagation: master→slave0(100ns)→slave1(600ns)→slave2(1150ns)
       →slave3(1750ns)→slave4(2400ns) */
    meas.receive_times[0] = 100;
    meas.receive_times[1] = 600;
    meas.receive_times[2] = 1150;
    meas.receive_times[3] = 1750;
    meas.receive_times[4] = 2400;

    for (uint8_t i = 0; i < N; i++) {
        dc_slaves[i].receive_time_sync = meas.receive_times[i];
        printf("  Slave %u: receive_time = %u ns\n",
               i, meas.receive_times[i]);
    }

    /* Calculate delays */
    int rc = dc_calc_propagation_delays(&meas, dc_slaves);
    if (rc == 0) {
        printf("\n  Reference clock: slave %u\n", meas.reference_slave_index);
        for (uint8_t i = 0; i < N; i++) {
            printf("  Slave %u: propagation_delay = %lld ns\n",
                   i, (long long)meas.propagation_delays[i]);
        }
    }

    /* =========================================================================
     * Step 3: Compute Time Offset for Each Slave
     */
    printf("\n  --- Step 3: Time Offset Computation ---\n");

    uint32_t ref_receive = dc_slaves[meas.reference_slave_index].receive_time_sync;

    for (uint8_t i = 0; i < N; i++) {
        int32_t offset = dc_calc_offset(&dc_slaves[i], ref_receive,
                                        (int32_t)meas.propagation_delays[i]);
        dc_slaves[i].time_offset = offset;
        printf("  Slave %u: time_offset = %d ns\n", i, offset);
    }

    /* =========================================================================
     * Step 4: Drift Compensation
     * After 1 second of operation, measure drift.
     */
    printf("\n  --- Step 4: Drift Measurement (after 1 second) ---\n");

    dc_drift_comp_t comp;
    dc_drift_comp_init(&comp, 1000000);  /* 1s correction interval */

    /* Simulate 1-second drift measurement */
    dc_system_time_t ref_t1  = {1000, 0};
    dc_system_time_t ref_t2  = {1001, 0};
    dc_system_time_t local_t1 = {1000, 0};
    dc_system_time_t local_t2 = {1001, 50};  /* 50 ns ahead after 1s */

    int64_t drift = dc_calc_drift(local_t1, local_t2, ref_t1, ref_t2);
    printf("  Measured drift: %lld ns over 1 second\n", (long long)drift);

    int32_t ppb = dc_drift_to_ppb(drift, 1000000000ULL);
    printf("  Drift rate: %d ppb (%.3f ppm)\n", ppb, (double)ppb / 1000.0);

    dc_drift_comp_update(&comp, drift, 1000000000ULL);
    printf("  Filtered drift: %.3f ppm\n", comp.drift_rate_ppm);
    printf("  Drift stable: %s\n", comp.drift_stable ? "YES" : "NO");

    /* =========================================================================
     * Step 5: System Performance Summary
     */
    printf("\n  --- Performance Summary ---\n");

    uint32_t min_cycle = dc_min_cycle_time(N, 200, 100);
    printf("  Min cycle time for %u slaves, 200B data: %u ns (%.1f us)\n",
           N, min_cycle, (double)min_cycle / 1000.0);

    /* Link health evaluation */
    printf("  Round-trip base: %lld ns\n", (long long)meas.round_trip_base_ns);
    printf("  Sync accuracy target: < 100 ns\n");

    printf("\n================================================================\n");
    printf("  DC Synchronization Complete\n");
    printf("================================================================\n\n");

    dc_delay_measure_cleanup(&meas);
    return 0;
}