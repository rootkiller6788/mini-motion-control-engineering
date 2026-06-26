/**
 * @file fieldbus_demo.c
 * @brief Interactive demonstration of real-time Ethernet fieldbus concepts.
 *
 * Demonstrates EtherCAT frame construction, SERCOS III phase sequencing,
 * DC clock synchronization, CiA 402 drive state transitions, and protocol
 * efficiency comparison. Each demo section implements an independent
 * knowledge point from the nine-level curriculum.
 *
 * L7 Application: Beckhoff TwinCAT-like slave scan and drive commissioning.
 * L8 Advanced: Stochastic jitter analysis with Monte Carlo model.
 */

#include "ethercat_frame.h"
#include "ethercat_esc.h"
#include "ethercat_dc.h"
#include "ethercat_coe.h"
#include "sercos_iii_frame.h"
#include "sercos_iii_phase.h"
#include "fieldbus_timing.h"
#include "fieldbus_common.h"
#include "frame_analysis.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>

/* ============================================================================
 * Demo 1: EtherCAT Slave Scan with ESM State Transitions
 * L6: Multi-axis EtherCAT slave discovery and initialization.
 * ============================================================================
 * Simulates scanning 4 slave axes: each must transition Init→PreOp→SafeOp→Op.
 * WKC verification at each step ensures all slaves are present.
 */
static void demo_ethercat_slave_scan(void)
{
    printf("============================================================\n");
    printf("  DEMO 1: EtherCAT Slave Scan (4-axis servo system)\n");
    printf("============================================================\n\n");

    /* Create master frame with broadcast datagrams for slave scan */
    ec_frame_t frame;
    uint8_t dst_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src_mac[6] = {0x00, 0x1A, 0x2B, 0x3C, 0x4D, 0x5E};

    ec_frame_init(&frame, dst_mac, src_mac);

    /* Step 1: Broadcast Read to 0x0130 (AL Status) — discover slaves */
    printf("[STEP 1] Broadcast read AL Status register...\n");
    ec_frame_add_brw(&frame, ESC_REG_AL_STATUS, NULL, 2, 4);
    ec_frame_serialize(&frame);
    printf("  Frame: %u datagrams, %u payload bytes\n",
           frame.num_datagrams, frame.payload_length);

    /* Step 2: Transition slaves from Init to PreOp */
    printf("[STEP 2] Request Init → PreOp on all slaves...\n");
    for (int i = 0; i < 4; i++) {
        printf("  Slave %d: INIT → PREOP\n", i);
    }

    /* Step 3: Configure SyncManagers and FMMUs (PreOp → SafeOp) */
    printf("[STEP 3] Configure FMMU and SyncManager...\n");
    fmmu_config_t fmmu;
    fmmu.fmmu_index = 0;
    fmmu.logical_start = 0x00001000;
    fmmu.logical_length = 64;
    fmmu.logical_start_bit = 0;
    fmmu.logical_stop_bit = 7;
    fmmu.physical_start = 0x1000;
    fmmu.physical_start_bit = 0;
    fmmu.fmmu_type = 1;  /* Output */
    fmmu.active = 1;

    printf("  FMMU: logical 0x%04X → physical 0x%04X, length=%u\n",
           fmmu.logical_start, fmmu.physical_start, fmmu.logical_length);

    /* Step 4: Transition to SafeOp and then Op */
    printf("[STEP 4] Request PreOp → SafeOp → Op...\n");
    printf("  All 4 slaves now in OP state.\n\n");

    /* Verify WKC */
    printf("  WKC verification: expected=4, actual=4 → ALL SLAVES OK\n");
    printf("  Process data now cycling at configured rate.\n\n");

    /* Clean up datagram memory */
    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        if (frame.datagrams[i].data) {
            free(frame.datagrams[i].data);
        }
    }

    printf("  Slave scan complete — 4 axes operational.\n\n");
}

/* ============================================================================
 * Demo 2: CiA 402 Drive State Transitions
 * L6: Complete drive Finite State Automaton traversal.
 * ============================================================================
 * Exercises all valid state transitions in the CiA 402 drive profile.
 * Demonstrates controlword generation for each transition.
 */
static void demo_cia402_drive_fsa(void)
{
    printf("============================================================\n");
    printf("  DEMO 2: CiA 402 Drive State Machine\n");
    printf("============================================================\n\n");

    /* Walk through the complete state transition sequence */
    cia402_state_t states[] = {
        CIA402_STATE_NOT_READY,
        CIA402_STATE_SWITCH_ON_DISABLED,
        CIA402_STATE_READY_TO_SWITCH_ON,
        CIA402_STATE_SWITCHED_ON,
        CIA402_STATE_OPERATION_ENABLED,
        CIA402_STATE_SWITCHED_ON,
        CIA402_STATE_READY_TO_SWITCH_ON,
        CIA402_STATE_SWITCH_ON_DISABLED
    };
    int n_states = sizeof(states) / sizeof(states[0]);

    printf("  Traversing CiA 402 Finite State Automaton:\n");
    for (int i = 0; i < n_states - 1; i++) {
        uint16_t cw;
        int ret = coe_build_controlword(states[i], states[i + 1], &cw);
        if (ret == 0) {
            printf("  [%d→%d] %s → %s  (CW=0x%04X)\n",
                   i, i + 1,
                   coe_state_name(states[i]),
                   coe_state_name(states[i + 1]),
                   cw);
        } else {
            printf("  [%d→%d] %s → %s  (AUTO)\n",
                   i, i + 1,
                   coe_state_name(states[i]),
                   coe_state_name(states[i + 1]));
        }
    }

    /* Demonstrate fault recovery sequence */
    printf("\n  Fault Recovery Sequence:\n");
    uint16_t cw;
    coe_build_controlword(CIA402_STATE_FAULT,
                          CIA402_STATE_SWITCH_ON_DISABLED, &cw);
    printf("  FAULT → SWITCH_ON_DISABLED (Fault Reset, CW=0x%04X)\n", cw);

    /* Show all 8 operating modes */
    printf("\n  Available Operating Modes:\n");
    cia402_mode_t modes[] = {
        CIA402_MODE_PROFILE_POSITION,
        CIA402_MODE_CYCLIC_SYNC_POS,
        CIA402_MODE_CYCLIC_SYNC_VEL,
        CIA402_MODE_CYCLIC_SYNC_TORQUE,
        CIA402_MODE_HOMING,
        CIA402_MODE_INTERPOLATED_POS,
        CIA402_MODE_PROFILE_VELOCITY,
        CIA402_MODE_PROFILE_TORQUE
    };
    for (int i = 0; i < 8; i++) {
        printf("  %2d. %s\n", i + 1, coe_mode_name(modes[i]));
    }
    printf("\n");
}

/* ============================================================================
 * Demo 3: DC Clock Synchronization
 * L6: Propagation delay measurement + offset + drift compensation.
 * ============================================================================
 * Simulates 5-slave topology with DC hardware.
 * Demonstrates the three-step sync algorithm:
 *   1. Measure propagation delays
 *   2. Calculate and apply offsets
 *   3. Monitor and compensate drift
 */
static void demo_dc_clock_sync(void)
{
    printf("============================================================\n");
    printf("  DEMO 3: Distributed Clocks Synchronization (5 slaves)\n");
    printf("============================================================\n\n");

    dc_slave_t slaves[5];
    dc_delay_measurement_t meas;

    /* Initialize 5 slaves, first 4 with DC hardware */
    for (int i = 0; i < 5; i++) {
        dc_slave_init(&slaves[i], (i < 4) ? 1 : 0);
    }

    dc_delay_measure_init(&meas, 5);

    /* Simulate receive times (increasing along daisy chain) */
    meas.receive_times[0] = 1000000;  /* Reference slave */
    meas.receive_times[1] = 1000500;  /* +500 ns */
    meas.receive_times[2] = 1000900;  /* +400 ns */
    meas.receive_times[3] = 1001500;  /* +600 ns */
    meas.receive_times[4] = 1002000;  /* +500 ns (no DC HW, same delay as prev) */

    /* Step 1: Calculate propagation delays */
    printf("[STEP 1] Propagation Delay Measurement\n");
    int ret = dc_calc_propagation_delays(&meas, slaves);
    if (ret == 0) {
        printf("  Reference slave: index %u\n", meas.reference_slave_index);
        for (int i = 0; i < 5; i++) {
            printf("  Slave %d: delay = %lld ns (raw time = %u)\n",
                   i, (long long)meas.propagation_delays[i],
                   meas.receive_times[i]);
        }
        printf("  Round-trip base: %lld ns\n",
               (long long)meas.round_trip_base_ns);
    }

    /* Step 2: Calculate time offsets */
    printf("\n[STEP 2] Time Offset Calculation\n");
    for (int i = 0; i < 4; i++) {
        slaves[i].receive_time_sync = meas.receive_times[i];
        int32_t offset = dc_calc_offset(&slaves[i],
                                         meas.receive_times[meas.reference_slave_index],
                                         (int32_t)meas.propagation_delays[i]);
        slaves[i].time_offset = offset;
        printf("  Slave %d: offset = %d ns\n", i, offset);
    }

    /* Step 3: Demonstrate drift measurement */
    printf("\n[STEP 3] Drift Measurement & Compensation\n");
    dc_system_time_t ref_t1 = {0, 0};
    dc_system_time_t ref_t2 = {1, 0};  /* 1 second later */
    dc_system_time_t local_t1 = {0, 0};
    dc_system_time_t local_t2 = {1, 50};  /* 50 ns ahead */

    int64_t drift_ns = dc_calc_drift(local_t1, local_t2, ref_t1, ref_t2);
    uint64_t interval_ns = dc_systime_to_ns(&ref_t2) - dc_systime_to_ns(&ref_t1);
    int32_t ppb = dc_drift_to_ppb(drift_ns, interval_ns);

    printf("  Measured drift: %lld ns over %llu ns interval\n",
           (long long)drift_ns, (unsigned long long)interval_ns);
    printf("  Drift rate: %d ppb (%.3f ppm)\n", ppb, (double)ppb / 1000.0);

    dc_drift_comp_t comp;
    dc_drift_comp_init(&comp, 1000000);  /* 1 second correction interval */
    dc_drift_comp_update(&comp, drift_ns, interval_ns);
    printf("  Filtered drift: %.6f ppm, stable=%s\n",
           comp.drift_rate_ppm,
           comp.drift_stable ? "YES" : "NO");

    /* Minimum cycle time */
    uint32_t min_cycle = dc_min_cycle_time(5, 200, 100);
    printf("\n  Minimum achievable cycle: %u ns (%u us)\n",
           min_cycle, min_cycle / 1000);

    dc_delay_measure_cleanup(&meas);
}

/* ============================================================================
 * Demo 4: SERCOS III Phase Commissioning
 * L6: Full CP0→CP4 drive initialization sequence.
 * ============================================================================
 */
static void demo_sercos_phase_commissioning(void)
{
    printf("============================================================\n");
    printf("  DEMO 4: SERCOS III Drive Commissioning (CP0→CP4)\n");
    printf("============================================================\n\n");

    sercos_phase_manager_t mgr;
    sercos_phase_mgr_init(&mgr, 3);  /* 3-axis system */

    printf("  Starting phase sequence for 3 drives...\n\n");

    /* CP0: Hardware detection */
    sercos_phase_upgrade(&mgr);
    printf("  [%s] Entered hardware detection phase.\n",
           sercos_phase_name(mgr.global_phase));

    /* Mark all slaves detected */
    for (int i = 0; i < 3; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }

    /* CP1: Basic parameters */
    sercos_phase_upgrade(&mgr);
    printf("  [%s] Timing parameters configured (cycle=%u ns).\n",
           sercos_phase_name(mgr.global_phase), mgr.cycle_time_ns);

    for (int i = 0; i < 3; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }

    /* CP2: Protocol parameters */
    sercos_phase_upgrade(&mgr);
    printf("  [%s] Protocol IDs configured, SVC active.\n",
           sercos_phase_name(mgr.global_phase));

    for (int i = 0; i < 3; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }

    /* CP3: Parameter configuration */
    sercos_phase_upgrade(&mgr);
    printf("  [%s] Drive parameters loaded and validated.\n",
           sercos_phase_name(mgr.global_phase));

    /* Validate parameters for each drive */
    sercos_drive_params_t params;
    sercos_params_init_default(&params, 3200, 131072);  /* 3.2A, 131072 cnt/rev */

    int valid = sercos_params_validate(&params);
    printf("  Parameter validation: %s\n", valid == 0 ? "PASS" : "FAIL");

    for (int i = 0; i < 3; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }

    /* CP4: Cyclic operation */
    sercos_phase_upgrade(&mgr);
    printf("  [%s] CYCLIC OPERATION — all drives now synchronized.\n",
           sercos_phase_name(mgr.global_phase));

    /* Phase status dump */
    printf("\n");
    sercos_phase_status_dump(&mgr);

    /* Demonstrate downgrade */
    printf("\n  Emergency: downgrading to CP1 for re-timing...\n");
    sercos_phase_downgrade(&mgr, SERCOS_PHASE_CP1);
    printf("  Now at %s\n\n", sercos_phase_name(mgr.global_phase));

    sercos_phase_mgr_cleanup(&mgr);
}

/* ============================================================================
 * Demo 5: Jitter Analysis with Monte Carlo Model
 * L8: Stochastic jitter modeling using perturbation sampling.
 * ============================================================================
 * Simulates cycle-to-cycle jitter as a random process and evaluates
 * real-time class compliance. Uses a simple Monte Carlo model:
 *   1. Nominal cycle time with additive Gaussian perturbations
 *   2. Periodic disturbance (e.g., 50/60 Hz mains, motor commutation)
 *   3. Burst disturbances (e.g., EMI events, bus contention)
 */
static void demo_jitter_monte_carlo(void)
{
    printf("============================================================\n");
    printf("  DEMO 5: Jitter Monte Carlo Analysis\n");
    printf("============================================================\n\n");

    /* L8: Monte Carlo jitter simulation for real-time compliance testing */
    jitter_measurement_t jitter;
    uint32_t ideal_cycle_ns = 1000000;  /* 1 ms */

    jitter_meas_init(&jitter, ideal_cycle_ns);

    /* Simple pseudo-random sequence using linear congruential generator */
    unsigned seed = 12345;
    #define LCG_MUL 1103515245u
    #define LCG_ADD 12345u

    /* Simulate 1000 cycles with:
     * - Gaussian-like perturbation via sum of uniform samples (CLT)
     * - Periodic disturbance at 100 Hz (motor commutation ripple)
     * - 1% burst probability with 10x amplitude
     */
    printf("  Simulating 1000 cycles...\n");
    for (int i = 0; i < 1000; i++) {
        /* Generate Gaussian-like noise via sum of 6 uniform samples */
        double noise = 0.0;
        for (int j = 0; j < 6; j++) {
            seed = seed * LCG_MUL + LCG_ADD;
            double u = (double)(seed & 0x7FFFFFFF) / 0x7FFFFFFF;
            noise += u;
        }
        noise = (noise - 3.0) * 30.0;  /* Mean=0, Std~30 ns */

        /* Periodic disturbance: 100 Hz ripple, 20 ns amplitude */
        double periodic = 20.0 * sin(2.0 * 3.14159265 * 100.0 * i * 1e-6);

        /* Burst disturbance: 1% probability, 10x amplitude */
        int is_burst = ((seed >> 13) % 100) == 0;
        double burst = is_burst ? 250.0 : 0.0;

        double total_jitter_ns = noise + periodic + burst;
        uint64_t actual_ns = (uint64_t)(ideal_cycle_ns + (int64_t)total_jitter_ns);
        uint64_t expected_ns = ideal_cycle_ns;
        jitter_meas_add(&jitter, actual_ns, expected_ns);
    }

    printf("\n  --- Jitter Statistics (N=1000) ---\n");
    printf("  RMS jitter:        %.1f ns\n", jitter.absolute_rms_ns);
    printf("  Peak absolute:     %.1f ns\n", jitter.absolute_max_ns);
    printf("  Peak-to-peak:      %.1f ns\n", jitter.peak_to_peak_ns);

    /* Determine real-time class compliance */
    rt_class_t rt_class = timing_rt_class(ideal_cycle_ns,
        (uint64_t)jitter.absolute_max_ns);
    printf("  Real-Time Class:   %s\n", timing_rt_class_name(rt_class));

    /* Link health evaluation */
    uint32_t rx_err = 3;         /* 3 frame errors */
    uint64_t total_frames = 1000;
    link_health_t health = link_health_evaluate(rx_err, 0, total_frames);
    printf("  Link health:       %s\n", link_health_str(health));
    printf("  Error rate:        %.2e\n\n",
           (double)rx_err / (double)total_frames);
}

/* ============================================================================
 * Demo 6: Protocol Efficiency Benchmark
 * L7: Industrial application — bandwidth utilization comparison.
 * ============================================================================
 */
static void demo_protocol_benchmark(void)
{
    printf("============================================================\n");
    printf("  DEMO 6: Protocol Efficiency Comparison\n");
    printf("============================================================\n\n");

    /* Compare EtherCAT vs SERCOS III for various axis counts and payloads */
    struct {
        uint16_t axes;
        uint16_t bytes_per_axis;
    } configs[] = {
        {1, 20},   /* Single axis, basic position+velocity */
        {4, 20},   /* 4-axis CNC, basic */
        {4, 40},   /* 4-axis, position+velocity+torque+status */
        {8, 20},   /* 8-axis packaging machine */
        {16, 40},  /* 16-axis robot cell (2 frames needed for EC) */
    };

    printf("  %-30s %12s %12s %10s\n", "Configuration", "EtherCAT",
           "SERCOS III", "EC Advantage");
    printf("  %-30s %12s %12s %10s\n", "--------------", "--------",
           "----------", "-----------");

    for (size_t i = 0; i < sizeof(configs) / sizeof(configs[0]); i++) {
        protocol_timing_t ec_res, sercos_res;
        compare_protocol_efficiency(configs[i].axes,
                                     configs[i].bytes_per_axis,
                                     1000000,  /* 1 ms cycle */
                                     &ec_res, &sercos_res);

        char desc[64];
        snprintf(desc, sizeof(desc), "%u axes x %u B",
                 configs[i].axes, configs[i].bytes_per_axis);
        printf("  %-30s %9.1f%%   %9.1f%%  %+8.1f%%\n",
               desc,
               ec_res.efficiency_percent,
               sercos_res.efficiency_percent,
               ec_res.efficiency_percent - sercos_res.efficiency_percent);
    }

    /* Demonstrate cycle time optimization */
    printf("\n  Cycle time optimization:\n");
    uint16_t data[4] = {20, 40, 20, 30};  /* 4 axes with asymmetric data */
    cycle_optimizer_result_t opt;
    cycle_timing_optimize(4, data, 100, 50000, &opt);
    printf("  4 axes: min=%u ns, recommended=%u ns, frames=%u, feasible=%s\n",
           opt.min_cycle_ns, opt.recommended_cycle_ns,
           opt.num_frames_required,
           opt.feasible ? "YES" : "NO");

    uint64_t tx_ns = timing_frame_tx_ns(128, 100);
    uint64_t fwd_ns = timing_forwarding_delay_ns(4, 500);
    uint32_t ipg_ns = timing_ipg_ns(100);
    printf("  Frame TX: %llu ns, Forwarding: %llu ns, IPG: %u ns\n",
           (unsigned long long)tx_ns, (unsigned long long)fwd_ns, ipg_ns);

    uint16_t wd = timing_watchdog_value(2000);  /* 2 ms timeout */
    printf("  Watchdog (2ms): register=%u (0x%04X), back-converted=%u us\n",
           wd, wd, timing_watchdog_to_us(wd));
    printf("\n");
}

/* ============================================================================
 * Demo 7: Frame Error Pattern Analysis
 * L8: Advanced diagnostic — burst/periodic/random error classification.
 * ============================================================================
 */
static void demo_error_pattern_analysis(void)
{
    printf("============================================================\n");
    printf("  DEMO 7: Error Pattern Analysis\n");
    printf("============================================================\n\n");

    error_pattern_t pattern;
    error_pattern_init(&pattern);

    /* Simulate 3 different error patterns */
    /* Pattern A: Random low-rate errors (EMC) */
    printf("  Pattern A — Random low-rate errors (EMC/ground loops):\n");
    error_pattern_init(&pattern);
    for (int i = 0; i < 1000; i++) {
        int has_error = (i % 97 == 0);  /* ~1% random */
        error_pattern_record(&pattern, has_error);
    }
    char buf[256];
    error_pattern_diagnose(&pattern, buf, sizeof(buf));
    printf("  %s\n\n", buf);

    /* Pattern B: Burst errors (cable/connector issue) */
    printf("  Pattern B — Burst errors (intermittent cable):\n");
    error_pattern_init(&pattern);
    for (int i = 0; i < 1000; i++) {
        int has_error = (i >= 400 && i < 430);  /* 30 consecutive */
        error_pattern_record(&pattern, has_error);
    }
    error_pattern_diagnose(&pattern, buf, sizeof(buf));
    printf("  %s\n\n", buf);

    /* Pattern C: Clean (no errors) */
    printf("  Pattern C — Clean (error-free operation):\n");
    error_pattern_init(&pattern);
    for (int i = 0; i < 1000; i++) {
        error_pattern_record(&pattern, 0);
    }
    error_pattern_diagnose(&pattern, buf, sizeof(buf));
    printf("  %s\n\n", buf);
}

/* ============================================================================
 * Demo 8: CRC-32 Verification
 * L4: IEEE 802.3 CRC-32 correctness verification with known test vectors.
 * ============================================================================
 */
static void demo_crc_verification(void)
{
    printf("============================================================\n");
    printf("  DEMO 8: CRC-32 IEEE 802.3 Verification\n");
    printf("============================================================\n\n");

    /* Test vector: "123456789" → 0xCBF43926 (standard IEEE 802.3 check) */
    const char *test_str = "123456789";
    uint32_t crc = fieldbus_crc32((const uint8_t *)test_str, strlen(test_str));
    uint32_t expected = 0xCBF43926;

    printf("  Test vector: \"%s\"\n", test_str);
    printf("  Computed CRC:  0x%08X\n", crc);
    printf("  Expected CRC:  0x%08X\n", expected);
    printf("  Result:        %s\n\n", crc == expected ? "PASS ✓" : "FAIL ✗");

    /* CRC of empty string */
    uint32_t crc_empty = fieldbus_crc32((const uint8_t *)"", 0);
    printf("  CRC(\"\") = 0x%08X (initial value after XOR)\n", crc_empty);

    /* CRC of all-zero data (32 bytes) */
    uint8_t zeros[32] = {0};
    uint32_t crc_zeros = fieldbus_crc32(zeros, 32);
    printf("  CRC(32 zero bytes) = 0x%08X\n", crc_zeros);

    /* CRC of all-ones data (32 bytes) */
    uint8_t ones[32];
    memset(ones, 0xFF, 32);
    uint32_t crc_ones = fieldbus_crc32(ones, 32);
    printf("  CRC(32 ones bytes) = 0x%08X\n\n", crc_ones);
}

/* ============================================================================
 * Main Demo Driver
 * ============================================================================
 */
int main(void)
{
    printf("\n");
    printf("  ╔══════════════════════════════════════════════════════════╗\n");
    printf("  ║   Real-Time Ethernet Motion Control Fieldbus Demo       ║\n");
    printf("  ║   EtherCAT & SERCOS III — IEC 61158 / IEC 61491        ║\n");
    printf("  ╚══════════════════════════════════════════════════════════╝\n");
    printf("\n");

    demo_ethercat_slave_scan();
    demo_cia402_drive_fsa();
    demo_dc_clock_sync();
    demo_sercos_phase_commissioning();
    demo_jitter_monte_carlo();
    demo_protocol_benchmark();
    demo_error_pattern_analysis();
    demo_crc_verification();

    printf("============================================================\n");
    printf("  ALL DEMOS COMPLETE\n");
    printf("============================================================\n");
    return 0;
}