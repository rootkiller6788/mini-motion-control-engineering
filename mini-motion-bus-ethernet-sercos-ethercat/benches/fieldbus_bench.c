/**
 * @file fieldbus_bench.c
 * @brief Performance benchmarks for real-time Ethernet fieldbus operations.
 *
 * Measures throughput and latency of key operations:
 *   - Frame serialization/parsing throughput (Mbps)
 *   - CRC-32 computation speed (GB/s)
 *   - DC propagation delay calculation for large topologies
 *   - Jitter statistics update latency
 *   - State machine decode throughput
 *
 * Each benchmark measures real wall-clock time and reports results.
 * L8: Advanced performance modeling for time-varying load conditions.
 */

#include "ethercat_frame.h"
#include "ethercat_dc.h"
#include "ethercat_coe.h"
#include "ethercat_esc.h"
#include "sercos_iii_frame.h"
#include "sercos_iii_phase.h"
#include "fieldbus_timing.h"
#include "fieldbus_common.h"
#include "frame_analysis.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

/* Simple high-resolution timer using clock() */
static double get_time_sec(void)
{
    return (double)clock() / (double)CLOCKS_PER_SEC;
}

/* ============================================================================
 * Bench 1: Frame Serialization Throughput
 * ============================================================================
 * Measures how many EtherCAT frames can be serialized per second.
 * Target: >1M frames/second for a 4-axis configuration.
 */
static void bench_frame_serialize(void)
{
    printf("--- Bench 1: Frame Serialization Throughput ---\n");

    ec_frame_t frame;
    uint8_t dst[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src[6] = {0x00, 0x1A, 0x2B, 0x3C, 0x4D, 0x5E};
    uint8_t data[20] = {0};  /* 20 bytes per axis */

    ec_frame_init(&frame, dst, src);
    ec_frame_add_datagram(&frame, EC_CMD_LRD, 0x1000, data, 20, 0x3000);
    ec_frame_add_datagram(&frame, EC_CMD_LRD, 0x2000, data, 20, 0x3000);
    ec_frame_add_datagram(&frame, EC_CMD_LWR, 0x3000, data, 20, 0x3000);
    ec_frame_add_datagram(&frame, EC_CMD_LWR, 0x4000, data, 20, 0x3000);

    int iterations = 100000;
    double start = get_time_sec();
    for (int i = 0; i < iterations; i++) {
        ec_frame_serialize(&frame);
    }
    double elapsed = get_time_sec() - start;

    double fps = (double)iterations / elapsed;
    double mbps = (fps * (double)frame.payload_length * 8.0) / 1e6;

    printf("  Iterations: %d\n", iterations);
    printf("  Total time: %.3f s\n", elapsed);
    printf("  Frames/sec: %.0f\n", fps);
    printf("  Throughput: %.1f Mbps\n", mbps);
    printf("  Per-frame:  %.1f us\n", (elapsed / iterations) * 1e6);

    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        free(frame.datagrams[i].data);
    }
    printf("\n");
}

/* ============================================================================
 * Bench 2: Frame Parse Throughput
 * ============================================================================
 * Measures parsing speed — the inverse of serialization.
 * Each parsed frame allocates memory for datagram data.
 */
static void bench_frame_parse(void)
{
    printf("--- Bench 2: Frame Parse Throughput ---\n");

    /* Build a reference frame with known content */
    ec_frame_t ref;
    uint8_t dst[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src[6] = {0x00, 0x1A, 0x2B, 0x3C, 0x4D, 0x5E};
    uint8_t data[20] = {0x11, 0x22, 0x33, 0x44};

    ec_frame_init(&ref, dst, src);
    ec_frame_add_brw(&ref, 0x0130, data, 4, 4);
    ec_frame_add_lrd(&ref, 0x1000, 8, 4);
    ec_frame_serialize(&ref);

    /* Parse repeatedly */
    int iterations = 50000;
    double start = get_time_sec();
    for (int i = 0; i < iterations; i++) {
        ec_frame_t parsed;
        ec_frame_parse(ref.raw_payload, ref.payload_length, &parsed);
        /* Free allocated datagram data */
        for (uint8_t j = 0; j < parsed.num_datagrams; j++) {
            free(parsed.datagrams[j].data);
        }
    }
    double elapsed = get_time_sec() - start;

    printf("  Iterations: %d\n", iterations);
    printf("  Total time: %.3f s\n", elapsed);
    printf("  Parses/sec: %.0f\n", (double)iterations / elapsed);
    printf("  Per-parse:  %.1f us\n", (elapsed / iterations) * 1e6);

    for (uint8_t i = 0; i < ref.num_datagrams; i++) {
        free(ref.datagrams[i].data);
    }
    printf("\n");
}

/* ============================================================================
 * Bench 3: CRC-32 Throughput
 * ============================================================================
 * Measures CRC computation speed on various data sizes.
 * CRC-32 is used in every frame for FCS verification.
 */
static void bench_crc32(void)
{
    printf("--- Bench 3: CRC-32 Computation Throughput ---\n");

    size_t sizes[] = {64, 256, 1024, 1518};  /* Bytes */
    for (int s = 0; s < 4; s++) {
        uint8_t *buf = (uint8_t *)malloc(sizes[s]);
        memset(buf, 0xA5, sizes[s]);

        int iterations = 100000;
        double start = get_time_sec();
        for (int i = 0; i < iterations; i++) {
            fieldbus_crc32(buf, sizes[s]);
        }
        double elapsed = get_time_sec() - start;

        double gbps = ((double)iterations * (double)sizes[s] * 8.0) / (elapsed * 1e9);
        printf("  %4zu bytes: %.3f s, %.2f GB/s\n", sizes[s], elapsed, gbps);
        free(buf);
    }
    printf("\n");
}

/* ============================================================================
 * Bench 4: DC Propagation Delay (Scalability)
 * ============================================================================
 * Measures delay calculation time for various topology sizes.
 * Tests O(N) scaling from 1 to 255 slaves.
 */
static void bench_dc_delay_scalability(void)
{
    printf("--- Bench 4: DC Propagation Delay Scalability ---\n");

    int topologies[] = {4, 16, 64, 128, 255};
    for (int t = 0; t < 5; t++) {
        int n = topologies[t];
        dc_slave_t *slaves = (dc_slave_t *)calloc((size_t)n, sizeof(dc_slave_t));
        dc_delay_measurement_t meas;
        dc_delay_measure_init(&meas, (uint8_t)n);

        for (int i = 0; i < n; i++) {
            dc_slave_init(&slaves[i], 1);
            meas.receive_times[i] = (uint32_t)(1000000 + i * 500);
        }

        int iterations = 10000;
        double start = get_time_sec();
        for (int i = 0; i < iterations; i++) {
            dc_calc_propagation_delays(&meas, slaves);
        }
        double elapsed = get_time_sec() - start;

        printf("  N=%3d: %.3f s (%d iters), %.1f us/iter, %.1f ns/slave\n",
               n, elapsed, iterations,
               (elapsed / iterations) * 1e6,
               (elapsed / iterations / n) * 1e9);

        dc_delay_measure_cleanup(&meas);
        free(slaves);
    }
    printf("\n");
}

/* ============================================================================
 * Bench 5: State Machine Decode Throughput
 * ============================================================================
 * Measures CiA 402 state decode and controlword generation speed.
 */
static void bench_state_machine(void)
{
    printf("--- Bench 5: State Machine Decode & Controlword ---\n");

    /* Pre-generate 1000 random statuswords */
    uint16_t statuswords[1000];
    for (int i = 0; i < 1000; i++) {
        statuswords[i] = (uint16_t)((i * 1103515245u + 12345u) & 0xFFFF);
    }

    int iterations = 100000;
    double start = get_time_sec();
    for (int i = 0; i < iterations; i++) {
        uint16_t sw = statuswords[i % 1000];
        cia402_state_t state = coe_decode_drive_state(sw);
        uint16_t cw;
        coe_build_controlword(state, CIA402_STATE_OPERATION_ENABLED, &cw);
    }
    double elapsed = get_time_sec() - start;

    printf("  Iterations: %d\n", iterations);
    printf("  Total time: %.3f s\n", elapsed);
    printf("  Decode+CW/ms: %.0f\n", (double)iterations / elapsed / 1000.0);
    printf("  Per-operation: %.1f ns\n", (elapsed / iterations) * 1e9);
    printf("\n");
}

/* ============================================================================
 * Bench 6: Protocol Efficiency Computation (Time-Varying Payloads)
 * ============================================================================
 * L8: Models time-varying load conditions where per-axis data sizes
 * change between cycles (e.g., mode switches, homing sequences).
 */
static void bench_time_varying_efficiency(void)
{
    printf("--- Bench 6: Time-Varying Protocol Efficiency ---\n");

    /* Varying payloads: [axes, bytes_per_axis] for different modes */
    struct { uint16_t axes; uint16_t bpa; } modes[] = {
        {4, 8},   /* CSP mode: position only */
        {4, 20},  /* CSP mode: position+velocity+status */
        {4, 40},  /* CSV mode: full feedback */
        {8, 20},  /* 8-axis packaging */
        {16, 40}, /* Large robot cell */
        {2, 60},  /* Torque loop: high-speed data */
    };

    int iterations = 50000;
    double start = get_time_sec();
    for (int i = 0; i < iterations; i++) {
        int mode = i % 6;
        protocol_timing_t ec_res, sercos_res;
        compare_protocol_efficiency(modes[mode].axes,
                                     modes[mode].bpa,
                                     1000000,
                                     &ec_res, &sercos_res);
    }
    double elapsed = get_time_sec() - start;

    printf("  Modes evaluated: %d (varying axes and payload)\n",
           (int)(sizeof(modes) / sizeof(modes[0])));
    printf("  Iterations: %d\n", iterations);
    printf("  Total time: %.3f s\n", elapsed);
    printf("  Evals/sec:  %.0f\n", (double)iterations / elapsed);
    printf("\n");
}

/* ============================================================================
 * Bench 7: Jitter Statistics Update (Real-Time Path)
 * ============================================================================
 * Measures the latency of the jitter statistics update path.
 * This runs every cycle in real-time and must complete within
 * the cycle budget. Target: < 1 us per call.
 */
static void bench_jitter_update(void)
{
    printf("--- Bench 7: Jitter Statistics Update Latency ---\n");

    jitter_measurement_t jitter;
    jitter_meas_init(&jitter, 1000000);

    int iterations = 500000;
    uint64_t expected = 1000000;
    double start = get_time_sec();
    for (int i = 0; i < iterations; i++) {
        uint64_t actual = expected + (uint64_t)((i % 31) - 15) * 10;
        jitter_meas_add(&jitter, actual, expected);
    }
    double elapsed = get_time_sec() - start;

    printf("  Iterations: %d\n", iterations);
    printf("  Total time: %.3f s\n", elapsed);
    printf("  Per-update: %.1f ns\n", (elapsed / iterations) * 1e9);
    printf("  Final RMS:  %.1f ns (from %u samples)\n",
           jitter.absolute_rms_ns, jitter.sample_count);
    printf("\n");
}

/* ============================================================================
 * Main Benchmark Driver
 * ============================================================================
 */
int main(void)
{
    printf("\n");
    printf("  ╔══════════════════════════════════════════════════════════╗\n");
    printf("  ║   Real-Time Ethernet Fieldbus — Performance Benchmarks ║\n");
    printf("  ╚══════════════════════════════════════════════════════════╝\n");
    printf("\n");

    bench_frame_serialize();
    bench_frame_parse();
    bench_crc32();
    bench_dc_delay_scalability();
    bench_state_machine();
    bench_time_varying_efficiency();
    bench_jitter_update();

    printf("============================================================\n");
    printf("  ALL BENCHMARKS COMPLETE\n");
    printf("============================================================\n");
    return 0;
}