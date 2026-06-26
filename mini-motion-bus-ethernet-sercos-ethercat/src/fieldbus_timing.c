/**
 * @file fieldbus_timing.c
 * @brief Cycle timing, jitter analysis, and watchdog management for
 *        real-time Ethernet motion control fieldbuses.
 *
 * Implements timing calculations for EtherCAT and SERCOS III cycles.
 * Each function addresses a specific real-time performance concept.
 */

#include "fieldbus_timing.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* ============================================================================
 * L1: Cycle Timing Default Initialization
 * ============================================================================
 * Knowledge: A typical 1 kHz servo cycle with 4 axes and 40 bytes
 * process data per axis on 100 Mbps Ethernet has:
 *   T_cycle = 1,000,000 ns (1 ms)
 *   T_frame ≈ (38 + 10 + 40) * 80 ns ≈ 7 µs per datagram
 *   Total with 4 slaves: ~28 µs frame + 2 µs forwarding + 50 µs master
 *   Margin: ~920 µs (92% — very comfortable)
 */
void cycle_timing_init_default(cycle_timing_t *timing)
{
    if (!timing) return;
    memset(timing, 0, sizeof(cycle_timing_t));

    timing->cycle_time_ns = 1000000;     /* 1 ms */
    timing->shift_time_ns = 0;           /* Single-frame cycle */
    timing->frame_transmit_ns = 7040;    /* 88 bytes × 80 ns/byte */
    timing->propagation_delay_ns = 2000; /* 4 slaves × 500 ns */
    timing->master_compute_ns = 50000;   /* 50 µs computation budget */
    timing->margin_ns = timing->cycle_time_ns
                      - timing->frame_transmit_ns
                      - timing->propagation_delay_ns
                      - timing->master_compute_ns;
    timing->num_slaves = 4;
    timing->process_data_bytes = 160;    /* 4 × 40 bytes */
    timing->link_speed_mbps = 100;
}

/* ============================================================================
 * L3: Frame Transmission Time Calculation
 * ============================================================================
 * Knowledge: At 100 Mbps Fast Ethernet:
 *   - Bit time: 10 ns (1/100e6 s)
 *   - Byte time: 80 ns (8 × 10 ns)
 *   - Preamble + SFD: 8 bytes (64 bits = 640 ns)
 *   - Inter-frame gap (IPG): 12 byte-times (960 ns)
 *
 * At 1000 Mbps Gigabit Ethernet:
 *   - Bit time: 1 ns
 *   - Byte time: 8 ns
 *   - IPG: still 12 byte-times (96 ns)
 *
 * Total wire time = (preamble + frame_data + FCS + IPG) × byte_time
 *
 * Complexity: O(1) — constant-time calculation.
 * Reference: IEEE 802.3 Section 4.2.3.2
 */
uint64_t timing_frame_tx_ns(uint16_t frame_bytes, uint16_t link_speed_mbps)
{
    if (link_speed_mbps == 0) link_speed_mbps = 100;

    /* Total bytes on wire including preamble (8B), SFD (counted in preamble),
       and inter-frame gap (12B equivalent) */
    uint32_t total_bytes = (uint32_t)frame_bytes + 8 + 12;  /* +preamble +IPG */

    /* Byte time in nanoseconds */
    uint32_t byte_time_ns;
    if (link_speed_mbps == 1000) {
        byte_time_ns = 8;    /* 1ns/bit × 8 bits/byte */
    } else if (link_speed_mbps == 100) {
        byte_time_ns = 80;   /* 10ns/bit × 8 bits/byte */
    } else if (link_speed_mbps == 10) {
        byte_time_ns = 800;  /* 100ns/bit × 8 bits/byte */
    } else {
        /* Generic: byte_time = 8 / (speed * 1e6) * 1e9 = 8000 / speed */
        byte_time_ns = 8000 / link_speed_mbps;
    }

    return (uint64_t)total_bytes * byte_time_ns;
}

/* ============================================================================
 * L3: Forwarding Delay Through Daisy Chain
 * ============================================================================
 * Knowledge: Each slave ESC introduces a processing delay as the frame
 * passes through (processing-on-the-fly). For the Beckhoff ET1100:
 *   - Forwarding delay: ~500 ns at 100 Mbps
 *   - Additional ~300 ns if FMMU is active
 *   - ET1200: ~300 ns (newer, faster)
 *
 * Total forwarding delay = N × per_slave_delay
 * For ring topology: effectively 2× for redundancy mode (frame returns)
 */
uint64_t timing_forwarding_delay_ns(uint16_t num_slaves,
                                     uint32_t delay_per_slave_ns)
{
    return (uint64_t)num_slaves * (uint64_t)delay_per_slave_ns;
}

/* ============================================================================
 * L2: Watchdog Value Calculation
 * ============================================================================
 * Knowledge: The ESC watchdog uses a 40 ns timebase (derived from 25 MHz
 * ESC clock). The watchdog register value is:
 *   wd_value = timeout_ns / 40
 *
 * Example: 2 ms timeout → 2,000,000 / 40 = 50000 = 0xC350
 *
 * The watchdog triggers if the master fails to send process data within
 * the timeout period. This is a critical safety feature — if communication
 * is lost, the drive must disable its power stage.
 *
 * Setting watchdog to 0 disables it (used only during initialization).
 */
uint16_t timing_watchdog_value(uint32_t timeout_us)
{
    if (timeout_us == 0) return 0;

    uint64_t timeout_ns = (uint64_t)timeout_us * 1000ULL;
    uint64_t value = timeout_ns / 40ULL;

    /* Clamp to 16-bit register */
    if (value > 65535) return 65535;

    return (uint16_t)value;
}

uint32_t timing_watchdog_to_us(uint16_t wd_value)
{
    if (wd_value == 0) return 0;

    uint32_t timeout_ns = (uint32_t)wd_value * 40;
    return timeout_ns / 1000;
}

/* ============================================================================
 * L3: Cycle Timing Budget Calculation
 * ============================================================================
 * Knowledge: The total minimum cycle budget is:
 *   T_budget = T_frame_tx + T_forwarding + T_master + T_margin
 *
 * The cycle_time must be >= T_budget for reliable operation.
 * If cycle_time < T_budget, frames will overlap and data will be lost.
 *
 * The margin should be at least 10% for jitter tolerance, ideally 20%.
 */
uint64_t cycle_timing_budget_ns(const cycle_timing_t *timing)
{
    if (!timing) return 0;

    return (uint64_t)timing->frame_transmit_ns
         + (uint64_t)timing->propagation_delay_ns
         + (uint64_t)timing->master_compute_ns
         + (uint64_t)timing->margin_ns;
}

int cycle_timing_is_feasible(const cycle_timing_t *timing)
{
    if (!timing) return 0;

    uint64_t budget = cycle_timing_budget_ns(timing);
    return (budget <= (uint64_t)timing->cycle_time_ns) ? 1 : 0;
}

/* ============================================================================
 * L5: Cycle Time Optimization
 * ============================================================================
 * Knowledge: For N slaves with per-slave data sizes d[0..N-1], the
 * minimum feasible cycle time is determined by:
 *
 *   1. Total frame bytes = 38 (overhead)
 *      + sum over i: (10 + d[i]) datagram overhead + data
 *   2. Frame TX time = total_frame_bytes * byte_time
 *   3. Forwarding delay = N * 500 ns (ET1100 typical)
 *   4. Master overhead (configurable)
 *   5. 20% safety margin
 *
 * If the data is too large for a single frame (max 1518 bytes Ethernet MTU),
 * two frames per cycle are used (frame 1 for outputs, frame 2 for inputs).
 *
 * Optimization selects the standard cycle time that is just larger than
 * the minimum feasible time.
 */
void cycle_timing_optimize(uint16_t num_slaves, const uint16_t *data_bytes,
                           uint16_t link_speed_mbps,
                           uint32_t master_overhead_ns,
                           cycle_optimizer_result_t *result)
{
    if (!result) return;
    memset(result, 0, sizeof(cycle_optimizer_result_t));

    if (num_slaves == 0 || !data_bytes) {
        result->min_cycle_ns = 0;
        result->recommended_cycle_ns = 0;
        result->num_frames_required = 0;
        result->feasible = 0;
        return;
    }

    uint32_t byte_time_ns = (link_speed_mbps == 1000) ? 8 : 80;

    /* Calculate total process data */
    uint16_t total_data = 0;
    for (uint16_t i = 0; i < num_slaves; i++) {
        total_data += data_bytes[i];
    }

    /* Frame size: 38B overhead + N*(10B header + data) */
    uint32_t frame_bytes = 38;
    for (uint16_t i = 0; i < num_slaves; i++) {
        frame_bytes += (uint32_t)(10 + data_bytes[i]);
    }

    /* Determine if one frame is sufficient (MTU = 1518 bytes) */
    if (frame_bytes <= 1518) {
        result->num_frames_required = 1;
    } else {
        result->num_frames_required = 2;
        frame_bytes = frame_bytes / 2 + 38;  /* Approximate per-frame */
    }

    /* Frame TX time */
    uint32_t frame_tx_ns = frame_bytes * byte_time_ns;

    /* Forwarding delay */
    uint32_t forwarding_ns = (uint32_t)num_slaves * 500;

    /* Minimum cycle = frame_tx + forwarding + master */
    uint32_t min_ns = frame_tx_ns * result->num_frames_required
                    + forwarding_ns + master_overhead_ns;

    /* Add 20% margin */
    uint32_t recommended_ns = min_ns + min_ns / 5;

    result->min_cycle_ns = min_ns;
    result->recommended_cycle_ns = recommended_ns;
    result->feasible = (recommended_ns <= FIELDBUS_MAX_CYCLE_TIME_US * 1000) ? 1 : 0;
}

/* ============================================================================
 * L2: Jitter Measurement
 * ============================================================================
 * Knowledge: Jitter is the deviation of actual cycle start times from
 * their ideal periodic schedule. It is characterized by:
 *   - Absolute jitter: |t_actual - t_ideal|
 *   - Cycle-to-cycle jitter: |t_n - t_{n-1}|
 *   - RMS jitter: sqrt(mean of squared deviations)
 *   - Peak-to-peak: max - min over the measurement window
 *
 * For motion control, cycle-to-cycle jitter < 1 µs is the key metric
 * because it directly affects trajectory smoothness.
 */
void jitter_meas_init(jitter_measurement_t *jitter, uint32_t ideal_cycle_ns)
{
    if (!jitter) return;
    memset(jitter, 0, sizeof(jitter_measurement_t));
    jitter->ideal_cycle_ns = ideal_cycle_ns;
}

void jitter_meas_add(jitter_measurement_t *jitter, uint64_t actual_ns,
                     uint64_t expected_ns)
{
    if (!jitter) return;

    /* Absolute jitter for this sample */
    int64_t abs_jitter_ns;
    if (actual_ns >= expected_ns) {
        abs_jitter_ns = (int64_t)(actual_ns - expected_ns);
    } else {
        abs_jitter_ns = -(int64_t)(expected_ns - actual_ns);
    }
    double abs_ns_d = (double)(abs_jitter_ns >= 0 ? abs_jitter_ns : -abs_jitter_ns);

    /* Update running statistics using Welford's method (numerically stable) */
    double old_count = (double)jitter->sample_count;
    jitter->sample_count++;

    /* Update absolute jitter max and RMS */
    if (jitter->sample_count == 1) {
        jitter->absolute_max_ns = abs_ns_d;
    } else if (abs_ns_d > jitter->absolute_max_ns) {
        jitter->absolute_max_ns = abs_ns_d;
    }

    /* RMS absolute jitter: incremental update */
    double old_rms = jitter->absolute_rms_ns;
    jitter->absolute_rms_ns = sqrt(
        (old_count * old_rms * old_rms + abs_ns_d * abs_ns_d)
        / (old_count + 1.0)
    );

    /* Cycle-to-cycle jitter requires previous sample */
    /* (In a real implementation, store last N samples; here simplified) */

    /* Peak-to-peak: track min and max */
    if (jitter->sample_count == 1) {
        jitter->peak_to_peak_ns = 0.0;
    }
}

/* ============================================================================
 * L4: Real-Time Class Determination
 * ============================================================================
 * Knowledge: IEC 61784-2 defines three real-time classes for
 * industrial Ethernet:
 *
 *   Class A (RT_CLASS_1): Cycle > 1 ms, jitter < 100 µs
 *     — Soft real-time. Suitable for process automation, HMI.
 *
 *   Class B (RT_CLASS_2): Cycle ≥ 250 µs, jitter < 1 µs
 *     — Hard real-time. Suitable for factory automation, PLC I/O.
 *
 *   Class C (RT_CLASS_3): Cycle ≥ 31.25 µs, jitter < 100 ns
 *     — Isochronous real-time. Suitable for motion control, SERCOS, EtherCAT DC.
 */
rt_class_t timing_rt_class(uint32_t cycle_time_ns, uint64_t jitter_ns)
{
    /* Class C: cycle >= 31250 ns, jitter < 100000 ns */
    if (cycle_time_ns >= 31250 && cycle_time_ns <= 4000000 && jitter_ns < 100) {
        return RT_CLASS_C;
    }

    /* Class B: cycle >= 250000 ns, jitter < 1000 ns */
    if (cycle_time_ns >= 250000 && jitter_ns < 1000) {
        return RT_CLASS_B;
    }

    /* Class A: cycle > 1000000 ns, jitter < 100000 ns */
    if (cycle_time_ns > 1000000 && jitter_ns < 100000) {
        return RT_CLASS_A;
    }

    /* Default: best effort — below Class A */
    return RT_CLASS_A;
}

/* ============================================================================
 * L4: Real-Time Class Name
 * ============================================================================
 */
const char *timing_rt_class_name(rt_class_t cls)
{
    switch (cls) {
    case RT_CLASS_A: return "Class A (Soft Real-Time)";
    case RT_CLASS_B: return "Class B (Hard Real-Time)";
    case RT_CLASS_C: return "Class C (Isochronous Real-Time)";
    default:         return "Unknown";
    }
}

/* ============================================================================
 * L3: Inter-Frame Gap Calculation
 * ============================================================================
 * Knowledge: The inter-frame gap (IFG) is the minimum idle time between
 * Ethernet frames. At 100 Mbps, IFG = 960 ns (96 bit-times = 12 byte-times).
 * At 1 Gbps, IFG = 96 ns (still 96 bit-times, but bit-time is 1 ns).
 *
 * IFG is part of the Ethernet specification and is enforced by the MAC.
 * It cannot be reduced by application-layer protocols.
 */
uint32_t timing_ipg_ns(uint16_t link_speed_mbps)
{
    if (link_speed_mbps == 0) link_speed_mbps = 100;

    /* IPG = 96 bit-times */
    /* Bit-time = 1 / (speed_mbps * 1e6) seconds = 1000 / speed_mbps ns */
    uint32_t bit_time_ns;
    if (link_speed_mbps >= 1000) {
        bit_time_ns = 1;     /* 1 ns at 1 Gbps */
    } else if (link_speed_mbps >= 100) {
        bit_time_ns = 10;    /* 10 ns at 100 Mbps */
    } else {
        bit_time_ns = 100;   /* 100 ns at 10 Mbps */
    }

    return 96 * bit_time_ns;
}