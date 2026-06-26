/**
 * @file ethercat_dc.c
 * @brief EtherCAT Distributed Clocks (DC) synchronization algorithms.
 *
 * Implements the DC protocol per ETG.1000.4 Section 8.
 * Key algorithms: propagation delay measurement, offset computation,
 * drift detection and compensation.
 */

#include "ethercat_dc.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* ============================================================================
 * L1: DC Slave Initialization
 * ============================================================================
 * Knowledge: The DC subsystem is an independent hardware unit within the ESC.
 * It contains its own 64-bit time counter that can be synchronized to a
 * reference clock with nanosecond precision.
 *
 * A slave without DC hardware (dc_supported=0) cannot participate in
 * distributed synchronization and must use SyncManager events instead.
 */
void dc_slave_init(dc_slave_t *dc, uint8_t has_dc_hw)
{
    if (!dc) return;
    memset(dc, 0, sizeof(dc_slave_t));

    dc->dc_supported = has_dc_hw;
    dc->mode = has_dc_hw ? DC_MODE_FREERUN : DC_MODE_FREERUN;

    /* Default system time: start at epoch 2000-01-01 */
    dc->system_time.seconds = 0;
    dc->system_time.nanoseconds = 0;

    /* Default compensation values: no offset/delay */
    dc->propagation_delay = 0;
    dc->time_offset = 0;
    dc->speed_counter_diff = 0;

    /* Default cycle time: 1 ms */
    dc->sync_cycle_time = 1000000;
    dc->sync_activation = 0;

    /* Estimated local clock frequency: 1 GHz (typical ESC reference) */
    dc->local_clock_freq_hz = 1000000000;
    dc->drift_ppb = 0;
}

/* ============================================================================
 * L1: Set System Time
 * ============================================================================
 * Knowledge: During initialization, the master broadcasts the current
 * system time to all slaves via a BWR to register 0x0910 (32-bit seconds)
 * and 0x0914 (32-bit nanoseconds). All slaves latch this time simultaneously.
 *
 * After initial time setting, the DC mechanism maintains synchronization
 * without further master intervention.
 */
void dc_set_system_time(dc_slave_t *dc, dc_system_time_t time)
{
    if (!dc) return;
    if (time.nanoseconds >= 1000000000) {
        /* Normalize: carry nanoseconds overflow to seconds */
        time.seconds += time.nanoseconds / 1000000000;
        time.nanoseconds = time.nanoseconds % 1000000000;
    }
    dc->system_time = time;
}

/* ============================================================================
 * L2: System Time to Nanoseconds Conversion
 * ============================================================================
 * Knowledge: All DC calculations use total nanoseconds for arithmetic
 * simplicity. The 64-bit unsigned integer can hold ~584 years of
 * nanoseconds, far exceeding any practical need.
 */
uint64_t dc_systime_to_ns(const dc_system_time_t *time)
{
    if (!time) return 0;
    if (time->nanoseconds >= 1000000000) return 0;
    return (uint64_t)time->seconds * 1000000000ULL + (uint64_t)time->nanoseconds;
}

/* ============================================================================
 * L2: System Time Difference (signed)
 * ============================================================================
 * Knowledge: When comparing two distributed clock timestamps, the signed
 * difference is used for drift calculation. Positive diff means t2 > t1.
 *
 * Overflow consideration: 32-bit seconds wraps at ~136 years, well beyond
 * any measurement interval (typically seconds to minutes).
 */
int64_t dc_systime_diff(const dc_system_time_t *t1, const dc_system_time_t *t2)
{
    if (!t1 || !t2) return 0;

    uint64_t ns1 = dc_systime_to_ns(t1);
    uint64_t ns2 = dc_systime_to_ns(t2);

    /* Use signed arithmetic for the difference */
    return (int64_t)(ns2 - ns1);
}

/* ============================================================================
 * L3: Delay Measurement Structure Initialization
 * ============================================================================
 * Knowledge: The master measures propagation delay by broadcasting a
 * write to the DC Receive Time register (0x0900) on all slaves. Each
 * slave latches its local system time when the write arrives. The master
 * then reads back these timestamps and computes per-slave delays.
 */
void dc_delay_measure_init(dc_delay_measurement_t *meas, uint8_t num_slaves)
{
    if (!meas) return;

    memset(meas, 0, sizeof(dc_delay_measurement_t));
    meas->num_slaves = num_slaves;

    if (num_slaves > 0) {
        meas->propagation_delays = (dc_time_ns_t *)calloc(num_slaves, sizeof(dc_time_ns_t));
        meas->receive_times = (uint32_t *)calloc(num_slaves, sizeof(uint32_t));
    }

    meas->reference_slave_index = 0;
    meas->round_trip_base_ns = 0;
}

/* ============================================================================
 * L5: Propagation Delay Calculation (Core DC Algorithm)
 * ============================================================================
 * Knowledge: The propagation delay from the reference clock to each slave
 * is computed as follows (ETG.1000.4 Section 8.3):
 *
 *   1. Master sends BWR to 0x0900 — all slaves latch receive time.
 *   2. Master reads back 0x0900 (t_slave) and 0x0904 (t_ref_receive) from each slave.
 *   3. The first DC-capable slave is the reference clock.
 *   4. For each subsequent slave i:
 *        delay[i] = delay[i-1] + (receive_time[i] - receive_time[i-1])
 *
 *   The receive times represent the local clock value when the frame
 *   arrived. Since the frame propagates sequentially, each slave's
 *   timestamp is later than the previous slave's timestamp.
 *
 *   Propagation delay to slave i = delay[i] - delay[reference]
 *
 * Complexity: O(N) where N = number of slaves.
 */
int dc_calc_propagation_delays(dc_delay_measurement_t *meas,
                                dc_slave_t *dc_slaves)
{
    if (!meas || !dc_slaves || meas->num_slaves == 0) return -1;
    if (!meas->receive_times || !meas->propagation_delays) return -1;

    /* Find reference clock slave (first DC-capable) */
    uint8_t ref_idx = 0;
    uint8_t found_ref = 0;
    for (uint8_t i = 0; i < meas->num_slaves; i++) {
        if (dc_slaves[i].dc_supported) {
            ref_idx = i;
            found_ref = 1;
            break;
        }
    }
    if (!found_ref) return -1;  /* No DC-capable slave */

    meas->reference_slave_index = ref_idx;

    /* Base delay: the forward-path delay from master to reference slave.
     * The reference slave's receive_time is the local clock when the
     * broadcast write arrived. The propagation delay to reference is
     * defined as 0 (relative reference). */
    meas->propagation_delays[ref_idx] = 0;

    /* Compute delays for slaves after reference (forward direction) */
    dc_time_ns_t accumulated_delay = 0;
    for (uint8_t i = (uint8_t)(ref_idx + 1); i < meas->num_slaves; i++) {
        if (!dc_slaves[i].dc_supported) {
            /* Non-DC slave: same delay as previous */
            meas->propagation_delays[i] = meas->propagation_delays[i - 1];
            continue;
        }

        /* Inter-slave delay = difference in receive times.
         * Each slave's receive time is in its own local clock, so
         * this difference includes both propagation delay AND clock offset.
         * For the initial calculation, we use the raw difference. */
        int64_t diff = (int64_t)meas->receive_times[i]
                     - (int64_t)meas->receive_times[i - 1];
        accumulated_delay += diff;
        meas->propagation_delays[i] = accumulated_delay;

        /* Store propagation delay in slave DC structure */
        if (accumulated_delay >= INT32_MIN && accumulated_delay <= INT32_MAX) {
            dc_slaves[i].propagation_delay = (int32_t)accumulated_delay;
        }
    }

    /* Compute delays for slaves before reference (reverse direction, for ring topology) */
    accumulated_delay = 0;
    for (int j = (int)ref_idx - 1; j >= 0; j--) {
        if (!dc_slaves[j].dc_supported) {
            meas->propagation_delays[j] = meas->propagation_delays[j + 1];
            continue;
        }
        int64_t diff = (int64_t)meas->receive_times[j]
                     - (int64_t)meas->receive_times[j + 1];
        accumulated_delay += diff;
        meas->propagation_delays[j] = accumulated_delay;
        if (accumulated_delay >= INT32_MIN && accumulated_delay <= INT32_MAX) {
            dc_slaves[j].propagation_delay = (int32_t)accumulated_delay;
        }
    }

    /* Calculate base round-trip: 2 * (delay_to_ref + cable_delay)
     * For simplicity, we estimate the cable delay as propagation_delay[last] / 2 */
    meas->round_trip_base_ns = 2LL * meas->propagation_delays[meas->num_slaves - 1];

    return 0;
}

/* ============================================================================
 * L2: Time Offset Calculation
 * ============================================================================
 * Knowledge: The offset between a slave's local clock and the reference
 * clock is:
 *   offset = (t_ref_receive - t_slave_receive) + propagation_delay
 *
 * This is the value written to register 0x092C (System Time Offset).
 * A negative offset means the slave's clock is ahead of reference.
 *
 * The offset compensates for:
 *   1. The initial clock difference between slave and reference
 *   2. The propagation delay of the sync frame through the network
 */
int32_t dc_calc_offset(const dc_slave_t *slave_dc, uint32_t ref_receive_time,
                       int32_t propagation_delay)
{
    if (!slave_dc) return 0;
    if (!slave_dc->dc_supported) return 0;

    /* offset = ref_time - local_time + delay */
    int64_t offset = (int64_t)ref_receive_time
                   - (int64_t)slave_dc->receive_time_sync
                   + (int64_t)propagation_delay;

    /* Clamp to int32 range */
    if (offset > INT32_MAX) offset = INT32_MAX;
    if (offset < INT32_MIN) offset = INT32_MIN;

    return (int32_t)offset;
}

/* ============================================================================
 * L5: Drift Calculation
 * ============================================================================
 * Knowledge: After initial synchronization, clocks drift due to oscillator
 * frequency differences. The drift rate is measured by comparing two
 * time intervals:
 *
 *   drift = (t2_local - t1_local) - (t2_ref - t1_ref)
 *
 * A positive drift means the local clock is running faster than the
 * reference. The speed counter (register 0x0934) is adjusted to compensate.
 *
 * For a typical 50 ppm crystal: drift = 50 ns per 1 ms interval.
 */
int64_t dc_calc_drift(dc_system_time_t local_t1, dc_system_time_t local_t2,
                      dc_system_time_t ref_t1, dc_system_time_t ref_t2)
{
    uint64_t local_interval = dc_systime_to_ns(&local_t2)
                            - dc_systime_to_ns(&local_t1);
    uint64_t ref_interval = dc_systime_to_ns(&ref_t2)
                          - dc_systime_to_ns(&ref_t1);

    return (int64_t)(local_interval - ref_interval);
}

/* ============================================================================
 * L5: Drift to Parts-Per-Billion Conversion
 * ============================================================================
 * Knowledge: ppb = (drift_ns / interval_ns) * 10^9
 *
 * Example: 100 ns drift over 1 second (10^9 ns):
 *   ppb = 100 / 10^9 * 10^9 = 100 ppb = 0.1 ppm
 *
 * Typical crystal oscillators have 10–100 ppm (10000–100000 ppb) of
 * absolute accuracy. DC compensates so residual drift is < 100 ppb.
 */
int32_t dc_drift_to_ppb(int64_t drift_ns, uint64_t interval_ns)
{
    if (interval_ns == 0) return 0;

    /* Use double for intermediate calculation to avoid overflow,
       then convert back to integer ppb. */
    double drift_d = (double)drift_ns;
    double interval_d = (double)interval_ns;
    double ppb_d = (drift_d / interval_d) * 1.0e9;

    return (int32_t)ppb_d;
}

/* ============================================================================
 * L5: Drift Compensation Update
 * ============================================================================
 * Knowledge: Drift compensation uses a simple exponential filter to smooth
 * measurements. The filtered drift rate is then used to adjust the speed
 * counter.
 *
 * Filter: drift_filtered = alpha * drift_measured + (1-alpha) * drift_filtered
 * with alpha = 0.1 (typical).
 *
 * Stability criterion: drift < 100 ppb for 10 consecutive measurements.
 */
void dc_drift_comp_init(dc_drift_comp_t *comp, uint32_t correction_interval_us)
{
    if (!comp) return;
    memset(comp, 0, sizeof(dc_drift_comp_t));
    comp->correction_interval_us = correction_interval_us;
    comp->drift_stable = 0;
}

void dc_drift_comp_update(dc_drift_comp_t *comp, int64_t drift_ns,
                          uint64_t interval_ns)
{
    if (!comp || interval_ns == 0) return;

    double alpha = 0.1;  /* Exponential filter coefficient */
    int32_t new_ppb = dc_drift_to_ppb(drift_ns, interval_ns);

    comp->drift_rate_ppm = alpha * ((double)new_ppb / 1000.0)
                         + (1.0 - alpha) * comp->drift_rate_ppm;

    comp->cumulative_drift_ns += drift_ns;

    /* Check stability: acceptable drift < 100 ppb (0.1 ppm) */
    int32_t abs_ppb = (new_ppb < 0) ? -new_ppb : new_ppb;
    comp->drift_stable = (abs_ppb < 100) ? 1 : 0;
}

/* ============================================================================
 * L2: Minimum Achievable Cycle Time
 * ============================================================================
 * Knowledge: The DC cycle time must accommodate:
 *   1. Frame transmission time (data / link speed)
 *   2. Forwarding delay through all slaves (~500 ns each)
 *   3. Master processing overhead (~10–50 µs typical)
 *   4. Safety margin (20% recommended)
 *
 * For 100 Mbps Ethernet:
 *   1 byte = 80 ns
 *   Forwarding per slave ≈ 500 ns (ET1100)
 *   Frame overhead: 38 bytes (Ethernet + EC header + FCS + IPG)
 *
 * Minimum: T_cycle >= T_frame + N_slaves * 500ns + 50µs (master)
 */
uint32_t dc_min_cycle_time(uint8_t num_slaves, uint16_t process_data_bytes,
                           uint16_t link_speed_mbps)
{
    if (link_speed_mbps == 0) link_speed_mbps = 100;

    /* Bytes-to-ns conversion: bytes * 8 bits/byte / (speed * 1e6) * 1e9 */
    uint32_t byte_time_ns;
    if (link_speed_mbps == 1000) {
        byte_time_ns = 8;    /* 1 ns per bit = 8 ns per byte at 1 Gbps */
    } else {
        byte_time_ns = 80;   /* 10 ns per bit = 80 ns per byte at 100 Mbps (default) */
    }

    /* Frame transmission: 38 bytes overhead + process data + 10B per datagram overhead */
    uint32_t frame_overhead = 38;  /* Eth header + EC header + FCS + IPG */
    uint32_t datagram_overhead = 10; /* Per-datagram header */
    uint32_t frame_bytes = frame_overhead + datagram_overhead + process_data_bytes;
    uint32_t frame_tx_ns = frame_bytes * byte_time_ns;

    /* Forwarding delay: ~500 ns per slave for ET1100 */
    uint32_t forwarding_ns = (uint32_t)num_slaves * 500;

    /* Master overhead: 50 µs for computation and OS scheduling */
    uint32_t master_ns = 50000;

    /* Total without margin */
    uint32_t total_ns = frame_tx_ns + forwarding_ns + master_ns;

    /* Add 20% margin */
    uint32_t with_margin = total_ns + total_ns / 5;

    return with_margin;
}

/* ============================================================================
 * L3: Cleanup
 * ============================================================================
 */
void dc_delay_measure_cleanup(dc_delay_measurement_t *meas)
{
    if (!meas) return;
    if (meas->propagation_delays) {
        free(meas->propagation_delays);
        meas->propagation_delays = NULL;
    }
    if (meas->receive_times) {
        free(meas->receive_times);
        meas->receive_times = NULL;
    }
    meas->num_slaves = 0;
}