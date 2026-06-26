/**
 * @file fieldbus_timing.h
 * @brief Cycle timing, jitter analysis, and watchdog management for
 *        real-time Ethernet motion control buses.
 *
 * Knowledge Coverage:
 *   L1 - Cycle time, jitter definitions; watchdog timeout calculation
 *   L2 - Determinism in real-time Ethernet; isochronous communication
 *   L3 - Frame timing analysis: T_cycle, T_frame, T_propagation
 *   L4 - IEC 61784-2 Real-Time Class A/B/C timing requirements
 *   L5 - Cycle time optimization algorithm for multi-slave topologies
 *
 * Reference: ETG.1000.4 Section 6 — Cycle Timing
 *            IEC 61784-2 Real-Time Ethernet performance indicators
 *            SERCOS III — Communication Timing Specification
 *
 * 9-School Curriculum Map:
 *   - MIT 2.171 Digital Control — sampling and communication timing
 *   - Stanford ENGR205 Process Control — real-time data acquisition timing
 *   - CMU 18-771 Linear Systems — discrete-time control with communication delay
 */

#ifndef FIELDBUS_TIMING_H
#define FIELDBUS_TIMING_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: Cycle Timing Parameters
 * ============================================================================
 * Real-time Ethernet for motion control operates on a fixed cycle time
 * (communication cycle). Within each cycle:
 *   1. Master sends process data frame(s) to all slaves
 *   2. Slaves process data and prepare response
 *   3. Master receives all response data
 *   4. Master computes control algorithm outputs
 *   5. Next cycle begins
 *
 * Cycle time is the reciprocal of the control loop update rate:
 *   f_control = 1 / T_cycle
 *
 * Common control loop rates:
 *   - 16 kHz (62.5 µs) — ultra-high-speed (SERCOS only)
 *   - 8 kHz  (125 µs)  — high-speed servo
 *   - 4 kHz  (250 µs)  — standard servo
 *   - 2 kHz  (500 µs)  — moderate servo
 *   - 1 kHz  (1000 µs) — typical industrial motion
 *   - 500 Hz (2000 µs) — coordinated axes
 */

#define TIMING_CYCLE_TIME_COUNT  10  /**< Number of standard cycle time options */

/** Standard cycle time options in microseconds. */
static const uint32_t TIMING_STANDARD_CYCLES_US[TIMING_CYCLE_TIME_COUNT] = {
    62, 125, 250, 500, 1000, 2000, 4000, 8000, 10000, 20000
};

/** Timing configuration for a fieldbus master. */
typedef struct {
    uint32_t  cycle_time_ns;       /**< Communication cycle time (ns) */
    uint32_t  shift_time_ns;       /**< Frame shift time for multi-frame cycles (ns) */
    uint32_t  frame_transmit_ns;   /**< Time to transmit one maximum frame (ns) */
    uint32_t  propagation_delay_ns; /**< Total network propagation delay (ns) */
    uint32_t  master_compute_ns;   /**< Master computation time budget (ns) */
    uint32_t  margin_ns;           /**< Safety margin (ns) */
    uint16_t  num_slaves;          /**< Number of slaves in topology */
    uint16_t  process_data_bytes;  /**< Total process data per cycle (bytes) */
    uint8_t   link_speed_mbps;     /**< Link speed (100 = FastE, 1000 = GigE) */
} cycle_timing_t;

/* ============================================================================
 * L2: Jitter Analysis
 * ============================================================================
 * Jitter is the deviation from ideal periodic timing. Sources:
 *   - Master NIC interrupt latency (OS scheduling jitter)
 *   - Slave ESC forwarding jitter (typically < 10 ns per slave)
 *   - PHY jitter (tens of ns)
 *   - Cable length variation (5 ns/m for copper)
 *
 * For motion control, cycle-to-cycle jitter should be:
 *   - < 1 µs for standard servo (CiA 402)
 *   - < 100 ns for high-precision applications
 *
 * Jitter definitions:
 *   - Absolute jitter: |t_actual - t_ideal|
 *   - Cycle-to-cycle jitter: |t_n - t_{n-1}|
 *   - Peak-to-peak jitter: max(t_i) - min(t_i) over N cycles
 */

typedef struct {
    double    absolute_max_ns;     /**< Maximum absolute jitter observed (ns) */
    double    absolute_rms_ns;     /**< RMS absolute jitter (ns) */
    double    cycle_to_cycle_max_ns; /**< Max cycle-to-cycle jitter (ns) */
    double    cycle_to_cycle_rms_ns; /**< RMS cycle-to-cycle jitter (ns) */
    double    peak_to_peak_ns;     /**< Peak-to-peak over measurement window (ns) */
    uint32_t  sample_count;        /**< Number of samples in measurement */
    uint32_t  ideal_cycle_ns;      /**< Ideal cycle time (ns) */
} jitter_measurement_t;

/* ============================================================================
 * L3: Frame Timing Budget Calculation
 * ============================================================================
 * Total frame transmission time per cycle is:
 *   T_frame = preamble + (header + num_datagrams * (dg_header + dg_data) + FCS) / link_speed
 *
 * For an EtherCAT frame with N datagrams, each with D bytes of data:
 *   T_frame_total ≈ (38 + N * (10 + D) + 2 + 4) * 8 / link_speed + T_ipg
 *
 * where:
 *   - 38 bytes: Ethernet header (14) + EC header (2) + preamble (8) + IPG (12) + FCS (4)
 *   - 10 bytes: Datagram header
 *   - D bytes: Datagram data payload
 *   - 2 bytes: Working counter
 *
 * Processing time through slave (forwarding delay):
 *   - ~500 ns for ET1100 at 100 Mbps (typical)
 *   - ~300 ns for ET1200 at 100 Mbps
 */

/** Calculate Ethernet frame transmission time in nanoseconds.
 *
 * L3: Uses wired-Fast-Ethernet timing model. Each byte takes 80 ns
 *     at 100 Mbps (100e6 bits/s = 12.5e6 bytes/s = 80 ns/byte).
 *     Includes inter-frame gap (960 ns = 12 bytes equivalent).
 *
 * @param  frame_bytes    Total frame size in bytes (including preamble+FCS).
 * @param  link_speed_mbps  Link speed (100 or 1000).
 * @return                Transmission time in nanoseconds.
 */
uint64_t timing_frame_tx_ns(uint16_t frame_bytes, uint16_t link_speed_mbps);

/** Calculate total forwarding delay through N slaves.
 *
 * L3: Each slave introduces a processing delay (frame cut-through).
 *     ET1100 typical: ~500 ns forwarding + 1 µs per FMMU access.
 *
 * @param  num_slaves       Number of slaves in daisy chain.
 * @param  delay_per_slave_ns  Per-slave forwarding delay (typical 500 ns).
 * @return                  Total forwarding delay in ns.
 */
uint64_t timing_forwarding_delay_ns(uint16_t num_slaves,
                                     uint32_t delay_per_slave_ns);

/* ============================================================================
 * L2: Watchdog Timeout Calculation
 * ============================================================================
 * Each slave has a watchdog that monitors communication from the master.
 * If the master fails to send process data within the watchdog period,
 * the slave enters a safe state (typically disabling the power stage).
 *
 * Standard practice:
 *   - SM Watchdog PDI = 0 (disabled) during initialization
 *   - Set to 2–5× cycle time for process data SyncManagers (SM2/SM3)
 *   - Shorter timeouts for safety-critical axes
 *   - Longer timeouts for non-critical I/O
 *
 * Watchdog register format (16-bit):
 *   - 0: disabled
 *   - 1–65535: watchdog time in units of 40 ns (nominal for ESC)
 *   - Special: value derived from DC clock for higher precision
 */

/** Calculate watchdog register value from timeout time.
 *
 * L3: The watchdog timebase is typically 40 ns (25 MHz ESC clock).
 *     watchdog_value = timeout_ns / 40
 *
 *     Example: 2ms timeout = 2,000,000 ns / 40 = 50000 decimal (0xC350)
 *
 * @param  timeout_us   Desired watchdog timeout in microseconds.
 * @return              Watchdog register value (0 = disabled).
 */
uint16_t timing_watchdog_value(uint32_t timeout_us);

/** Calculate timeout for given watchdog register value.
 * @param  wd_value   Watchdog register value.
 * @return            Timeout in microseconds.
 */
uint32_t timing_watchdog_to_us(uint16_t wd_value);

/* ============================================================================
 * L5: Cycle Time Optimization
 * ============================================================================
 * Given N slaves with known process data sizes, determine the minimum
 * feasible cycle time. The optimization considers:
 *   1. Frame transmission time (dominated by process data)
 *   2. Forwarding delay through all slaves
 *   3. Master processing overhead
 *   4. Safety margin (recommended 10–20%)
 *
 * Minimum T_cycle = T_frame_tx + T_forwarding + T_master + T_margin
 */

/** Cycle time optimizer result. */
typedef struct {
    uint32_t min_cycle_ns;           /**< Hard minimum cycle time */
    uint32_t recommended_cycle_ns;   /**< Recommended with margin */
    uint32_t num_frames_required;    /**< Number of frames needed (1 or 2 for large data) */
    uint8_t  feasible;               /**< 1 if achievable at this link speed */
} cycle_optimizer_result_t;

/* ============================================================================
 * L4: IEC 61784-2 Real-Time Classes
 * ============================================================================
 * IEC 61784-2 defines three real-time performance classes:
 *   - Class A (RT_CLASS_1): Cycle time > 1 ms, jitter < 100 µs
 *     Suitable for process automation, building control.
 *   - Class B (RT_CLASS_2): Cycle time 250 µs–10 ms, jitter < 1 µs
 *     Suitable for most factory automation, coordinated drives.
 *   - Class C (RT_CLASS_3): Cycle time 31.25 µs–4 ms, jitter < 100 ns
 *     Suitable for high-speed motion control, SERCOS III, EtherCAT DC.
 */

typedef enum {
    RT_CLASS_A = 1,  /**< Soft real-time (process automation) */
    RT_CLASS_B = 2,  /**< Hard real-time (factory automation) */
    RT_CLASS_C = 3   /**< Isochronous real-time (motion control) */
} rt_class_t;

/* ============================================================================
 * API: Timing Functions
 * ============================================================================
 */

/**
 * @brief  Initialize cycle timing with typical 1 kHz servo defaults.
 *
 * L1: Default setup for 1 kHz motion control:
 *     - 100 Mbps (Fast Ethernet)
 *     - 1 ms cycle time
 *     - 4 slaves
 *     - 40 bytes process data per slave
 *
 * @param  timing  Timing structure to initialize.
 */
void cycle_timing_init_default(cycle_timing_t *timing);

/**
 * @brief  Calculate total cycle budget in nanoseconds.
 *
 * L3: Computes T_cycle = T_frame_tx + T_forwarding + T_master + T_margin.
 *     Used to verify that the chosen cycle time is feasible.
 *
 * @param  timing  Timing configuration.
 * @return         Total minimum cycle time budget in ns.
 */
uint64_t cycle_timing_budget_ns(const cycle_timing_t *timing);

/**
 * @brief  Check if a given cycle time can meet timing requirements.
 *
 * L2: Verifies that timing.budget ≤ timing.cycle_time_ns.
 *     Fails if insufficient time for data exchange.
 *
 * @param  timing  Timing configuration.
 * @return         1 if feasible, 0 if cycle time too short.
 */
int cycle_timing_is_feasible(const cycle_timing_t *timing);

/**
 * @brief  Optimize cycle time for N slaves with per-slave data sizes.
 *
 * L5: Given per-slave process data requirements, determine the minimum
 *     feasible cycle time and recommended setting.
 *
 * @param  num_slaves     Number of slaves.
 * @param  data_bytes     Array[num_slaves] of per-slave PDO sizes.
 * @param  link_speed_mbps Link speed.
 * @param  master_overhead_ns Master processing overhead.
 * @param  result         [out] Optimization result.
 */
void cycle_timing_optimize(uint16_t num_slaves, const uint16_t *data_bytes,
                           uint16_t link_speed_mbps,
                           uint32_t master_overhead_ns,
                           cycle_optimizer_result_t *result);

/**
 * @brief  Initialize jitter measurement structure.
 * @param  jitter         Jitter measurement.
 * @param  ideal_cycle_ns Ideal cycle time.
 */
void jitter_meas_init(jitter_measurement_t *jitter, uint32_t ideal_cycle_ns);

/**
 * @brief  Add a timing sample to jitter measurement.
 *
 * L2: Each cycle, the master records the actual start time.
 *     This function updates running jitter statistics.
 *
 * @param  jitter       Jitter measurement state.
 * @param  actual_ns    Actual cycle start time (ns from epoch).
 * @param  expected_ns  Expected cycle start time (ns from epoch).
 */
void jitter_meas_add(jitter_measurement_t *jitter, uint64_t actual_ns,
                     uint64_t expected_ns);

/**
 * @brief  Get the real-time class for a given cycle time and jitter spec.
 * @param  cycle_time_ns  Cycle time in ns.
 * @param  jitter_ns      Max allowed jitter in ns.
 * @return                Real-time class (A, B, or C).
 */
rt_class_t timing_rt_class(uint32_t cycle_time_ns, uint64_t jitter_ns);

/**
 * @brief  Get real-time class name string.
 * @param  cls  Class enum.
 * @return      Static string.
 */
const char *timing_rt_class_name(rt_class_t cls);

/**
 * @brief  Calculate inter-frame gap for a given link speed.
 * @param  link_speed_mbps  Link speed.
 * @return                  IPG in nanoseconds.
 */
uint32_t timing_ipg_ns(uint16_t link_speed_mbps);

#ifdef __cplusplus
}
#endif

#endif /* FIELDBUS_TIMING_H */