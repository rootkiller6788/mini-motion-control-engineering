/**
 * @file ethercat_dc.h
 * @brief EtherCAT Distributed Clocks (DC) synchronization.
 *
 * Knowledge Coverage:
 *   L1 - DC register layout, system time format, reference clock concept
 *   L2 - Propagation delay measurement, offset compensation, drift compensation
 *   L3 - DC algorithm: delay measurement → offset calculation → speed counter
 *   L4 - IEEE 1588 Precision Time Protocol (PTP) influence on DC design
 *   L5 - Two-step clock synchronization algorithm (IEC 61158 Type 12 Annex D)
 *
 * Reference: ETG.1000.4 Section 8 — Distributed Clocks
 *            ETG.1020 — EtherCAT Protocol Enhancements
 *            IEEE 1588-2008 Precision Time Protocol (conceptual basis)
 *
 * 9-School Curriculum Map:
 *   - MIT 6.302 Feedback Systems — clock drift and synchronization
 *   - Stanford EE392 Industrial AI — precision timing for multi-axis control
 *   - Berkeley EE C128 Mechatronics — synchronized distributed control
 */

#ifndef ETHERCAT_DC_H
#define ETHERCAT_DC_H

#include "fieldbus_common.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: DC Register Map (ESC Registers 0x0900–0x09FF)
 * ============================================================================
 * The Distributed Clocks subsystem provides a common time base across all
 * slaves. One slave serves as the Reference Clock (usually the first DC-capable
 * slave). All other slaves synchronize to this reference.
 *
 * System Time: 64-bit (32-bit seconds since 2000-01-01 + 32-bit nanoseconds).
 * Resolution: 1 ns. The 32-bit nanosecond field wraps at 1e9 (1 second).
 */

#define DC_REG_RECEIVE_TIME_0      0x0900  /**< Receive time of DC sync frame (32-bit) */
#define DC_REG_RECEIVE_TIME_1      0x0904  /**< Receive time at reference clock (32-bit) */
#define DC_REG_SYSTEM_TIME_0       0x0910  /**< System time local copy (32-bit seconds) */
#define DC_REG_SYSTEM_TIME_1       0x0914  /**< System time nanoseconds */
#define DC_REG_SYSTEM_TIME_DELAY   0x0928  /**< Propagation delay from ref clock (32-bit ns) */
#define DC_REG_SYSTEM_TIME_OFFSET  0x092C  /**< Local time offset to ref clock (signed 32-bit ns) */
#define DC_REG_SPEED_COUNTER_START 0x0930  /**< Speed counter start value */
#define DC_REG_SPEED_COUNTER_DIFF  0x0934  /**< Speed counter difference (drift) */
#define DC_REG_SYNC_ACTIVATION     0x0980  /**< DC sync activation register */
#define DC_REG_SYNC_CYCLE_TIME     0x0984  /**< DC cycle time (SYNC0 period) */
#define DC_REG_SYNC0_CYCLE_TIME    0x09A0  /**< SYNC0 cycle time */
#define DC_REG_SYNC1_CYCLE_TIME    0x09A4  /**< SYNC1 cycle time */
#define DC_REG_LATCH0_TIME         0x09B0  /**< Latch 0 timestamp */
#define DC_REG_LATCH1_TIME         0x09B4  /**< Latch 1 timestamp */

/* ============================================================================
 * L1: DC System Time Structure
 * ============================================================================
 * EtherCAT System Time epoch: 2000-01-01 00:00:00.000000000 UTC.
 * Format: 32-bit seconds (unsigned) + 32-bit nanoseconds (0–999,999,999).
 */

typedef struct {
    uint32_t seconds;      /**< Seconds since 2000-01-01 epoch */
    uint32_t nanoseconds;  /**< Nanosecond fraction (0–999,999,999) */
} dc_system_time_t;

/** DC time represented as signed 64-bit nanosecond offset from reference.
 *  Used for offset/delay compensation calculations.
 */
typedef int64_t dc_time_ns_t;

/* ============================================================================
 * L1: DC Slave Configuration
 * ============================================================================
 */
typedef enum {
    DC_MODE_FREERUN    = 0,  /**< No synchronization, free-running local clock */
    DC_MODE_SYNCHRON   = 1,  /**< Synchronized to reference clock (standard DC) */
    DC_MODE_REFERENCE  = 2   /**< This slave is the reference clock */
} dc_mode_t;

/** DC synchronization control/activation (register 0x0980 bitfield). */
#define DC_SYNC_ACT_ENA_SYNC0      0x01  /**< Enable SYNC0 output */
#define DC_SYNC_ACT_ENA_SYNC1      0x02  /**< Enable SYNC1 output */
#define DC_SYNC_ACT_SYNC_LATCH     0x04  /**< Sync latch on SYNC0 */
#define DC_SYNC_ACT_AUTO_ACTIVATE  0x08  /**< Auto-activate on operational */
#define DC_SYNC_ACT_PDI_SYNC       0x10  /**< Sync PDI to SYNC0 event */

/** DC-specific state for a single slave. */
typedef struct {
    dc_mode_t     mode;                    /**< Current DC operating mode */
    uint8_t       dc_supported;            /**< Non-zero if ESC has DC hardware */

    /* System time registers */
    uint32_t      receive_time_sync;       /**< Timestamp when sync frame received (0x0900) */
    uint32_t      receive_time_ref;        /**< Receive time at reference slave (0x0904) */
    dc_system_time_t system_time;          /**< Current system time (0x0910+0x0914) */

    /* Compensation values */
    int32_t       propagation_delay;       /**< Delay from ref clock to this slave (ns, 0x0928) */
    int32_t       time_offset;             /**< Offset to ref clock (signed ns, 0x092C) */
    int32_t       speed_counter_diff;      /**< Speed counter drift (0x0934) */

    /* Configuration */
    uint32_t      sync_cycle_time;         /**< SYNC0 cycle time in ns (0x09A0) */
    uint16_t      sync_activation;         /**< Sync activation flags (0x0980) */

    /* Measured values */
    uint32_t      local_clock_freq_hz;     /**< Estimated local oscillator frequency */
    int32_t       drift_ppb;               /**< Measured drift in parts-per-billion */

} dc_slave_t;

/* ============================================================================
 * L3: Propagation Delay Measurement (ETG.1000.4 Section 8.3)
 * ============================================================================
 * The master measures the round-trip delay to each slave:
 *   1. Send broadcast write to 0x0900 (latch receive time) on all slaves
 *   2. Read back 0x0900 from each slave = local time when frame arrived
 *   3. For each slave pair (n and n-1):
 *      delay_n = delay_{n-1} + (t_n_local - t_{n-1}_local) / 2
 *
 * The reference clock (first DC slave) has delay = 0.
 *
 * Structure for the delay measurement process.
 */
typedef struct {
    uint8_t    num_slaves;                    /**< Number of slaves in topology */
    dc_time_ns_t *propagation_delays;         /**< Array[num_slaves] of measured delays */
    uint32_t   *receive_times;                /**< Array[num_slaves] of raw timestamps */
    uint8_t    reference_slave_index;         /**< Index of reference clock slave */
    int64_t    round_trip_base_ns;            /**< Base round-trip time (master→ref→master) */
} dc_delay_measurement_t;

/* ============================================================================
 * L5: DC Drift Compensation
 * ============================================================================
 * Even after initial synchronization, clock oscillators drift apart.
 * EtherCAT DC compensates for drift using a speed counter mechanism:
 *   - The reference clock sends periodic SYNC frames
 *   - Each slave compares its local time with the reference time
 *   - The speed counter adjusts the local clock frequency
 *
 * Drift rate: typical crystal oscillators drift 10–50 ppm.
 * DC target accuracy: < 1 μs between any two slaves.
 */

/** Drift compensation state. */
typedef struct {
    double   drift_rate_ppm;        /**< Measured drift rate (ppm) */
    uint32_t correction_interval_us;/**< Interval between drift corrections (µs) */
    int32_t  cumulative_drift_ns;   /**< Accumulated uncorrected drift (ns) */
    uint8_t  drift_stable;          /**< 1 if drift is below acceptable threshold */
} dc_drift_comp_t;

/* ============================================================================
 * API: DC Functions
 * ============================================================================
 */

/**
 * @brief  Initialize a DC slave structure with default values.
 * @param  dc         DC slave structure.
 * @param  has_dc_hw  Non-zero if slave supports DC hardware.
 */
void dc_slave_init(dc_slave_t *dc, uint8_t has_dc_hw);

/**
 * @brief  Set the system time on a slave.
 *
 * L2: During initialization, the master sets all slave clocks to an initial
 *     common system time. After that, the DC mechanism maintains sync.
 *
 * @param  dc    DC slave.
 * @param  time  System time to set.
 */
void dc_set_system_time(dc_slave_t *dc, dc_system_time_t time);

/**
 * @brief  Get current system time estimate as nanoseconds since epoch.
 * @param  time  System time structure.
 * @return       Total nanoseconds.
 */
uint64_t dc_systime_to_ns(const dc_system_time_t *time);

/**
 * @brief  Compare two system times, returning difference in ns (t2 - t1).
 * @param  t1  First time.
 * @param  t2  Second time.
 * @return     Signed difference in nanoseconds.
 */
int64_t dc_systime_diff(const dc_system_time_t *t1, const dc_system_time_t *t2);

/**
 * @brief  Initialize delay measurement structure.
 *
 * L3: Pre-allocates arrays for storing per-slave receive times and delays.
 *     Caller must free with dc_delay_measurement_cleanup().
 *
 * @param  meas        Measurement structure to initialize.
 * @param  num_slaves  Number of slaves in topology.
 */
void dc_delay_measure_init(dc_delay_measurement_t *meas, uint8_t num_slaves);

/**
 * @brief  Calculate propagation delays from raw receive timestamps.
 *
 * L5: Core DC algorithm: Given the timestamp when each slave latched the
 *     broadcast write frame, compute the forward-path delay from
 *     reference clock to each slave.
 *
 * Algorithm (per ETG.1000.4 §8.3):
 *   delay[0] = (t_ref - t_send) for reference slave
 *   for each subsequent slave i:
 *     delay[i] = delay[i-1] + (t[i] - t[i-1])
 *   Propagation delay to slave = delay[i] - delay[reference]
 *
 * @param  meas        Delay measurement with receive times populated.
 * @param  dc_slaves   Array of DC slaves (length = num_slaves).
 * @return             0 on success.
 */
int dc_calc_propagation_delays(dc_delay_measurement_t *meas,
                               dc_slave_t *dc_slaves);

/**
 * @brief  Compute the time offset required for a slave to sync to reference.
 *
 * L2: The offset is calculated as:
 *   time_offset = (t_ref_receive - t_slave_receive) + propagation_delay
 * This compensates for both the clock difference and the wire delay.
 *
 * @param  slave_dc           DC state of the slave to synchronize.
 * @param  ref_receive_time   Receive time at reference clock (from 0x0904).
 * @param  propagation_delay  Measured propagation delay to this slave (ns).
 * @return                    Required time offset in ns (written to 0x092C).
 */
int32_t dc_calc_offset(const dc_slave_t *slave_dc, uint32_t ref_receive_time,
                       int32_t propagation_delay);

/**
 * @brief  Compute drift between two system time measurements.
 *
 * L5: Drift = (t2_local - t1_local) - (t2_ref - t1_ref).
 * Positive drift means local clock is faster than reference.
 *
 * @param  local_t1     First local timestamp.
 * @param  local_t2     Second local timestamp.
 * @param  ref_t1       First reference timestamp.
 * @param  ref_t2       Second reference timestamp.
 * @return              Drift in nanoseconds (positive = local faster).
 */
int64_t dc_calc_drift(dc_system_time_t local_t1, dc_system_time_t local_t2,
                      dc_system_time_t ref_t1, dc_system_time_t ref_t2);

/**
 * @brief  Convert drift in ns over interval to parts-per-billion.
 *
 * L5: ppb = (drift_ns / interval_ns) * 1e9.
 * Typical acceptable range: +/- 100 ppb (0.1 ppm) after compensation.
 *
 * @param  drift_ns     Measured drift (ns).
 * @param  interval_ns  Measurement interval (ns).
 * @return              Drift rate in parts-per-billion.
 */
int32_t dc_drift_to_ppb(int64_t drift_ns, uint64_t interval_ns);

/**
 * @brief  Initialize drift compensation state.
 * @param  comp               Drift compensation structure.
 * @param  correction_interval_us  Correction interval in microseconds.
 */
void dc_drift_comp_init(dc_drift_comp_t *comp, uint32_t correction_interval_us);

/**
 * @brief  Update drift compensation estimate with new measurement.
 * @param  comp        Drift compensation state.
 * @param  drift_ns    New drift measurement (ns).
 * @param  interval_ns Interval over which drift was measured.
 */
void dc_drift_comp_update(dc_drift_comp_t *comp, int64_t drift_ns,
                          uint64_t interval_ns);

/**
 * @brief  Clean up delay measurement structure.
 * @param  meas  Measurement structure to free.
 */
void dc_delay_measure_cleanup(dc_delay_measurement_t *meas);

/**
 * @brief  Calculate minimum achievable DC cycle time.
 *
 * L2: The DC cycle time must be long enough for the master to:
 *   1. Send all process data frames
 *   2. Receive all frames back
 *   3. Compute next outputs
 *
 * @param  num_slaves       Number of slaves.
 * @param  process_data_bytes  Total process data per cycle.
 * @param  link_speed_mbps  Link speed (100 for Fast Ethernet).
 * @return                  Minimum cycle time in microseconds.
 */
uint32_t dc_min_cycle_time(uint8_t num_slaves, uint16_t process_data_bytes,
                           uint16_t link_speed_mbps);

#ifdef __cplusplus
}
#endif

#endif /* ETHERCAT_DC_H */