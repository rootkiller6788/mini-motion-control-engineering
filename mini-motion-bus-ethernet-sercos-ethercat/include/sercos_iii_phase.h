/**
 * @file sercos_iii_phase.h
 * @brief SERCOS III communication phase management (CP0 through CP4).
 *
 * Knowledge Coverage:
 *   L1 - Five communication phases (CP0–CP4) definitions
 *   L2 - Phase progression concept: stepwise device discovery and configuration
 *   L3 - Phase transition handshakes, timeout management, error handling
 *   L4 - IEC 61491 phase specification
 *   L6 - Drive commissioning workflow through phases CP0→CP4
 *
 * Reference: IEC 61491 Ed. 2 — SERCOS III Communication Phases
 *
 * 9-School Curriculum Map:
 *   - RWTH Aachen Industrial Control Systems — SERCOS drive commissioning
 *   - Berkeley EE C128 Mechatronics — real-time bus initialization sequence
 */

#ifndef SERCOS_III_PHASE_H
#define SERCOS_III_PHASE_H

#include "fieldbus_common.h"
#include "sercos_iii_frame.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: SERCOS III Communication Phases
 * ============================================================================
 * SERCOS III devices progress through five phases during initialization:
 *
 *   NRT (Non-Real-Time): Standard Ethernet, no real-time guarantees.
 *        Used for initial device discovery via DHCP/BOOTP, firmware updates.
 *
 *   CP0 — Hardware Detection: Master detects topology by sending MST.
 *        Each slave registers its presence. MAC addresses collected.
 *
 *   CP1 — Basic Parameters: Telegram timing parameters configured.
 *        Cycle time, MDT/AT lengths, device addresses assigned.
 *
 *   CP2 — Protocol Parameters: Communication parameters negotiated.
 *        Service channel enabled, device IDs assigned, topology confirmed.
 *
 *   CP3 — Parameter Configuration: Drive/power-specific parameters set.
 *        All IDN parameters written (motor data, limits, tuning).
 *        This is where the actual drive commissioning happens.
 *
 *   CP4 — Cyclic Operation: Real-time data exchange active.
 *        Normal operation. MDT/AT exchange every cycle.
 *        Drive control word active.
 *
 * Phase transitions are sequential: CP0→CP1→CP2→CP3→CP4.
 * Phase downgrade (e.g., CP4→CP3) is possible on error.
 */

typedef enum {
    SERCOS_PHASE_NRT = 0,  /**< Non-Real-Time (standard Ethernet) */
    SERCOS_PHASE_CP0 = 1,  /**< Hardware detection */
    SERCOS_PHASE_CP1 = 2,  /**< Basic parameters (timing) */
    SERCOS_PHASE_CP2 = 3,  /**< Protocol parameters (IDs) */
    SERCOS_PHASE_CP3 = 4,  /**< Parameter configuration (commissioning) */
    SERCOS_PHASE_CP4 = 5   /**< Cyclic operation (normal run) */
} sercos_phase_t;

/* ============================================================================
 * L2: Phase Transition Management
 * ============================================================================
 */
typedef enum {
    PHASE_TRANS_OK               = 0,  /**< Transition successful */
    PHASE_TRANS_TIMEOUT          = 1,  /**< Slave did not respond in time */
    PHASE_TRANS_SLAVE_ERROR      = 2,  /**< Slave reported error */
    PHASE_TRANS_INVALID_PARAM    = 3,  /**< Parameter out of range */
    PHASE_TRANS_TOPOLOGY_ERROR   = 4,  /**< Topology mismatch detected */
    PHASE_TRANS_NOT_ALL_READY    = 5,  /**< Not all slaves ready for next phase */
    PHASE_TRANS_ALREADY_IN_PHASE = 6   /**< Already in requested phase */
} phase_transition_result_t;

#define SERCOS_DEFAULT_TIMEOUT_MS    5000  /**< Default phase transition timeout (ms) */
#define SERCOS_CP3_MAX_RETRIES       3     /**< Max parameter write retries in CP3 */

/* ============================================================================
 * L3: Phase State Machine for a Single Slave
 * ============================================================================
 */
typedef struct {
    sercos_phase_t   current_phase;       /**< Current communication phase */
    sercos_phase_t   target_phase;        /**< Requested target phase */
    uint32_t         phase_entry_time_ms; /**< Timestamp when entered current phase */
    uint32_t         timeout_ms;          /**< Phase transition timeout */
    uint8_t          phase_change_pending; /**< 1 if transition in progress */
    phase_transition_result_t last_result; /**< Result of last transition attempt */
    uint16_t         error_idn;           /**< IDN that caused error (0 if none) */

    /* Device-specific phase status */
    uint16_t         device_address;      /**< Assigned device address */
    uint8_t          topology_detected;   /**< 1 if CP0 completed for this device */
    uint8_t          timing_configured;   /**< 1 if CP1 completed */
    uint8_t          ids_configured;      /**< 1 if CP2 completed */
    uint8_t          params_configured;   /**< 1 if CP3 completed */
    uint8_t          cyclic_operational;  /**< 1 if CP4 active */
} sercos_slave_phase_t;

/* ============================================================================
 * L3: Master-side Phase Manager
 * ============================================================================
 * The master coordinates phase transitions across all slaves.
 * All slaves must be ready before the master advances to the next phase.
 */
typedef struct {
    sercos_phase_t            global_phase;     /**< Current global phase */
    uint16_t                  num_slaves;       /**< Number of known slaves */
    sercos_slave_phase_t     *slaves;           /**< Per-slave phase state array */
    uint32_t                  cycle_time_ns;    /**< Configured cycle time (ns) */
    uint16_t                  mdt_length;       /**< Configured MDT length */
    uint16_t                  at_length;        /**< Configured AT length */
    uint32_t                  master_timestamp; /**< Master cycle generation time */
    uint16_t                  mst_sequence;     /**< MST sequence number */
} sercos_phase_manager_t;

/* ============================================================================
 * L6: Parameter Configuration Records for CP3
 * ============================================================================
 * During CP3, the master writes a sequence of IDN parameters to each drive.
 * Standard parameters include motor type, rated current, feedback resolution,
 * velocity/position limits, and control loop gains.
 */

/** Commonly configured parameters during CP3. */
typedef struct {
    uint16_t idn_rated_current_mA;     /**< S-0-0036: Motor rated current (mA) */
    uint16_t idn_max_current_mA;       /**< S-0-0038: Max motor current (mA) */
    uint32_t idn_feedback_resolution;  /**< S-0-0051: Feedback resolution (counts/rev) */
    int32_t  idn_pos_limit_pos;        /**< S-0-0049: Positive position limit */
    int32_t  idn_pos_limit_neg;        /**< S-0-0050: Negative position limit */
    int32_t  idn_vel_limit_pos;        /**< S-0-0091: Bipolar velocity limit */
    int32_t  idn_vel_limit_neg;        /**< S-0-0092: Bipolar velocity limit (negative) */
    uint16_t idn_kp;                   /**< S-0-0100: Velocity loop proportional gain */
    uint16_t idn_tn;                   /**< S-0-0101: Velocity loop integral time (0.1 ms) */
    uint32_t idn_cycle_time_ns;        /**< S-0-0002: Communication cycle time (ns) */
    uint16_t idn_drive_enable;         /**< S-0-0034: Drive enable signal config */
    uint16_t idn_power_up_mode;        /**< S-0-0040: Power-up mode setting */
} sercos_drive_params_t;

/* ============================================================================
 * API: Phase Management Functions
 * ============================================================================
 */

/**
 * @brief  Get string name for a SERCOS communication phase.
 * @param  phase  Phase enum value.
 * @return        Static string.
 */
const char *sercos_phase_name(sercos_phase_t phase);

/**
 * @brief  Get string name for a transition result.
 * @param  result  Result enum.
 * @return         Static string.
 */
const char *sercos_transition_result_name(phase_transition_result_t result);

/**
 * @brief  Initialize a master phase manager.
 *
 * L3: Sets up the phase manager with NRT as starting phase.
 *     Allocates per-slave state arrays.
 *
 * @param  mgr         Phase manager.
 * @param  num_slaves  Number of slaves in topology.
 */
void sercos_phase_mgr_init(sercos_phase_manager_t *mgr, uint16_t num_slaves);

/**
 * @brief  Free resources allocated by phase manager.
 * @param  mgr  Phase manager.
 */
void sercos_phase_mgr_cleanup(sercos_phase_manager_t *mgr);

/**
 * @brief  Attempt phase transition to the next phase.
 *
 * L2: This function checks that all slaves are ready, then increments
 *     the global phase. Each slave's readiness depends on the phase:
 *       CP0→CP1: All slaves topology-detected
 *       CP1→CP2: Timing configured for all slaves
 *       CP2→CP3: IDs configured
 *       CP3→CP4: Parameters configured
 *
 * @param  mgr  Phase manager.
 * @return      Transition result.
 */
phase_transition_result_t sercos_phase_upgrade(sercos_phase_manager_t *mgr);

/**
 * @brief  Downgrade phase (e.g., on error, CP4 → CP3).
 * @param  mgr          Phase manager.
 * @param  target_phase  Target (lower) phase.
 * @return               Transition result.
 */
phase_transition_result_t sercos_phase_downgrade(sercos_phase_manager_t *mgr,
                                                  sercos_phase_t target_phase);

/**
 * @brief  Set a slave's phase readiness flag.
 *
 * L3: As each slave completes its per-phase initialization, the master
 *     marks it ready. Once all slaves are ready, phase can advance.
 *
 * @param  mgr      Phase manager.
 * @param  slave_id  Slave index (0-based).
 * @param  ready    1 = ready for next phase, 0 = not ready.
 */
void sercos_slave_set_ready(sercos_phase_manager_t *mgr, uint16_t slave_id,
                            uint8_t ready);

/**
 * @brief  Check if all slaves are ready for the next phase.
 * @param  mgr  Phase manager.
 * @return      1 if all ready, 0 otherwise.
 */
int sercos_all_slaves_ready(const sercos_phase_manager_t *mgr);

/**
 * @brief  Check if a phase transition timeout has occurred.
 *
 * L3: Each phase transition has a configurable timeout.
 *     If not all slaves respond within the timeout, the transition fails.
 *
 * @param  mgr         Phase manager.
 * @param  current_ms  Current system time in ms.
 * @return             1 if timed out, 0 otherwise.
 */
int sercos_phase_timeout(const sercos_phase_manager_t *mgr,
                         uint32_t current_ms);

/**
 * @brief  Initialize drive parameters with safe defaults.
 *
 * L6: Typical CP3 parameter defaults for a servo drive:
 *     - Cycle time: 1 ms (1 kHz)
 *     - Current limits: conservative (50% of rated)
 *     - Position limits: ±1000000 encoder counts
 *     - Velocity loop: Kp=100, Tn=20 (0.1 ms units → 2 ms)
 *
 * @param  params             Drive parameters structure.
 * @param  rated_current_mA   Motor rated current.
 * @param  feedback_res       Encoder resolution (counts/rev).
 */
void sercos_params_init_default(sercos_drive_params_t *params,
                                uint16_t rated_current_mA,
                                uint32_t feedback_res);

/**
 * @brief  Validate that parameters are within acceptable ranges.
 *
 * L6: Basic range checking for safety-critical parameters before
 *     writing to the drive.
 *
 * @param  params  Parameters to validate.
 * @return         0 if all valid, -1 with idn_rated_current_mA set to the
 *                 invalid parameter index.
 */
int sercos_params_validate(const sercos_drive_params_t *params);

/**
 * @brief  Dump the current phase status for all slaves (diagnostic).
 * @param  mgr  Phase manager.
 */
void sercos_phase_status_dump(const sercos_phase_manager_t *mgr);

#ifdef __cplusplus
}
#endif

#endif /* SERCOS_III_PHASE_H */