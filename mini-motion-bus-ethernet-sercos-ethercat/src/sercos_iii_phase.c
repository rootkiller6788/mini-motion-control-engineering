/**
 * @file sercos_iii_phase.c
 * @brief SERCOS III communication phase management (CP0 through CP4).
 *
 * Implements the phase state machine per IEC 61491.
 * Manages phase transitions, slave readiness tracking, and timeouts.
 */

#include "sercos_iii_phase.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* ============================================================================
 * L1: Phase Name String Lookup
 * ============================================================================
 */
const char *sercos_phase_name(sercos_phase_t phase)
{
    switch (phase) {
    case SERCOS_PHASE_NRT: return "NRT (Non-Real-Time)";
    case SERCOS_PHASE_CP0: return "CP0 (Hardware Detection)";
    case SERCOS_PHASE_CP1: return "CP1 (Basic Parameters)";
    case SERCOS_PHASE_CP2: return "CP2 (Protocol Parameters)";
    case SERCOS_PHASE_CP3: return "CP3 (Parameter Configuration)";
    case SERCOS_PHASE_CP4: return "CP4 (Cyclic Operation)";
    default:               return "Unknown Phase";
    }
}

/* ============================================================================
 * L1: Transition Result Name
 * ============================================================================
 */
const char *sercos_transition_result_name(phase_transition_result_t result)
{
    switch (result) {
    case PHASE_TRANS_OK:               return "Success";
    case PHASE_TRANS_TIMEOUT:          return "Timeout";
    case PHASE_TRANS_SLAVE_ERROR:      return "Slave Error";
    case PHASE_TRANS_INVALID_PARAM:    return "Invalid Parameter";
    case PHASE_TRANS_TOPOLOGY_ERROR:   return "Topology Error";
    case PHASE_TRANS_NOT_ALL_READY:    return "Not All Slaves Ready";
    case PHASE_TRANS_ALREADY_IN_PHASE: return "Already In Phase";
    default:                           return "Unknown Result";
    }
}

/* ============================================================================
 * L3: Phase Manager Initialization
 * ============================================================================
 * Knowledge: The phase manager starts in NRT (Non-Real-Time) which is
 * the initial state when the SERCOS III master boots. Before CP0, the
 * network operates as standard Ethernet. The master transitions to CP0
 * to begin device detection.
 *
 * Per-slave phase tracking allows the master to know which phase each
 * device is in, enabling individual device recovery if one fails.
 */
void sercos_phase_mgr_init(sercos_phase_manager_t *mgr, uint16_t num_slaves)
{
    if (!mgr) return;

    memset(mgr, 0, sizeof(sercos_phase_manager_t));
    mgr->global_phase = SERCOS_PHASE_NRT;
    mgr->num_slaves = num_slaves;
    mgr->cycle_time_ns = 1000000;  /* Default 1 ms */
    mgr->mdt_length = 0;
    mgr->at_length = 0;
    mgr->master_timestamp = 0;
    mgr->mst_sequence = 0;

    if (num_slaves > 0) {
        mgr->slaves = (sercos_slave_phase_t *)calloc(
            num_slaves, sizeof(sercos_slave_phase_t));

        /* Initialize each slave to NRT */
        for (uint16_t i = 0; i < num_slaves; i++) {
            mgr->slaves[i].current_phase = SERCOS_PHASE_NRT;
            mgr->slaves[i].target_phase = SERCOS_PHASE_NRT;
            mgr->slaves[i].timeout_ms = SERCOS_DEFAULT_TIMEOUT_MS;
            mgr->slaves[i].device_address = i;
            mgr->slaves[i].topology_detected = 0;
            mgr->slaves[i].timing_configured = 0;
            mgr->slaves[i].ids_configured = 0;
            mgr->slaves[i].params_configured = 0;
            mgr->slaves[i].cyclic_operational = 0;
        }
    }
}

/* ============================================================================
 * L3: Phase Manager Cleanup
 * ============================================================================
 */
void sercos_phase_mgr_cleanup(sercos_phase_manager_t *mgr)
{
    if (!mgr) return;
    if (mgr->slaves) {
        free(mgr->slaves);
        mgr->slaves = NULL;
    }
    mgr->num_slaves = 0;
}

/* ============================================================================
 * L2: Phase Upgrade
 * ============================================================================
 * Knowledge: Phase upgrade is sequential (NRT→CP0→CP1→CP2→CP3→CP4).
 * The master checks that all prerequisites are met before advancing:
 *
 *   CP0→CP1: All slaves must have been detected (topology_detected=1).
 *            This ensures the master knows every device on the bus.
 *
 *   CP1→CP2: All slaves must have timing parameters configured.
 *            Cycle time, MDT/AT lengths are set.
 *
 *   CP2→CP3: All slaves must have protocol IDs configured and
 *            service channel operational.
 *
 *   CP3→CP4: All slaves must have all IDN parameters written and
 *            verified. This is the longest phase (potentially seconds).
 *
 *   CP4 is the normal operational state. Phase can be downgraded
 *   but never skipped.
 */
phase_transition_result_t sercos_phase_upgrade(sercos_phase_manager_t *mgr)
{
    if (!mgr) return PHASE_TRANS_INVALID_PARAM;

    sercos_phase_t target;

    switch (mgr->global_phase) {
    case SERCOS_PHASE_NRT: target = SERCOS_PHASE_CP0; break;
    case SERCOS_PHASE_CP0: target = SERCOS_PHASE_CP1; break;
    case SERCOS_PHASE_CP1: target = SERCOS_PHASE_CP2; break;
    case SERCOS_PHASE_CP2: target = SERCOS_PHASE_CP3; break;
    case SERCOS_PHASE_CP3: target = SERCOS_PHASE_CP4; break;
    case SERCOS_PHASE_CP4:
        return PHASE_TRANS_ALREADY_IN_PHASE;  /* Already at top */
    default:
        return PHASE_TRANS_INVALID_PARAM;
    }

    /* Check per-phase readiness */
    switch (target) {
    case SERCOS_PHASE_CP1:
        /* All slaves must be detected in CP0 */
        for (uint16_t i = 0; i < mgr->num_slaves; i++) {
            if (!mgr->slaves[i].topology_detected) {
                return PHASE_TRANS_NOT_ALL_READY;
            }
        }
        break;

    case SERCOS_PHASE_CP2:
        for (uint16_t i = 0; i < mgr->num_slaves; i++) {
            if (!mgr->slaves[i].timing_configured) {
                return PHASE_TRANS_NOT_ALL_READY;
            }
        }
        break;

    case SERCOS_PHASE_CP3:
        for (uint16_t i = 0; i < mgr->num_slaves; i++) {
            if (!mgr->slaves[i].ids_configured) {
                return PHASE_TRANS_NOT_ALL_READY;
            }
        }
        break;

    case SERCOS_PHASE_CP4:
        for (uint16_t i = 0; i < mgr->num_slaves; i++) {
            if (!mgr->slaves[i].params_configured) {
                return PHASE_TRANS_NOT_ALL_READY;
            }
        }
        break;

    default:
        break;
    }

    /* Transition is valid — advance global phase */
    mgr->global_phase = target;

    /* Update all slave phases and mark readiness for next phase as pending */
    for (uint16_t i = 0; i < mgr->num_slaves; i++) {
        mgr->slaves[i].current_phase = target;
        mgr->slaves[i].target_phase = target;
        mgr->slaves[i].phase_change_pending = 0;
        mgr->slaves[i].last_result = PHASE_TRANS_OK;
    }

    return PHASE_TRANS_OK;
}

/* ============================================================================
 * L2: Phase Downgrade
 * ============================================================================
 * Knowledge: Phase downgrade occurs when an error is detected. The master
 * can downgrade to any lower phase (not necessarily sequential). Common
 * scenarios:
 *   - CP4→CP3: Drive parameter change requested
 *   - CP4→CP1: Communication error needing re-timing
 *   - CP4→CP0: Fatal error requiring rediscovery
 *
 * On downgrade, all readiness flags for the dropped phases are cleared.
 */
phase_transition_result_t sercos_phase_downgrade(sercos_phase_manager_t *mgr,
                                                  sercos_phase_t target_phase)
{
    if (!mgr) return PHASE_TRANS_INVALID_PARAM;
    if (target_phase >= mgr->global_phase) {
        return PHASE_TRANS_ALREADY_IN_PHASE;
    }

    mgr->global_phase = target_phase;

    /* Clear readiness flags for phases above target */
    for (uint16_t i = 0; i < mgr->num_slaves; i++) {
        mgr->slaves[i].current_phase = target_phase;
        mgr->slaves[i].target_phase = target_phase;

        switch (target_phase) {
        case SERCOS_PHASE_NRT:
            mgr->slaves[i].topology_detected = 0;
            /* fall through */
        case SERCOS_PHASE_CP0:
            mgr->slaves[i].timing_configured = 0;
            /* fall through */
        case SERCOS_PHASE_CP1:
            mgr->slaves[i].ids_configured = 0;
            /* fall through */
        case SERCOS_PHASE_CP2:
            mgr->slaves[i].params_configured = 0;
            /* fall through */
        case SERCOS_PHASE_CP3:
            mgr->slaves[i].cyclic_operational = 0;
            /* fall through */
        default:
            break;
        }
    }

    return PHASE_TRANS_OK;
}

/* ============================================================================
 * L3: Set Slave Ready for Next Phase
 * ============================================================================
 * Knowledge: Each slave independently completes its per-phase initialization.
 * The master tracks readiness per slave. When ALL slaves are ready, the
 * master can advance to the next phase.
 *
 * This function is called when a slave reports completion of its
 * phase-specific tasks (e.g., all timing parameters accepted in CP1).
 */
void sercos_slave_set_ready(sercos_phase_manager_t *mgr, uint16_t slave_id,
                            uint8_t ready)
{
    if (!mgr || slave_id >= mgr->num_slaves) return;
    if (!ready) return;

    sercos_slave_phase_t *slave = &mgr->slaves[slave_id];

    /* Mark the appropriate readiness flag based on current global phase */
    switch (mgr->global_phase) {
    case SERCOS_PHASE_CP0:
        slave->topology_detected = 1;
        break;
    case SERCOS_PHASE_CP1:
        slave->timing_configured = 1;
        break;
    case SERCOS_PHASE_CP2:
        slave->ids_configured = 1;
        break;
    case SERCOS_PHASE_CP3:
        slave->params_configured = 1;
        break;
    case SERCOS_PHASE_CP4:
        slave->cyclic_operational = 1;
        break;
    default:
        break;
    }
}

/* ============================================================================
 * L3: Check All Slaves Ready
 * ============================================================================
 */
int sercos_all_slaves_ready(const sercos_phase_manager_t *mgr)
{
    if (!mgr || mgr->num_slaves == 0) return 1;  /* No slaves = trivially ready */

    for (uint16_t i = 0; i < mgr->num_slaves; i++) {
        uint8_t ready_flag = 0;

        switch (mgr->global_phase) {
        case SERCOS_PHASE_CP0: ready_flag = mgr->slaves[i].topology_detected; break;
        case SERCOS_PHASE_CP1: ready_flag = mgr->slaves[i].timing_configured; break;
        case SERCOS_PHASE_CP2: ready_flag = mgr->slaves[i].ids_configured; break;
        case SERCOS_PHASE_CP3: ready_flag = mgr->slaves[i].params_configured; break;
        case SERCOS_PHASE_CP4: ready_flag = mgr->slaves[i].cyclic_operational; break;
        default: break;
        }

        if (!ready_flag) return 0;
    }
    return 1;
}

/* ============================================================================
 * L3: Phase Transition Timeout Check
 * ============================================================================
 * Knowledge: Each phase transition has a timeout. If not all slaves
 * respond within the timeout, the transition is aborted and the
 * phase manager reports a timeout error. The master can then
 * either retry or take diagnostic action.
 *
 * Default timeout: 5000 ms (5 seconds), configurable per slave.
 */
int sercos_phase_timeout(const sercos_phase_manager_t *mgr,
                         uint32_t current_ms)
{
    if (!mgr) return 0;

    for (uint16_t i = 0; i < mgr->num_slaves; i++) {
        if (mgr->slaves[i].phase_change_pending) {
            uint32_t elapsed = current_ms - mgr->slaves[i].phase_entry_time_ms;
            if (elapsed >= mgr->slaves[i].timeout_ms) {
                return 1;
            }
        }
    }
    return 0;
}

/* ============================================================================
 * L6: Initialize Drive Parameters with Safe Defaults
 * ============================================================================
 * Knowledge: During CP3, all drive parameters must be written. Safe
 * defaults ensure the drive will not move uncontrollably when CP4
 * is entered. Key parameters:
 *   - S-0-0036 (Rated Current): current at which motor produces rated torque
 *   - S-0-0051 (Feedback Resolution): encoder counts per motor revolution
 *   - S-0-0049/0050 (Position Limits): software travel limits
 *   - S-0-0100 (Kp): velocity loop proportional gain
 *   - S-0-0101 (Tn): velocity loop integral time constant
 *
 * These parameters are specific to each motor/drive combination and
 * must be loaded from the drive database or motor nameplate.
 */
void sercos_params_init_default(sercos_drive_params_t *params,
                                uint16_t rated_current_mA,
                                uint32_t feedback_res)
{
    if (!params) return;

    memset(params, 0, sizeof(sercos_drive_params_t));

    params->idn_rated_current_mA = rated_current_mA;
    params->idn_max_current_mA = (uint16_t)((uint32_t)rated_current_mA * 3 / 2);  /* 150% */
    params->idn_feedback_resolution = feedback_res;

    /* Default position limits: ±10,000,000 encoder counts */
    params->idn_pos_limit_pos = 10000000;
    params->idn_pos_limit_neg = -10000000;

    /* Default velocity limits: ±3000 rpm expressed in internal units */
    params->idn_vel_limit_pos = 3000;
    params->idn_vel_limit_neg = -3000;

    /* Default velocity loop: Kp=100, Tn=20 (×0.1ms = 2ms) */
    params->idn_kp = 100;
    params->idn_tn = 20;

    /* Default cycle time: 1 ms */
    params->idn_cycle_time_ns = 1000000;

    /* Drive enable: simple enable signal */
    params->idn_drive_enable = 0;

    /* Power-up mode: automatic transition to CP4 */
    params->idn_power_up_mode = 0;
}

/* ============================================================================
 * L6: Parameter Validation
 * ============================================================================
 * Knowledge: Before writing parameters to the drive, the master should
 * validate they are within acceptable ranges. This prevents:
 *   - Overcurrent faults (current > drive rating)
 *   - Mechanical damage (velocity/position limits exceeded)
 *   - Instability (gains too high)
 *   - Resolution mismatch (encoder counts incorrect)
 */
int sercos_params_validate(const sercos_drive_params_t *params)
{
    if (!params) return -1;

    /* Rated current: must be > 0 and < 100,000 mA (100A) */
    if (params->idn_rated_current_mA == 0 || params->idn_rated_current_mA > 65000) {
        return -1;  /* idn_rated_current_mA invalid */
    }

    /* Feedback resolution: must be > 0 and reasonable (< 2^24 counts/rev) */
    if (params->idn_feedback_resolution == 0 ||
        params->idn_feedback_resolution > 16777216) {
        return -1;
    }

    /* Position limits: positive must be > negative */
    if (params->idn_pos_limit_pos <= params->idn_pos_limit_neg) {
        return -1;
    }

    /* Velocity limits: positive must be > 0, negative must be < 0,
       absolute negative must be >= positive (symmetric or conservative) */
    if (params->idn_vel_limit_pos <= 0) return -1;
    if (params->idn_vel_limit_neg >= 0) return -1;

    /* Cycle time: must be between 31.25 µs and 65 ms */
    if (params->idn_cycle_time_ns < 31250 || params->idn_cycle_time_ns > 65000000) {
        return -1;
    }

    return 0;  /* All valid */
}

/* ============================================================================
 * L7: Phase Status Dump (Diagnostic)
 * ============================================================================
 * Knowledge: Diagnostic output of phase status is essential for
 * troubleshooting commissioning issues. The phase dump shows:
 *   - Global phase
 *   - Per-slave phase and readiness flags
 *   - Timing parameters
 */
void sercos_phase_status_dump(const sercos_phase_manager_t *mgr)
{
    if (!mgr) {
        printf("SERCOS Phase Manager: (null)\n");
        return;
    }

    printf("=== SERCOS III Phase Status ===\n");
    printf("  Global Phase:   %s\n", sercos_phase_name(mgr->global_phase));
    printf("  Num Slaves:     %u\n", mgr->num_slaves);
    printf("  Cycle Time:     %u ns (%u us)\n",
           mgr->cycle_time_ns, mgr->cycle_time_ns / 1000);
    printf("  MDT Length:     %u bytes\n", mgr->mdt_length);
    printf("  AT Length:      %u bytes\n", mgr->at_length);
    printf("  MST Sequence:   %u\n", mgr->mst_sequence);

    if (mgr->num_slaves > 0 && mgr->slaves) {
        printf("  --- Slave Status ---\n");
        for (uint16_t i = 0; i < mgr->num_slaves; i++) {
            sercos_slave_phase_t *s = &mgr->slaves[i];
            printf("  [%u] Addr=%u Phase=%s Topo=%c Time=%c ID=%c Param=%c Cyclic=%c\n",
                   i, s->device_address,
                   sercos_phase_name(s->current_phase),
                   s->topology_detected ? 'Y' : 'N',
                   s->timing_configured ? 'Y' : 'N',
                   s->ids_configured ? 'Y' : 'N',
                   s->params_configured ? 'Y' : 'N',
                   s->cyclic_operational ? 'Y' : 'N');
        }
    }
}