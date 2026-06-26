/**
 * @file ethercat_coe.c
 * @brief CANopen over EtherCAT (CoE) — SDO protocol and CiA 402 drive profile.
 *
 * Implements CoE mailbox framing, SDO expedited transfers, and the
 * CiA 402 (IEC 61800-7) servo drive state machine.
 *
 * Reference: ETG.5001 — CANopen over EtherCAT
 *            CiA 402 / IEC 61800-7-201 — Drive Profile
 */

#include "ethercat_coe.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ============================================================================
 * L2: SDO Expedited Transfer Initialization
 * ============================================================================
 * Knowledge: An SDO expedited transfer carries up to 4 bytes of data
 * in a single message. The CCS/SCS byte encodes:
 *   - Bit 7-5: Command specifier
 *   - Bit 4-3: Reserved (0)
 *   - Bit 2:   Expedited transfer (1 = expedited)
 *   - Bit 1:   Size indicated (1 = data size follows in bits 3-2 of byte 4)
 *   - Bit 0:   Reserved (0)
 *
 * Expedited is much faster than segmented for small data items.
 */
void coe_sdo_init_upload_expedited(coe_sdo_transfer_t *sdo,
                                   uint16_t index, uint8_t subindex)
{
    if (!sdo) return;
    memset(sdo, 0, sizeof(coe_sdo_transfer_t));

    sdo->command = SDO_CCS_INIT_UPLOAD;  /* Client → Server upload request */
    sdo->index = index;
    sdo->subindex = subindex;
    sdo->data_length = 0;
    sdo->data_size = 0;
    sdo->data = NULL;
    sdo->abort_code = 0;
    sdo->complete = 0;
    sdo->toggle_bit = 0;
}

void coe_sdo_init_download_expedited(coe_sdo_transfer_t *sdo,
                                     uint16_t index, uint8_t subindex,
                                     const uint8_t *data, uint8_t len)
{
    if (!sdo) return;
    memset(sdo, 0, sizeof(coe_sdo_transfer_t));

    if (len > 4) len = 4;  /* Expedited limit */

    sdo->command = SDO_CCS_INIT_DOWNLOAD;
    sdo->index = index;
    sdo->subindex = subindex;
    sdo->data_length = len;
    sdo->data_size = len;
    sdo->abort_code = 0;
    sdo->complete = 1;  /* Expedited is always complete in one message */
    sdo->toggle_bit = 0;

    if (data && len > 0) {
        sdo->data = (uint8_t *)malloc(len);
        if (sdo->data) {
            memcpy(sdo->data, data, len);
        }
    }
}

/* ============================================================================
 * L1: CiA 402 Mode Name Lookup
 * ============================================================================
 */
const char *coe_mode_name(cia402_mode_t mode)
{
    switch (mode) {
    case CIA402_MODE_NO_MODE:          return "No mode";
    case CIA402_MODE_PROFILE_POSITION: return "Profile Position (PP)";
    case CIA402_MODE_VELOCITY:         return "Velocity (VL)";
    case CIA402_MODE_PROFILE_VELOCITY: return "Profile Velocity (PV)";
    case CIA402_MODE_PROFILE_TORQUE:   return "Profile Torque (TQ)";
    case CIA402_MODE_HOMING:           return "Homing (HM)";
    case CIA402_MODE_INTERPOLATED_POS: return "Interpolated Position (IP)";
    case CIA402_MODE_CYCLIC_SYNC_POS:  return "Cyclic Sync Position (CSP)";
    case CIA402_MODE_CYCLIC_SYNC_VEL:  return "Cyclic Sync Velocity (CSV)";
    case CIA402_MODE_CYCLIC_SYNC_TORQUE: return "Cyclic Sync Torque (CST)";
    default:                           return "Unknown mode";
    }
}

/* ============================================================================
 * L1: CiA 402 State Name Lookup
 * ============================================================================
 */
const char *coe_state_name(cia402_state_t state)
{
    switch (state) {
    case CIA402_STATE_NOT_READY:             return "Not Ready to Switch On";
    case CIA402_STATE_SWITCH_ON_DISABLED:    return "Switch On Disabled";
    case CIA402_STATE_READY_TO_SWITCH_ON:    return "Ready to Switch On";
    case CIA402_STATE_SWITCHED_ON:           return "Switched On";
    case CIA402_STATE_OPERATION_ENABLED:     return "Operation Enabled";
    case CIA402_STATE_QUICK_STOP_ACTIVE:     return "Quick Stop Active";
    case CIA402_STATE_FAULT_REACTION_ACTIVE: return "Fault Reaction Active";
    case CIA402_STATE_FAULT:                 return "Fault";
    default:                                 return "Unknown state";
    }
}

/* ============================================================================
 * L3: Decode Drive State from Statusword
 * ============================================================================
 * Knowledge: The CiA 402 statusword encodes the drive state in bits [5:0]:
 *
 *   State               Bits [5:0] = x0xx xxxx (binary)
 *   Not Ready           0000 0000  xxxx xxxx
 *   Switch On Disabled  0100 0000  xxxx xxxx
 *   Ready to Switch On  0010 0001  xxxx xxxx
 *   Switched On         0010 0011  xxxx xxxx
 *   Operation Enabled   0010 0111  xxxx xxxx
 *   Quick Stop Active   0000 0111  xxxx xxxx
 *   Fault Reaction      0000 1111  xxxx xxxx
 *   Fault               0000 1000  xxxx xxxx
 *
 * The key bits are:
 *   Bit 0: Ready to Switch On
 *   Bit 1: Switched On
 *   Bit 2: Operation Enabled
 *   Bit 3: Fault
 *   Bit 4: Voltage Enabled
 *   Bit 5: Quick Stop
 *   Bit 6: Switch On Disabled
 */
cia402_state_t coe_decode_drive_state(uint16_t statusword)
{
    /* Fault check first (highest priority) */
    if (statusword & SW_FAULT) {
        /* Differentiate between Fault and Fault Reaction Active */
        if ((statusword & 0x004F) == 0x000F) {
            return CIA402_STATE_FAULT_REACTION_ACTIVE;
        }
        return CIA402_STATE_FAULT;
    }

    /* Quick Stop Active */
    if ((statusword & 0x006F) == 0x0007) {
        return CIA402_STATE_QUICK_STOP_ACTIVE;
    }

    /* Check state-defining bit patterns */
    /* Bit patterns excluding manufacturer-specific and reserved bits */
    uint16_t state_bits = statusword & 0x006F;

    switch (state_bits) {
    case 0x0000:  /* x0xx 0000 */
        return CIA402_STATE_NOT_READY;
    case 0x0040:  /* x1xx 0000 — Switch On Disabled */
        return CIA402_STATE_SWITCH_ON_DISABLED;
    case 0x0021:  /* x0xx 0001 — Ready to Switch On */
        return CIA402_STATE_READY_TO_SWITCH_ON;
    case 0x0023:  /* x0xx 0011 — Switched On */
        return CIA402_STATE_SWITCHED_ON;
    case 0x0027:  /* x0xx 0111 — Operation Enabled */
        return CIA402_STATE_OPERATION_ENABLED;
    default:
        /* Unknown state pattern — best guess based on dominant bits */
        if (state_bits & 0x0004) return CIA402_STATE_OPERATION_ENABLED;
        if (state_bits & 0x0002) return CIA402_STATE_SWITCHED_ON;
        if (state_bits & 0x0001) return CIA402_STATE_READY_TO_SWITCH_ON;
        if (state_bits & 0x0040) return CIA402_STATE_SWITCH_ON_DISABLED;
        return CIA402_STATE_NOT_READY;
    }
}

/* ============================================================================
 * L3: Build Controlword for State Transition
 * ============================================================================
 * Knowledge: Each state transition requires a specific controlword bit
 * pattern. The drive state machine (DSS) defines transitions based on
 * the CiA 402 specification:
 *
 * Transition                   Controlword Bits [7:0]
 * Shutdown                     xxxx x110  (Voltage=1, QS=1, SV_ON=0)
 * Switch On                    xxxx x111  (Voltage=1, QS=1, SV_ON=1)
 * Disable Voltage              xxxx xx0x  (Voltage=0)
 * Quick Stop                   xxxx x01x  (QS=0)
 * Disable Operation            xxxx 0111  (EO=0, others on)
 * Enable Operation             xxxx 1111  (EO=1, others on)
 * Fault Reset                  x1xx xxxx  (rising edge on bit 7)
 *
 * The bits (as defined in the header):
 *   Bit 0: Switch On
 *   Bit 1: Enable Voltage
 *   Bit 2: Quick Stop
 *   Bit 3: Enable Operation
 *   Bit 7: Fault Reset
 */
int coe_build_controlword(cia402_state_t current_state,
                          cia402_state_t target_state,
                          uint16_t *controlword)
{
    if (!controlword) return -1;

    /* Start with default: no fault reset, remote enabled */
    uint16_t cw = 0x0000;

    switch (current_state) {
    case CIA402_STATE_NOT_READY:
        /* Automatic transition to Switch On Disabled (no command needed) */
        if (target_state == CIA402_STATE_SWITCH_ON_DISABLED) {
            *controlword = 0x0000;
            return 0;  /* Automatic — drive does this on power-up */
        }
        return -1;

    case CIA402_STATE_SWITCH_ON_DISABLED:
        if (target_state == CIA402_STATE_READY_TO_SWITCH_ON) {
            /* Shutdown command: xxxx 0110 */
            cw = CW_QUICK_STOP;  /* Quick Stop = 1 */
            /* Enable Voltage = 0, Switch On = 0 — wait for Shutdown */
            *controlword = cw;
            return 0;
        }
        return -1;

    case CIA402_STATE_READY_TO_SWITCH_ON:
        if (target_state == CIA402_STATE_SWITCHED_ON) {
            /* Switch On: xxxx 0111 */
            cw = CW_SWITCH_ON | CW_ENABLE_VOLTAGE | CW_QUICK_STOP;
            *controlword = cw;
            return 0;
        }
        if (target_state == CIA402_STATE_SWITCH_ON_DISABLED) {
            /* Disable Voltage: xxxx xx00 */
            cw = 0x0000;
            *controlword = cw;
            return 0;
        }
        return -1;

    case CIA402_STATE_SWITCHED_ON:
        if (target_state == CIA402_STATE_OPERATION_ENABLED) {
            /* Enable Operation: xxxx 1111 */
            cw = CW_SWITCH_ON | CW_ENABLE_VOLTAGE | CW_QUICK_STOP | CW_ENABLE_OPERATION;
            *controlword = cw;
            return 0;
        }
        if (target_state == CIA402_STATE_READY_TO_SWITCH_ON) {
            /* Shutdown: xxxx 0110 */
            cw = CW_QUICK_STOP;
            *controlword = cw;
            return 0;
        }
        return -1;

    case CIA402_STATE_OPERATION_ENABLED:
        if (target_state == CIA402_STATE_SWITCHED_ON) {
            /* Disable Operation: xxxx 0111 */
            cw = CW_SWITCH_ON | CW_ENABLE_VOLTAGE | CW_QUICK_STOP;
            /* EO = 0 */
            *controlword = cw;
            return 0;
        }
        if (target_state == CIA402_STATE_READY_TO_SWITCH_ON) {
            /* Shutdown: xxxx 0110 */
            cw = CW_QUICK_STOP;
            *controlword = cw;
            return 0;
        }
        if (target_state == CIA402_STATE_QUICK_STOP_ACTIVE) {
            /* Quick Stop: xxxx 0011 */
            cw = CW_SWITCH_ON | CW_ENABLE_VOLTAGE;
            *controlword = cw;
            return 0;
        }
        return -1;

    case CIA402_STATE_QUICK_STOP_ACTIVE:
        if (target_state == CIA402_STATE_SWITCH_ON_DISABLED) {
            /* Disable Voltage: xxxx xx00 */
            cw = 0x0000;
            *controlword = cw;
            return 0;
        }
        /* After quick stop complete, auto-transitions to Switch On Disabled */
        return -1;

    case CIA402_STATE_FAULT:
        if (target_state == CIA402_STATE_SWITCH_ON_DISABLED) {
            /* Fault Reset: x1xx xxxx */
            cw = CW_FAULT_RESET;
            *controlword = cw;
            return 0;
        }
        return -1;

    case CIA402_STATE_FAULT_REACTION_ACTIVE:
        /* Automatic transition to Fault — no command needed */
        return -1;

    default:
        return -1;
    }
}

/* ============================================================================
 * L1: SDO Abort Code String
 * ============================================================================
 */
const char *coe_abort_str(uint32_t abort_code)
{
    switch (abort_code) {
    case SDO_ABORT_TOGGLE_BIT:       return "Toggle bit not alternated";
    case SDO_ABORT_SDO_TIMEOUT:      return "SDO protocol timeout";
    case SDO_ABORT_UNKNOWN_CMD:      return "Invalid/unknown command specifier";
    case SDO_ABORT_INVALID_BLOCK:    return "Invalid block size";
    case SDO_ABORT_INVALID_SEQ:      return "Invalid sequence number";
    case SDO_ABORT_OUT_OF_MEMORY:    return "Out of memory";
    case SDO_ABORT_UNSUPPORTED:      return "Unsupported access to object";
    case SDO_ABORT_WRITE_ONLY:       return "Attempt to read write-only object";
    case SDO_ABORT_READ_ONLY:        return "Attempt to write read-only object";
    case SDO_ABORT_OBJECT_NOT_FOUND: return "Object not found in dictionary";
    case SDO_ABORT_OBJECT_MAP_FAIL:  return "Object cannot be mapped to PDO";
    case SDO_ABORT_OBJECT_LENGTH:    return "Data type/length mismatch";
    case SDO_ABORT_GENERAL_ERROR:    return "General error";
    default:                         return "Unknown abort code";
    }
}

/* ============================================================================
 * L2: Expedited Transfer Check
 * ============================================================================
 * Knowledge: The SDO expedited transfer mode can carry up to 4 bytes
 * of data (for standard SDO) or more (for USDO — Universal SDO).
 * For standard CoE, the limit is 4 bytes.
 */
int coe_can_expedite(uint16_t size)
{
    return (size <= 4) ? 1 : 0;
}

/* ============================================================================
 * L6: Build Profile Position Mode Command
 * ============================================================================
 * Knowledge: In Profile Position mode, each new target position is triggered
 * by toggling bit 4 (new setpoint) or bit 6 (change set immediately) in
 * the controlword. The drive moves to the target using the configured
 * profile velocity and acceleration.
 *
 * Typical workflow:
 *   1. Write Target Position (0x607A)
 *   2. Write Profile Velocity (0x6081) if changed
 *   3. Set bit 4 in Controlword (0x6040) → triggers move
 *   4. Monitor Statusword bit 10 (Target Reached)
 *
 * For relative moves: set bit 6 instead of bit 4.
 */
void coe_build_pp_command(int32_t target_pos, uint32_t profile_vel,
                          uint32_t profile_acc, uint32_t deceleration,
                          uint16_t *controlword)
{
    if (!controlword) return;

    /* In Operation Enabled state with PP mode active */
    /* Base controlword: all enable bits set */
    uint16_t cw = CW_SWITCH_ON | CW_ENABLE_VOLTAGE
                | CW_QUICK_STOP | CW_ENABLE_OPERATION;

    /* Set "new setpoint" bit (bit 4) to trigger move */
    cw |= 0x0010;

    /* "Change set immediately" (bit 5) = 0 for buffered move */
    /* Absolute move (bit 6) = 0 for absolute positioning */

    *controlword = cw;

    /* Note: target_pos, profile_vel, profile_acc, deceleration are
       written to their respective OD entries (0x607A, 0x6081, 0x6083,
       0x6084) via SDO or configured as PDO mapped variables.
       This function only builds the controlword to trigger the move. */
    (void)target_pos;
    (void)profile_vel;
    (void)profile_acc;
    (void)deceleration;
}