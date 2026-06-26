/**
 * @file ethercat_coe.h
 * @brief CANopen over EtherCAT (CoE) — Mailbox protocol, SDO/PDO, CiA 402 drive profile.
 *
 * Knowledge Coverage:
 *   L1 - CoE mailbox structure, SDO expedited/segmented/block transfer
 *   L2 - PDO mapping, SyncManager assignment, process data image
 *   L3 - CiA 402 (IEC 61800-7) servo drive state machine, controlword/statusword
 *   L4 - CANopen CiA 301, CiA 402 standards; IEC 61800-7-201/301
 *   L6 - Servo drive commissioning workflow over CoE
 *
 * Reference: ETG.1000.6 — EtherCAT Application Layer
 *            ETG.5001 — CANopen over EtherCAT (CoE)
 *            CiA 402 / IEC 61800-7-201 — Drive Profile
 *            CiA 301 — CANopen Application Layer
 *
 * 9-School Curriculum Map:
 *   - CMU 24-677 Advanced Control — networked control and drive profiles
 *   - RWTH Aachen Industrial Control Systems — CiA 402 in practice
 *   - Purdue ME 575 Industrial Control — drive parameterization
 */

#ifndef ETHERCAT_COE_H
#define ETHERCAT_COE_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: CoE Mailbox Protocol Header (ETG.5001 Section 5.2)
 * ============================================================================
 * CoE mailbox communication uses a 6-byte header followed by the CoE
 * service-specific data. The mailbox is mapped to a SyncManager channel
 * (typically SM0 = master→slave, SM1 = slave→master).
 */

#define COE_MAILBOX_HEADER_SIZE  6    /**< CoE mailbox header length */

/** CoE Mailbox Header. */
typedef struct {
    uint16_t number;         /**< CANopen SDO channel number (0 = reserved) */
    uint16_t reserved;       /**< Reserved (must be 0) */
    uint16_t service;        /**< Service type */
} coe_mailbox_header_t;

/* CoE service types */
#define COE_SERVICE_EMERGENCY     0x01  /**< Emergency message */
#define COE_SERVICE_SDO_REQUEST   0x02  /**< SDO Request */
#define COE_SERVICE_SDO_RESPONSE  0x03  /**< SDO Response */
#define COE_SERVICE_TX_PDO        0x04  /**< TxPDO (slave → master) */
#define COE_SERVICE_RX_PDO        0x05  /**< RxPDO (master → slave) */
#define COE_SERVICE_TX_PDO_REMOTE 0x06  /**< Remote TxPDO request */
#define COE_SERVICE_RX_PDO_REMOTE 0x07  /**< Remote RxPDO request */
#define COE_SERVICE_SDO_INFO      0x08  /**< SDO Information */

/* ============================================================================
 * L1: SDO Protocol (CANopen CiA 301, adapted for CoE)
 * ============================================================================
 * The Service Data Object (SDO) provides acyclic access to the CANopen
 * Object Dictionary (OD). Objects are identified by 16-bit index and
 * 8-bit sub-index.
 *
 * Transfer types:
 *   - Expedited: up to 4 bytes in a single message (no fragmentation)
 *   - Segmented: > 4 bytes, multiple messages with toggle bit
 *   - Block: high-throughput multi-segment transfer (CoE specific)
 */

/* SDO Command Specifier (CCS) codes — in client→server direction */
#define SDO_CCS_DOWNLOAD_SEGMENTED  0x00  /**< Download segment (following init) */
#define SDO_CCS_INIT_DOWNLOAD       0x01  /**< Initiate download (write) */
#define SDO_CCS_INIT_UPLOAD         0x02  /**< Initiate upload (read) */
#define SDO_CCS_UPLOAD_SEGMENTED    0x03  /**< Upload segment */
#define SDO_CCS_ABORT               0x04  /**< Abort transfer */
#define SDO_CCS_BLOCK_DOWNLOAD      0x05  /**< Block download (CoE extension) */
#define SDO_CCS_BLOCK_UPLOAD        0x06  /**< Block upload (CoE extension) */

/* SDO Command Specifier (SCS) codes — in server→client direction */
#define SDO_SCS_DOWNLOAD_SEGMENTED  0x00
#define SDO_SCS_INIT_DOWNLOAD       0x03
#define SDO_SCS_INIT_UPLOAD         0x02
#define SDO_SCS_UPLOAD_SEGMENTED    0x01
#define SDO_SCS_ABORT               0x04
#define SDO_SCS_BLOCK_DOWNLOAD      0x05
#define SDO_SCS_BLOCK_UPLOAD        0x06

/* SDO abort codes (selected from CiA 301) */
#define SDO_ABORT_TOGGLE_BIT        0x05030000  /**< Toggle bit not alternated */
#define SDO_ABORT_SDO_TIMEOUT       0x05040000  /**< SDO protocol timeout */
#define SDO_ABORT_UNKNOWN_CMD       0x05040001  /**< Invalid/unknown command */
#define SDO_ABORT_INVALID_BLOCK     0x05040002  /**< Invalid block size */
#define SDO_ABORT_INVALID_SEQ       0x05040003  /**< Invalid sequence number */
#define SDO_ABORT_OUT_OF_MEMORY     0x05040005  /**< Out of memory */
#define SDO_ABORT_UNSUPPORTED       0x06010000  /**< Unsupported access */
#define SDO_ABORT_WRITE_ONLY        0x06010001  /**< Attempt to read write-only */
#define SDO_ABORT_READ_ONLY         0x06010002  /**< Attempt to write read-only */
#define SDO_ABORT_OBJECT_NOT_FOUND  0x06020000  /**< Object not in dictionary */
#define SDO_ABORT_OBJECT_MAP_FAIL   0x06040041  /**< Cannot map to PDO */
#define SDO_ABORT_OBJECT_LENGTH     0x06070010  /**< Data type/length mismatch */
#define SDO_ABORT_GENERAL_ERROR     0x08000000  /**< General error */

/* SDO transfer type flags (byte 0 of SDO data) */
#define SDO_SIZE_INDICATED          0x01  /**< Data size is indicated */
#define SDO_EXPEDITED               0x02  /**< Expedited transfer (>4 bytes) */
#define SDO_SIZE_MASK_1             0x04  /**< Size bit 0 (with SIZE_INDICATED) */
#define SDO_SIZE_MASK_2             0x08  /**< Size bit 1 (with SIZE_INDICATED) */

/** SDO transfer request/response structure. */
typedef struct {
    uint8_t  command;            /**< CCS or SCS code */
    uint16_t index;              /**< Object dictionary index (0x0000–0xFFFF) */
    uint8_t  subindex;           /**< Object dictionary sub-index (0–255) */
    uint32_t data_size;          /**< Total data size for segmented transfers */
    uint16_t data_length;        /**< Payload length in this message (0–1486) */
    uint8_t  *data;              /**< Payload data (or NULL) */
    uint32_t abort_code;         /**< Abort code (valid only on abort) */
    uint8_t  complete;           /**< 1 if transfer is complete */
    uint8_t  toggle_bit;         /**< Toggle bit for segmented transfer (0 or 1) */
} coe_sdo_transfer_t;

/* ============================================================================
 * L1: CANopen Object Dictionary Key Entries (CiA 301 / CiA 402)
 * ============================================================================
 */

/** CANopen data type codes. */
typedef enum {
    COE_TYPE_BOOLEAN       = 0x0001,
    COE_TYPE_INTEGER8      = 0x0002,
    COE_TYPE_INTEGER16     = 0x0003,
    COE_TYPE_INTEGER32     = 0x0004,
    COE_TYPE_UNSIGNED8     = 0x0005,
    COE_TYPE_UNSIGNED16    = 0x0006,
    COE_TYPE_UNSIGNED32    = 0x0007,
    COE_TYPE_REAL32        = 0x0008,  /**< IEEE 754 single precision */
    COE_TYPE_VISIBLE_STR   = 0x0009,
    COE_TYPE_OCTET_STRING  = 0x000A,
    COE_TYPE_INTEGER64     = 0x0015,
    COE_TYPE_UNSIGNED64    = 0x0016
} coe_data_type_t;

/** Object dictionary entry descriptor. */
typedef struct {
    uint16_t        index;          /**< Object index (0x0000–0xFFFF) */
    uint8_t         subindex;       /**< Sub-index (0 = all sub-indices) */
    coe_data_type_t data_type;      /**< Data type */
    uint16_t        bit_length;     /**< Bit length of the object */
    uint8_t         access;         /**< Access: bit0=read, bit1=write */
    const char     *name;           /**< Object name string */
} coe_od_entry_t;

/* Object dictionary access permissions */
#define COE_ACCESS_RO    0x01  /**< Read-only */
#define COE_ACCESS_WO    0x02  /**< Write-only */
#define COE_ACCESS_RW    0x03  /**< Read-write */

/* ============================================================================
 * L1: CiA 402 Drive Profile Object Dictionary (selected key objects)
 * ============================================================================
 * IEC 61800-7-201 (CiA 402) defines the standard object dictionary for
 * servo drives. Below are the key indices used in motion control.
 */

/* Communication Profile Area (0x1000–0x1FFF) */
#define COE_INDEX_DEVICE_TYPE          0x1000  /**< Device type (0x00020192 = servo) */
#define COE_INDEX_ERROR_REGISTER       0x1001  /**< Error register */
#define COE_INDEX_MANUFACTURER_DEVICE  0x1008  /**< Device name */
#define COE_INDEX_MANUFACTURER_HW_VER  0x1009  /**< Hardware version */
#define COE_INDEX_MANUFACTURER_SW_VER  0x100A  /**< Software version */
#define COE_INDEX_IDENTITY             0x1018  /**< Identity object (VendorID etc.) */

/* PDO Communication Parameters (0x1400–0x1BFF) */
#define COE_INDEX_RX_PDO_COMM_START    0x1400  /**< RxPDO comm param base */
#define COE_INDEX_TX_PDO_COMM_START    0x1800  /**< TxPDO comm param base */

/* PDO Mapping Parameters (0x1600–0x1BFF) */
#define COE_INDEX_RX_PDO_MAP_START     0x1600  /**< RxPDO mapping base */
#define COE_INDEX_TX_PDO_MAP_START     0x1A00  /**< TxPDO mapping base */

/* Manufacturer-Specific Profile Area (0x2000–0x5FFF) */
/* CiA 402 Drive Profile Area (0x6000–0x9FFF) */

#define COE_INDEX_CONTROLWORD          0x6040  /**< Controlword */
#define COE_INDEX_STATUSWORD           0x6041  /**< Statusword */
#define COE_INDEX_MODES_OF_OPERATION   0x6060  /**< Modes of operation */
#define COE_INDEX_MODES_OF_OP_DISPLAY  0x6061  /**< Modes of operation display */

/* Position mode objects */
#define COE_INDEX_TARGET_POSITION      0x607A  /**< Target position (int32) */
#define COE_INDEX_ACTUAL_POSITION       0x6064  /**< Actual position (int32) */
#define COE_INDEX_POSITION_WINDOW      0x6067  /**< Position window */
#define COE_INDEX_POSITION_WINDOW_TIME 0x6068  /**< Position window time */
#define COE_INDEX_PROFILE_VELOCITY     0x6081  /**< Profile velocity (uint32) */
#define COE_INDEX_PROFILE_ACCELERATION 0x6083  /**< Profile acceleration (uint32) */
#define COE_INDEX_PROFILE_DECELERATION 0x6084  /**< Profile deceleration (uint32) */
#define COE_INDEX_QUICK_STOP_DECEL     0x6085  /**< Quick stop deceleration */
#define COE_INDEX_MOTION_PROFILE_TYPE  0x6086  /**< Motion profile type */

/* Velocity mode objects */
#define COE_INDEX_TARGET_VELOCITY      0x60FF  /**< Target velocity (int32) */
#define COE_INDEX_ACTUAL_VELOCITY       0x606C  /**< Actual velocity (int32) */
#define COE_INDEX_VELOCITY_WINDOW      0x606D  /**< Velocity window */
#define COE_INDEX_VELOCITY_WINDOW_TIME 0x606E  /**< Velocity window time */

/* Torque mode objects */
#define COE_INDEX_TARGET_TORQUE        0x6071  /**< Target torque (int16) */
#define COE_INDEX_ACTUAL_TORQUE         0x6077  /**< Actual torque (int16) */
#define COE_INDEX_TORQUE_SLOPE         0x6087  /**< Torque slope */

/* Homing objects */
#define COE_INDEX_HOMING_METHOD        0x6098  /**< Homing method */
#define COE_INDEX_HOMING_SPEEDS        0x6099  /**< Homing speeds */
#define COE_INDEX_HOMING_ACCELERATION  0x609A  /**< Homing acceleration */

/* Digital I/O */
#define COE_INDEX_DIGITAL_INPUTS       0x60FD  /**< Digital inputs (uint32) */
#define COE_INDEX_DIGITAL_OUTPUTS      0x60FE  /**< Digital outputs (uint32) */

/* ============================================================================
 * L1: CiA 402 Modes of Operation
 * ============================================================================
 */
typedef enum {
    CIA402_MODE_NO_MODE             = 0,
    CIA402_MODE_PROFILE_POSITION    = 1,    /**< PP: Profile Position */
    CIA402_MODE_VELOCITY            = 2,    /**< VL: Velocity mode */
    CIA402_MODE_PROFILE_VELOCITY    = 3,    /**< PV: Profile Velocity */
    CIA402_MODE_PROFILE_TORQUE      = 4,    /**< TQ: Profile Torque */
    CIA402_MODE_HOMING              = 6,    /**< HM: Homing */
    CIA402_MODE_INTERPOLATED_POS    = 7,    /**< IP: Interpolated Position */
    CIA402_MODE_CYCLIC_SYNC_POS     = 8,    /**< CSP: Cyclic Sync Position */
    CIA402_MODE_CYCLIC_SYNC_VEL     = 9,    /**< CSV: Cyclic Sync Velocity */
    CIA402_MODE_CYCLIC_SYNC_TORQUE  = 10    /**< CST: Cyclic Sync Torque */
} cia402_mode_t;

/* ============================================================================
 * L2: CiA 402 Controlword Bits (0x6040)
 * ============================================================================
 * The controlword is a 16-bit register that commands state transitions
 * in the drive state machine.
 */
#define CW_SWITCH_ON          0x0001  /**< Switch On */
#define CW_ENABLE_VOLTAGE     0x0002  /**< Enable Voltage */
#define CW_QUICK_STOP         0x0004  /**< Quick Stop */
#define CW_ENABLE_OPERATION   0x0008  /**< Enable Operation */
#define CW_OPERATION_SPECIFIC 0x0060  /**< Mode-specific bits [6:5] */
#define CW_FAULT_RESET        0x0080  /**< Fault Reset (rising edge) */
#define CW_HALT               0x0100  /**< Halt */
#define CW_OP_MODE_SPECIFIC   0x0E00  /**< Operation mode specific [11:9] */
#define CW_MANUFACTURER       0xF000  /**< Manufacturer-specific [15:12] */

/* ============================================================================
 * L2: CiA 402 Statusword Bits (0x6041)
 * ============================================================================
 */
#define SW_READY_TO_SWITCH_ON  0x0001  /**< Ready to Switch On */
#define SW_SWITCHED_ON         0x0002  /**< Switched On */
#define SW_OPERATION_ENABLED   0x0004  /**< Operation Enabled */
#define SW_FAULT               0x0008  /**< Fault */
#define SW_VOLTAGE_ENABLED     0x0010  /**< Voltage Enabled */
#define SW_QUICK_STOP          0x0020  /**< Quick Stop */
#define SW_SWITCH_ON_DISABLED  0x0040  /**< Switch On Disabled */
#define SW_WARNING             0x0080  /**< Warning */
#define SW_REMOTE              0x0200  /**< Remote (bus control active) */
#define SW_TARGET_REACHED      0x0400  /**< Target Reached */
#define SW_INTERNAL_LIMIT      0x0800  /**< Internal Limit Active */
#define SW_OP_MODE_SPECIFIC    0x6000  /**< Operation mode specific [14:13] */
#define SW_MANUFACTURER        0x8000  /**< Manufacturer-specific [15] */

/* ============================================================================
 * L2: CiA 402 Drive State Machine
 * ============================================================================
 * States and transitions as defined in IEC 61800-7-201 Section 6.5.
 */
typedef enum {
    CIA402_STATE_NOT_READY             = 0,  /**< Initializing */
    CIA402_STATE_SWITCH_ON_DISABLED    = 1,  /**< Initialized, ready for voltage */
    CIA402_STATE_READY_TO_SWITCH_ON   = 2,  /**< High voltage can be applied */
    CIA402_STATE_SWITCHED_ON           = 3,  /**< Power stage not yet enabled */
    CIA402_STATE_OPERATION_ENABLED     = 4,  /**< Normal operation */
    CIA402_STATE_QUICK_STOP_ACTIVE     = 5,  /**< Quick stop executing */
    CIA402_STATE_FAULT_REACTION_ACTIVE = 6,  /**< Fault reaction in progress */
    CIA402_STATE_FAULT                 = 7   /**< Fault state, requires reset */
} cia402_state_t;

/** Decode the current state from the statusword.
 *
 * L3: The drive state is encoded in bits [3:0] of the statusword
 *     with specific bit patterns per state.
 */
cia402_state_t coe_decode_drive_state(uint16_t statusword);

/** Compute the controlword value to trigger a state transition.
 *
 * L3: Each state transition requires a specific controlword pattern
 *     as defined in the CiA 402 state transition table.
 *
 * @param  current_state  Current drive state.
 * @param  target_state   Desired drive state.
 * @param  controlword    [out] Controlword value to write.
 * @return                0 if valid transition, -1 if invalid.
 */
int coe_build_controlword(cia402_state_t current_state,
                          cia402_state_t target_state,
                          uint16_t *controlword);

/* ============================================================================
 * API: CoE SDO Functions
 * ============================================================================
 */

/**
 * @brief  Initialize an SDO transfer structure for expedited upload (read).
 *
 * L2: Expedited upload reads up to 4 bytes from the object dictionary
 *     in a single SDO exchange.
 *
 * @param  sdo       Transfer structure.
 * @param  index     Object dictionary index.
 * @param  subindex  Sub-index.
 */
void coe_sdo_init_upload_expedited(coe_sdo_transfer_t *sdo,
                                   uint16_t index, uint8_t subindex);

/**
 * @brief  Initialize an SDO transfer for expedited download (write).
 * @param  sdo       Transfer structure.
 * @param  index     Object dictionary index.
 * @param  subindex  Sub-index.
 * @param  data      Data to write (max 4 bytes).
 * @param  len       Data length (1–4).
 */
void coe_sdo_init_download_expedited(coe_sdo_transfer_t *sdo,
                                     uint16_t index, uint8_t subindex,
                                     const uint8_t *data, uint8_t len);

/**
 * @brief  Get the name of a CiA 402 operating mode.
 * @param  mode  Mode code.
 * @return       Static string.
 */
const char *coe_mode_name(cia402_mode_t mode);

/**
 * @brief  Get the name of a CiA 402 drive state.
 * @param  state  State code.
 * @return        Static string.
 */
const char *coe_state_name(cia402_state_t state);

/**
 * @brief  Get the SDO abort code description string.
 * @param  abort_code  Abort code (32-bit).
 * @return             Static string.
 */
const char *coe_abort_str(uint32_t abort_code);

/**
 * @brief  Check if an SDO data size can use expedited transfer (≤4 bytes).
 * @param  size  Data size in bytes.
 * @return       1 if expedited is possible, 0 if segmented required.
 */
int coe_can_expedite(uint16_t size);

/**
 * @brief  Build a target position command for profile position mode.
 *
 * L6: In Profile Position mode, the drive moves to the target position
 *     using profile velocity/acceleration limits. The controlword setpoint
 *     bit must be toggled for each new move (bit 4 or bit 6 depending on
 *     manufacturer interpretation).
 *
 * @param  target_pos    Target position (user units).
 * @param  profile_vel   Profile velocity (user units/s).
 * @param  profile_acc   Profile acceleration (user units/s^2).
 * @param  deceleration  Profile deceleration (user units/s^2).
 * @param  controlword   [out] Required controlword value.
 */
void coe_build_pp_command(int32_t target_pos, uint32_t profile_vel,
                          uint32_t profile_acc, uint32_t deceleration,
                          uint16_t *controlword);

#ifdef __cplusplus
}
#endif

#endif /* ETHERCAT_COE_H */