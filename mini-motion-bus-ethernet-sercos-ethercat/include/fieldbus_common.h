/**
 * @file fieldbus_common.h
 * @brief Common types, constants, and data structures shared between
 *        EtherCAT and SERCOS III real-time Ethernet motion control buses.
 *
 * Knowledge Coverage:
 *   L1 - Definitions: FMMU, SyncManager, watchdog, addressing modes
 *   L2 - Core Concepts: logical/physical addressing, consistent data exchange
 *   L3 - Engineering Structures: ESC memory layout, FMMU/SM configuration
 *
 * Standards References:
 *   - IEC 61158 Type 12 (EtherCAT) - Sections 5.2 (FMMU), 5.3 (SyncManager)
 *   - IEC 61784-2 CPF 12 (EtherCAT Real-Time)
 *   - IEC 61491 (SERCOS III)
 *   - ETG.1000.3 (EtherCAT Data Link Layer)
 *
 * 9-School Curriculum Map:
 *   - MIT 2.171 Digital Control - real-time communication timing
 *   - RWTH Aachen Industrial Control Systems - fieldbus architectures
 *   - Berkeley EE C128 Mechatronics - distributed servo networks
 */

#ifndef FIELDBUS_COMMON_H
#define FIELDBUS_COMMON_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: Core Definitions - Addressing Modes (IEC 61158 Type 12 Section 5.1)
 * ============================================================================
 * EtherCAT supports four addressing modes used in datagrams:
 *   - Position (Auto-Increment): address = slave position on wire
 *   - Node (Configured Station Alias): address = pre-configured alias
 *   - Logical: address via FMMU mapping to process image
 *   - Broadcast: address to all slaves
 */

typedef enum {
    EC_ADDR_AUTO_INCREMENT  = 0,
    EC_ADDR_CONFIGURED      = 1,
    EC_ADDR_LOGICAL         = 2,
    EC_ADDR_BROADCAST       = 3
} ec_addressing_mode_t;

typedef enum {
    FIELDBUS_ETHERCAT     = 0,
    FIELDBUS_SERCOS_III   = 1,
    FIELDBUS_PROFINET_IRT = 2,
    FIELDBUS_POWERLINK    = 3
} fieldbus_protocol_t;

/* ============================================================================
 * L1: FMMU - Fieldbus Memory Management Unit (ETG.1000.3 Section 5.2)
 * ============================================================================
 * FMMU maps logical addresses to physical slave memory. Each FMMU can map
 * a contiguous logical address range to a contiguous physical memory range
 * with optional bit-wise mapping. Max 16 FMMU units per slave.
 */

typedef enum {
    FMMU_DIR_INPUT   = 0,
    FMMU_DIR_OUTPUT  = 1
} fmmu_direction_t;

typedef struct {
    uint32_t logical_start;
    uint16_t logical_length;
    uint8_t  logical_start_bit;
    uint8_t  logical_stop_bit;
    uint16_t physical_start;
    uint8_t  physical_start_bit;
    uint8_t  fmmu_type;
    uint8_t  active;
    uint8_t  fmmu_index;
} fmmu_config_t;

/* ============================================================================
 * L1: SyncManager - Consistent Data Exchange (ETG.1000.3 Section 5.3)
 * ============================================================================
 * SyncManager ensures consistent data exchange between master and slave's
 * local application. Max 16 SyncManager channels per slave.
 */

typedef enum {
    SM_MODE_UNUSED    = 0,
    SM_MODE_MAILBOX   = 1,
    SM_MODE_BUFFERED  = 2,
    SM_MODE_RESERVED  = 3
} syncmanager_mode_t;

typedef enum {
    SM_DIR_MASTER_TO_SLAVE = 0,
    SM_DIR_SLAVE_TO_MASTER = 1
} syncmanager_direction_t;

typedef struct {
    uint16_t physical_start;
    uint16_t length;
    uint8_t  control;
    uint8_t  status;
    uint8_t  activate;
    uint8_t  pdi_control;
    uint8_t  sm_index;
} syncmanager_config_t;

/* ============================================================================
 * L1: Cycle Time Constants
 * ============================================================================
 */
#define FIELDBUS_MIN_CYCLE_TIME_US       50
#define FIELDBUS_TYPICAL_CYCLE_TIME_US  1000
#define FIELDBUS_MAX_CYCLE_TIME_US     10000

#define EC_MAX_FMMU_UNITS   16
#define EC_MAX_SM_CHANNELS  16
#define EC_MAX_DATAGRAMS_PER_FRAME 15
#define EC_MIN_FRAME_SIZE   64
#define EC_MAX_FRAME_SIZE   1518

/* ============================================================================
 * L2: Watchdog Configuration (ETG.1000.3 Section 5.3.5)
 * ============================================================================
 */
typedef struct {
    uint16_t watchdog_pdi;
    uint16_t watchdog_sm;
} watchdog_config_t;

/* ============================================================================
 * L3: ESC Memory Map (ETG.1000.4)
 * ============================================================================
 */
#define ESC_REG_TYPE             0x0000
#define ESC_REG_REVISION         0x0001
#define ESC_REG_BUILD            0x0002
#define ESC_REG_FMMU_COUNT       0x0004
#define ESC_REG_SM_COUNT         0x0005
#define ESC_REG_RAM_SIZE         0x0006
#define ESC_REG_PORT_DESC        0x0007
#define ESC_REG_ESC_FEATURES     0x0008
#define ESC_REG_PDI_CONTROL      0x0140
#define ESC_REG_ESC_CONF         0x0141
#define ESC_REG_DL_STATUS        0x0110
#define ESC_REG_DL_CONTROL       0x0100
#define ESC_REG_AL_CONTROL       0x0120
#define ESC_REG_AL_STATUS        0x0130
#define ESC_REG_AL_STATUS_CODE   0x0134
#define ESC_REG_FMMU_BASE        0x0600
#define ESC_REG_SM_BASE          0x0800
#define ESC_REG_DC_BASE          0x0900
#define ESC_REG_PROCESS_RAM      0x1000

/* ============================================================================
 * L2: Network Topology Types
 * ============================================================================
 */
typedef enum {
    TOPO_LINE = 0,
    TOPO_RING = 1,
    TOPO_TREE = 2,
    TOPO_STAR = 3
} topology_type_t;

/* ============================================================================
 * L2: Frame Error Categories
 * ============================================================================
 */
typedef enum {
    FERR_NONE              = 0,
    FERR_WKC_MISMATCH      = 1,
    FERR_CRC_INVALID       = 2,
    FERR_DATAGRAM_LENGTH   = 3,
    FERR_LOST_FRAME        = 4,
    FERR_RX_ERROR          = 5,
    FERR_AL_STATUS         = 6,
    FERR_TOPOLOGY_MISMATCH = 7,
    FERR_WATCHDOG_TIMEOUT  = 8
} frame_error_t;

/* ============================================================================
 * L3: Frame Diagnostics
 * ============================================================================
 */
typedef struct {
    uint32_t       frame_count;
    uint32_t       error_count;
    uint32_t       wkc_mismatch_count;
    uint32_t       lost_frame_count;
    uint32_t       rx_error_count;
    frame_error_t  last_error;
    uint16_t       last_error_slave;
} frame_diagnostics_t;

/* ============================================================================
 * API: Common Functions
 * ============================================================================
 */

/** Convert 64-bit EtherCAT system time to nanoseconds. */
uint64_t fieldbus_systime_to_ns(uint32_t sec, uint32_t nsec);

/** Convert nanoseconds to EtherCAT system time. */
void fieldbus_ns_to_systime(uint64_t ns_total, uint32_t *sec, uint32_t *nsec);

/** Calculate Ethernet FCS (CRC-32) per IEEE 802.3. */
uint32_t fieldbus_crc32(const uint8_t *data, size_t len);

/** Initialize frame diagnostics to zero. */
void fieldbus_diag_init(frame_diagnostics_t *diag);

/** Record a frame error. */
void fieldbus_diag_record(frame_diagnostics_t *diag, frame_error_t err,
                          uint16_t slave_pos);

/** Get string description of error type. */
const char *fieldbus_error_str(frame_error_t err);

#ifdef __cplusplus
}
#endif

#endif /* FIELDBUS_COMMON_H */