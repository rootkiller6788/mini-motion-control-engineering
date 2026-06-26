/**
 * @file sercos_iii_frame.h
 * @brief SERCOS III real-time Ethernet frame and telegram structure definitions.
 *
 * Knowledge Coverage:
 *   L1 - MDT (Master Data Telegram) and AT (Acknowledge Telegram) structures
 *   L2 - Cyclic/synchronous real-time communication, service channel
 *   L3 - SERCOS III frame format: timing, MST, hotplug, service channel, RT data
 *   L4 - IEC 61491 SERCOS specification, IEEE 802.3 MAC layer
 *
 * Reference: IEC 61491 Ed. 2 — SERCOS III Specification
 *            SERCOS International — Communication Specification V1.3
 *
 * 9-School Curriculum Map:
 *   - RWTH Aachen Industrial Control Systems — SERCOS III in German automation
 *   - CMU 24-677 Advanced Control — deterministic motion bus comparison
 */

#ifndef SERCOS_III_FRAME_H
#define SERCOS_III_FRAME_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: SERCOS III Frame Structure Overview
 * ============================================================================
 * A SERCOS III cycle consists of:
 *   1. MST (Master Synchronization Telegram) — timing reference
 *   2. MDT (Master Data Telegram) — master → slaves, contains per-slave containers
 *   3. AT  (Acknowledge Telegram) — slaves → master, each slave appends data
 *
 * The cycle is strictly time-division multiplexed. All timing is derived
 * from the MST which marks the start of each communication cycle.
 *
 * Typical cycle times:
 *   - 31.25 µs (32 kHz) — ultra-high-speed for fast axes
 *   - 62.5 µs  (16 kHz)
 *   - 125 µs   (8 kHz)  — common for servo drives
 *   - 250 µs   (4 kHz)
 *   - 500 µs   (2 kHz)
 *   - 1000 µs  (1 kHz)  — default for many applications
 *   - 2000 µs  (500 Hz)
 */

/* ============================================================================
 * L1: SERCOS III MST — Master Synchronization Telegram
 * ============================================================================
 * The MST is a short (46-byte) Ethernet frame that:
 *   1. Provides the cycle timing reference (all slaves latch MST arrival time)
 *   2. Carries the SERCOS III phase (CP0–CP4)
 *   3. Contains the MDT and AT lengths for the current cycle
 *   4. Supports hotplug device detection
 */

#define SERCOS_MST_SIZE             46    /**< MST frame size in bytes */
#define SERCOS_MST_ETHERTYPE        0x88CD /**< SERCOS III EtherType */

/** MST frame structure (46 bytes fixed length). */
typedef struct {
    uint8_t   dst_mac[6];         /**< Destination MAC (FF:FF:FF:FF:FF:FF) */
    uint8_t   src_mac[6];         /**< Source MAC (master) */
    uint16_t  ethertype;          /**< 0x88CD = SERCOS III */
    uint8_t   version;            /**< SERCOS III version (1, 2) */
    uint8_t   phase;              /**< Communication phase (0–4) */
    uint16_t  mdt_length;         /**< MDT length in bytes */
    uint16_t  at_length;          /**< AT length in bytes */
    uint16_t  sequence_number;    /**< Cycle sequence number (rolling) */
    uint8_t   topology_mode;      /**< Topology mode (ring/line) */
    uint8_t   hotplug_flags;      /**< Hotplug detection flags */
    uint16_t  device_count;       /**< Number of detected devices */
    uint16_t  sync_jitter;        /**< MST jitter measurement (ns) */
    uint32_t  mst_timestamp;      /**< MST send timestamp (ns) */
    uint16_t  reserved[3];        /**< Reserved */
    uint32_t  fcs;               /**< Ethernet FCS */
} sercos_mst_t;

/* ============================================================================
 * L1: SERCOS III MDT — Master Data Telegram
 * ============================================================================
 * The MDT carries command data from the master to each slave. It consists of:
 *   - MDT Header (8 bytes): length, cycle counter, hotplug data
 *   - Device Container 0: data for slave 0 (usually the first drive)
 *   - Device Container 1: data for slave 1
 *   - ...
 *   - Device Container N-1
 *
 * Each device container contains:
 *   - Fixed cyclic data (real-time control: position, velocity, torque setpoints)
 *   - Optional service channel data (parameter access, diagnostics)
 */

#define SERCOS_MDT_HEADER_SIZE    8     /**< MDT header size */

/** MDT Header. */
typedef struct {
    uint16_t total_length;        /**< Total MDT length including header */
    uint16_t cycle_counter;       /**< Incrementing cycle counter */
    uint16_t hotplug_request;     /**< Hotplug scan request flags */
    uint16_t reserved;            /**< Reserved */
} sercos_mdt_header_t;

/* Data container within MDT per slave */
#define SERCOS_MAX_CYCLIC_DATA    256   /**< Max cyclic data per slave (bytes) */
#define SERCOS_MAX_SVC_DATA       164   /**< Max service channel data (bytes) */

/** Device container in MDT — per-slave data sent from master. */
typedef struct {
    uint16_t address;             /**< Device address (topology position) */
    uint16_t control_word;        /**< Drive control word */
    uint16_t cyclic_data_len;     /**< Cyclic data length in bytes */
    uint8_t  cyclic_data[SERCOS_MAX_CYCLIC_DATA];  /**< Real-time command data */
    uint8_t  service_channel_en;  /**< 1 if service channel data follows */
    uint8_t  service_data_len;    /**< Service channel data length */
    uint8_t  service_data[SERCOS_MAX_SVC_DATA];     /**< Service channel payload */
    uint16_t container_crc;       /**< Device container CRC */
} sercos_mdt_container_t;

/* ============================================================================
 * L1: SERCOS III AT — Acknowledge Telegram
 * ============================================================================
 * The AT carries feedback data from slaves back to the master. Structure:
 *   - AT Header (6 bytes): length, flags
 *   - Device Container 0: data from slave 0
 *   - ...
 *   - Device Container N-1
 *
 * Each slave appends its own device container as the AT passes through.
 * The master receives the fully assembled AT with all slave data.
 */

#define SERCOS_AT_HEADER_SIZE     6

/** AT Header. */
typedef struct {
    uint16_t total_length;        /**< Total AT length including header */
    uint16_t device_count;        /**< Number of responding devices */
    uint16_t flags;               /**< AT flags (error indicators) */
} sercos_at_header_t;

/** Device container in AT — per-slave data sent to master. */
typedef struct {
    uint16_t address;             /**< Device address */
    uint16_t status_word;         /**< Drive status word */
    uint16_t cyclic_data_len;     /**< Cyclic data length */
    uint8_t  cyclic_data[SERCOS_MAX_CYCLIC_DATA];  /**< Real-time feedback data */
    uint8_t  service_channel_en;  /**< 1 if service channel data follows */
    uint8_t  service_data_len;    /**< Service channel data length */
    uint8_t  service_data[SERCOS_MAX_SVC_DATA];     /**< Service channel response */
    uint16_t container_crc;       /**< Device container CRC */
} sercos_at_container_t;

/* ============================================================================
 * L1: SERCOS III Cyclic Data (Real-Time) Structures
 * ============================================================================
 * SERCOS defines standard data layouts for drives, I/O, and other devices.
 * The most common profile is the SERCOS Drive Profile, analogous to CiA 402.
 */

/** SERCOS standard drive telegram — typical cyclic data layout. */
typedef struct {
    /* Master → Slave (MDT data) */
    uint16_t master_control_word; /**< Master control word (state transitions) */
    int32_t  position_command;    /**< Position command value */
    int32_t  velocity_command;    /**< Velocity command */
    int16_t  torque_command;      /**< Torque command */
    uint16_t digital_outputs;     /**< Digital outputs */

    /* Slave → Master (AT data) */
    uint16_t drive_status_word;   /**< Drive status word */
    int32_t  position_feedback;   /**< Actual position feedback */
    int32_t  velocity_feedback;   /**< Actual velocity feedback */
    int16_t  torque_feedback;     /**< Actual torque feedback */
    uint16_t digital_inputs;      /**< Digital inputs */
    uint16_t error_code;          /**< Drive error code */
} sercos_drive_telegram_t;

/* SERCOS drive control word bit definitions (selected) */
#define SERCOS_CW_DRIVE_ON        0x0001  /**< Drive On (power stage enable) */
#define SERCOS_CW_DRIVE_ENABLE    0x0002  /**< Drive Enable */
#define SERCOS_CW_DRIVE_HALT      0x0008  /**< Drive Halt */
#define SERCOS_CW_DRIVE_STOP      0x0010  /**< Drive Stop (controlled) */
#define SERCOS_CW_CLEAR_ERROR     0x0040  /**< Clear Drive Error */
#define SERCOS_CW_OPERATION_MODE  0x0380  /**< Operation mode bits [9:7] */
#define SERCOS_CW_IP_SYNC         0x0400  /**< Interpolation sync pulse */

/* SERCOS drive status word bit definitions */
#define SERCOS_SW_DRIVE_READY     0x0001  /**< Drive ready */
#define SERCOS_SW_DRIVE_ON        0x0002  /**< Drive On (power stage active) */
#define SERCOS_SW_IN_POSITION     0x0004  /**< In Position */
#define SERCOS_SW_IN_VELOCITY     0x0008  /**< In Velocity */
#define SERCOS_SW_WARNING         0x0010  /**< Warning active */
#define SERCOS_SW_ERROR           0x0020  /**< Error active */
#define SERCOS_SW_CW_ACTIVE       0x0040  /**< Control word active (remote) */
#define SERCOS_SW_CW_ACK          0x0080  /**< Control word acknowledged */

/* ============================================================================
 * L2: SERCOS Service Channel
 * ============================================================================
 * The service channel provides acyclic access to drive parameters (IDNs).
 * It operates within the MDT/AT as an embedded protocol, allowing parameter
 * reads/writes during cyclic operation without disrupting real-time data.
 *
 * An IDN (Identification Number) is the SERCOS equivalent of a CANopen
 * object dictionary index. Standard IDNs are defined in the SERCOS drive
 * profile specification.
 */

#define SERCOS_SVC_CHAN_MAX_DATA  160   /**< Max service channel payload bytes */

/** Service channel command codes. */
typedef enum {
    SERCOS_SVC_READ       = 0x01,  /**< Read parameter */
    SERCOS_SVC_WRITE      = 0x02,  /**< Write parameter */
    SERCOS_SVC_READ_RESP  = 0x03,  /**< Read response */
    SERCOS_SVC_WRITE_RESP = 0x04,  /**< Write response */
    SERCOS_SVC_ERROR      = 0x05,  /**< Service channel error */
    SERCOS_SVC_PROC_CMD   = 0x06   /**< Procedure command */
} sercos_svc_cmd_t;

/** SERCOS service channel transaction structure. */
typedef struct {
    sercos_svc_cmd_t  command;     /**< Service command */
    uint16_t          idn;         /**< Parameter IDN (S-0-XXXX or P-0-XXXX) */
    uint8_t           element;     /**< Element number (for list parameters) */
    uint16_t          data_length; /**< Payload length */
    uint8_t           data[SERCOS_SVC_CHAN_MAX_DATA];  /**< Payload */
    uint16_t          error_code;  /**< Error code (0 = no error) */
    uint8_t           complete;    /**< 1 = transfer complete */
} sercos_svc_transaction_t;

/* ============================================================================
 * L3: SERCOS III Frame Serialization
 * ============================================================================
 */

/** Complete SERCOS III cycle representation (for simulation/analysis). */
typedef struct {
    sercos_mst_t              mst;            /**< Master Sync Telegram */
    sercos_mdt_header_t       mdt_header;     /**< MDT header */
    sercos_mdt_container_t   *mdt_containers; /**< Array[device_count] of device containers */
    sercos_at_header_t        at_header;      /**< AT header */
    sercos_at_container_t    *at_containers;  /**< Array[device_count] of device containers */
    uint16_t                  device_count;   /**< Number of devices in this cycle */
} sercos_cycle_t;

/* ============================================================================
 * API: SERCOS III Frame Functions
 * ============================================================================
 */

/**
 * @brief  Initialize a SERCOS III MST with default values.
 *
 * L1: The MST is the timing anchor of every SERCOS cycle.
 *
 * @param  mst           MST structure to initialize.
 * @param  src_mac       Source MAC (master).
 * @param  phase         Current communication phase (0–4).
 * @param  mdt_length    MDT length for this cycle.
 * @param  at_length     AT length for this cycle.
 * @param  device_count  Number of known devices.
 * @param  timestamp     MST send timestamp in ns.
 */
void sercos_mst_init(sercos_mst_t *mst, const uint8_t src_mac[6],
                     uint8_t phase, uint16_t mdt_length, uint16_t at_length,
                     uint16_t device_count, uint32_t timestamp);

/**
 * @brief  Initialize a SERCOS cycle structure.
 *
 * @param  cycle        Cycle to initialize.
 * @param  num_devices  Number of devices.
 */
void sercos_cycle_init(sercos_cycle_t *cycle, uint16_t num_devices);

/**
 * @brief  Build a device container for MDT (master → slave).
 *
 * L3: The MDT container packages cyclic commands and optional service
 *     channel data for one slave.
 *
 * @param  container    Container to populate.
 * @param  address      Device address.
 * @param  cyclic_data  Cyclic command data.
 * @param  cyclic_len   Length of cyclic data.
 * @return              0 on success, -1 if data too large.
 */
int sercos_mdt_container_build(sercos_mdt_container_t *container,
                               uint16_t address,
                               const uint8_t *cyclic_data,
                               uint16_t cyclic_len);

/**
 * @brief  Build a device container for AT (slave → master).
 * @param  container    Container to populate.
 * @param  address      Device address.
 * @param  cyclic_data  Cyclic feedback data.
 * @param  cyclic_len   Length of cyclic data.
 * @return              0 on success.
 */
int sercos_at_container_build(sercos_at_container_t *container,
                              uint16_t address,
                              const uint8_t *cyclic_data,
                              uint16_t cyclic_len);

/**
 * @brief  Calculate total MDT length for a given set of containers.
 *
 * L3: MDT length = header + sum(container sizes).
 *     This function helps the master determine cycle timing.
 *
 * @param  num_devices  Number of devices.
 * @param  cyclic_lens  Array of per-device cyclic data lengths.
 * @return              Total MDT length in bytes.
 */
uint16_t sercos_calc_mdt_length(uint16_t num_devices,
                                const uint16_t *cyclic_lens);

/**
 * @brief  Calculate total AT length for a given set of containers.
 * @param  num_devices  Number of devices.
 * @param  cyclic_lens  Array of per-device cyclic feedback lengths.
 * @return              Total AT length in bytes.
 */
uint16_t sercos_calc_at_length(uint16_t num_devices,
                               const uint16_t *cyclic_lens);

/**
 * @brief  Free memory allocated by sercos_cycle_init.
 * @param  cycle  Cycle to clean up.
 */
void sercos_cycle_cleanup(sercos_cycle_t *cycle);

/**
 * @brief  Initialize a service channel transaction for reading a parameter.
 *
 * L2: Service channel allows IDN parameter access during cyclic operation.
 *     Standard IDN format: S-0-XXXX (standard parameter) or P-0-XXXX
 *     (product-specific parameter).
 *
 * @param  tx   Transaction structure.
 * @param  idn  Parameter IDN to read.
 */
void sercos_svc_init_read(sercos_svc_transaction_t *tx, uint16_t idn);

/**
 * @brief  Initialize a service channel transaction for writing a parameter.
 * @param  tx    Transaction structure.
 * @param  idn   Parameter IDN to write.
 * @param  data  Data to write.
 * @param  len   Data length.
 */
void sercos_svc_init_write(sercos_svc_transaction_t *tx, uint16_t idn,
                           const uint8_t *data, uint16_t len);

/**
 * @brief  Get string name of a SERCOS service channel command.
 * @param  cmd  Command code.
 * @return      Static string.
 */
const char *sercos_svc_cmd_name(sercos_svc_cmd_t cmd);

#ifdef __cplusplus
}
#endif

#endif /* SERCOS_III_FRAME_H */