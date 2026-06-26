/**
 * @file ethercat_frame.h
 * @brief EtherCAT frame and datagram structure definitions per ETG.1000.3.
 *
 * Knowledge Coverage:
 *   L1 - Definitions: EtherCAT frame header, datagram structure, working counter
 *   L2 - Core Concepts: Processing-on-the-fly, logical addressing via FMMU
 *   L3 - Engineering Structures: Frame layout, datagram command set, WKC semantics
 *   L4 - Engineering Laws: IEC 61158 Type 12 frame format, EtherType 0x88A4
 *
 * Reference: ETG.1000.3 - EtherCAT Data Link Layer Protocol
 *            IEC 61158-4-12 Type 12
 */

#ifndef ETHERCAT_FRAME_H
#define ETHERCAT_FRAME_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: EtherCAT EtherType and Frame Header
 * ============================================================================
 * Standard Ethernet header (14 bytes) + ECAT header (2 bytes) = 16 bytes
 * before the first datagram. EtherType 0x88A4 identifies EtherCAT frames.
 */

#define EC_ETHERTYPE                0x88A4  /**< IEEE-assigned EtherType for EtherCAT */
#define EC_HEADER_LENGTH            2       /**< EtherCAT header length in bytes */
#define EC_DATAGRAM_HEADER_LENGTH   10      /**< Datagram header (Cmd+Idx+Addr+Len+Flags+IRQ) */
#define EC_WKC_LENGTH               2       /**< Working Counter at end of datagram */

/** EtherCAT frame header: 2 bytes following Ethernet header.
 *
 *  Bits 0-10: Length of all datagrams in this frame (11 bits, max 1498)
 *  Bit  11:   Reserved (must be 0)
 *  Bits 12-15: Type (0x1 = EtherCAT datagrams, others reserved)
 */
typedef struct {
    uint16_t length  : 11;   /**< Total datagram data length (0–1498) */
    uint16_t reserved : 1;   /**< Reserved bit (must be 0) */
    uint16_t type     : 4;   /**< Protocol type: 0x1 = EtherCAT */
} ec_frame_header_t;

/* ============================================================================
 * L1: Datagram Command Codes (ETG.1000.3 Table 3)
 * ============================================================================
 * Each datagram carries a command that specifies the operation and addressing
 * mode. The command byte encodes: addressing type + read/write/readwrite.
 */

/** Datagram commands with addressing mode encoded in the command byte.
 *
 *  AP = Auto-increment Physical   (address: 16-bit position)
 *  FP = Configured-station-alias Physical (address: 16-bit alias)
 *  BR = Broadcast (address: 0x0000)
 *  L  = Logical (address: 32-bit FMMU-mapped)
 *  ARM = Auto-increment Read-Multiple-Write
 *  FRM = Configured Read-Multiple-Write
 */
typedef enum {
    EC_CMD_NOP     = 0x00,  /**< No operation (used for padding) */
    EC_CMD_APRD    = 0x01,  /**< Auto-increment Physical Read */
    EC_CMD_APWR    = 0x02,  /**< Auto-increment Physical Write */
    EC_CMD_APRW    = 0x03,  /**< Auto-increment Physical ReadWrite */
    EC_CMD_FPRD    = 0x04,  /**< Configured-station Physical Read */
    EC_CMD_FPWR    = 0x05,  /**< Configured-station Physical Write */
    EC_CMD_FPRW    = 0x06,  /**< Configured-station Physical ReadWrite */
    EC_CMD_BRD     = 0x07,  /**< Broadcast Read */
    EC_CMD_BWR     = 0x08,  /**< Broadcast Write */
    EC_CMD_BRW     = 0x09,  /**< Broadcast ReadWrite */
    EC_CMD_LRD     = 0x0A,  /**< Logical Read (32-bit address via FMMU) */
    EC_CMD_LWR     = 0x0B,  /**< Logical Write (32-bit address via FMMU) */
    EC_CMD_LRW     = 0x0C,  /**< Logical ReadWrite (32-bit address via FMMU) */
    EC_CMD_ARMW    = 0x0D,  /**< Auto-inc Read-Multiple-Write (for DC) */
    EC_CMD_FRMW    = 0x0E   /**< Configured Read-Multiple-Write (for DC) */
} ec_datagram_cmd_t;

/* ============================================================================
 * L1: Datagram Structure (ETG.1000.3 Section 5.1)
 * ============================================================================
 * Each EtherCAT datagram inside a frame:
 *   [Cmd:1B] [Idx:1B] [Address:4B] [Length:2B flags] [IRQ:2B] [Data:N] [WKC:2B]
 *
 * The Length field encodes 11 bits of data length + flag bits:
 *   Bit 0-10: Data length (0–1498 bytes)
 *   Bit 11:   R = Read (1 = read operation requested)
 *   Bit 12:   Reserved
 *   Bit 13:   M = More datagrams follow (1 = yes)
 *   Bit 14:   Circulating frame flag (1 = frame returns to master)
 *   Bit 15:   IRQ on error flag
 */

#define EC_DATAGRAM_FLAG_R      0x0800  /**< Read access requested */
#define EC_DATAGRAM_FLAG_C      0x2000  /**< Circulating frame */
#define EC_DATAGRAM_FLAG_M      0x1000  /**< More datagrams follow */

/** Complete datagram descriptor (for building and parsing frames). */
typedef struct {
    ec_datagram_cmd_t  cmd;           /**< Command code */
    uint8_t            idx;           /**< Index (command-specific, often 0) */
    uint32_t           address;       /**< Address (16-bit for AP/FP/BR, 32-bit for L) */
    uint16_t           data_length;   /**< Data payload length (0–1498) */
    uint16_t           flags;         /**< Bitfield: bit0=R, bit1=M, bit2=C */
    uint16_t           irq;           /**< Interrupt request on arrival */
    uint8_t           *data;          /**< Pointer to data payload (or NULL) */
    uint16_t           working_counter; /**< Expected/actual WKC value */
} ec_datagram_t;

/* ============================================================================
 * L1: Working Counter (ETG.1000.3 Section 5.4)
 * ============================================================================
 * The Working Counter is incremented by each slave that successfully
 * processes the datagram. A read returns the accumulated count.
 * For write datagrams: WKC = number of addressed slaves that wrote data.
 * For read datagrams: WKC = number of slaves that provided data.
 *
 * Expected WKC for a datagram addressing N slaves = N (or N+1 in some modes).
 * WKC mismatch indicates frame loss or slave error.
 */

/** Interpret working counter value for diagnostics. */
typedef struct {
    uint16_t wkc_value;        /**< Raw WKC from frame */
    uint16_t expected_value;   /**< Expected WKC based on topology */
    uint8_t  is_match;         /**< 1 if wkc == expected, else 0 */
} wkc_result_t;

/* ============================================================================
 * L3: Complete Frame Structure
 * ============================================================================
 */
#define EC_MAX_DATAGRAM_DATA   1498   /**< Max data per datagram (= max Ethernet payload - overhead) */

/** Maximum datagrams in a single frame (practical limit). */
#define EC_MAX_DATAGRAMS       15

/** Complete EtherCAT frame. */
typedef struct {
    uint8_t            dst_mac[6];      /**< Destination MAC (FF:FF:FF:FF:FF:FF or unicast) */
    uint8_t            src_mac[6];      /**< Source MAC (master's NIC) */
    uint16_t           ethertype;       /**< 0x88A4 */
    ec_frame_header_t  ec_header;       /**< EtherCAT frame header */
    uint8_t            num_datagrams;   /**< Number of datagrams in this frame */
    ec_datagram_t      datagrams[EC_MAX_DATAGRAMS]; /**< Datagram array */
    uint8_t            raw_payload[EC_MAX_FRAME_SIZE]; /**< Serialized frame buffer */
    uint16_t           payload_length;  /**< Total serialized length (excluding Ethernet+FCS) */
} ec_frame_t;

/* ============================================================================
 * L4: AL Status Codes (ETG.1000.6 - Application Layer)
 * ============================================================================
 * Standard AL status codes returned by slaves in ESC register 0x0134.
 */

typedef enum {
    AL_STATUS_NO_ERROR              = 0x0000,
    AL_STATUS_UNSPECIFIED_ERROR     = 0x0001,
    AL_STATUS_NO_MEMORY             = 0x0002,
    AL_STATUS_INVALID_DEVICE_SETUP  = 0x0011,
    AL_STATUS_INVALID_STATE_CHANGE  = 0x001D,
    AL_STATUS_UNKNOWN_REQUEST       = 0x001E,
    AL_STATUS_SDO_ABORT             = 0x0020,
    AL_STATUS_MAILBOX_FULL          = 0x0023,
    AL_STATUS_WATCHDOG_TIMEOUT      = 0x001C,
    AL_STATUS_DC_SYNC_ERROR         = 0x002A,
    AL_STATUS_PDI_WATCHDOG_TIMEOUT  = 0x001B,
    AL_STATUS_EEPROM_LOAD_ERROR     = 0x0025,
    AL_STATUS_SII_INTERFACE_ERROR   = 0x0027
} ec_al_status_code_t;

/* ============================================================================
 * L1: EtherCAT State Machine (ESM) - ETG.1000.6 Section 5
 * ============================================================================
 * The ESM defines the operational states a slave transitions through during
 * initialization and operation. States are requested by the master via
 * ESC register 0x0120 (AL Control) and acknowledged in 0x0130 (AL Status).
 *
 * Transition order: Init → Pre-Operational → Safe-Operational → Operational
 *                    ↑         ↑                  ↑
 *            Bootstrap (optional, for firmware update)
 */

typedef enum {
    EC_STATE_INIT            = 1,  /**< Initial state: no communication */
    EC_STATE_PREOP           = 2,  /**< Pre-Operational: mailbox only, no PDO */
    EC_STATE_BOOTSTRAP       = 3,  /**< Bootstrap: firmware download (optional) */
    EC_STATE_SAFEOP          = 4,  /**< Safe-Operational: PDI inputs, no outputs */
    EC_STATE_OP              = 8   /**< Operational: full cyclic data exchange */
} ec_slave_state_t;

/**
 * @brief  Get string name for an ESM state.
 * @param  state  Slave state enum value.
 * @return        Static string.
 */
const char *ec_state_name(ec_slave_state_t state);

/**
 * @brief  Validate state transition (ETG.1000.6 Table 5.1).
 * @param  from  Current state.
 * @param  to    Requested state.
 * @return       1 if transition is valid, 0 otherwise.
 */
int ec_state_transition_valid(ec_slave_state_t from, ec_slave_state_t to);

/* ============================================================================
 * API: Frame Construction and Parsing
 * ============================================================================
 */

/**
 * @brief  Initialize an empty EtherCAT frame with given MAC addresses.
 * @param  frame    Frame structure to initialize.
 * @param  dst_mac  Destination MAC (6 bytes).
 * @param  src_mac  Source MAC (6 bytes).
 */
void ec_frame_init(ec_frame_t *frame, const uint8_t dst_mac[6],
                   const uint8_t src_mac[6]);

/**
 * @brief  Add a datagram to the frame.
 * @param  frame    Target frame.
 * @param  cmd      Datagram command.
 * @param  address  Address (16-bit for AP/FP/BR, 32-bit for Logical).
 * @param  data     Data buffer for write datagrams (NULL for read-only).
 * @param  length   Data length in bytes.
 * @param  flags    Flags (EC_DATAGRAM_FLAG_*).
 * @return          Datagram index in frame, or -1 if frame full.
 */
int ec_frame_add_datagram(ec_frame_t *frame, ec_datagram_cmd_t cmd,
                          uint32_t address, const uint8_t *data,
                          uint16_t length, uint16_t flags);

/**
 * @brief  Add a logical read datagram for reading process data via FMMU.
 *
 * L2: Logical read uses FMMU mapping to fetch data from multiple slaves into
 *     a single contiguous logical address space. The master determines the
 *     logical address from the ENI configuration.
 *
 * @param  frame           Target frame.
 * @param  logical_addr    32-bit logical address.
 * @param  expected_wkc    Expected working counter (= number of contributing slaves).
 * @return                 Datagram index or -1.
 */
int ec_frame_add_lrd(ec_frame_t *frame, uint32_t logical_addr,
                     uint16_t data_length, uint16_t expected_wkc);

/**
 * @brief  Add a logical write datagram for writing process data via FMMU.
 * @param  frame           Target frame.
 * @param  logical_addr    32-bit logical address.
 * @param  data            Data to write.
 * @param  data_length     Data length.
 * @param  expected_wkc    Expected working counter.
 * @return                 Datagram index or -1.
 */
int ec_frame_add_lwr(ec_frame_t *frame, uint32_t logical_addr,
                     const uint8_t *data, uint16_t data_length,
                     uint16_t expected_wkc);

/**
 * @brief  Add a broadcast write datagram (address to all slaves).
 * @param  frame        Target frame.
 * @param  address      16-bit register address.
 * @param  data         Data to write (2 bytes for AL control).
 * @param  data_length  Data length.
 * @param  num_slaves   Expected number of slaves (for WKC expectation).
 * @return              Datagram index or -1.
 */
int ec_frame_add_brw(ec_frame_t *frame, uint16_t address,
                     const uint8_t *data, uint16_t data_length,
                     uint16_t num_slaves);

/**
 * @brief  Serialize frame to wire format in raw_payload buffer.
 *
 * L3: Serialization converts the structured frame into the byte sequence
 *     that appears on the wire: [EC Header:2B] [DG0 header:10B] [DG0 data:N0B]
 *     [DG0 WKC:2B] [DG1 header:10B] ...
 *
 * @param  frame  Frame to serialize (raw_payload and payload_length are filled).
 * @return        0 on success, -1 on error (e.g., data too large).
 */
int ec_frame_serialize(ec_frame_t *frame);

/**
 * @brief  Parse a raw wire-format frame into structured ec_frame_t.
 *
 * L3: Parsing reverse-engineers wire bytes into datagram structure.
 *     Critical for analyzing captured frames and debugging.
 *
 * @param  raw_data  Raw bytes from wire (EtherCAT header through last WKC).
 * @param  len       Length of raw data.
 * @param  frame     [out] Parsed frame structure.
 * @return           0 on success, -1 on parse error.
 */
int ec_frame_parse(const uint8_t *raw_data, size_t len, ec_frame_t *frame);

/**
 * @brief  Extract WKC from a parsed datagram.
 * @param  datagram  Parsed datagram.
 * @param  expected  Expected WKC value.
 * @return           WKC analysis result.
 */
wkc_result_t ec_wkc_check(const ec_datagram_t *datagram, uint16_t expected);

/**
 * @brief  Print frame contents in human-readable format (diagnostic).
 * @param  frame  Frame to print.
 */
void ec_frame_print(const ec_frame_t *frame);

/**
 * @brief  Get command name as string.
 * @param  cmd  Command code.
 * @return      Static string.
 */
const char *ec_cmd_name(ec_datagram_cmd_t cmd);

/**
 * @brief  Get AL status code description string.
 * @param  code  Status code.
 * @return       Static string.
 */
const char *ec_al_status_str(ec_al_status_code_t code);

#ifdef __cplusplus
}
#endif

#endif /* ETHERCAT_FRAME_H */