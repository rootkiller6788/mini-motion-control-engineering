/**
 * @file ethercat_esc.h
 * @brief EtherCAT Slave Controller (ESC) register definitions and access.
 *
 * Knowledge Coverage:
 *   L1 - ESC address space, register layout, process data RAM structure
 *   L2 - Slave information interface (SII/EEPROM), station alias addressing
 *   L3 - Register access semantics, DL status, AL control/status handshake
 *
 * Reference: ETG.1000.4 - EtherCAT Slave Controller hardware description
 *            Beckhoff ET1100/ET1200 datasheets (representative ESC)
 */

#ifndef ETHERCAT_ESC_H
#define ETHERCAT_ESC_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * L1: ESC Feature Flags Register (0x0008, 16-bit)
 * ============================================================================
 */
#define ESC_FEAT_FMMU             0x0001  /**< FMMU supported */
#define ESC_FEAT_DC               0x0002  /**< Distributed Clocks supported */
#define ESC_FEAT_LRW              0x0004  /**< LRW command supported */
#define ESC_FEAT_EEPROM_ACCESS    0x0008  /**< EEPROM access via ESC supported */
#define ESC_FEAT_EEPROM_I2C       0x0010  /**< I2C EEPROM interface available */
#define ESC_FEAT_SII              0x0020  /**< Slave Information Interface supported */
#define ESC_FEAT_HOT_CONNECT      0x0040  /**< Hot-connect (dynamic topology change) */
#define ESC_FEAT_ECAT_P           0x0080  /**< EtherCAT P (Power over EtherCAT) */
#define ESC_FEAT_ENHANCED_LINK    0x0100  /**< Enhanced link detection */

/* ============================================================================
 * L1: Physical Port Descriptor Register (0x0007)
 * ============================================================================
 */
#define ESC_PORT_EBUS             0x01  /**< EBUS (LVDS) port present */
#define ESC_PORT_MII0             0x02  /**< MII port 0 present */
#define ESC_PORT_MII1             0x04  /**< MII port 1 present */
#define ESC_PORT_MII2             0x08  /**< MII port 2 present */
#define ESC_PORT_MII3             0x10  /**< MII port 3 present */

/* ============================================================================
 * L3: Data Link (DL) Control Register (0x0100)
 * ============================================================================
 */
#define DL_CTRL_FORWARDED_ERROR   0x01  /**< Forward RX error to next slave */
#define DL_CTRL_CLOSE_PORT0       0x02  /**< Close port 0 */
#define DL_CTRL_CLOSE_PORT1       0x04  /**< Close port 1 */
#define DL_CTRL_CLOSE_PORT2       0x08  /**< Close port 2 */
#define DL_CTRL_CLOSE_PORT3       0x10  /**< Close port 3 */
#define DL_CTRL_LOOP_PORT0        0x20  /**< Loop port 0 (for processing-on-the-fly) */
#define DL_CTRL_LOOP_PORT1        0x40  /**< Loop port 1 */

/* ============================================================================
 * L3: Data Link (DL) Status Register (0x0110)
 * ============================================================================
 */
#define DL_STATUS_PORT0_LINK      0x01  /**< Port 0 link detected */
#define DL_STATUS_PORT1_LINK      0x02  /**< Port 1 link detected */
#define DL_STATUS_PORT2_LINK      0x04  /**< Port 2 link detected */
#define DL_STATUS_PORT3_LINK      0x08  /**< Port 3 link detected */
#define DL_STATUS_PORT0_ACT       0x10  /**< Port 0 activity */
#define DL_STATUS_PORT1_ACT       0x20  /**< Port 1 activity */
#define DL_STATUS_PORT2_ACT       0x40  /**< Port 2 activity */
#define DL_STATUS_PORT3_ACT       0x80  /**< Port 3 activity */
#define DL_STATUS_LOOP            0x100 /**< Loop function active */
#define DL_STATUS_FRAME_LOST      0x200 /**< At least one RX frame was lost */

/* ============================================================================
 * L3: AL Control Register (0x0120)
 * ============================================================================
 */
#define AL_CTRL_STATE_MASK        0x000F  /**< State request bits [0:3] */
#define AL_CTRL_ACKNOWLEDGE       0x0010  /**< Acknowledge state change */
#define AL_CTRL_ERROR_ACK         0x0010  /**< Error Ind Ack (same bit, different context) */
#define AL_CTRL_ID_REQUEST        0x0020  /**< Request ID (identification) */

/* ============================================================================
 * L3: AL Status Register (0x0130)
 * ============================================================================
 */
#define AL_STATUS_STATE_MASK      0x000F  /**< Current state */
#define AL_STATUS_STATE_CHANGED   0x0020  /**< State change acknowledged */
#define AL_STATUS_ERROR_IND       0x0040  /**< Error indicator set */
#define AL_STATUS_ID_FLAG         0x0080  /**< ID flag (reply to ID request) */

/* ============================================================================
 * L3: Error Counter Registers (0x0300–0x030F)
 * ============================================================================
 * Each port has: RX error counter, TX error counter, lost link counter.
 */
#define ESC_REG_RX_ERR_PORT0      0x0300
#define ESC_REG_RX_ERR_PORT1      0x0301
#define ESC_REG_RX_ERR_PORT2      0x0302
#define ESC_REG_RX_ERR_PORT3      0x0303
#define ESC_REG_FWD_RX_ERR_PORT0  0x0308
#define ESC_REG_FWD_RX_ERR_PORT1  0x0309
#define ESC_REG_FWD_RX_ERR_PORT2  0x030A
#define ESC_REG_FWD_RX_ERR_PORT3  0x030B
#define ESC_REG_LOST_LINK_CNT0    0x0310
#define ESC_REG_LOST_LINK_CNT1    0x0311
#define ESC_REG_LOST_LINK_CNT2    0x0312
#define ESC_REG_LOST_LINK_CNT3    0x0313

/* ============================================================================
 * L3: ESC Configuration Register (0x0141)
 * ============================================================================
 */
#define ESC_CONF_EEPROM_SIZE_1K   0x00  /**< 1 Kbit EEPROM */
#define ESC_CONF_EEPROM_SIZE_2K   0x01  /**< 2 Kbit */
#define ESC_CONF_EEPROM_SIZE_4K   0x02  /**< 4 Kbit */
#define ESC_CONF_EEPROM_SIZE_8K   0x03  /**< 8 Kbit */
#define ESC_CONF_EEPROM_SIZE_16K  0x04  /**< 16 Kbit */
#define ESC_CONF_PDI_ASYNC        0x00  /**< Async PDI (SPI, uC interface) */
#define ESC_CONF_PDI_SYNC         0x10  /**< Sync PDI (latched on SYNC) */
#define ESC_CONF_PDI_ONCHIP       0x20  /**< On-chip bus PDI */
#define ESC_CONF_ECAT_P           0x80  /**< EtherCAT P enabled */

/* ============================================================================
 * L1: ESC Virtual Register File
 * ============================================================================
 * Simulated ESC register space for master-side emulation and testing.
 * Represents the full ESC address space from 0x0000 to ESC_REG_PROCESS_RAM.
 */

#define ESC_REG_SPACE_SIZE        0x1000   /**< Register space (0x0000–0x0FFF) */
#define ESC_PROCESS_RAM_MAX       0xF000   /**< Max process data RAM (0x1000–0xFFFF) */

/** Abstract ESC representation — one per slave. */
typedef struct {
    /* ESC identity (0x0000–0x000F) */
    uint8_t  esc_type;           /**< ESC type (e.g., 5 = ET1100, 10 = ET1200) */
    uint8_t  esc_revision;       /**< ESC chip revision */
    uint16_t esc_build;          /**< Build number */
    uint8_t  fmmu_count;         /**< Supported FMMU units */
    uint8_t  sm_count;           /**< Supported SyncManager channels */
    uint8_t  ram_size_kb;        /**< DPRAM size in KB */
    uint8_t  port_descriptor;    /**< Available physical ports */
    uint16_t esc_features;       /**< Feature flags */

    /* Configured Station Address / Alias (0x0010–0x0013) */
    uint16_t station_alias;      /**< Configured station address (ADDR) */
    uint8_t  station_alias_enable; /**< Non-zero if alias addressing used */

    /* Data Link layer (0x0100–0x010F) */
    uint16_t dl_control;         /**< DL control register */
    uint16_t dl_status;          /**< DL status register */

    /* Application Layer (0x0120–0x013F) */
    uint16_t al_control;         /**< Requested state (master writes) */
    uint16_t al_status;          /**< Current state (slave sets) */
    uint16_t al_status_code;     /**< AL status code (0x0134) */

    /* Error counters (0x0300–0x03FF) */
    uint8_t  rx_error[4];        /**< RX error counters per port */
    uint8_t  fwd_rx_error[4];    /**< Forwarded RX error counters */
    uint8_t  lost_link_cnt[4];   /**< Lost link counters */
    uint8_t  rx_frame_count[4];  /**< Received frame counters */

    /* PDI Control (0x0140) */
    uint8_t  pdi_control;        /**< Process Data Interface control */
    uint8_t  esc_config;         /**< ESC configuration register */

    /* FMMU Configuration (0x0600–0x06FF) */
    fmmu_config_t fmmu[EC_MAX_FMMU_UNITS];

    /* SyncManager Configuration (0x0800–0x08FF) */
    syncmanager_config_t sm[EC_MAX_SM_CHANNELS];

    /* Watchdog (SM watchdogs and PDI watchdog) */
    watchdog_config_t watchdog;

    /* Distributed Clocks (0x0900–0x09FF) — defined in ethercat_dc.h
     * Extended DC register set with receive timestamps, system time,
     * propagation delay, offset compensation, and speed counter. */

    /* Process Data RAM */
    uint8_t *process_ram;         /**< Process data memory (0x1000+) */
    uint16_t process_ram_size;    /**< Allocated process RAM size */

    /* Slave identity */
    uint32_t vendor_id;           /**< Vendor ID (from ESI/EEPROM) */
    uint32_t product_code;        /**< Product code */
    uint32_t revision_number;     /**< Revision number */
    uint32_t serial_number;       /**< Serial number */

    /* Topology position */
    uint16_t auto_inc_address;    /**< Current auto-increment position (0 = master side) */
    uint8_t  port0_link;          /**< Port 0 link status */
    uint8_t  port1_link;          /**< Port 1 link status */
    uint8_t  port2_link;          /**< Port 2 link status */
    uint8_t  port3_link;          /**< Port 3 link status */

} esc_slave_t;

/* ============================================================================
 * L1: Slave Information Interface (SII) / EEPROM Categories
 * ============================================================================
 * The EEPROM attached to each ESC holds slave identity, mailbox
 * configuration, and process data definitions (ESI XML equivalent).
 *
 * EEPROM word layout (each word = 2 bytes, big-endian):
 *   0x0000: ESC register mapping start (alias, vendor-specific)
 *   0x0040: Category strings (vendor name, product name, etc.)
 *   0x0080: General device information
 *   0x0100: FMMU/SM usage
 *   0x0200: String data
 */

#define SII_EEPROM_SIZE_WORDS      2048   /**< Typical EEPROM size in 16-bit words */
#define SII_CATEGORY_START         0x0040 /**< Start of string category section */

/* ============================================================================
 * API: ESC Emulation Functions
 * ============================================================================
 */

/**
 * @brief  Initialize an ESC slave with typical ET1100-compatible defaults.
 *
 * L1: ET1100 is the classic Beckhoff ESC ASIC with 4 FMMU and 8 SyncManager.
 *     This function sets up the standard register values.
 *
 * @param  esc            Slave to initialize.
 * @param  station_alias  Configured station alias (0 if auto-inc only).
 * @param  process_ram_kb Process data RAM size in KB (0=default 4KB).
 */
void esc_init_default(esc_slave_t *esc, uint16_t station_alias,
                      uint8_t process_ram_kb);

/**
 * @brief  Read a byte from ESC register space.
 * @param  esc     Slave.
 * @param  address Register/ram address (0x0000–0xFFFF).
 * @param  value   [out] Read value.
 * @return         0 on success, -1 if address invalid.
 */
int esc_read_byte(const esc_slave_t *esc, uint16_t address, uint8_t *value);

/**
 * @brief  Write a byte to ESC register space.
 * @param  esc     Slave.
 * @param  address Register/ram address.
 * @param  value   Byte to write.
 * @return         0 on success, -1 if address invalid or read-only.
 */
int esc_write_byte(esc_slave_t *esc, uint16_t address, uint8_t value);

/**
 * @brief  Read a 16-bit word from ESC register space (little-endian).
 * @param  esc     Slave.
 * @param  address Register/ram address (must be word-aligned).
 * @param  value   [out] Read value.
 * @return         0 on success.
 */
int esc_read_word(const esc_slave_t *esc, uint16_t address, uint16_t *value);

/**
 * @brief  Write a 16-bit word to ESC register space.
 * @param  esc     Slave.
 * @param  address Register/ram address.
 * @param  value   Word to write.
 * @return         0 on success.
 */
int esc_write_word(esc_slave_t *esc, uint16_t address, uint16_t value);

/**
 * @brief  Read block of data from ESC process RAM.
 * @param  esc        Slave.
 * @param  offset     Offset from process RAM base (0 = 0x1000).
 * @param  buf        Output buffer.
 * @param  len        Number of bytes to read.
 * @return            0 on success.
 */
int esc_read_process_data(const esc_slave_t *esc, uint16_t offset,
                          uint8_t *buf, uint16_t len);

/**
 * @brief  Write block of data to ESC process RAM.
 * @param  esc     Slave.
 * @param  offset  Offset from process RAM base.
 * @param  buf     Data to write.
 * @param  len     Number of bytes.
 * @return         0 on success.
 */
int esc_write_process_data(esc_slave_t *esc, uint16_t offset,
                           const uint8_t *buf, uint16_t len);

/**
 * @brief  Detect port link status from DL status register.
 *
 * L3: Each port's link status is reported in 0x0110. This function
 *     extracts the individual port status bits.
 *
 * @param  esc       Slave.
 * @param  port      Port number (0–3).
 * @param  link_up   [out] 1 if link detected, 0 otherwise.
 * @param  activity  [out] 1 if port active, 0 otherwise.
 * @return           0 on success.
 */
int esc_port_status(const esc_slave_t *esc, uint8_t port,
                    uint8_t *link_up, uint8_t *activity);

/**
 * @brief  Reset error counters for all ports.
 * @param  esc  Slave.
 */
void esc_reset_error_counters(esc_slave_t *esc);

/**
 * @brief  Configure an FMMU unit on the slave.
 *
 * L3: FMMU configuration is written to registers 0x0600+N*16 through
 *     0x060F+N*16. This function encodes the FMMU configuration.
 *
 * @param  esc   Slave.
 * @param  fmmu  FMMU configuration to apply.
 * @return       0 on success, -1 if invalid.
 */
int esc_configure_fmmu(esc_slave_t *esc, const fmmu_config_t *fmmu);

/**
 * @brief  Configure a SyncManager channel on the slave.
 * @param  esc  Slave.
 * @param  sm   SyncManager configuration.
 * @return      0 on success.
 */
int esc_configure_sm(esc_slave_t *esc, const syncmanager_config_t *sm);

/**
 * @brief  Request a state change on the slave (write AL Control + acknowledge).
 *
 * L2: The EtherCAT State Machine (ESM) requires the master to write
 *     the target state to AL Control (0x0120) with the acknowledge bit set.
 *     The slave processes this and updates AL Status (0x0130).
 *
 * @param  esc        Slave.
 * @param  new_state  Target state (EC_STATE_*).
 * @return            0 if state change accepted, -1 if invalid transition.
 */
int esc_request_state(esc_slave_t *esc, uint8_t new_state);

/**
 * @brief  Get the current ESM state of the slave.
 * @param  esc    Slave.
 * @param  state  [out] Current state (EC_STATE_*).
 * @return        0 on success.
 */
int esc_get_state(const esc_slave_t *esc, uint8_t *state);

/**
 * @brief  Free process RAM allocated by esc_init_default.
 * @param  esc  Slave to clean up.
 */
void esc_cleanup(esc_slave_t *esc);

#ifdef __cplusplus
}
#endif

#endif /* ETHERCAT_ESC_H */