/**
 * @file ethercat_esc.c
 * @brief EtherCAT Slave Controller (ESC) register emulation and access.
 *
 * Implements the ESC register model from ETG.1000.4.
 * Each function corresponds to a specific ESC access pattern.
 */

#include "ethercat_esc.h"
#include "ethercat_frame.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* ============================================================================
 * L1: ESC Initialization with ET1100-compatible defaults
 * ============================================================================
 * Knowledge: The Beckhoff ET1100 is the reference ESC ASIC. It provides:
 *   - 4 FMMU units
 *   - 8 SyncManager channels
 *   - 4 MII ports (port 0–3)
 *   - 64-bit Distributed Clocks
 *   - 8 KB process data RAM (typical)
 *   - I2C EEPROM interface for ESI
 */
void esc_init_default(esc_slave_t *esc, uint16_t station_alias,
                      uint8_t process_ram_kb)
{
    if (!esc) return;

    memset(esc, 0, sizeof(esc_slave_t));

    /* ESC identity — ET1100-compatible */
    esc->esc_type = 5;             /* ET1100 */
    esc->esc_revision = 0;
    esc->esc_build = 0x0001;
    esc->fmmu_count = 4;
    esc->sm_count = 8;
    esc->ram_size_kb = process_ram_kb > 0 ? process_ram_kb : 8;
    esc->port_descriptor = ESC_PORT_MII0 | ESC_PORT_MII1 | ESC_PORT_MII2 | ESC_PORT_MII3;
    esc->esc_features = ESC_FEAT_FMMU | ESC_FEAT_DC | ESC_FEAT_LRW
                      | ESC_FEAT_EEPROM_ACCESS | ESC_FEAT_SII;

    /* Configured station address */
    esc->station_alias = station_alias;
    esc->station_alias_enable = (station_alias > 0) ? 1 : 0;

    /* Data link defaults */
    esc->dl_control = 0;
    esc->dl_status = 0;

    /* AL status: start in INIT state */
    esc->al_control = 0;
    esc->al_status = EC_STATE_INIT;   /* Bits[3:0] = INIT */
    esc->al_status_code = AL_STATUS_NO_ERROR;

    /* PDI/ESC config */
    esc->pdi_control = 0;
    esc->esc_config = 0;

    /* Process RAM allocation */
    esc->process_ram_size = (uint16_t)process_ram_kb * 1024;
    if (esc->process_ram_size > 0) {
        esc->process_ram = (uint8_t *)calloc(1, esc->process_ram_size);
    } else {
        esc->process_ram = NULL;
        esc->process_ram_size = 0;
    }

    /* Default port link: port 0 and port 1 linked for line topology */
    esc->port0_link = 1;
    esc->port1_link = 1;
    esc->port2_link = 0;
    esc->port3_link = 0;

    /* Initialize FMMU and SM to unused */
    for (int i = 0; i < EC_MAX_FMMU_UNITS; i++) {
        esc->fmmu[i].fmmu_index = (uint8_t)i;
        esc->fmmu[i].active = 0;
    }
    for (int i = 0; i < EC_MAX_SM_CHANNELS; i++) {
        esc->sm[i].sm_index = (uint8_t)i;
        esc->sm[i].activate = 0;
    }

    /* Watchdog defaults: disabled */
    esc->watchdog.watchdog_pdi = 0;
    esc->watchdog.watchdog_sm = 0;

    /* Identity defaults */
    esc->vendor_id = 0x00000002;     /* Beckhoff */
    esc->product_code = 0x00000001;
    esc->revision_number = 0x00010000;
    esc->serial_number = 0;
}

/* ============================================================================
 * L3: ESC Register Byte Read
 * ============================================================================
 * Knowledge: ESC registers are directly addressable through the datagram
 * mechanism. The address space is divided into:
 *   0x0000–0x0FFF: ESC registers (read-only, read-write, or write-only)
 *   0x1000–0xFFFF: Process data RAM (read-write via SyncManager)
 *
 * Register access must respect:
 *   - Alignment: some registers require 2/4-byte alignment
 *   - Access size: some registers are byte, word, or dword only
 *   - Read-only registers: writes are ignored or cause errors
 */
int esc_read_byte(const esc_slave_t *esc, uint16_t address, uint8_t *value)
{
    if (!esc || !value) return -1;

    /* Process RAM region? */
    if (address >= ESC_REG_PROCESS_RAM) {
        uint16_t ram_offset = address - ESC_REG_PROCESS_RAM;
        if (!esc->process_ram || ram_offset >= esc->process_ram_size) {
            return -1;
        }
        *value = esc->process_ram[ram_offset];
        return 0;
    }

    /* Register space — map known registers */
    switch (address) {
    case ESC_REG_TYPE:       *value = esc->esc_type; break;
    case ESC_REG_REVISION:   *value = esc->esc_revision; break;
    case ESC_REG_FMMU_COUNT: *value = esc->fmmu_count; break;
    case ESC_REG_SM_COUNT:   *value = esc->sm_count; break;
    case ESC_REG_RAM_SIZE:   *value = esc->ram_size_kb; break;
    case ESC_REG_PORT_DESC:  *value = esc->port_descriptor; break;

    case ESC_REG_AL_STATUS:
        /* Low byte of AL status register (current state) */
        *value = (uint8_t)(esc->al_status & 0xFF);
        break;
    case ESC_REG_AL_STATUS + 1:
        *value = (uint8_t)((esc->al_status >> 8) & 0xFF);
        break;

    case ESC_REG_AL_STATUS_CODE:
        *value = (uint8_t)(esc->al_status_code & 0xFF);
        break;
    case ESC_REG_AL_STATUS_CODE + 1:
        *value = (uint8_t)((esc->al_status_code >> 8) & 0xFF);
        break;

    case ESC_REG_RX_ERR_PORT0: *value = esc->rx_error[0]; break;
    case ESC_REG_RX_ERR_PORT1: *value = esc->rx_error[1]; break;
    case ESC_REG_RX_ERR_PORT2: *value = esc->rx_error[2]; break;
    case ESC_REG_RX_ERR_PORT3: *value = esc->rx_error[3]; break;

    case ESC_REG_LOST_LINK_CNT0: *value = esc->lost_link_cnt[0]; break;
    case ESC_REG_LOST_LINK_CNT1: *value = esc->lost_link_cnt[1]; break;
    case ESC_REG_LOST_LINK_CNT2: *value = esc->lost_link_cnt[2]; break;
    case ESC_REG_LOST_LINK_CNT3: *value = esc->lost_link_cnt[3]; break;

    default:
        /* Unknown register: return 0 for unhandled addresses */
        *value = 0;
        break;
    }
    return 0;
}

/* ============================================================================
 * L3: ESC Register Byte Write
 * ============================================================================
 * Knowledge: Write operations trigger side effects for certain registers:
 *   - AL Control (0x0120): writing target state starts state change
 *   - DL Control (0x0100): writing closes/opens ports
 *   - Error counters (0x0300+): writing 0 clears the counter
 */
int esc_write_byte(esc_slave_t *esc, uint16_t address, uint8_t value)
{
    if (!esc) return -1;

    /* Process RAM write */
    if (address >= ESC_REG_PROCESS_RAM) {
        uint16_t ram_offset = address - ESC_REG_PROCESS_RAM;
        if (!esc->process_ram || ram_offset >= esc->process_ram_size) {
            return -1;
        }
        esc->process_ram[ram_offset] = value;
        return 0;
    }

    /* Register space writes */
    switch (address) {
    case ESC_REG_AL_CONTROL:
        esc->al_control = (esc->al_control & 0xFF00) | value;
        break;
    case ESC_REG_AL_CONTROL + 1:
        esc->al_control = (esc->al_control & 0x00FF) | ((uint16_t)value << 8);
        break;

    case ESC_REG_DL_CONTROL:
        esc->dl_control = (esc->dl_control & 0xFF00) | value;
        break;
    case ESC_REG_DL_CONTROL + 1:
        esc->dl_control = (esc->dl_control & 0x00FF) | ((uint16_t)value << 8);
        break;

    case ESC_REG_RX_ERR_PORT0: esc->rx_error[0] = value; break;
    case ESC_REG_RX_ERR_PORT1: esc->rx_error[1] = value; break;
    case ESC_REG_RX_ERR_PORT2: esc->rx_error[2] = value; break;
    case ESC_REG_RX_ERR_PORT3: esc->rx_error[3] = value; break;

    case ESC_REG_LOST_LINK_CNT0: esc->lost_link_cnt[0] = value; break;
    case ESC_REG_LOST_LINK_CNT1: esc->lost_link_cnt[1] = value; break;
    case ESC_REG_LOST_LINK_CNT2: esc->lost_link_cnt[2] = value; break;
    case ESC_REG_LOST_LINK_CNT3: esc->lost_link_cnt[3] = value; break;

    case ESC_REG_PDI_CONTROL: esc->pdi_control = value; break;
    case ESC_REG_ESC_CONF:    esc->esc_config = value; break;

    default:
        /* Unknown register: ignore write (like real hardware) */
        break;
    }
    return 0;
}

/* ============================================================================
 * L3: ESC Word Read/Write
 * ============================================================================
 */
int esc_read_word(const esc_slave_t *esc, uint16_t address, uint16_t *value)
{
    if (!esc || !value) return -1;

    uint8_t lo, hi;
    if (esc_read_byte(esc, address, &lo) != 0) return -1;
    if (esc_read_byte(esc, address + 1, &hi) != 0) return -1;

    *value = (uint16_t)lo | ((uint16_t)hi << 8);
    return 0;
}

int esc_write_word(esc_slave_t *esc, uint16_t address, uint16_t value)
{
    if (!esc) return -1;

    if (esc_write_byte(esc, address, (uint8_t)(value & 0xFF)) != 0) return -1;
    if (esc_write_byte(esc, address + 1, (uint8_t)((value >> 8) & 0xFF)) != 0) return -1;

    return 0;
}

/* ============================================================================
 * L3: Process Data Block Read/Write
 * ============================================================================
 * Knowledge: Process data is exchanged via SyncManager-managed buffers.
 * The master reads/writes blocks of process data at configurable offsets
 * within the ESC process RAM. SyncManager handles buffer consistency.
 */
int esc_read_process_data(const esc_slave_t *esc, uint16_t offset,
                          uint8_t *buf, uint16_t len)
{
    if (!esc || !buf || !esc->process_ram) return -1;
    if (offset + len > esc->process_ram_size) return -1;

    memcpy(buf, esc->process_ram + offset, len);
    return 0;
}

int esc_write_process_data(esc_slave_t *esc, uint16_t offset,
                           const uint8_t *buf, uint16_t len)
{
    if (!esc || !buf || !esc->process_ram) return -1;
    if (offset + len > esc->process_ram_size) return -1;

    memcpy(esc->process_ram + offset, buf, len);
    return 0;
}

/* ============================================================================
 * L3: Port Link Status Detection
 * ============================================================================
 * Knowledge: The DL Status register (0x0110) provides per-port link
 * and activity information. The master scans this during topology
 * detection to determine which ports are connected.
 *
 * Bits [3:0] = link status for ports 0–3
 * Bits [7:4] = activity for ports 0–3
 */
int esc_port_status(const esc_slave_t *esc, uint8_t port,
                    uint8_t *link_up, uint8_t *activity)
{
    if (!esc || !link_up || !activity) return -1;
    if (port > 3) return -1;

    switch (port) {
    case 0: *link_up = esc->port0_link; break;
    case 1: *link_up = esc->port1_link; break;
    case 2: *link_up = esc->port2_link; break;
    case 3: *link_up = esc->port3_link; break;
    default: *link_up = 0; break;
    }
    *activity = 0; /* Activity tracking not emulated */

    return 0;
}

/* ============================================================================
 * L3: Error Counter Reset
 * ============================================================================
 * Knowledge: Error counters (RX errors, lost links) accumulate in the ESC.
 * Resetting them is part of the diagnostic workflow — after a known issue is
 * resolved, counters are cleared to detect new errors.
 */
void esc_reset_error_counters(esc_slave_t *esc)
{
    if (!esc) return;
    memset(esc->rx_error, 0, sizeof(esc->rx_error));
    memset(esc->fwd_rx_error, 0, sizeof(esc->fwd_rx_error));
    memset(esc->lost_link_cnt, 0, sizeof(esc->lost_link_cnt));
    memset(esc->rx_frame_count, 0, sizeof(esc->rx_frame_count));
}

/* ============================================================================
 * L3: FMMU Configuration
 * ============================================================================
 * Knowledge: Each FMMU maps a logical address range to a physical address
 * range within the ESC. The configuration is written to registers
 * 0x0600 + i*16 through 0x060F + i*16.
 *
 * FMMU configuration bytes (16 bytes per FMMU):
 *   [0:3]   Logical start address
 *   [4:5]   Logical length
 *   [6]     Logical start bit
 *   [7]     Logical stop bit
 *   [8:9]   Physical start address
 *   [10]    Physical start bit
 *   [11]    Type (0=unused, 1=output, 2=input)
 *   [12]    Activate (1=active)
 *   [13:15] Reserved
 */
int esc_configure_fmmu(esc_slave_t *esc, const fmmu_config_t *fmmu)
{
    if (!esc || !fmmu) return -1;
    if (fmmu->fmmu_index >= esc->fmmu_count) return -1;
    if (fmmu->physical_start + fmmu->logical_length > esc->process_ram_size) return -1;

    esc->fmmu[fmmu->fmmu_index] = *fmmu;
    esc->fmmu[fmmu->fmmu_index].active = fmmu->fmmu_type > 0 ? 1 : 0;

    return 0;
}

/* ============================================================================
 * L3: SyncManager Configuration
 * ============================================================================
 * Knowledge: SyncManager configuration is written to registers 0x0800 + i*8.
 * Each SM entry uses 8 bytes: Physical Start (2B), Length (2B), Control (1B),
 * Status (1B), Activate (1B), PDI Control (1B).
 *
 * SM0/SM1 are typically Mailbox (acyclic), SM2/SM3 are Buffered (cyclic).
 */
int esc_configure_sm(esc_slave_t *esc, const syncmanager_config_t *sm)
{
    if (!esc || !sm) return -1;
    if (sm->sm_index >= esc->sm_count) return -1;
    if (sm->physical_start + sm->length > esc->process_ram_size) return -1;

    esc->sm[sm->sm_index] = *sm;
    return 0;
}

/* ============================================================================
 * L2: State Change Request (ESM)
 * ============================================================================
 * Knowledge: The master requests a state change by writing the target state
 * to AL Control register (0x0120) with the acknowledge bit set. The slave
 * processes the request and updates AL Status (0x0130).
 *
 * State change acceptance:
 *   - Slave checks if transition is valid from current state.
 *   - If valid: slave transitions and sets State Changed bit (0x0020) in AL Status.
 *   - If invalid: slave stays in current state and may set error.
 *
 * The master must poll AL Status until State Changed is set.
 */
int esc_request_state(esc_slave_t *esc, uint8_t new_state)
{
    if (!esc) return -1;

    uint8_t current_state = (uint8_t)(esc->al_status & AL_STATUS_STATE_MASK);

    /* Map enum values to ESM state numbers */
    ec_slave_state_t from, to;
    switch (current_state) {
    case 1: from = EC_STATE_INIT; break;
    case 2: from = EC_STATE_PREOP; break;
    case 3: from = EC_STATE_BOOTSTRAP; break;
    case 4: from = EC_STATE_SAFEOP; break;
    case 8: from = EC_STATE_OP; break;
    default: return -1;
    }

    switch (new_state) {
    case 1: to = EC_STATE_INIT; break;
    case 2: to = EC_STATE_PREOP; break;
    case 3: to = EC_STATE_BOOTSTRAP; break;
    case 4: to = EC_STATE_SAFEOP; break;
    case 8: to = EC_STATE_OP; break;
    default: return -1;
    }

    if (!ec_state_transition_valid(from, to)) return -1;

    /* Simulate state transition: set AL control, then AL status follows */
    esc->al_control = (esc->al_control & ~(uint16_t)AL_CTRL_STATE_MASK) | new_state;
    esc->al_control |= AL_CTRL_ACKNOWLEDGE;

    /* Emulate slave processing: transition state */
    esc->al_status = (esc->al_status & ~(uint16_t)AL_STATUS_STATE_MASK) | new_state;
    esc->al_status |= AL_STATUS_STATE_CHANGED;
    esc->al_status_code = AL_STATUS_NO_ERROR;

    return 0;
}

/* ============================================================================
 * L2: Get Current ESM State
 * ============================================================================
 */
int esc_get_state(const esc_slave_t *esc, uint8_t *state)
{
    if (!esc || !state) return -1;
    *state = (uint8_t)(esc->al_status & AL_STATUS_STATE_MASK);
    return 0;
}

/* ============================================================================
 * L3: ESC Cleanup
 * ============================================================================
 */
void esc_cleanup(esc_slave_t *esc)
{
    if (!esc) return;
    if (esc->process_ram) {
        free(esc->process_ram);
        esc->process_ram = NULL;
    }
    esc->process_ram_size = 0;
}