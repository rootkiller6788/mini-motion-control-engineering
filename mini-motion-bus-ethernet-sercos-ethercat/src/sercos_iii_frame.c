/**
 * @file sercos_iii_frame.c
 * @brief SERCOS III frame construction, initialization, and analysis.
 *
 * Implements IEC 61491 frame operations: MST generation, MDT/AT
 * container construction, and cycle length calculation.
 */

#include "sercos_iii_frame.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* ============================================================================
 * L1: MST Initialization
 * ============================================================================
 * Knowledge: The Master Synchronization Telegram (MST) is the timing
 * reference for every SERCOS III cycle. The MST:
 *   - Is always 46 bytes (minimum Ethernet frame + padding)
 *   - Uses broadcast destination MAC
 *   - Contains the current phase, MDT/AT lengths, and timestamp
 *   - Is sent at the start of every communication cycle
 *
 * The cycle sequence number increments each cycle and wraps at 65535.
 * This allows slaves to detect missed cycles.
 */
void sercos_mst_init(sercos_mst_t *mst, const uint8_t src_mac[6],
                     uint8_t phase, uint16_t mdt_length, uint16_t at_length,
                     uint16_t device_count, uint32_t timestamp)
{
    if (!mst || !src_mac) return;

    memset(mst, 0, sizeof(sercos_mst_t));

    /* Ethernet header: broadcast destination */
    for (int i = 0; i < 6; i++) {
        mst->dst_mac[i] = 0xFF;
    }
    memcpy(mst->src_mac, src_mac, 6);
    mst->ethertype = SERCOS_MST_ETHERTYPE;

    /* SERCOS III parameters */
    mst->version = 2;        /* SERCOS III V1.3 / IEC 61491 Ed.2 */
    mst->phase = phase;
    mst->mdt_length = mdt_length;
    mst->at_length = at_length;
    mst->sequence_number = 0;
    mst->topology_mode = 0;  /* 0 = ring, 1 = line */
    mst->hotplug_flags = 0;
    mst->device_count = device_count;
    mst->sync_jitter = 0;
    mst->mst_timestamp = timestamp;
}

/* ============================================================================
 * L3: SERCOS Cycle Initialization
 * ============================================================================
 * Knowledge: A SERCOS III cycle consists of MST, MDT, and AT. The cycle
 * structure holds all three components for simulation and analysis.
 * Per-device containers are dynamically allocated based on device count.
 */
void sercos_cycle_init(sercos_cycle_t *cycle, uint16_t num_devices)
{
    if (!cycle) return;

    memset(cycle, 0, sizeof(sercos_cycle_t));
    cycle->device_count = num_devices;

    if (num_devices > 0) {
        cycle->mdt_containers = (sercos_mdt_container_t *)calloc(
            num_devices, sizeof(sercos_mdt_container_t));
        cycle->at_containers = (sercos_at_container_t *)calloc(
            num_devices, sizeof(sercos_at_container_t));
    }
}

/* ============================================================================
 * L3: MDT Container Construction
 * ============================================================================
 * Knowledge: Each device container in the MDT carries:
 *   1. Device address (topology position)
 *   2. Control word (state machine commands)
 *   3. Cyclic real-time data (position/velocity/torque setpoints)
 *   4. Optional service channel data (parameter access)
 *
 * The container length determines the total MDT length and thus
 * the cycle timing budget.
 */
int sercos_mdt_container_build(sercos_mdt_container_t *container,
                               uint16_t address,
                               const uint8_t *cyclic_data,
                               uint16_t cyclic_len)
{
    if (!container) return -1;
    if (cyclic_len > SERCOS_MAX_CYCLIC_DATA) return -1;

    memset(container, 0, sizeof(sercos_mdt_container_t));
    container->address = address;
    container->control_word = 0;  /* Default: drive disabled */
    container->cyclic_data_len = cyclic_len;
    container->service_channel_en = 0;
    container->service_data_len = 0;

    if (cyclic_data && cyclic_len > 0) {
        memcpy(container->cyclic_data, cyclic_data, cyclic_len);
    }

    /* CRC — computed by ESC hardware in real deployment.
     * The container CRC covers address + control + cyclic data.
     * CRC-16 (CCITT polynomial 0x1021) is used per IEC 61491 §6.3. */
    container->container_crc = 0;

    return 0;
}

/* ============================================================================
 * L3: AT Container Construction
 * ============================================================================
 * Knowledge: The AT container is constructed by the slave, carrying
 * feedback data back to the master. The structure mirrors the MDT
 * container but carries drive status and feedback values.
 */
int sercos_at_container_build(sercos_at_container_t *container,
                              uint16_t address,
                              const uint8_t *cyclic_data,
                              uint16_t cyclic_len)
{
    if (!container) return -1;
    if (cyclic_len > SERCOS_MAX_CYCLIC_DATA) return -1;

    memset(container, 0, sizeof(sercos_at_container_t));
    container->address = address;
    container->status_word = 0;   /* Default: no status bits set */
    container->cyclic_data_len = cyclic_len;
    container->service_channel_en = 0;
    container->service_data_len = 0;

    if (cyclic_data && cyclic_len > 0) {
        memcpy(container->cyclic_data, cyclic_data, cyclic_len);
    }

    container->container_crc = 0;

    return 0;
}

/* ============================================================================
 * L3: MDT and AT Length Calculation
 * ============================================================================
 * Knowledge: The total MDT/AT length determines the communication cycle
 * budget. Each device container includes:
 *   - Fixed overhead: 8 bytes (address + control + lengths + CRC)
 *   - Cyclic data: variable, per-drive
 *   - Service channel: optional, up to 164 bytes
 *
 * MDT length = SERCOS_MDT_HEADER_SIZE + sum(per_device_overhead + data)
 * AT length  = SERCOS_AT_HEADER_SIZE  + sum(per_device_overhead + data)
 */
uint16_t sercos_calc_mdt_length(uint16_t num_devices,
                                const uint16_t *cyclic_lens)
{
    uint16_t total = SERCOS_MDT_HEADER_SIZE;

    for (uint16_t i = 0; i < num_devices; i++) {
        uint16_t data_len = cyclic_lens ? cyclic_lens[i] : 0;
        /* Per-device overhead: address(2) + control(2) + len(2) +
           svc_en(1) + svc_len(1) + crc(2) = 10 bytes */
        total += 10 + data_len;
    }
    return total;
}

uint16_t sercos_calc_at_length(uint16_t num_devices,
                               const uint16_t *cyclic_lens)
{
    uint16_t total = SERCOS_AT_HEADER_SIZE;

    for (uint16_t i = 0; i < num_devices; i++) {
        uint16_t data_len = cyclic_lens ? cyclic_lens[i] : 0;
        total += 10 + data_len;
    }
    return total;
}

/* ============================================================================
 * L3: Cleanup
 * ============================================================================
 */
void sercos_cycle_cleanup(sercos_cycle_t *cycle)
{
    if (!cycle) return;
    if (cycle->mdt_containers) {
        free(cycle->mdt_containers);
        cycle->mdt_containers = NULL;
    }
    if (cycle->at_containers) {
        free(cycle->at_containers);
        cycle->at_containers = NULL;
    }
    cycle->device_count = 0;
}

/* ============================================================================
 * L2: Service Channel Transaction Initialization
 * ============================================================================
 * Knowledge: The SERCOS service channel enables acyclic parameter access
 * during cyclic operation. This is essential for:
 *   - Reading drive diagnostics while running
 *   - Adjusting tuning parameters without stopping
 *   - Reading actual values for monitoring
 *
 * Each transaction targets a specific IDN (Identification Number).
 * Standard IDNs use the S-0-XXXX namespace; product-specific use P-0-XXXX.
 */
void sercos_svc_init_read(sercos_svc_transaction_t *tx, uint16_t idn)
{
    if (!tx) return;
    memset(tx, 0, sizeof(sercos_svc_transaction_t));
    tx->command = SERCOS_SVC_READ;
    tx->idn = idn;
    tx->element = 0;
    tx->data_length = 0;
    tx->error_code = 0;
    tx->complete = 0;
}

void sercos_svc_init_write(sercos_svc_transaction_t *tx, uint16_t idn,
                           const uint8_t *data, uint16_t len)
{
    if (!tx) return;
    memset(tx, 0, sizeof(sercos_svc_transaction_t));
    tx->command = SERCOS_SVC_WRITE;
    tx->idn = idn;
    tx->element = 0;
    tx->data_length = len;

    if (data && len > 0 && len <= SERCOS_SVC_CHAN_MAX_DATA) {
        memcpy(tx->data, data, len);
    }

    tx->error_code = 0;
    tx->complete = 0;
}

/* ============================================================================
 * L1: Service Channel Command Name
 * ============================================================================
 */
const char *sercos_svc_cmd_name(sercos_svc_cmd_t cmd)
{
    switch (cmd) {
    case SERCOS_SVC_READ:       return "READ";
    case SERCOS_SVC_WRITE:      return "WRITE";
    case SERCOS_SVC_READ_RESP:  return "READ_RESP";
    case SERCOS_SVC_WRITE_RESP: return "WRITE_RESP";
    case SERCOS_SVC_ERROR:      return "ERROR";
    case SERCOS_SVC_PROC_CMD:   return "PROC_CMD";
    default:                    return "UNKNOWN";
    }
}