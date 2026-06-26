/**
 * @file ethercat_frame.c
 * @brief EtherCAT frame construction, serialization, parsing, and WKC checking.
 *
 * Implementation of ETG.1000.3 Data Link Layer frame operations.
 * Each function implements an independent layer of the protocol stack.
 */

#include "ethercat_frame.h"
#include "fieldbus_common.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ============================================================================
 * L1-L2: ESM State Names and Valid Transitions
 * ============================================================================
 * Knowledge: The ESM defines states visible at the Application Layer.
 * State transitions follow a specific directed graph (ETG.1000.6 Table 5.1):
 *   Init → (PreOp | Bootstrap)
 *   PreOp → (SafeOp | Init)
 *   Bootstrap → Init
 *   SafeOp → (Op | PreOp | Init)
 *   Op → (SafeOp | Init)
 */

const char *ec_state_name(ec_slave_state_t state)
{
    switch (state) {
    case EC_STATE_INIT:      return "INIT";
    case EC_STATE_PREOP:     return "PREOP";
    case EC_STATE_BOOTSTRAP: return "BOOTSTRAP";
    case EC_STATE_SAFEOP:    return "SAFEOP";
    case EC_STATE_OP:        return "OP";
    default:                 return "UNKNOWN";
    }
}

int ec_state_transition_valid(ec_slave_state_t from, ec_slave_state_t to)
{
    /* ETG.1000.6 Table 5.1 — valid state transitions */
    switch (from) {
    case EC_STATE_INIT:
        return (to == EC_STATE_PREOP || to == EC_STATE_BOOTSTRAP);
    case EC_STATE_PREOP:
        return (to == EC_STATE_SAFEOP || to == EC_STATE_INIT);
    case EC_STATE_BOOTSTRAP:
        return (to == EC_STATE_INIT);  /* Only back to Init */
    case EC_STATE_SAFEOP:
        return (to == EC_STATE_OP || to == EC_STATE_PREOP || to == EC_STATE_INIT);
    case EC_STATE_OP:
        return (to == EC_STATE_SAFEOP || to == EC_STATE_INIT);
    default:
        return 0;
    }
}

/* ============================================================================
 * L1: Datagram Command Name Lookup
 * ============================================================================
 */
const char *ec_cmd_name(ec_datagram_cmd_t cmd)
{
    switch (cmd) {
    case EC_CMD_NOP:   return "NOP";
    case EC_CMD_APRD:  return "APRD";
    case EC_CMD_APWR:  return "APWR";
    case EC_CMD_APRW:  return "APRW";
    case EC_CMD_FPRD:  return "FPRD";
    case EC_CMD_FPWR:  return "FPWR";
    case EC_CMD_FPRW:  return "FPRW";
    case EC_CMD_BRD:   return "BRD";
    case EC_CMD_BWR:   return "BWR";
    case EC_CMD_BRW:   return "BRW";
    case EC_CMD_LRD:   return "LRD";
    case EC_CMD_LWR:   return "LWR";
    case EC_CMD_LRW:   return "LRW";
    case EC_CMD_ARMW:  return "ARMW";
    case EC_CMD_FRMW:  return "FRMW";
    default:           return "???";
    }
}

/* ============================================================================
 * L1: AL Status Code String Lookup
 * ============================================================================
 */
const char *ec_al_status_str(ec_al_status_code_t code)
{
    switch (code) {
    case AL_STATUS_NO_ERROR:             return "No error";
    case AL_STATUS_UNSPECIFIED_ERROR:    return "Unspecified error";
    case AL_STATUS_NO_MEMORY:            return "No memory";
    case AL_STATUS_INVALID_DEVICE_SETUP: return "Invalid device setup";
    case AL_STATUS_INVALID_STATE_CHANGE: return "Invalid state change request";
    case AL_STATUS_UNKNOWN_REQUEST:      return "Unknown mailbox request";
    case AL_STATUS_SDO_ABORT:            return "SDO abort";
    case AL_STATUS_MAILBOX_FULL:         return "Mailbox full";
    case AL_STATUS_WATCHDOG_TIMEOUT:     return "SM watchdog timeout";
    case AL_STATUS_DC_SYNC_ERROR:        return "DC sync error";
    case AL_STATUS_PDI_WATCHDOG_TIMEOUT: return "PDI watchdog timeout";
    case AL_STATUS_EEPROM_LOAD_ERROR:    return "EEPROM load error";
    case AL_STATUS_SII_INTERFACE_ERROR:  return "SII interface error";
    default:                             return "Reserved/unknown AL status";
    }
}

/* ============================================================================
 * L3: Frame Initialization
 * ============================================================================
 * Knowledge: Every EtherCAT frame starts with a standard Ethernet header
 * (6B dst + 6B src + 2B type) followed by the 2B EC header. The EC header
 * length field (11 bits) records total datagram payload bytes.
 */
void ec_frame_init(ec_frame_t *frame, const uint8_t dst_mac[6],
                   const uint8_t src_mac[6])
{
    if (!frame || !dst_mac || !src_mac) return;

    memset(frame, 0, sizeof(ec_frame_t));
    memcpy(frame->dst_mac, dst_mac, 6);
    memcpy(frame->src_mac, src_mac, 6);
    frame->ethertype = EC_ETHERTYPE;

    /* Default EC header: type=1 (EtherCAT), no datagrams yet */
    frame->ec_header.type = 1;
    frame->ec_header.length = 0;
    frame->ec_header.reserved = 0;

    frame->num_datagrams = 0;
    frame->payload_length = 0;
}

/* ============================================================================
 * L3: Add Datagram to Frame
 * ============================================================================
 * Knowledge: Each datagram adds 10 bytes header + N bytes data + 2 bytes WKC
 * to the frame payload. The M (More) flag must be set on all but the last
 * datagram. The frame's EC header length must be updated.
 */
int ec_frame_add_datagram(ec_frame_t *frame, ec_datagram_cmd_t cmd,
                          uint32_t address, const uint8_t *data,
                          uint16_t length, uint16_t flags)
{
    if (!frame) return -1;
    if (frame->num_datagrams >= EC_MAX_DATAGRAMS) return -1;
    if (length > EC_MAX_DATAGRAM_DATA) return -1;

    uint8_t idx = frame->num_datagrams;
    ec_datagram_t *dg = &frame->datagrams[idx];

    dg->cmd = cmd;
    dg->idx = 0;              /* Typically 0 for most commands */
    dg->address = address;
    dg->data_length = length;
    dg->flags = flags;
    dg->irq = 0;
    dg->working_counter = 0;  /* Set after frame processing */

    /* Copy data if provided (for write datagrams) */
    if (data && length > 0) {
        dg->data = (uint8_t *)malloc(length);
        if (!dg->data) return -1;
        memcpy(dg->data, data, length);
    } else {
        dg->data = NULL;
    }

    frame->num_datagrams++;
    return idx;
}

/* ============================================================================
 * L2: Convenience functions for logical addressing
 * ============================================================================
 * Knowledge: Logical read/write uses FMMU to translate 32-bit logical
 * addresses to physical slave memory. The master sets up FMMU mapping
 * during initialization (PreOp→SafeOp transition).
 *
 * LRD: Read data from all slaves that have FMMU mapped to this logical region.
 *      WKC = number of slaves contributing data.
 * LWR: Write data to all slaves that have FMMU mapped to this logical region.
 */
int ec_frame_add_lrd(ec_frame_t *frame, uint32_t logical_addr,
                     uint16_t data_length, uint16_t expected_wkc)
{
    if (!frame) return -1;
    uint16_t flags = EC_DATAGRAM_FLAG_R | EC_DATAGRAM_FLAG_M | EC_DATAGRAM_FLAG_C;
    int idx = ec_frame_add_datagram(frame, EC_CMD_LRD, logical_addr,
                                    NULL, data_length, flags);
    if (idx >= 0) {
        frame->datagrams[idx].working_counter = expected_wkc;
    }
    return idx;
}

int ec_frame_add_lwr(ec_frame_t *frame, uint32_t logical_addr,
                     const uint8_t *data, uint16_t data_length,
                     uint16_t expected_wkc)
{
    if (!frame) return -1;
    uint16_t flags = EC_DATAGRAM_FLAG_M | EC_DATAGRAM_FLAG_C;
    int idx = ec_frame_add_datagram(frame, EC_CMD_LWR, logical_addr,
                                    data, data_length, flags);
    if (idx >= 0) {
        frame->datagrams[idx].working_counter = expected_wkc;
    }
    return idx;
}

int ec_frame_add_brw(ec_frame_t *frame, uint16_t address,
                     const uint8_t *data, uint16_t data_length,
                     uint16_t num_slaves)
{
    if (!frame) return -1;
    uint16_t flags = EC_DATAGRAM_FLAG_M | EC_DATAGRAM_FLAG_C;
    int idx = ec_frame_add_datagram(frame, EC_CMD_BWR, (uint32_t)address,
                                    data, data_length, flags);
    if (idx >= 0) {
        frame->datagrams[idx].working_counter = num_slaves;
    }
    return idx;
}

/* ============================================================================
 * L3: Frame Serialization (to wire format)
 * ============================================================================
 * Knowledge: On the wire, an EtherCAT frame is:
 *   [Ethernet Header 14B] [EC Header 2B] [DG1 Header 10B] [DG1 Data NB]
 *   [DG1 WKC 2B] [DG2...] ... [FCS 4B]
 *
 * The EC header length is the sum of all datagram header+data+wkc bytes.
 * The last datagram must NOT have the M (More) flag set.
 *
 * Serialization produces the complete Ethernet frame payload (excluding
 * Ethernet header and FCS, which are added by the NIC).
 */
int ec_frame_serialize(ec_frame_t *frame)
{
    if (!frame) return -1;
    if (frame->num_datagrams == 0) {
        frame->payload_length = 0;
        frame->raw_payload[0] = 0; /* EC header only, no datagrams */
        return 0;
    }

    /* Start after EC header (2 bytes) */
    uint16_t offset = 0;
    uint16_t total_data_len = 0;

    /* Clear the last datagram's M flag */
    if (frame->num_datagrams > 0) {
        frame->datagrams[frame->num_datagrams - 1].flags &= ~EC_DATAGRAM_FLAG_M;
    }

    for (uint8_t i = 0; i < frame->num_datagrams; i++) {
        ec_datagram_t *dg = &frame->datagrams[i];

        /* Check buffer space */
        if (offset + 10 + dg->data_length + 2 > EC_MAX_FRAME_SIZE) {
            return -1;  /* Frame too large */
        }

        /* Datagram header: Cmd(1) + Idx(1) + Addr(4) + Len(2) + IRQ(2) */
        frame->raw_payload[offset++] = (uint8_t)dg->cmd;
        frame->raw_payload[offset++] = dg->idx;
        /* Address: little-endian 32-bit */
        frame->raw_payload[offset++] = (uint8_t)(dg->address & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((dg->address >> 8) & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((dg->address >> 16) & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((dg->address >> 24) & 0xFF);

        /* Length field: 11 bits data length + flags in upper 5 bits */
        uint16_t len_word = (dg->data_length & 0x07FF);
        if (dg->flags & EC_DATAGRAM_FLAG_R) len_word |= 0x0800;  /* bit 11 */
        if (dg->flags & EC_DATAGRAM_FLAG_M) len_word |= 0x1000;  /* bit 12 */
        if (dg->flags & EC_DATAGRAM_FLAG_C) len_word |= 0x2000;  /* bit 13 */

        frame->raw_payload[offset++] = (uint8_t)(len_word & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((len_word >> 8) & 0xFF);

        /* IRQ */
        frame->raw_payload[offset++] = (uint8_t)(dg->irq & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((dg->irq >> 8) & 0xFF);

        /* Data payload */
        if (dg->data && dg->data_length > 0) {
            memcpy(&frame->raw_payload[offset], dg->data, dg->data_length);
            offset += dg->data_length;
        }

        /* Working Counter — set by slave hardware during frame processing.
         * Each addressed slave increments WKC by 1 if it successfully
         * processes the datagram. Master reads WKC to verify operation. */
        frame->raw_payload[offset++] = (uint8_t)(dg->working_counter & 0xFF);
        frame->raw_payload[offset++] = (uint8_t)((dg->working_counter >> 8) & 0xFF);

        total_data_len += (uint16_t)(10 + dg->data_length + 2);
    }

    frame->payload_length = offset;

    /* Build EC header in raw_payload (prepend) — but we stored directly.
       Actually, the raw_payload starts at the first datagram for parse clarity.
       The EC header length field tracks total datagram bytes. */
    frame->ec_header.length = total_data_len;

    return 0;
}

/* ============================================================================
 * L3: Frame Parsing (from wire format)
 * ============================================================================
 * Knowledge: Parsing reverses serialization. It extracts the EC header length
 * (11 bits), then iterates through datagrams. For each datagram:
 *   - Read 10-byte header
 *   - Extract length and flags
 *   - Read N data bytes
 *   - Read 2-byte WKC
 *
 * Edge cases: truncated frames, zero-length datagrams, flag consistency.
 */
int ec_frame_parse(const uint8_t *raw_data, size_t len, ec_frame_t *frame)
{
    if (!raw_data || !frame) return -1;
    if (len < EC_HEADER_LENGTH) return -1;  /* Need at least EC header */

    memset(frame, 0, sizeof(ec_frame_t));
    frame->ethertype = EC_ETHERTYPE;

    /* Parse EC header (2 bytes): bits [10:0]=length, [15:12]=type */
    uint16_t ec_hdr = (uint16_t)raw_data[0] | ((uint16_t)raw_data[1] << 8);
    frame->ec_header.length = ec_hdr & 0x07FF;
    frame->ec_header.type   = (ec_hdr >> 12) & 0x0F;
    frame->ec_header.reserved = (ec_hdr >> 11) & 0x01;

    size_t offset = EC_HEADER_LENGTH;
    size_t max_offset = EC_HEADER_LENGTH + frame->ec_header.length;

    if (max_offset > len) return -1;  /* Frame truncated */

    uint8_t dg_idx = 0;
    while (offset < max_offset && dg_idx < EC_MAX_DATAGRAMS) {
        /* Need at least 12 bytes for header + WKC */
        if (offset + 12 > max_offset) return -1;

        ec_datagram_t *dg = &frame->datagrams[dg_idx];

        dg->cmd = (ec_datagram_cmd_t)raw_data[offset];
        dg->idx = raw_data[offset + 1];

        /* Address (4 bytes, little-endian) */
        dg->address = (uint32_t)raw_data[offset + 2]
                    | ((uint32_t)raw_data[offset + 3] << 8)
                    | ((uint32_t)raw_data[offset + 4] << 16)
                    | ((uint32_t)raw_data[offset + 5] << 24);

        /* Length + flags (2 bytes) */
        uint16_t len_word = (uint16_t)raw_data[offset + 6]
                          | ((uint16_t)raw_data[offset + 7] << 8);
        dg->data_length = len_word & 0x07FF;
        dg->flags = 0;
        if (len_word & 0x0800) dg->flags |= EC_DATAGRAM_FLAG_R;
        if (len_word & 0x1000) dg->flags |= EC_DATAGRAM_FLAG_M;
        if (len_word & 0x2000) dg->flags |= EC_DATAGRAM_FLAG_C;

        /* IRQ (2 bytes) */
        dg->irq = (uint16_t)raw_data[offset + 8]
                | ((uint16_t)raw_data[offset + 9] << 8);

        offset += 10;  /* Skip past header */

        /* Data payload */
        if (dg->data_length > 0) {
            if (offset + dg->data_length > max_offset) return -1;
            dg->data = (uint8_t *)malloc(dg->data_length);
            if (!dg->data) return -1;
            memcpy(dg->data, &raw_data[offset], dg->data_length);
            offset += dg->data_length;
        }

        /* Working Counter */
        dg->working_counter = (uint16_t)raw_data[offset]
                            | ((uint16_t)raw_data[offset + 1] << 8);
        offset += 2;

        dg_idx++;
    }

    frame->num_datagrams = dg_idx;
    memcpy(frame->raw_payload, raw_data, len > EC_MAX_FRAME_SIZE ? EC_MAX_FRAME_SIZE : len);

    return 0;
}

/* ============================================================================
 * L2: Working Counter Check
 * ============================================================================
 * Knowledge: Each slave increments the WKC by 1 as the datagram passes through
 * (if the slave successfully processes it). The master can detect failed
 * slaves by comparing the returned WKC with the expected value.
 *
 * For read operations: WKC = number of slaves that provided data.
 * For write operations: WKC = number of slaves that accepted data.
 *
 * A read with expected WKC=N that returns WKC=N-1 means one slave did not
 * respond — possibly disconnected, in wrong state, or address mismatch.
 */
wkc_result_t ec_wkc_check(const ec_datagram_t *datagram, uint16_t expected)
{
    wkc_result_t result;
    result.wkc_value = datagram ? datagram->working_counter : 0;
    result.expected_value = expected;
    result.is_match = (result.wkc_value == expected) ? 1 : 0;
    return result;
}

/* ============================================================================
 * L7: Frame Diagnostic Print (for debugging/demo)
 * ============================================================================
 */
void ec_frame_print(const ec_frame_t *frame)
{
    if (!frame) {
        printf("(null frame)\n");
        return;
    }

    printf("=== EtherCAT Frame ===\n");
    printf("  EC Header: length=%u, type=%u\n",
           frame->ec_header.length, frame->ec_header.type);
    printf("  Datagrams: %u\n", frame->num_datagrams);

    for (uint8_t i = 0; i < frame->num_datagrams; i++) {
        const ec_datagram_t *dg = &frame->datagrams[i];
        printf("  [%u] %s addr=0x%08X len=%u flags=0x%02X WKC=%u (exp=%u)\n",
               i, ec_cmd_name(dg->cmd), dg->address, dg->data_length,
               dg->flags, dg->working_counter, dg->working_counter);
    }
    printf("  Payload bytes: %u\n", frame->payload_length);
}