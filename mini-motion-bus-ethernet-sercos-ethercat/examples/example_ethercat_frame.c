/**
 * @file example_ethercat_frame.c
 * @brief L6 Example: Demonstrate EtherCAT frame construction, parsing, and
 *        ESC state machine transitions for a typical slave scan sequence.
 *
 * This is an end-to-end example simulating a 4-slave EtherCAT network
 * initialization: topology detection, state transitions, and WKC checking.
 */

#include "ethercat_frame.h"
#include "ethercat_esc.h"
#include "ethercat_dc.h"
#include "fieldbus_common.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

int main(void)
{
    printf("\n");
    printf("================================================================\n");
    printf("  Example: EtherCAT Slave Scan and ESM State Transitions\n");
    printf("================================================================\n\n");

    /* --- Step 1: Initialize 4 slave ESCs --- */
    esc_slave_t slaves[4];
    for (int i = 0; i < 4; i++) {
        esc_init_default(&slaves[i], i + 1, 4);
        printf("  Slave %d: type=ET1100, alias=%d, FMMU=%d, SM=%d\n",
               i, slaves[i].station_alias,
               slaves[i].fmmu_count, slaves[i].sm_count);
    }

    printf("\n  --- ESM State Transition Sequence ---\n\n");

    /* --- Step 2: Transition all slaves INIT → PREOP --- */
    printf("  [1] INIT → PREOP\n");
    for (int i = 0; i < 4; i++) {
        int rc = esc_request_state(&slaves[i], EC_STATE_PREOP);
        uint8_t state;
        esc_get_state(&slaves[i], &state);
        printf("       Slave %d: rc=%d, state=%s\n",
               i, rc, ec_state_name((ec_slave_state_t)state));
    }

    /* --- Step 3: PREOP → SAFEOP (requires mailbox init — simulated) --- */
    printf("\n  [2] PREOP → SAFEOP\n");
    for (int i = 0; i < 4; i++) {
        int rc = esc_request_state(&slaves[i], EC_STATE_SAFEOP);
        uint8_t state;
        esc_get_state(&slaves[i], &state);
        printf("       Slave %d: rc=%d, state=%s\n",
               i, rc, ec_state_name((ec_slave_state_t)state));
    }

    /* --- Step 4: SAFEOP → OP --- */
    printf("\n  [3] SAFEOP → OP\n");
    for (int i = 0; i < 4; i++) {
        int rc = esc_request_state(&slaves[i], EC_STATE_OP);
        uint8_t state;
        esc_get_state(&slaves[i], &state);
        printf("       Slave %d: rc=%d, state=%s\n",
               i, rc, ec_state_name((ec_slave_state_t)state));
    }

    /* --- Step 5: Build a logical process data frame --- */
    printf("\n  --- Building Process Data Frame ---\n");

    ec_frame_t frame;
    uint8_t dst[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src[6] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05};

    ec_frame_init(&frame, dst, src);

    /* Logical write: output process data to 4 slaves via FMMU */
    uint8_t pdo_out[40];
    memset(pdo_out, 0, 40);
    pdo_out[0] = 0x0F; pdo_out[1] = 0x00;  /* Controlword: enable operation */

    ec_frame_add_lwr(&frame, 0x00001000, pdo_out, 40, 4);
    printf("  Added LWR datagram: addr=0x00001000, len=40, expWKC=4\n");

    /* Logical read: input process data from 4 slaves */
    ec_frame_add_lrd(&frame, 0x00002000, 40, 4);
    printf("  Added LRD datagram: addr=0x00002000, len=40, expWKC=4\n");

    /* Serialize */
    ec_frame_serialize(&frame);
    printf("  Frame serialized: %u datagrams, %u payload bytes\n",
           frame.num_datagrams, frame.payload_length);

    /* --- Step 6: Working Counter verification --- */
    printf("\n  --- WKC Verification ---\n");

    /* Simulate: all 4 slaves responded correctly */
    frame.datagrams[0].working_counter = 4;
    frame.datagrams[1].working_counter = 4;

    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        wkc_result_t wkc = ec_wkc_check(&frame.datagrams[i],
                                         frame.datagrams[i].working_counter);
        printf("  Datagram %u: WKC=%u, expected=%u, match=%s\n",
               i, wkc.wkc_value, wkc.expected_value,
               wkc.is_match ? "YES" : "MISMATCH!");
    }

    /* --- Step 7: Simulate a WKC mismatch (slave 2 lost) --- */
    printf("\n  --- Simulating Slave 2 Communication Loss ---\n");
    frame.datagrams[0].working_counter = 3;  /* One slave missing */
    wkc_result_t bad_wkc = ec_wkc_check(&frame.datagrams[0], 4);
    printf("  WKC=%u (expected 4), match=%s — DETECTED SLAVE LOSS!\n",
           bad_wkc.wkc_value, bad_wkc.is_match ? "YES" : "NO");

    /* Cleanup */
    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        if (frame.datagrams[i].data) free(frame.datagrams[i].data);
    }
    for (int i = 0; i < 4; i++) {
        esc_cleanup(&slaves[i]);
    }

    printf("\n================================================================\n");
    printf("  Example Complete\n");
    printf("================================================================\n\n");

    return 0;
}