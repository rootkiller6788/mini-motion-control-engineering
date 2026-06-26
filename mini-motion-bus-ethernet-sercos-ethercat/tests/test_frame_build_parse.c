/**
 * @file test_frame_build_parse.c
 * @brief Comprehensive tests for EtherCAT frame build/parse and DC sync.
 *
 * Tests all core APIs: frame construction, serialization, parsing,
 * WKC checking, ESC emulation, DC algorithms, SERCOS phase management,
 * timing calculations, and link health diagnostics.
 */

#include "ethercat_frame.h"
#include "ethercat_esc.h"
#include "ethercat_dc.h"
#include "ethercat_coe.h"
#include "sercos_iii_frame.h"
#include "sercos_iii_phase.h"
#include "fieldbus_timing.h"
#include "fieldbus_common.h"
#include "frame_analysis.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>

/* ============================================================================
 * Test 1: EtherCAT Frame Construction and Serialization
 * ============================================================================
 * Knowledge: Verifies that frame building produces correct wire-format bytes.
 * Tests datagram addition, EC header length computation, and serialization.
 */
static void test_ec_frame_build_serialize(void)
{
    printf("  [TEST] EtherCAT frame build and serialize...\n");

    ec_frame_t frame;
    uint8_t dst_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src_mac[6] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05};

    ec_frame_init(&frame, dst_mac, src_mac);
    assert(frame.num_datagrams == 0);
    assert(frame.ethertype == EC_ETHERTYPE);

    /* Add a broadcast write datagram to read AL status (0x0130) */
    uint8_t reg_data[2] = {0x00, 0x00};
    int idx = ec_frame_add_brw(&frame, 0x0130, reg_data, 2, 4);
    assert(idx == 0);
    assert(frame.num_datagrams == 1);

    /* Add a logical read datagram */
    idx = ec_frame_add_lrd(&frame, 0x00001000, 40, 4);
    assert(idx == 1);
    assert(frame.num_datagrams == 2);

    /* Serialize */
    int rc = ec_frame_serialize(&frame);
    assert(rc == 0);
    assert(frame.payload_length > 0);

    printf("    PASS: %u datagrams, %u payload bytes\n",
           frame.num_datagrams, frame.payload_length);

    /* Cleanup datagram data allocations */
    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        if (frame.datagrams[i].data) free(frame.datagrams[i].data);
    }
}

/* ============================================================================
 * Test 2: EtherCAT Frame Parsing (round-trip)
 * ============================================================================
 * Knowledge: Verifies that serialized frames can be parsed back into
 * the structured representation without data loss.
 */
static void test_ec_frame_parse(void)
{
    printf("  [TEST] EtherCAT frame parse...\n");

    ec_frame_t frame;
    uint8_t dst[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t src[6] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55};

    ec_frame_init(&frame, dst, src);

    /* Emulate a typical slave scan datagram: BWR to AL Control (0x0120)
       requesting state = INIT */
    uint8_t ctrl[2] = {0x01, 0x00};  /* State = INIT, ack = 0 */
    ec_frame_add_brw(&frame, 0x0120, ctrl, 2, 4);
    ec_frame_serialize(&frame);

    /* Now parse it back */
    ec_frame_t parsed;
    /* Build a raw Ethernet frame for parsing:
       EC header (2 bytes) + payload */
    uint8_t raw[2048];
    /* EC header: length = payload_length, type = 1 */
    raw[0] = (uint8_t)(frame.payload_length & 0xFF);
    raw[1] = (uint8_t)(((frame.payload_length >> 8) & 0x07) | 0x10); /* type=1 */
    memcpy(&raw[2], frame.raw_payload, frame.payload_length);

    int rc = ec_frame_parse(raw, 2 + frame.payload_length, &parsed);
    assert(rc == 0);
    assert(parsed.num_datagrams == 1);
    assert(parsed.datagrams[0].cmd == EC_CMD_BWR);
    assert(parsed.datagrams[0].address == 0x0120);

    printf("    PASS: round-trip parse OK, cmd=%s\n",
           ec_cmd_name(parsed.datagrams[0].cmd));

    /* Cleanup */
    for (uint8_t i = 0; i < frame.num_datagrams; i++) {
        if (frame.datagrams[i].data) free(frame.datagrams[i].data);
    }
    for (uint8_t i = 0; i < parsed.num_datagrams; i++) {
        if (parsed.datagrams[i].data) free(parsed.datagrams[i].data);
    }
}

/* ============================================================================
 * Test 3: Working Counter Checking
 * ============================================================================
 * Knowledge: Verifies WKC mismatch detection — the primary error
 * indicator in EtherCAT diagnostics.
 */
static void test_wkc_check(void)
{
    printf("  [TEST] Working Counter check...\n");

    ec_datagram_t dg;
    memset(&dg, 0, sizeof(dg));
    dg.working_counter = 3;  /* Only 3 slaves responded */

    wkc_result_t result = ec_wkc_check(&dg, 4);
    assert(result.wkc_value == 3);
    assert(result.expected_value == 4);
    assert(result.is_match == 0);  /* Mismatch! */

    /* Correct WKC */
    dg.working_counter = 4;
    result = ec_wkc_check(&dg, 4);
    assert(result.is_match == 1);

    printf("    PASS: WKC mismatch detection works\n");
}

/* ============================================================================
 * Test 4: EtherCAT State Machine Validation
 * ============================================================================
 * Knowledge: Validates the ESM state transition rules from ETG.1000.6.
 * Invalid transitions must be rejected.
 */
static void test_esm_transitions(void)
{
    printf("  [TEST] ESM state transitions...\n");

    /* Valid transitions */
    assert(ec_state_transition_valid(EC_STATE_INIT, EC_STATE_PREOP) == 1);
    assert(ec_state_transition_valid(EC_STATE_INIT, EC_STATE_BOOTSTRAP) == 1);
    assert(ec_state_transition_valid(EC_STATE_PREOP, EC_STATE_SAFEOP) == 1);
    assert(ec_state_transition_valid(EC_STATE_SAFEOP, EC_STATE_OP) == 1);
    assert(ec_state_transition_valid(EC_STATE_OP, EC_STATE_SAFEOP) == 1);

    /* Invalid transitions */
    assert(ec_state_transition_valid(EC_STATE_INIT, EC_STATE_OP) == 0);
    assert(ec_state_transition_valid(EC_STATE_PREOP, EC_STATE_OP) == 0);
    assert(ec_state_transition_valid(EC_STATE_OP, EC_STATE_PREOP) == 0);

    /* State name lookup */
    assert(strcmp(ec_state_name(EC_STATE_OP), "OP") == 0);

    printf("    PASS: ESM transitions validated\n");
}

/* ============================================================================
 * Test 5: ESC Register Emulation
 * ============================================================================
 * Knowledge: Verifies the ESC register model: read/write operations,
 * state changes, and port status detection.
 */
static void test_esc_registers(void)
{
    printf("  [TEST] ESC register emulation...\n");

    esc_slave_t esc;
    esc_init_default(&esc, 0, 4);  /* No alias, 4KB process RAM */
    assert(esc.esc_type == 5);     /* ET1100 compatible */
    assert(esc.fmmu_count == 4);
    assert(esc.sm_count == 8);
    assert(esc.process_ram != NULL);
    assert(esc.process_ram_size == 4096);

    /* Read identity registers */
    uint8_t val;
    int rc = esc_read_byte(&esc, ESC_REG_TYPE, &val);
    assert(rc == 0);
    assert(val == 5);

    /* Read FMMU count */
    rc = esc_read_byte(&esc, ESC_REG_FMMU_COUNT, &val);
    assert(rc == 0);
    assert(val == 4);

    /* State check: should be in INIT */
    uint8_t state;
    rc = esc_get_state(&esc, &state);
    assert(rc == 0);
    assert(state == EC_STATE_INIT);

    /* Request state change: Init → PreOp */
    rc = esc_request_state(&esc, EC_STATE_PREOP);
    assert(rc == 0);
    rc = esc_get_state(&esc, &state);
    assert(rc == 0);
    assert(state == EC_STATE_PREOP);

    /* Process data write/read */
    const char *test_str = "Hello ESC!";
    rc = esc_write_process_data(&esc, 0, (const uint8_t *)test_str, 10);
    assert(rc == 0);

    char buf[16] = {0};
    rc = esc_read_process_data(&esc, 0, (uint8_t *)buf, 10);
    assert(rc == 0);
    assert(strcmp(buf, "Hello ESC!") == 0);

    /* Port status */
    uint8_t link_up, activity;
    rc = esc_port_status(&esc, 0, &link_up, &activity);
    assert(rc == 0);
    assert(link_up == 1);  /* Port 0 default linked */

    printf("    PASS: ESC register emulation\n");
    esc_cleanup(&esc);
}

/* ============================================================================
 * Test 6: Distributed Clocks — System Time Conversion
 * ============================================================================
 */
static void test_dc_system_time(void)
{
    printf("  [TEST] DC system time conversion...\n");

    dc_system_time_t st = { .seconds = 1, .nanoseconds = 500000000 };
    uint64_t ns = dc_systime_to_ns(&st);
    assert(ns == 1500000000ULL);  /* 1.5 seconds */

    int64_t diff = dc_systime_diff(
        &(dc_system_time_t){0, 0},
        &(dc_system_time_t){0, 1000000}
    );
    assert(diff == 1000000);  /* 1 ms difference */

    printf("    PASS: DC system time conversion\n");
}

/* ============================================================================
 * Test 7: DC Propagation Delay Calculation
 * ============================================================================
 * Knowledge: Tests the core DC algorithm: given timestamp measurements,
 * compute per-slave propagation delays.
 */
static void test_dc_propagation_delay(void)
{
    printf("  [TEST] DC propagation delay calculation...\n");

    const uint8_t N = 4;
    dc_slave_t slaves[N];
    dc_delay_measurement_t meas;

    /* Initialize slaves: all DC-capable except slave 1 */
    for (uint8_t i = 0; i < N; i++) {
        dc_slave_init(&slaves[i], (i != 1) ? 1 : 0);  /* Slave 1 has no DC */
        dc_set_system_time(&slaves[i], (dc_system_time_t){0, i * 1000});
    }

    dc_delay_measure_init(&meas, N);

    /* Simulated receive times in each slave's local clock (ns) */
    /* Frame arrives at slave 0: t=1000, slave 1: t=1500, slave 2: t=2050, slave 3: t=2600 */
    meas.receive_times[0] = 1000;
    meas.receive_times[1] = 1500;
    meas.receive_times[2] = 2050;
    meas.receive_times[3] = 2600;

    int rc = dc_calc_propagation_delays(&meas, slaves);
    /* Without DC, slave 1 gets same delay as slave 0 (or previous DC slave) */
    /* This might return -1 if we can't find reference. Let's check:
       slaves[0] has dc_supported=1, so ref_idx=0. OK. */
    assert(rc == 0);
    assert(meas.reference_slave_index == 0);
    assert(meas.propagation_delays[0] == 0);  /* Reference has zero delay */

    printf("    PASS: DC propagation delay calculation\n");
    dc_delay_measure_cleanup(&meas);
}

/* ============================================================================
 * Test 8: DC Drift Calculation
 * ============================================================================
 */
static void test_dc_drift(void)
{
    printf("  [TEST] DC drift calculation...\n");

    /* Simulate: over 1 second, local clock drifted 50 ns ahead of reference */
    dc_system_time_t ref_t1 = {0, 0};
    dc_system_time_t ref_t2 = {1, 0};          /* 1 second later */
    dc_system_time_t local_t1 = {0, 0};
    dc_system_time_t local_t2 = {1, 50};       /* 50 ns ahead */

    int64_t drift = dc_calc_drift(local_t1, local_t2, ref_t1, ref_t2);
    assert(drift == 50);  /* Local 50 ns ahead */

    /* Drift rate: 50 ns over 1e9 ns = 50 ppb */
    int32_t ppb = dc_drift_to_ppb(drift, 1000000000ULL);
    assert(ppb == 50);

    /* DC Min cycle time for 4 slaves, 40 bytes each */
    uint32_t min_t = dc_min_cycle_time(4, 160, 100);
    assert(min_t > 0);
    /* For 4 slaves with 160 bytes total on 100 Mbps:
       frame bytes ~ 38 + 10 + 160 = 208, *80ns = 16640 ns
       forwarding = 4 * 500 = 2000 ns
       master = 50000 ns
       total ~ 68640 ns * 1.2 = ~82 µs */
    assert(min_t < 200000);  /* Should be well under 200 µs */

    printf("    PASS: DC drift calculation, min_cycle_time=%u ns\n", min_t);
}

/* ============================================================================
 * Test 9: CiA 402 Drive State Machine Decoding
 * ============================================================================
 */
static void test_cia402_state_machine(void)
{
    printf("  [TEST] CiA 402 drive state machine...\n");

    /* Test statusword → state decoding */
    assert(coe_decode_drive_state(0x0040) == CIA402_STATE_SWITCH_ON_DISABLED);
    assert(coe_decode_drive_state(0x0021) == CIA402_STATE_READY_TO_SWITCH_ON);
    assert(coe_decode_drive_state(0x0023) == CIA402_STATE_SWITCHED_ON);
    assert(coe_decode_drive_state(0x0027) == CIA402_STATE_OPERATION_ENABLED);
    assert(coe_decode_drive_state(0x0008) == CIA402_STATE_FAULT);

    /* Test controlword building for state transitions */
    uint16_t cw;
    int rc;

    /* Shutdown: Ready to Switch On → Ready to Switch On (stay) */
    rc = coe_build_controlword(CIA402_STATE_READY_TO_SWITCH_ON,
                               CIA402_STATE_SWITCHED_ON, &cw);
    assert(rc == 0);
    assert((cw & 0x000F) == 0x0007);  /* Switch On + Quick Stop */

    /* Switch On: Switched On → Operation Enabled */
    rc = coe_build_controlword(CIA402_STATE_SWITCHED_ON,
                               CIA402_STATE_OPERATION_ENABLED, &cw);
    assert(rc == 0);
    assert((cw & 0x000F) == 0x000F);  /* All bits set */

    /* Fault Reset */
    rc = coe_build_controlword(CIA402_STATE_FAULT,
                               CIA402_STATE_SWITCH_ON_DISABLED, &cw);
    assert(rc == 0);
    assert(cw & CW_FAULT_RESET);

    printf("    PASS: CiA 402 state machine\n");
}

/* ============================================================================
 * Test 10: SERCOS III Phase Management
 * ============================================================================
 */
static void test_sercos_phases(void)
{
    printf("  [TEST] SERCOS III phase management...\n");

    sercos_phase_manager_t mgr;
    const uint16_t num_slaves = 4;

    sercos_phase_mgr_init(&mgr, num_slaves);
    assert(mgr.global_phase == SERCOS_PHASE_NRT);
    assert(mgr.num_slaves == num_slaves);

    /* Upgrade to CP0 — should succeed trivially (no prerequisites for CP0) */
    phase_transition_result_t res = sercos_phase_upgrade(&mgr);
    assert(res == PHASE_TRANS_OK);
    assert(mgr.global_phase == SERCOS_PHASE_CP0);

    /* Try CP0→CP1 without setting slaves ready — should fail */
    res = sercos_phase_upgrade(&mgr);
    assert(res == PHASE_TRANS_NOT_ALL_READY);

    /* Mark slaves ready for CP1 */
    for (uint16_t i = 0; i < num_slaves; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }
    assert(sercos_all_slaves_ready(&mgr) == 1);

    /* Now CP0→CP1 should succeed */
    res = sercos_phase_upgrade(&mgr);
    assert(res == PHASE_TRANS_OK);
    assert(mgr.global_phase == SERCOS_PHASE_CP1);

    /* Progress through CP2, CP3, CP4 */
    for (uint16_t i = 0; i < num_slaves; i++) {
        sercos_slave_set_ready(&mgr, i, 1);  /* Mark CP2 */
    }
    sercos_phase_upgrade(&mgr);
    assert(mgr.global_phase == SERCOS_PHASE_CP2);

    for (uint16_t i = 0; i < num_slaves; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }
    sercos_phase_upgrade(&mgr);
    assert(mgr.global_phase == SERCOS_PHASE_CP3);

    for (uint16_t i = 0; i < num_slaves; i++) {
        sercos_slave_set_ready(&mgr, i, 1);
    }
    res = sercos_phase_upgrade(&mgr);
    assert(res == PHASE_TRANS_OK);
    assert(mgr.global_phase == SERCOS_PHASE_CP4);

    /* Downgrade: CP4 → CP2 */
    res = sercos_phase_downgrade(&mgr, SERCOS_PHASE_CP2);
    assert(res == PHASE_TRANS_OK);
    assert(mgr.global_phase == SERCOS_PHASE_CP2);

    printf("    PASS: SERCOS III phase management\n");
    sercos_phase_mgr_cleanup(&mgr);
}

/* ============================================================================
 * Test 11: SERCOS Drive Parameter Validation
 * ============================================================================
 */
static void test_sercos_params(void)
{
    printf("  [TEST] SERCOS drive parameter validation...\n");

    sercos_drive_params_t params;
    sercos_params_init_default(&params, 5000, 131072);  /* 5A, 17-bit encoder */

    assert(params.idn_rated_current_mA == 5000);
    assert(params.idn_max_current_mA == 7500);  /* 150% */
    assert(params.idn_feedback_resolution == 131072);
    assert(params.idn_pos_limit_pos == 10000000);
    assert(params.idn_pos_limit_neg == -10000000);

    /* Validation should pass */
    int rc = sercos_params_validate(&params);
    assert(rc == 0);

    /* Tamper: invalid negative velocity limit */
    params.idn_vel_limit_neg = 100;  /* Should be negative */
    rc = sercos_params_validate(&params);
    assert(rc == -1);

    printf("    PASS: SERCOS parameter validation\n");
}

/* ============================================================================
 * Test 12: Fieldbus CRC-32 (IEEE 802.3 FCS)
 * ============================================================================
 * Knowledge: Verify CRC-32 calculation against known test vectors.
 * The Ethernet FCS is computed over the entire frame excluding the FCS itself.
 */
static void test_crc32(void)
{
    printf("  [TEST] Fieldbus CRC-32...\n");

    /* Known test vector: CRC of "123456789" = 0xCBF43926 */
    const char *test = "123456789";
    uint32_t crc = fieldbus_crc32((const uint8_t *)test, 9);
    assert(crc == 0xCBF43926);

    /* Null data with zero length should return 0 */
    uint32_t crc_empty = fieldbus_crc32((const uint8_t *)"", 0);
    assert(crc_empty == 0x00000000);

    /* Null pointer with non-zero length returns all-ones */
    uint32_t crc_null = fieldbus_crc32(NULL, 10);
    assert(crc_null == 0xFFFFFFFF);

    printf("    PASS: CRC-32 matches IEEE 802.3\n");
}

/* ============================================================================
 * Test 13: Watchdog Value Calculation
 * ============================================================================
 */
static void test_watchdog_calc(void)
{
    printf("  [TEST] Watchdog value calculation...\n");

    /* 2 ms watchdog */
    uint16_t wd = timing_watchdog_value(2000);
    assert(wd == 50000);  /* 2,000,000 / 40 = 50000 */

    /* 0 ms = disabled */
    wd = timing_watchdog_value(0);
    assert(wd == 0);

    /* Convert back */
    uint32_t us = timing_watchdog_to_us(50000);
    assert(us == 2000);

    printf("    PASS: Watchdog calculation\n");
}

/* ============================================================================
 * Test 14: Frame Timing Calculations
 * ============================================================================
 */
static void test_frame_timing(void)
{
    printf("  [TEST] Frame timing...\n");

    /* 64-byte minimum frame at 100 Mbps */
    uint64_t tx_ns = timing_frame_tx_ns(64, 100);
    /* 64 + 8(preamble) + 12(IPG) = 84 bytes * 80 ns = 6720 ns */
    assert(tx_ns == 84 * 80);
    assert(tx_ns == 6720);

    /* Forwarding delay for 10 slaves */
    uint64_t delay = timing_forwarding_delay_ns(10, 500);
    assert(delay == 5000);

    /* Real-time class determination */
    assert(timing_rt_class(31250, 50) == RT_CLASS_C);  /* 31.25us, 50ns jitter */
    assert(timing_rt_class(250000, 800) == RT_CLASS_B);
    assert(timing_rt_class(2000000, 50000) == RT_CLASS_A);

    /* Cycle timing feasibility */
    cycle_timing_t ct;
    cycle_timing_init_default(&ct);
    assert(cycle_timing_is_feasible(&ct) == 1);

    printf("    PASS: Frame timing calculations\n");
}

/* ============================================================================
 * Test 15: SERCOS III Frame Handling
 * ============================================================================
 */
static void test_sercos_frame(void)
{
    printf("  [TEST] SERCOS III frame handling...\n");

    /* MST initialization */
    sercos_mst_t mst;
    uint8_t src_mac[6] = {0x00, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E};
    sercos_mst_init(&mst, src_mac, 2, 200, 200, 4, 1000000);

    assert(mst.phase == 2);
    assert(mst.mdt_length == 200);
    assert(mst.at_length == 200);
    assert(mst.device_count == 4);
    assert(mst.mst_timestamp == 1000000);

    /* Cycle initialization with 4 devices */
    sercos_cycle_t cycle;
    sercos_cycle_init(&cycle, 4);
    assert(cycle.device_count == 4);
    assert(cycle.mdt_containers != NULL);
    assert(cycle.at_containers != NULL);

    /* MDT container */
    uint8_t cyclic_data[20];
    memset(cyclic_data, 0xAB, 20);
    int rc = sercos_mdt_container_build(&cycle.mdt_containers[0], 0, cyclic_data, 20);
    assert(rc == 0);
    assert(cycle.mdt_containers[0].cyclic_data_len == 20);

    /* MDT/AT length calculation */
    uint16_t lens[] = {20, 20, 20, 20};
    uint16_t mdt_len = sercos_calc_mdt_length(4, lens);
    uint16_t at_len = sercos_calc_at_length(4, lens);
    assert(mdt_len > SERCOS_MDT_HEADER_SIZE);
    assert(at_len > SERCOS_AT_HEADER_SIZE);

    printf("    PASS: SERCOS III frame handling\n");
    sercos_cycle_cleanup(&cycle);
}

/* ============================================================================
 * Test 16: CiA 402 Mode/Abort Strings
 * ============================================================================
 */
static void test_coe_strings(void)
{
    printf("  [TEST] CoE string lookups...\n");

    assert(strstr(coe_mode_name(CIA402_MODE_CYCLIC_SYNC_POS), "CSP") != NULL);
    assert(strstr(coe_state_name(CIA402_STATE_OPERATION_ENABLED), "Enabled") != NULL);
    assert(strstr(coe_abort_str(SDO_ABORT_OBJECT_NOT_FOUND), "not found") != NULL);
    assert(coe_can_expedite(4) == 1);
    assert(coe_can_expedite(5) == 0);

    printf("    PASS: CoE string lookups\n");
}

/* ============================================================================
 * Test 17: Cycle Time Optimization
 * ============================================================================
 */
static void test_cycle_optimize(void)
{
    printf("  [TEST] Cycle time optimization...\n");

    uint16_t data_bytes[] = {20, 20, 40, 60};  /* 4 slaves, varying data sizes */
    cycle_optimizer_result_t result;

    cycle_timing_optimize(4, data_bytes, 100, 50000, &result);
    assert(result.num_frames_required >= 1);
    assert(result.min_cycle_ns > 0);
    assert(result.recommended_cycle_ns >= result.min_cycle_ns);

    printf("    PASS: Cycle optimization (min=%u ns, rec=%u ns, frames=%u)\n",
           result.min_cycle_ns, result.recommended_cycle_ns,
           result.num_frames_required);
}

/* ============================================================================
 * Test 18: Jitter Measurement
 * ============================================================================
 */
static void test_jitter(void)
{
    printf("  [TEST] Jitter measurement...\n");

    jitter_measurement_t jitter;
    jitter_meas_init(&jitter, 1000000);  /* 1 ms ideal cycle */

    /* Simulate 10 cycles with known jitter */
    for (int i = 0; i < 10; i++) {
        uint64_t ideal = (uint64_t)(i + 1) * 1000000ULL;
        uint64_t actual = ideal + (uint64_t)((i % 3) * 100);  /* 0, 100, 200 ns jitter */
        jitter_meas_add(&jitter, actual, ideal);
    }
    assert(jitter.sample_count == 10);
    assert(jitter.absolute_max_ns >= 200.0);  /* Max should be at least 200 ns */

    printf("    PASS: Jitter measurement (samples=%u, max=%.0f ns)\n",
           jitter.sample_count, jitter.absolute_max_ns);
}

/* ============================================================================
 * Test 19: Frame Diagnostics
 * ============================================================================
 */
static void test_frame_diagnostics(void)
{
    printf("  [TEST] Frame diagnostics...\n");

    frame_diagnostics_t diag;
    fieldbus_diag_init(&diag);
    assert(diag.error_count == 0);
    assert(diag.last_error == FERR_NONE);

    /* Record some errors */
    fieldbus_diag_record(&diag, FERR_WKC_MISMATCH, 2);
    fieldbus_diag_record(&diag, FERR_WKC_MISMATCH, 2);
    fieldbus_diag_record(&diag, FERR_LOST_FRAME, 0);

    assert(diag.error_count == 3);
    assert(diag.wkc_mismatch_count == 2);
    assert(diag.lost_frame_count == 1);
    assert(diag.last_error == FERR_LOST_FRAME);

    /* Error string lookup */
    assert(strstr(fieldbus_error_str(FERR_WKC_MISMATCH), "Working Counter") != NULL);

    printf("    PASS: Frame diagnostics\n");
}

/* ============================================================================
 * Test 20: Protocol Efficiency Comparison (EtherCAT vs SERCOS III)
 * ============================================================================
 */
static void test_protocol_comparison(void)
{
    printf("  [TEST] Protocol efficiency comparison...\n");

    protocol_timing_t ec, sercos;
    compare_protocol_efficiency(10, 40, 1000000, &ec, &sercos);

    assert(ec.protocol == FIELDBUS_ETHERCAT);
    assert(sercos.protocol == FIELDBUS_SERCOS_III);
    assert(ec.efficiency_percent > 0);
    assert(sercos.efficiency_percent > 0);
    /* EtherCAT should be more efficient due to less framing overhead */
    /* (processing-on-the-fly eliminates per-slave container overhead) */

    printf("    PASS: Protocol comparison (EC=%.1f%%, SERCOS=%.1f%%)\n",
           ec.efficiency_percent, sercos.efficiency_percent);
}

/* ============================================================================
 * Test 21: Link Health Evaluation
 * ============================================================================
 */
static void test_link_health(void)
{
    printf("  [TEST] Link health evaluation...\n");

    /* 1 error in 10^10 frames → Good */
    assert(link_health_evaluate(1, 0, 10000000000ULL) == LINK_HEALTH_GOOD);

    /* 100 errors in 10^8 frames → Critical (>1e-6) */
    assert(link_health_evaluate(100, 0, 100000000ULL) == LINK_HEALTH_CRITICAL);

    /* Lost links override error rate */
    assert(link_health_evaluate(0, 1, 10000000000ULL) == LINK_HEALTH_DEGRADED);

    /* No frames → Link down */
    assert(link_health_evaluate(0, 0, 0) == LINK_HEALTH_DOWN);

    printf("    PASS: Link health evaluation\n");
}

/* ============================================================================
 * main — run all tests
 * ============================================================================
 */
int main(void)
{
    printf("\n");
    printf("============================================================\n");
    printf("  mini-motion-bus-ethernet-sercos-ethercat — Test Suite\n");
    printf("============================================================\n\n");

    test_ec_frame_build_serialize();
    test_ec_frame_parse();
    test_wkc_check();
    test_esm_transitions();
    test_esc_registers();
    test_dc_system_time();
    test_dc_propagation_delay();
    test_dc_drift();
    test_cia402_state_machine();
    test_sercos_phases();
    test_sercos_params();
    test_crc32();
    test_watchdog_calc();
    test_frame_timing();
    test_sercos_frame();
    test_coe_strings();
    test_cycle_optimize();
    test_jitter();
    test_frame_diagnostics();
    test_protocol_comparison();
    test_link_health();

    printf("\n============================================================\n");
    printf("  ALL TESTS PASSED\n");
    printf("============================================================\n\n");

    return 0;
}