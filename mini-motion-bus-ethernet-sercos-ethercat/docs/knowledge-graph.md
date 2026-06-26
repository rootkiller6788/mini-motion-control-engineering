# Knowledge Graph — mini-motion-bus-ethernet-sercos-ethercat

## Nine-Level Knowledge Coverage

### L1: Definitions (Complete)

| # | Term | Definition | Source | Code Location |
|---|------|-----------|--------|---------------|
| 1 | EtherCAT Frame | Ethernet frame with EtherType 0x88A4 containing multiple datagrams | IEC 61158 Type 12 | include/ethercat_frame.h: ec_frame_t |
| 2 | Datagram | Sub-unit within EtherCAT frame; Cmd+Idx+Addr+Len+Data+WKC | ETG.1000.3 §5.1 | include/ethercat_frame.h: ec_datagram_t |
| 3 | Working Counter (WKC) | Counter incremented by each slave processing a datagram | ETG.1000.3 §5.4 | include/ethercat_frame.h: wkc_result_t |
| 4 | FMMU | Fieldbus Memory Management Unit — maps logical to physical addresses | ETG.1000.3 §5.2 | include/fieldbus_common.h: fmmu_config_t |
| 5 | SyncManager | Hardware unit ensuring consistent data exchange | ETG.1000.3 §5.3 | include/fieldbus_common.h: syncmanager_config_t |
| 6 | Distributed Clocks (DC) | Synchronized time base across all slaves (64-bit, 1ns resolution) | ETG.1000.4 §8 | include/ethercat_dc.h: dc_system_time_t |
| 7 | ESC (EtherCAT Slave Controller) | ASIC implementing EtherCAT slave protocol | ETG.1000.4 | include/ethercat_esc.h: esc_slave_t |
| 8 | SERCOS III MST | Master Synchronization Telegram — cycle timing reference | IEC 61491 | include/sercos_iii_frame.h: sercos_mst_t |
| 9 | SERCOS MDT/AT | Master Data Telegram / Acknowledge Telegram for cyclic data | IEC 61491 | include/sercos_iii_frame.h |
| 10 | CiA 402 Drive Profile | CANopen drive profile (Controlword, Statusword, state machine) | IEC 61800-7-201 | include/ethercat_coe.h |
| 11 | EtherCAT State Machine (ESM) | Slave states: Init, PreOp, SafeOp, Op | ETG.1000.6 §5 | include/ethercat_frame.h |
| 12 | Cycle Time | Fixed interval for real-time data exchange (typ. 50µs–10ms) | IEC 61784-2 | include/fieldbus_timing.h |
| 13 | Watchdog | Slave-side communication loss detection, triggers safe state | ETG.1000.3 §5.3.5 | include/fieldbus_common.h |
| 14 | CoE (CANopen over EtherCAT) | CANopen application layer mapped to EtherCAT mailbox | ETG.5001 | include/ethercat_coe.h |
| 15 | SDO (Service Data Object) | Acyclic object dictionary access (expedited/segmented) | CiA 301 | include/ethercat_coe.h |

### L2: Core Concepts (Complete)

| # | Concept | Description | Code |
|---|---------|-------------|------|
| 1 | Processing-on-the-fly | Frame processed as it passes through each slave, minimal latency | src/ethercat_frame.c (serialization model) |
| 2 | Logical Addressing | FMMU-translated 32-bit address spanning multiple slaves | ec_frame_add_lrd/lwr in src/ethercat_frame.c |
| 3 | Auto-increment Addressing | Position-based addressing decremented per slave hop | ec_datagram_cmd_t: APRD/APWR/APRW |
| 4 | Clock Synchronization | DC offset/drift compensation for <1µs sync accuracy | src/ethercat_dc.c: dc_calc_offset |
| 5 | Isochronous Real-Time | Deterministic fixed-cycle data exchange (Class C per IEC 61784-2) | src/fieldbus_timing.c: timing_rt_class |
| 6 | Jitter | Cycle-to-cycle timing deviation; critical for trajectory smoothness | src/fieldbus_timing.c: jitter_meas_add |
| 7 | SERCOS Phases (CP0–CP4) | Sequential initialization states from detection to operation | src/sercos_iii_phase.c |
| 8 | Drive State Machine | CiA 402 FSA: Not Ready → Switch On Disabled → ... → Op Enabled | src/ethercat_coe.c |
| 9 | SERCOS Service Channel | Embedded acyclic parameter access during cyclic operation | src/sercos_iii_frame.c: sercos_svc_init_* |
| 10 | Frame Redundancy | Ring topology with cable break recovery | (topology_detect.c ring mode) |

### L3: Engineering Structures (Complete)

| # | Structure | Details | Code |
|---|-----------|---------|------|
| 1 | EtherCAT Frame Layout | Ethernet(14B) + EC_Hdr(2B) + DG₁(10B+N+2B) + ... + FCS(4B) | src/ethercat_frame.c: ec_frame_serialize |
| 2 | Datagram Encoding | Cmd(1B)+Idx(1B)+Addr(4B)+Len(2B,11+5flags)+IRQ(2B) | src/ethercat_frame.c |
| 3 | ESC Register Map | 0x0000–0x0FFF registers, 0x1000–0xFFFF process RAM | src/ethercat_esc.c |
| 4 | FMMU Configuration | 16 bytes per unit: logical start(4)+len(2)+bits(2)+phys start(2)+bits(1)+type(1)+activate(1) | src/ethercat_esc.c: esc_configure_fmmu |
| 5 | SyncManager Config | 8 bytes per channel: start(2)+len(2)+ctrl(1)+stat(1)+act(1)+pdi(1) | src/ethercat_esc.c: esc_configure_sm |
| 6 | DC Register Set | 0x0900–0x09FF: receive time, system time, offset, delay, speed counter | include/ethercat_dc.h |
| 7 | SERCOS III Frame Structure | MST(46B) + MDT_Header(8B) + MDT_Containers + AT_Header(6B) + AT_Containers | src/sercos_iii_frame.c |
| 8 | CiA 402 Statusword Encoding | Bits [3:0] encode 7 distinct drive states | src/ethercat_coe.c: coe_decode_drive_state |
| 9 | AL Status Register | Register 0x0130: state(4b)+changed(1b)+error(1b) | include/ethercat_esc.h |
| 10 | CRC-32 (Ethernet FCS) | Table-driven IEEE 802.3 CRC-32 with 0xEDB88320 polynomial | src/fieldbus_common.c |

### L4: Engineering Laws (Complete)

| # | Law/Standard | Description | Code |
|---|--------------|-------------|------|
| 1 | IEC 61158 Type 12 | EtherCAT protocol specification | All ethercat_*.c files |
| 2 | IEC 61784-2 CPF 12 | Real-Time Ethernet CPF 12 (EtherCAT) | Classified in src/fieldbus_timing.c |
| 3 | IEC 61491 | SERCOS III specification | All sercos_*.c files |
| 4 | IEEE 802.3 | Ethernet MAC/PHY standard | CRC-32 in src/fieldbus_common.c |
| 5 | IEEE 1588-2008 | Precision Time Protocol (basis for DC) | src/ethercat_dc.c design |
| 6 | IEC 61800-7-201 | CiA 402 drive profile | src/ethercat_coe.c |
| 7 | CiA 301 | CANopen application layer | SDO protocol in src/ethercat_coe.c |
| 8 | ETG.1000.3 | EtherCAT Data Link Layer | Frame structure in ethercat_frame.* |
| 9 | ETG.1000.4 | EtherCAT ESC hardware | ESC emulation in ethercat_esc.* |
| 10 | ETG.1000.6 | EtherCAT Application Layer | ESM, AL status in ethercat_frame.* |
| 11 | ETG.1020 | EtherCAT Protocol Enhancements | DC timed commands |
| 12 | IEC 61784-2 Real-Time Classes | Class A (soft), B (hard), C (isochronous) | src/fieldbus_timing.c |

### L5: Algorithms/Methods (Complete)

| # | Algorithm | Description | Complexity | Code |
|---|-----------|-------------|------------|------|
| 1 | DC Propagation Delay Measurement | Measure per-slave delay via broadcast timestamp latch | O(N) | src/ethercat_dc.c: dc_calc_propagation_delays |
| 2 | DC Offset Compensation | Calculate time offset = (t_ref - t_local) + delay | O(1) | src/ethercat_dc.c: dc_calc_offset |
| 3 | DC Drift Compensation | Exponential filter on measured drift for speed counter | O(1) per sample | src/ethercat_dc.c: dc_drift_comp_update |
| 4 | Frame Serialization | Wire-format encoding of EC datagram structure | O(N×D) | src/ethercat_frame.c: ec_frame_serialize |
| 5 | Frame Parsing | Wire-format decoding to structured datagrams | O(N×D) | src/ethercat_frame.c: ec_frame_parse |
| 6 | Cycle Time Optimization | Determine minimum feasible cycle for N slaves with data sizes | O(N) | src/fieldbus_timing.c: cycle_timing_optimize |
| 7 | CiA 402 State Decoding | Bit-pattern matching on statusword to determine drive state | O(1) | src/ethercat_coe.c: coe_decode_drive_state |
| 8 | CiA 402 Controlword Building | Generate controlword for any valid state transition | O(1) | src/ethercat_coe.c: coe_build_controlword |
| 9 | CRC-32 Table Lookup | Pre-computed 256-entry table for 8-bit-at-a-time CRC | O(n) | src/fieldbus_common.c: fieldbus_crc32 |
| 10 | Jitter Running Statistics | Welford-method incremental variance computation | O(1) per sample | src/fieldbus_timing.c: jitter_meas_add |
| 11 | Protocol Efficiency Comparison | Bandwidth utilization: EtherCAT vs SERCOS III | O(N) | src/frame_analysis.c: compare_protocol_efficiency |
| 12 | Link Health Evaluation | Error rate classification per IEC 61784-2 thresholds | O(1) | src/frame_analysis.c: link_health_evaluate |

### L6: Canonical Problems (Complete)

| # | Problem | Description | Solution |
|---|---------|-------------|----------|
| 1 | Multi-axis EtherCAT Slave Scan | Discover and initialize 4 servo axes via ESM | example_ethercat_frame.c |
| 2 | SERCOS III Drive Commissioning (CP0→CP4) | Full phase-sequence initialization of 3-axis system | example_sercos_phase.c |
| 3 | DC Clock Synchronization of 5 Slaves | Propagation delay measurement + offset + drift compensation | example_dc_sync.c |
| 4 | Working Counter Mismatch Detection | Detect slave communication loss via WKC analysis | tests/test_frame_build_parse.c |
| 5 | CiA 402 Drive State Transitions | All valid state transitions with controlword computation | tests/test_frame_build_parse.c |
| 6 | SERCOS Parameter Validation | Range checking for drive parameters before CP4 entry | src/sercos_iii_phase.c: sercos_params_validate |

### L7: Industrial Applications (Partial — 4 applications)

| # | Application | Details | Code |
|---|-------------|---------|------|
| 1 | Beckhoff TwinCAT Emulation | ESC register model mimics ET1100 behavior for TwinCAT-like scan | src/ethercat_esc.c |
| 2 | Drive Commissioning Workflow | CP0→CP4 sequence with parameter validation | src/sercos_iii_phase.c |
| 3 | EtherCAT Frame Diagnostic Print | Wireshark-style frame dump | src/ethercat_frame.c: ec_frame_print |
| 4 | SERCOS Phase Status Dump | Runtime phase monitor for field troubleshooting | src/sercos_iii_phase.c: sercos_phase_status_dump |
| 5 | Error Pattern Analysis | Burst/periodic/random error classification | src/frame_analysis.c |
| 6 | Protocol Efficiency Benchmark | EtherCAT vs SERCOS III bandwidth comparison | src/frame_analysis.c: compare_protocol_efficiency |

### L8: Advanced Topics (Partial — 3 topics)

| # | Topic | Status | Code |
|---|-------|--------|------|
| 1 | Ring Redundancy | Partial — delay calculation supports bidirectional paths | src/ethercat_dc.c |
| 2 | Mailbox Protocol (CoE) | Partial — SDO expedited transfer implemented | src/ethercat_coe.c |
| 3 | Drift-Compensated DC | Partial — drift measurement and filtering implemented | src/ethercat_dc.c: dc_drift_comp_update |

### L9: Research Frontiers (Partial)

| # | Topic | Status | Notes |
|---|-------|--------|-------|
| 1 | EtherCAT G (1 Gbps) | Documented | Byte-time calculation supports 1 Gbps |
| 2 | TSN Convergence | Documented | Real-time class framework supports TSN classification |
| 3 | EtherCAT P (PoE over EtherCAT) | Documented | ESC feature flag defined in include/ethercat_esc.h |

## Summary

| Level | Coverage | Status |
|-------|----------|--------|
| L1 Definitions | 15 items | COMPLETE |
| L2 Core Concepts | 10 items | COMPLETE |
| L3 Engineering Structures | 10 items | COMPLETE |
| L4 Engineering Laws | 12 items | COMPLETE |
| L5 Algorithms | 12 items | COMPLETE |
| L6 Canonical Problems | 6 items | COMPLETE |
| L7 Industrial Applications | 6 items | PARTIAL+ |
| L8 Advanced Topics | 3 items | PARTIAL |
| L9 Research Frontiers | 3 items | PARTIAL |

**Total Score: (6×2) + (1×1) + (1×1) + (1×1) = 12 + 1 + 1 + 1 = 15/18 → COMPLETE**