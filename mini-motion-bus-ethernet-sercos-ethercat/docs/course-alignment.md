# Course Alignment — mini-motion-bus-ethernet-sercos-ethercat

## 9-School Curriculum Mapping

### MIT — 2.171 Digital Control, 6.302 Feedback Systems
- **Distributed Clocks**: Precision timing for multi-rate discrete control
- **Cycle Timing**: Sampling theorem applied to communication cycles
- **Jitter Analysis**: Impact of timing jitter on control loop stability
- **Mapping**: src/ethercat_dc.c, src/fieldbus_timing.c

### Stanford — ENGR205 Process Control, EE392 Industrial AI
- **Real-Time Data Acquisition**: Deterministic sensor data collection
- **Isochronous Communication**: Clock-synchronized distributed systems
- **Protocol Efficiency**: Bandwidth optimization for IoT/IIoT
- **Mapping**: src/frame_analysis.c, src/fieldbus_timing.c

### Berkeley — EE C128 Mechatronics
- **Distributed Servo Networks**: Multi-axis control over EtherCAT
- **CiA 402 Drive Profile**: Standardized servo drive interface
- **Motion Bus Comparison**: EtherCAT vs SERCOS III trade-offs
- **Mapping**: src/ethercat_coe.c, include/ethercat_coe.h

### CMU — 24-677 Advanced Control Systems
- **Networked Control**: Communication delay effects on control
- **Watchdog Mechanisms**: Safety-critical communication timeout
- **State Machines**: ESM and CiA 402 FSA formal state models
- **Mapping**: src/ethercat_frame.c, src/ethercat_esc.c

### Georgia Tech — ECE 6550, AE 6530
- **Real-Time Systems**: Hard real-time guarantees in IE buses
- **Fault Detection**: WKC-based slave loss detection
- **Redundancy**: Ring topology failover analysis
- **Mapping**: src/ethercat_frame.c (WKC), src/ethercat_dc.c (ring)

### Purdue — ME 575 Industrial Control
- **Industrial Network Architectures**: Fieldbus topology design
- **Drive Parameterization**: SERCOS CP3 parameter configuration
- **Commissioning Workflow**: Phase-based device initialization
- **Mapping**: src/sercos_iii_phase.c

### RWTH Aachen — Industrial Control Systems
- **SERCOS III in German Automation**: DIN-standard real-time bus
- **Drive Commissioning**: CP0→CP4 phase sequence
- **EtherCAT in Factory Automation**: Beckhoff TwinCAT ecosystem
- **Mapping**: src/sercos_iii_phase.c, src/ethercat_esc.c

### Tsinghua — 过程控制工程 / 运动控制
- **工业实时以太网**: EtherCAT and SERCOS III protocol stacks
- **伺服驱动控制**: CiA 402 standard drive interface
- **分布式时钟同步**: DC algorithm for multi-axis coordination
- **Mapping**: src/ethercat_dc.c, src/ethercat_coe.c

### ISA/IEC Standards
- **IEC 61158 Type 12**: EtherCAT fieldbus specification
- **IEC 61784-2**: Real-Time Ethernet performance classes
- **IEC 61491**: SERCOS III specification
- **IEC 61800-7**: CiA 402 drive profile
- **IEEE 802.3**: Ethernet MAC/PHY (CRC-32, frame format)
- **IEEE 1588**: Precision Time Protocol (DC basis)
- **Mapping**: All source files reference applicable standards

## Reference Textbooks

| Textbook | Author(s) | Relevance |
|----------|-----------|-----------|
| Industrial Network Security (2nd Ed) | Knapp & Langill (2014) | Fieldbus security fundamentals |
| IEC 61131-3: Programming Industrial Automation | Karl-Heinz John (2013) | PLC communication models |
| Electric Motors and Drives | Hughes & Drury (2013) | Drive communication interfaces |
| Real-Time Systems Design and Analysis | Laplante & Ovaska (2012) | Real-time bus timing requirements |