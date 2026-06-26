# Course Tree — mini-motion-bus-ethernet-sercos-ethercat

## Prerequisites (What You Need Before This Module)

```
Ethernet Fundamentals (IEEE 802.3)
├── MAC addressing, frame format
├── CSMA/CD (legacy) / Full-duplex
├── CRC-32 frame check sequence
└── Link speed negotiation (10/100/1000 Mbps)

CANopen Basics (CiA 301)
├── Object Dictionary (Index/Subindex)
├── SDO protocol (expedited, segmented, block)
├── PDO mapping and transmission types
└── NMT state machine

Control Theory Fundamentals
├── Discrete-time control (sampling theorem)
├── Real-time system concepts
├── Clock synchronization (PTP/IEEE 1588 overview)
└── Latency and jitter in control systems

Servo Drive Fundamentals
├── Position/Velocity/Torque control modes
├── Drive state machine (enable, disable, fault)
├── Feedback devices (encoder, resolver)
└── Motor parameters (rated current, pole pairs)
```

## Module Content Tree

```
mini-motion-bus-ethernet-sercos-ethercat
│
├── Fieldbus Common Layer
│   ├── FMMU mapping (logical → physical address)
│   ├── SyncManager buffer management
│   ├── Watchdog configuration
│   ├── CRC-32 computation
│   └── Frame diagnostics
│
├── EtherCAT Data Link Layer
│   ├── Frame structure (EtherType 0x88A4)
│   ├── Datagram format (Cmd, Addr, Len, WKC)
│   ├── Addressing modes (AutoInc, Fixed, Logical, Broadcast)
│   ├── Frame serialization/parsing
│   └── Working Counter validation
│
├── EtherCAT Slave Controller (ESC)
│   ├── Register space (0x0000–0xFFFF)
│   ├── AL Control/Status (state machine)
│   ├── DL Control/Status (port management)
│   ├── Error counters (RX, forwarded, lost link)
│   ├── FMMU configuration
│   └── SyncManager configuration
│
├── EtherCAT Distributed Clocks (DC)
│   ├── System time format (32s + 32ns)
│   ├── Reference clock selection
│   ├── Propagation delay measurement
│   ├── Time offset computation
│   ├── Drift detection and compensation
│   └── Cycle time optimization
│
├── CANopen over EtherCAT (CoE)
│   ├── Mailbox protocol header
│   ├── SDO expedited transfer
│   ├── CiA 402 object dictionary
│   ├── Drive state machine decoding
│   ├── Controlword construction
│   └── Profile Position mode commands
│
├── SERCOS III Frame Layer
│   ├── MST (Master Sync Telegram)
│   ├── MDT structure (master → slaves)
│   ├── AT structure (slaves → master)
│   ├── Drive telegram layout
│   ├── Service channel protocol
│   └── Cycle length calculation
│
├── SERCOS III Phase Management
│   ├── NRT (Non-Real-Time)
│   ├── CP0: Hardware detection
│   ├── CP1: Basic timing parameters
│   ├── CP2: Protocol parameters
│   ├── CP3: Parameter configuration
│   ├── CP4: Cyclic operation
│   └── Phase upgrade/downgrade logic
│
└── Fieldbus Timing & Diagnostics
    ├── Cycle timing budget
    ├── Frame transmission time
    ├── Forwarding delay model
    ├── Jitter measurement (Welford algorithm)
    ├── Real-time class determination
    ├── Cycle time optimization
    ├── Protocol efficiency comparison
    ├── Error pattern analysis
    └── Link health evaluation
```

## Follow-on Modules (What Builds on This)

```
This Module → mini-motion-coordinated-multi-axis
            → mini-servo-drive-closed-loop-control
            → mini-motion-safety-safe-torque-off-sto
            → mini-industrial-communication-protocol (for comparison)
```

## L9 Research Frontiers
- EtherCAT G: 1 Gbps and 10 Gbps physical layer
- TSN (IEEE 802.1 Time-Sensitive Networking): convergence of IT/OT networks
- EtherCAT P: Power over EtherCAT for single-cable solutions
- OPC UA FX (Field eXchange): publisher-subscriber over TSN
- APL (Advanced Physical Layer): Ethernet for hazardous areas (Ethernet-APL)