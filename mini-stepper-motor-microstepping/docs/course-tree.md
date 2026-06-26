# Course Tree — mini-stepper-motor-microstepping

## Prerequisite Dependency Tree

```
mini-stepper-motor-microstepping
├── [PREREQ] mini-industrial-measurement-actuator
│   └── Current/voltage sensing (sense resistor, amplifier)
│   └── ADC quantization for current measurement
│   └── Signal conditioning (anti-alias filter)
│
├── [PREREQ] mini-pid-control-engineering
│   └── PID current regulation (`current_chopper_pid_regulate()`)
│   └── Discrete-time PID for stepper control loop
│   └── Anti-windup for integral term
│
├── [PREREQ] mini-plc-iec61131-fundamentals
│   └── PLCopen motion function blocks (MC_MoveAbsolute)
│   └── IEC 61131-3 data types for motion parameters
│
├── [PREREQ] mini-motion-control-engineering
│   ├── mini-motion-profile-trapezoidal-scurve
│   │   └── Trajectory planning (`motion_profile_plan_trapezoidal()`)
│   │   └── S-curve with jerk limit (`motion_profile_plan_scurve()`)
│   │
│   ├── mini-servo-drive-closed-loop-control
│   │   └── Closed-loop current control concept
│   │   └── FOC background (extended to steppers in L8)
│   │
│   └── mini-motion-bus-ethernet-sercos-ethercat
│       └── Stepper over EtherCAT (CiA 402)
│       └── SPI/UART driver communication
│
└── [PREREQ] Electromagnetics (Physics)
    └── Lorentz force → stepper torque equation
    └── Faraday's law → back-EMF
    └── Magnetic circuits → detent torque
```

## Internal Dependency Map

```
stepper_motor.h (L1-L2-L4: types, params, core model)
    │
    ├──> microstep_control.h (L2-L5: current waveform, LUT, SVM)
    │       ├── uses: stepper_motor.h (types)
    │       └── used by: current_chopper.h (target currents)
    │
    ├──> current_chopper.h (L3-L5: PWM control, hysteresis, PID)
    │       ├── uses: stepper_motor.h (types)
    │       └── used by: stepper_driver.h (low-level control)
    │
    ├──> motion_profile.h (L3-L5: trajectory planning)
    │       ├── uses: stepper_motor.h (types)
    │       └── used by: application layer (position commands)
    │
    ├──> stepper_diagnostics.h (L5-L6-L8: stall, resonance, thermal)
    │       ├── uses: stepper_motor.h (types)
    │       └── used by: stepper_driver.h (fault monitoring)
    │
    └──> stepper_driver.h (L3-L7: driver IC interface)
            ├── uses: all above headers
            └── used by: application layer (hardware abstraction)
```

## Knowledge Progression

```
L1 → L2: Definitions enable concepts
   stepper_motor_type_t → microstep_compute_currents()

L2 → L3: Concepts become structures
   sinusoidal commutation → LUT-based waveform generation

L3 → L4: Structures embody laws
   H-bridge topology → phase voltage equation

L4 → L5: Laws enable algorithms
   torque equation → StallGuard load detection

L5 → L6: Algorithms solve problems
   trapezoidal planning → 180-degree PTP move

L6 → L7: Problems map to applications
   NEMA 17 modeling → 3D printer extruder control

L7 → L8: Applications drive advances
   TMC5160 driver → CoolStep dynamic current control

L8 → L9: Advances inform frontiers
   predictive maintenance → digital twin framework
```

## Learning Path

1. **Start with L1**: Understand stepper motor physical construction and parameters
   - File: `include/stepper_motor.h`, `src/stepper_motor.c`

2. **Move to L2**: Grasp microstepping principle and sinusoidal commutation
   - File: `include/microstep_control.h`, `src/microstep_control.c`

3. **Advance to L3**: Learn H-bridge and PWM current control
   - File: `include/current_chopper.h`, `src/current_chopper.c`

4. **Master L5**: Implement trajectory planning and diagnostics
   - Files: `src/motion_profile.c`, `src/stepper_diagnostics.c`

5. **Apply L6-L7**: Solve real problems with driver integration
   - Files: `src/stepper_driver.c`, `examples/`

6. **Explore L8-L9**: Advanced topics and industry frontiers
   - Files: `src/stepper_diagnostics.c` (advanced sections), `docs/`
