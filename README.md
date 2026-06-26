# Mini Motion Control Engineering

A collection of **from-scratch, zero-dependency C implementations** of industrial motion control algorithms. Each module maps to MIT, Stanford, Berkeley, CMU, and other top-tier university courses, bridging theory and practice by translating textbook equations and fieldbus specifications into runnable C code.

## Sub-Modules

| Sub-Module | Topics | Key Courses |
|-----------|--------|-------------|
| [mini-electronic-cam-gearing-camming](mini-electronic-cam-gearing-camming/) | Electronic cam tables, gearing ratios, feedforward + PID compensation, velocity observer for cam/gear following | MIT 2.171, Berkeley ME233 |
| [mini-linear-rotary-motor-selection](mini-linear-rotary-motor-selection/) | Motion profile generation, motor sizing algorithms, speed-torque matching, inertia matching, thermal modeling, selection workflow | MIT 2.004, MIT 6.131 |
| [mini-motion-bus-ethernet-sercos-ethercat](mini-motion-bus-ethernet-sercos-ethercat/) | EtherCAT CoE (CiA 402 drive profile), Distributed Clocks (DC), ESC registers, SERCOS III phases (CP0–CP4), real-time Ethernet diagnostics | MIT 6.302, CMU 24-677, RWTH Aachen ICS |
| [mini-motion-coordinated-multi-axis](mini-motion-coordinated-multi-axis/) | Multi-axis coordination, linear/circular/spline path interpolation, forward/inverse kinematics, look-ahead planning, blending, trajectory generation | Berkeley ME233, CMU 24-677, RWTH Aachen ICS |
| [mini-motion-profile-trapezoidal-scurve](mini-motion-profile-trapezoidal-scurve/) | Trapezoidal velocity profiles, S-curve (jerk-limited) profiles, polynomial/spline blending, motion constraints, real-time online trajectory execution | MIT 2.171, Stanford ENGR205, CMU 24-677, Georgia Tech ECE 6550 |
| [mini-motion-safety-safe-torque-off-sto](mini-motion-safety-safe-torque-off-sto/) | Safe Torque Off (STO) core, SIL/PL safety integrity levels, dual-channel architecture, diagnostic coverage, response time measurement, IEC 61800-5-2 / ISO 13849 | IEC 61800-5-2, ISO 13849 |
| [mini-servo-drive-closed-loop-control](mini-servo-drive-closed-loop-control/) | Cascaded current/velocity/position control loops, sliding mode observer for sensorless FOC, servo drive architecture, loop discretization | MIT 2.171, Berkeley ME233 |
| [mini-stepper-motor-microstepping](mini-stepper-motor-microstepping/) | PWM current chopping, microstepping current waveform generation, stall detection, resonance diagnostics, SPI/Step-Dir driver interface | MIT 2.171, Berkeley EE C128, Purdue ME 575 |

## Design Philosophy

- **Zero external dependencies** — pure C (C99/C11), only `libc` and `libm`
- **Self-contained modules** — each directory has its own `Makefile`, `include/`, `src/`, `examples/`, `tests/`
- **Theory-to-code mapping** — header files include `@brief` documentation and university course alignment notes
- **Industrial-grade algorithms** — fieldbus protocols, functional safety, closed-loop servo control, and real-time motion profiles

## Building

Each module is standalone. Navigate to a module directory and run:

```bash
cd mini-electronic-cam-gearing-camming
make all    # build everything
make test   # run tests
```

Requires **GCC** and **GNU Make**.

## Project Structure

```
mini-motion-control-engineering/
├── mini-electronic-cam-gearing-camming/    # Electronic cam, gearing, PID feedforward compensation
├── mini-linear-rotary-motor-selection/     # Motor sizing, speed-torque matching, thermal analysis
├── mini-motion-bus-ethernet-sercos-ethercat/ # EtherCAT CoE/DC/ESC, SERCOS III fieldbus
├── mini-motion-coordinated-multi-axis/     # Multi-axis interpolation, kinematics, path planning
├── mini-motion-profile-trapezoidal-scurve/ # Trapezoidal, S-curve, jerk-limited motion profiles
├── mini-motion-safety-safe-torque-off-sto/ # STO functional safety, SIL/PL, IEC 61800-5-2
├── mini-servo-drive-closed-loop-control/   # Cascaded servo loops, sliding mode observer, FOC
└── mini-stepper-motor-microstepping/       # Microstepping, current chopping, stall detection
```

## License

MIT
