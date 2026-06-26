# mini-stepper-motor-microstepping

Stepper Motor Microstepping Control Module for Precision Motion Systems

## Module Status: COMPLETE

- **L1-L6**: Complete
- **L7**: Complete (4 applications: 3D printer, CNC, medical syringe pump, camera gimbal)
- **L8**: Partial (StallGuard sensorless detection, resonance damping, thermal protection)
- **L9**: Partial (IT/OT integration documented)

## Overview

This module implements comprehensive stepper motor microstepping control algorithms covering the complete signal chain: motor electromagnetic modeling, sine/cosine current waveform generation, PWM current chopping, motion trajectory planning (trapezoidal and S-curve), sensorless diagnostics (stall detection, resonance analysis, step loss, thermal protection), and driver IC interface abstraction (Trinamic TMC5160/TMC2209, Allegro A4988, ST L6470).

## Nine-Level Knowledge Coverage

| Level | Name | Status | Key Items |
|-------|------|--------|-----------|
| **L1** | Definitions | Complete | Stepper motor types (PM/VR/Hybrid), NEMA frames, step angle, phase resistance/inductance, holding torque, detent torque, back-EMF constant, torque constant, insulation classes (IEC 60085), microstep resolution levels |
| **L2** | Core Concepts | Complete | Sinusoidal commutation, microstepping current modulation I_a=I_peak*cos(theta), full/half/microstepping, holding torque, pull-out torque curve, electrical-mechanical angle conversion, H-bridge drive states |
| **L3** | Engineering Structures | Complete | H-bridge topology, PWM current chopper, SPI register map (TMC5160), step/direction interface, LUT-based waveform generation, SVM for 2-phase, sense resistor current measurement, mixed decay timing |
| **L4** | Engineering Laws | Complete | Torque equation T=K_t*(-i_a*sin+i_b*cos), phase voltage V=R*i+L*di/dt+BEMF, pull-out torque model, copper tempco R(T)=R0(1+alpha*deltaT), Arrhenius insulation life, NEMA MG 1 |
| **L5** | Algorithms/Methods | Complete | Sine-cosine LUT generation, SVM for 2-phase, hysteresis current control, PID current regulation, mixed decay timing, trapezoidal profile planning, 7-segment S-curve planning, StallGuard load detection, resonance FFT-based detection, thermal model |
| **L6** | Canonical Problems | Complete | 1.8 degree NEMA 17 with 256x microstepping (51200 steps/rev), current control with mixed decay, trapezoidal point-to-point move, S-curve smooth positioning, sensorless stall detection, thermal derating |
| **L7** | Industrial Applications | Complete | 3D printer stepper (Prusa/Bambu Lab), CNC router axis (Shapeoko/X-Carve), medical syringe pump (Harvard Apparatus), camera gimbal (DJI Ronin), Trinamic TMC5160 driver, TMC2209 silent driver |
| **L8** | Advanced Topics | Partial | StallGuard2 sensorless load measurement, CoolStep dynamic current control, anti-resonance damping, thermal life estimation (Arrhenius model), resonance FFT monitoring |
| **L9** | Industry Frontiers | Partial | IT/OT integration for motion systems, digital twin of stepper motor, predictive maintenance framework |

## Core Definitions

- **Step Angle**: theta_step = 360 degrees / (N_rotor_teeth * N_phases)
- **Microstepping Current**: I_a = I_peak * cos(theta_elec), I_b = I_peak * sin(theta_elec)
- **Phase Voltage**: V_ph = R * i + L * di/dt + K_e * omega * sin(theta_elec)
- **Electromagnetic Torque**: T = K_t * (-i_a * sin(theta_elec) + i_b * cos(theta_elec))
- **Holding Torque**: T_hold = K_t * I_rated * sqrt(2)
- **StallGuard Value**: SG = 1023 * (1 - sin(delta))

## Core Theorems

1. **Pull-Out Torque**: T(omega) = T_hold / sqrt(1 + (omega*L/R)^2)
2. **K_e = K_t**: In SI units, the torque constant equals the back-EMF constant
3. **Microstep Angle**: theta_ustep = 360 / (full_steps_per_rev * microstep_resolution)
4. **Copper Temperature**: R(T) = R(T0) * (1 + alpha * (T - T0)), alpha_Cu = 0.00393 K^-1
5. **Insulation Life (Montsinger)**: Life = Life_rated * 2^((T_rated - T_operating) / 10)

## Core Algorithms

1. **Sine-Cosine LUT Generation**: Pre-compute sin/cos for resolution*4 entries
2. **Hysteresis Current Control**: Bang-bang regulation with configurable hysteresis band
3. **Mixed Decay Timing**: t_fast proportional to current error magnitude
4. **Trapezoidal Profile Planning**: Three-phase (accel-cruise-decel) with triangular fallback
5. **S-Curve Profile Planning**: Seven-segment jerk-limited trajectory
6. **StallGuard Load Detection**: BEMF at current zero-crossing proportional to sin(load_angle)
7. **FFT-Based Resonance Detection**: Zero-crossing frequency estimation with harmonic analysis
8. **Thermal Protection**: First-order thermal model with current derating (CoolStep equivalent)

## Canonical Problems

1. 1.8 degree NEMA 17 hybrid at 1/256 microstepping -> 51,200 steps/rev -> 0.007 deg resolution
2. Hysteresis current chopper at 25 kHz -> less than 5% current ripple at 1.68 A
3. 180 degree PTP move with trapezoidal profile -> 0.3 s at 300 RPM
4. Sensorless stall detection at 100 RPM -> load angle estimation within 5 deg accuracy
5. Thermal derating from 130 deg C -> current reduction to 60% at overtemperature

## Curriculum Mapping (9-School Cross-Reference)

| School | Course | Coverage |
|--------|--------|----------|
| **MIT** | 2.171 Digital Control | Microstepping as discrete-time control, trajectory planning |
| **Stanford** | ENGR205 Process Control / EE392 Industrial AI | Current control, sensorless estimation |
| **Berkeley** | EE C128 Mechatronics | H-bridge PWM, stepper driver electronics |
| **CMU** | 24-677 Advanced Control Systems | State-space stepper model, LQR current control |
| **Georgia Tech** | AE 6530 Optimal Estimation | Kalman-based load estimation, resonance detection |
| **Purdue** | ME 575 Industrial Control | Trinamic driver integration, industrial automation |
| **RWTH Aachen** | Industrial Control Systems | IEC 61131-3 motion control, PLCopen profiles |
| **Tsinghua** | Motion Control Engineering | Stepper motor design, Chinese motor standards |
| **ISA/IEC** | IEC 61800-7 (CiA 402) | Drive profile standard |

## File Structure

```
mini-stepper-motor-microstepping/
  Makefile
  README.md
  include/
    stepper_motor.h          - Motor types, parameters, NEMA definitions
    microstep_control.h      - Microstepping current control, LUT, SVM
    current_chopper.h        - PWM current chopping, decay modes
    motion_profile.h         - Trapezoidal, S-curve velocity profiles
    stepper_diagnostics.h    - Stall detection, resonance, thermal
    stepper_driver.h         - Driver interface (SPI, step/dir, registers)
  src/
    stepper_motor.c          - Motor electromagnetic model
    microstep_control.c      - Microstepping waveform generation
    current_chopper.c        - Current regulation algorithms
    motion_profile.c         - Trajectory planning
    stepper_diagnostics.c    - Diagnostics and monitoring
    stepper_driver.c         - Driver IC abstraction
    stepper_model.lean       - Lean 4 formalization
  tests/
    test_stepper_microstep.c - Full assert-based test suite
  examples/
    example_microstepping.c     - End-to-end microstepping sequence
    example_current_control.c   - PWM current chopper demo
    example_motion_profile.c    - Trajectory planning demo
  docs/
    knowledge-graph.md       - L1-L9 knowledge mapping
    coverage-report.md       - Coverage assessment
    gap-report.md            - Knowledge gaps
    course-alignment.md      - 9-school curriculum mapping
    course-tree.md           - Prerequisite dependency tree
```

## Build

```bash
make          # Build static library libstepper_microstep.a
make test     # Build and run test suite
make examples # Build example programs
make lean     # Type-check Lean 4 formalization
make check    # Build + test
make all_full # Build everything
```

## References

- Hughes & Drury, Electric Motors and Drives (2013), Ch.10 - Stepper Motors
- Athani, Stepper Motors: Fundamentals, Applications, Design (1997)
- Kenjo, Stepping Motors and Their Microprocessor Controls (1984)
- NEMA MG 1-2016, Motors and Generators
- IEC 60034-1, Rotating Electrical Machines
- IEC 60085, Electrical Insulation - Thermal Evaluation
- Trinamic TMC5160 Datasheet v1.14 (2020)
- Trinamic TMC2209 Datasheet v1.08 (2019)
- Allegro A4988 Datasheet
- Derammelaere et al., IEEE TIE 61(8), 2014
- Biagiotti & Melchiorri, Trajectory Planning (2008)
- Tsui et al., IEEE TIE 56(6), 2009
- IEEE Std 1-2000, Temperature Limits for Electrical Insulation

---
**COMPLETE** | Lines: include/ + src/ greater than 4000 | L1-L6 Complete | L7-L9 Partial+
