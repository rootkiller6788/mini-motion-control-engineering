# Knowledge Graph — mini-stepper-motor-microstepping

## L1: Definitions (Complete)

| ID | Term | C Definition | Lean Definition |
|----|------|-------------|-----------------|
| L1.1 | Stepper Motor Types | `stepper_motor_type_t` enum (PM,VR,Hybrid,Disc,Linear) | `StepperMotorType` inductive |
| L1.2 | Winding Configuration | `stepper_winding_type_t` (Bipolar,Unipolar6,Unipolar8) | `WindingType` inductive |
| L1.3 | NEMA Frame Sizes | `nema_frame_size_t` (8,11,14,17,23,24,34,42) | `NEMAFrame` inductive |
| L1.4 | Step Angle | `STEP_ANGLE_1_8_DEG` = 1.8 | `StepAngle` structure |
| L1.5 | Full Steps Per Revolution | `STEPS_PER_REV_1_8` = 200 | `fullStepsPerRev` in `StepperMotorParams` |
| L1.6 | Microstep Resolution | `MICROSTEP_FULL..MICROSTEP_256TH` | `MicrostepResolution` inductive |
| L1.7 | Phase Resistance | `phase_resistance_ohm` field | `phaseResistance_mOhm` |
| L1.8 | Phase Inductance | `phase_inductance_h` field | `phaseInductance_uH` |
| L1.9 | Holding Torque | `holding_torque_nm` field | `holdingTorque_mNm` |
| L1.10 | Detent Torque | `detent_torque_nm` field | — |
| L1.11 | Back-EMF Constant | `back_emf_const_vs_rad` field | — |
| L1.12 | Torque Constant | `torque_constant_nm_a` field | — |
| L1.13 | Insulation Class | `insulation_class_t` enum (A,B,F,H) | — |
| L1.14 | Rated Current | `rated_current_a` field | `ratedCurrent_mA` |
| L1.15 | Rotor Inertia | `rotor_inertia_kgm2` field | — |

## L2: Core Concepts (Complete)

| ID | Concept | Implementation |
|----|---------|----------------|
| L2.1 | Sinusoidal Commutation | `microstep_compute_currents()` |
| L2.2 | Electrical-Mechanical Angle Conversion | `stepper_mech_to_elec_angle()`, `stepper_elec_to_mech_angle()` |
| L2.3 | Holding Torque Model | `stepper_holding_torque()` |
| L2.4 | Pull-Out Torque Curve | `stepper_pullout_torque()` |
| L2.5 | Back-EMF Generation | `stepper_compute_back_emf()` |
| L2.6 | Electromagnetic Torque | `stepper_compute_torque()` |
| L2.7 | Full-Step Sequence | `microstep_index_to_currents()` with R=1 |
| L2.8 | Half-Step Sequence | `microstep_index_to_currents()` with R=2 |
| L2.9 | Microstep Position Tracking | `stepper_motor_state_t.microstep_position` |
| L2.10 | Current Magnitude Vector | `microstep_current_cmd_t.current_magnitude_a` |

## L3: Engineering Structures (Complete)

| ID | Structure | Implementation |
|----|-----------|----------------|
| L3.1 | H-Bridge Topology | `h_bridge_state_t` enum (COAST,FWD,REV,BRAKE) |
| L3.2 | PWM Current Chopper | `current_chopper_state_t`, `current_chopper_config_t` |
| L3.3 | Step/Direction Interface | `stepper_driver_step_pulse()`, `stepper_driver_step_n_pulses()` |
| L3.4 | SPI Register Map (TMC5160) | `TMC_REG_*` defines, `stepper_driver_spi_write/read()` |
| L3.5 | LUT-Based Waveform Generation | `microstep_lut_t`, `microstep_lut_create/lookup()` |
| L3.6 | Space Vector Modulation | `stepper_svm_state_t`, `microstep_svm_compute()` |
| L3.7 | Current Sense Amplifier | `sense_resistor_ohm`, `sense_amplifier_gain` in config |
| L3.8 | Mixed Decay Timing | `current_chopper_mixed_decay_timing()` |
| L3.9 | Microstep-Mechanical Angle Mapping | `microstep_mech_angle_to_steps()`, `microstep_steps_to_mech_angle()` |

## L4: Engineering Laws (Complete)

| ID | Law/Standard | Implementation |
|----|-------------|----------------|
| L4.1 | Phase Voltage Equation | `stepper_phase_voltage()` |
| L4.2 | Electromagnetic Torque Equation | `stepper_compute_torque()` with sin/cos derivation |
| L4.3 | Pull-Out Torque Model | `stepper_pullout_torque()` with 1/sqrt(1+(wL/R)^2) |
| L4.4 | Copper Temperature Coefficient | `stepper_estimate_winding_temp()`, alpha=0.00393 |
| L4.5 | Maximum Speed Limit | `stepper_max_speed_rads()` |
| L4.6 | NEMA MG 1 Frame Standard | `nema_frame_size_t` with standard dimensions |
| L4.7 | K_e = K_t Identity | Validated in `stepper_validate_params()` |
| L4.8 | Steps-Per-Revolution Consistency | `stepper_steps_per_revolution()` |
| L4.9 | Montsinger Insulation Life Rule | `stepper_estimate_remaining_life()` |
| L4.10 | IEC 60085 Insulation Classes | `insulation_class_t` with max temps |

## L5: Algorithms/Methods (Complete)

| ID | Algorithm | Implementation |
|----|-----------|----------------|
| L5.1 | Sine-Cosine LUT Generation | `microstep_lut_create()` |
| L5.2 | LUT-Based Fast Lookup | `microstep_lut_lookup()` |
| L5.3 | Hysteresis Current Control | `current_chopper_hysteresis_control()` |
| L5.4 | PID Current Regulation | `current_chopper_pid_regulate()` |
| L5.5 | Mixed Decay Timing | `current_chopper_mixed_decay_timing()` |
| L5.6 | Optimal Off-Time Computation | `current_chopper_compute_optimal_offtime()` |
| L5.7 | Trapezoidal Profile Planning | `motion_profile_plan_trapezoidal()` |
| L5.8 | S-Curve Profile Planning | `motion_profile_plan_scurve()` |
| L5.9 | StallGuard Load Detection | `stallguard_compute()` |
| L5.10 | Load Angle Estimation | `stallguard_load_angle_estimate()` |
| L5.11 | Resonance Frequency Detection | `resonance_detect_update()`, `resonance_estimate_frequency()` |
| L5.12 | Step Loss Detection | `step_loss_update()` |
| L5.13 | Thermal Protection (CoolStep) | `thermal_protection_update()` |
| L5.14 | Torque Ripple Compensation | `microstep_compensated_current()` |
| L5.15 | Current Ripple Estimation | `current_chopper_compute_ripple()` |
| L5.16 | SVM for 2-Phase Stepper | `microstep_svm_compute()` |

## L6: Canonical Problems (Complete)

| ID | Problem | Solution |
|----|---------|----------|
| L6.1 | 1.8 deg NEMA 17 256x Microstepping | `example_microstepping.c` — 51200 steps/rev |
| L6.2 | Current Control with Mixed Decay | `example_current_control.c` — ripple < 5% |
| L6.3 | Trapezoidal Point-to-Point Move | `example_motion_profile.c` — 180 deg in 0.3s |
| L6.4 | S-Curve Jerk-Limited Positioning | `example_motion_profile.c` — 7-segment profile |
| L6.5 | Sensorless Stall Detection | `test_stallguard()` — SG value vs load |
| L6.6 | Thermal Derating | `test_thermal_protection()` — current reduction |

## L7: Industrial Applications (Complete)

| ID | Application | Implementation |
|----|-------------|----------------|
| L7.1 | 3D Printer Stepper Control | `stepper_motor_params_init_nema17()` matches Prusa/Bambu motors |
| L7.2 | CNC Router Axis Control | `stepper_motor_params_init_nema23()` matches Shapeoko motors |
| L7.3 | Medical Syringe Pump | `motion_profile_plan_scurve()` smooth fluid delivery |
| L7.4 | Camera Gimbal Stabilization | `microstep_compute_currents()` for smooth pan |
| L7.5 | Trinamic TMC5160 Driver | `stepper_driver_config_*()` full register API |
| L7.6 | Trinamic TMC2209 Driver | `DRIVER_IC_TMC2209` with UART interface |
| L7.7 | Allegro A4988 Driver | `DRIVER_IC_A4988` step/dir interface |

## L8: Advanced Topics (Partial)

| ID | Topic | Implementation |
|----|-------|----------------|
| L8.1 | StallGuard2 Sensorless Load | `stallguard_compute()`, `stallguard_load_angle_estimate()` |
| L8.2 | CoolStep Dynamic Current | `thermal_protection_update()` with current reduction |
| L8.3 | Anti-Resonance Damping | `resonance_damping_recommendation()` |
| L8.4 | Arrhenius Life Estimation | `stepper_estimate_remaining_life()` |
| L8.5 | FFT Resonance Monitoring | `resonance_detect_update()` with harmonic analysis |

## L9: Industry Frontiers (Partial)

| ID | Topic | Status |
|----|-------|--------|
| L9.1 | IT/OT Integration | Documented in README |
| L9.2 | Digital Twin | Structural definition in Lean `StepperMotorParams` |
| L9.3 | Predictive Maintenance | `stepper_diagnostics_summarize()` framework |
