# Course Alignment — mini-stepper-motor-microstepping

## 9-School Curriculum Cross-Reference

### MIT — 2.171 Digital Control Systems
- **Coverage**: State-space modeling of stepper motor as discrete-time system
- **Alignment**: `stepper_motor_state_t` as state vector, `stepper_compute_torque()` as output equation
- **Relevant Chapters**: Ch.4 (State-Space), Ch.6 (Digital PID)
- **Missing**: Observer-based sensorless control (L8 gap)

### MIT — 2.737 Mechatronics
- **Coverage**: Stepper motor as mechatronic system component
- **Alignment**: `stepper_motor_params_t` integrating electrical + mechanical parameters
- **Relevant Chapters**: Ch.4 (DC/BLDC/Stepper Motors)

### Stanford — ENGR205 Process Control
- **Coverage**: Motion control as process automation subsystem
- **Alignment**: `motion_profile_*` functions for trajectory planning
- **Relevant Chapters**: Ch.10 (Motion Control)

### Stanford — EE392 Industrial AI
- **Coverage**: Sensorless diagnostics using signal processing
- **Alignment**: `stallguard_compute()`, `resonance_detect_update()` as AI-ready features
- **Relevant Chapters**: Ch.5 (Anomaly Detection)

### Berkeley — ME233 Advanced Control
- **Coverage**: Nonlinear motor dynamics, feedback linearization
- **Alignment**: Pull-out torque model `stepper_pullout_torque()` capturing nonlinearity
- **Relevant Chapters**: Ch.6 (Nonlinear Systems)

### Berkeley — EE C128 Mechatronics
- **Coverage**: H-bridge power electronics, PWM control
- **Alignment**: `current_chopper_*` functions, `h_bridge_state_t`
- **Relevant Chapters**: Ch.8 (Power Electronics for Motion)

### CMU — 24-677 Advanced Control Systems
- **Coverage**: Optimal control for motion systems
- **Alignment**: S-curve profile `motion_profile_plan_scurve()` as minimum-jerk solution
- **Relevant Chapters**: Ch.5 (Optimal Control)

### Georgia Tech — ECE 6550 Nonlinear Control
- **Coverage**: Lyapunov stability of stepping motion
- **Alignment**: Stall detection `stallguard_is_stall()` as stability boundary
- **Relevant Chapters**: Ch.3 (Lyapunov Theory)

### Georgia Tech — AE 6530 Optimal Estimation
- **Coverage**: Load estimation from electrical measurements
- **Alignment**: `stallguard_load_angle_estimate()` implementing Derammelaere et al. 2014
- **Relevant Chapters**: Ch.4 (Kalman Filtering)

### Purdue — ME 575 Industrial Control
- **Coverage**: Industrial stepper driver integration
- **Alignment**: `stepper_driver_*` API for Trinamic/Allegro ICs
- **Relevant Chapters**: Ch.7 (Industrial Drives)

### RWTH Aachen — Industrial Control Systems
- **Coverage**: IEC 61131-3 motion control function blocks
- **Alignment**: `motion_profile_state_t` as PLCopen MC_MoveAbsolute equivalent
- **Relevant Chapters**: Ch.5 (PLC Motion Control)

### Tsinghua — Motion Control Engineering
- **Coverage**: Stepper motor design and Chinese industrial standards
- **Alignment**: NEMA frame definitions, `stepper_motor_params_t` comprehensive model
- **Relevant Chapters**: Ch.3 (Stepper Motors), Ch.6 (Microstepping)

### ISA/IEC Standards
- **IEC 61800-7 (CiA 402)**: Drive profile state machine → `motion_profile_phase_t`
- **IEC 60034-1**: Motor rating → `stepper_motor_params_t` rated values
- **IEC 60085**: Insulation classes → `insulation_class_t`
- **NEMA MG 1**: Frame dimensions → `nema_frame_size_t`

## Course Coverage Matrix

| School | L1 | L2 | L3 | L4 | L5 | L6 | L7 | L8 | L9 |
|--------|----|----|----|----|----|----|----|----|-----|
| MIT | X | X | X | X | X | X | — | Partial | — |
| Stanford | X | X | X | — | X | X | X | Partial | Partial |
| Berkeley | X | X | X | X | X | X | X | — | — |
| CMU | X | X | — | X | X | X | — | Partial | — |
| Georgia Tech | X | X | — | X | — | X | — | Partial | — |
| Purdue | X | X | X | X | X | X | X | Partial | — |
| RWTH Aachen | X | X | X | X | — | X | X | — | Partial |
| Tsinghua | X | X | X | X | X | X | X | — | Partial |
| ISA/IEC | X | X | X | X | — | — | X | — | — |
