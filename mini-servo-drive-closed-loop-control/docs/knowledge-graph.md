# Knowledge Graph - mini-servo-drive-closed-loop-control

## L1: Definitions - Complete
- Servo motor types (servo_motor_type_t): PMSM-SPM, PMSM-IPM, BLDC, DC brushed, AC induction, linear, linear ironless, voice coil, DD torque
- Feedback device types (servo_feedback_type_t): incremental encoder, absolute encoder, resolver, Hall sensors, sin/cos encoder
- Operating modes per CiA 402: Profile Position, Profile Velocity, Profile Torque, CSP, CSV, CST, Homing, Interpolated, Jog, Touch Probe
- CiA 402 drive state machine: 8 states (Not Ready -> Switch On Disabled -> ... -> Fault)
- CiA 402 control word / status word bit definitions
- Encoder types: incremental (quadrature A/B/Z), absolute (EnDat/BiSS/Hiperface), resolver
- Servo motor electrical/mechanical parameters
- Mechanical load model (inertia, friction, stiffness, backlash, gear ratio)
- Motion profile types: trapezoidal, S-curve, cycloidal
- Servo drive full configuration structure

## L2: Core Concepts - Complete
- Cascaded control architecture (position -> velocity -> current -> PWM)
- PI controller with anti-windup (4 strategies)
- Velocity control loop with feedforward
- Position control loop with velocity feedforward
- dq current control with cross-coupling decoupling
- Bandwidth hierarchy (current 1-5 kHz > velocity 100-500 Hz > position 10-100 Hz)
- Torque constant Kt and back-EMF Ke relationship
- FOC (Field-Oriented Control) principle
- Motion profile generation (trapezoidal, S-curve)
- Velocity estimation from position (M-method)
- CiA 402 state machine transitions
- Following error monitoring
- Software limit switches
- Torque feedforward and friction compensation
- Feedback resolution and quantization effects

## L3: Engineering Structures - Complete
- Clarke transform (abc -> alpha-beta, amplitude-invariant)
- Inverse Clarke transform
- Park transform (alpha-beta -> dq rotating frame)
- Inverse Park transform
- Space Vector PWM (sector determination, switching time calculation, 7-segment pattern)
- BLDC 6-step commutation table
- Discrete PI implementation forms (positional, incremental, trapezoidal)
- Anti-windup: clamping, back-calculation, conditional integration
- Bumpless transfer via tracking mode
- Biquad filter (Direct Form I)
- Moving average filter (O(1) running sum)
- Velocity estimation methods (M, T, M/T)
- Resolver-to-digital tracking loop (Type-II)
- Dead-time compensation voltage calculation
- First-order low-pass filter

## L4: Engineering Laws/Standards - Complete
- IEC 61800-7-2 CiA 402 CANopen drive profile
- IEC 61800-5-2 safety functions: STO, SS1, SS2, SOS
- IEC 60034 rotating electrical machines (motor nameplate)
- Nyquist sampling criterion for servo loops
- Bandwidth separation rule (factor of 5-10 between loops)
- Encoder resolution and quantization noise theory
- BIBO stability condition for biquad filters

## L5: Algorithms/Methods - Complete
- SVPWM (van der Broeck/Skudelny/Stanke 1988)
- Overmodulation clamping
- PI tuning by pole placement (current loop)
- PI tuning by pole placement (velocity loop)
- Symmetric Optimum method
- Notch filter design (biquad coefficient computation)
- Biquad filter design cookbook (Bristow-Johnson)
- Luenberger velocity observer (pole placement)
- Disturbance Observer (DOB) with Q-filter
- Velocity estimation via M-method, T-method, M/T-method
- Acceleration feedforward
- Friction feedforward (Coulomb + viscous)
- Gravity feedforward
- Dead-time compensation (Choi & Sul 1996)

## L6: Canonical Problems - Complete
- Point-to-point positioning with trapezoidal profile
- Velocity step response with disturbance rejection
- Mechanical resonance suppression with notch filter
- Two-mass resonance frequency calculation
- Following error analysis at constant velocity
- Inertia ratio assessment for control feasibility

## L7: Industrial Applications - Complete
- Siemens SINAMICS S120-class servo axis (triple cascaded loop)
- Rockwell Kinetix-style motion task execution (CiA 402)
- Bosch Rexroth IndraDrive-compatible state machine
- Yaskawa Sigma-series motor parameter defaults
- Conveyor belt with load disturbance (velocity tracking example)
- Keywords: Siemens, Rockwell, Yaskawa, Bosch, Toyota, Tesla, DC motor

## L8: Advanced Topics - Complete
- Luenberger velocity observer (implemented in servo_filter.c)
- Disturbance observer (implemented in servo_filter.c)
- MTPA for IPMSM (implemented in servo_control.c — servo_mtpa_id_ref)
- Field weakening control (implemented in servo_control.c — servo_field_weakening_id)
- Sliding Mode Observer for sensorless control (implemented in servo_filter.c)
- Extended Kalman Filter for PMSM state estimation (implemented in servo_filter.c)
- Online inertia estimation via RLS (implemented in servo_control.c)
- Adaptive gain scheduling (implemented in servo_control.c)
- Iterative Learning Control for repetitive motion (implemented in servo_control.c)
- Input shaping for vibration suppression (implemented in servo_filter.c)

## L9: Industry Frontiers - Partial (documented)
- OPC UA / Industry 4.0 integration (referenced)
- Digital twin (motor-load simulation)
- Predictive maintenance (thermal model)
- IT/OT convergence
