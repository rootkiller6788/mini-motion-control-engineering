# Knowledge Graph: Linear & Rotary Motor Selection

## L1: Definitions

| Item | Type | Location |
|------|------|----------|
| Linear motor types (iron-core, ironless, tubular, voice coil, piezo, LIM) | enum | motor_types.h |
| Rotary motor types (PMSM, BLDC, DC brushed, AC induction, stepper PM/VR/hybrid, torque, SynRM) | enum | motor_types.h |
| Insulation classes (A, B, F, H, C) per IEC 60034-1 | enum | motor_types.h |
| Feedback devices (incremental, absolute, resolver, Hall, Tamagawa, sin/cos, magnetic) | enum | motor_types.h |
| IP ratings (IP40, IP54, IP65, IP67, IP69K) | enum | motor_types.h |
| Duty cycles (S1-S9) per IEC 60034-1 | enum | motor_types.h |
| Mounting configurations (IM B3, B5, B14, V1, V3, B35) | enum | motor_types.h |
| Cooling methods (IC00-IC410) per IEC 60034-6 | enum | motor_types.h |
| Motor electrical parameters (R, L, Kt, Ke, Km, rated/peak current) | struct | motor_types.h |
| Rotary mechanical parameters (inertia, speed, torque, thermal R, mass) | struct | motor_types.h |
| Linear mechanical parameters (forcer mass, force constant, cogging) | struct | motor_types.h |
| Load parameters (move distance, velocity, acceleration, mechanism) | struct | motor_types.h |
| Motor sizing result (RMS/peak torque, inertia ratio, thermal rise) | struct | motor_types.h |
| Selection configuration (inertia ratio limits, margins, preferences) | struct | motor_types.h |
| Motor catalog entries (rotary and linear) | struct | motor_types.h |

## L2: Core Concepts

| Concept | Implementation |
|---------|---------------|
| Inertia matching (J_load / J_motor) | sizing_check_inertia_ratio() |
| RMS torque equivalent heating | sizing_rms_torque() |
| Speed-torque curve evaluation | sizing_verify_speed_torque() |
| Peak vs continuous torque | sizing_verify_peak_torque() |
| Thermal derating | thermal_derate_for_ambient() |
| Motor catalog management | motor_catalog_* functions |
| Motor selection workflow | motor_selection_run_rotary/linear() |
| Motion profile computation | motion_profile_compute_*() |

## L3: Engineering Structures

| Structure | Location |
|-----------|----------|
| Trapezoidal velocity profile | motion_profile.h |
| S-curve 7-segment profile | motion_profile.h |
| Duty cycle multi-segment | motion_profile.h |
| 2-node thermal equivalent circuit | thermal_model.h |
| Inertia reflection through gearbox | motor_dynamics.c |
| Ball screw reflected inertia | motor_dynamics.c |
| Belt drive reflected inertia | motor_dynamics.c |
| Motor catalog database structure | motor_selection.h |

## L4: Engineering Laws

| Law | Implementation | Formal Proof |
|-----|---------------|-------------|
| Newton 2nd Law: F = m*a | sizing_force_required() | Lean: force computation |
| Euler Equation: T = J*alpha | sizing_torque_required() | Lean: torque computation |
| Lorentz Force: F = Kf*I | motor catalog params | Lean: force-current relation |
| Kt = Ke (ideal motor) | motor_ke_to_kt() | Lean: kt_equals_ke_ideal |
| Joule Heating: P = I^2*R | thermal_copper_loss() | Lean: thermal_rise_positive |
| Reflected Inertia: J/n^2 | sizing_reflect_inertia() | Lean: reflected_inertia_ratio_reduction |
| RMS Equivalence | sizing_rms_torque() | Lean: rms_torque_nonneg |
| Fourier/Newton Cooling | thermal_steady_state_rise() | Lean: thermal_rise |
| IEC 60034-1 Thermal Classes | insulation_class_t | Lean: insulation_class_ordering |
| Speed-Torque Envelope | sizing_torque_available_at_speed() | - |

## L5: Algorithms

| Algorithm | Function |
|-----------|----------|
| Trapezoidal profile (time-optimal) | motion_profile_compute_trapezoidal() |
| S-curve profile (jerk-limited) | motion_profile_compute_scurve() |
| State at time along profile | motion_profile_state_at_time_*() |
| RMS velocity (analytical) | motion_rms_velocity_*() |
| RMS torque from duty cycle | sizing_rms_torque() |
| RMS force from duty cycle | sizing_rms_force() |
| Full rotary motor evaluation | sizing_evaluate_rotary_motor() |
| Full linear motor evaluation | sizing_evaluate_linear_motor() |
| Motor ranking with weighted scoring | sizing_rank_motors() |
| Safety factor computation | sizing_overall_safety_factor() |
| Thermal transient (1st order) | thermal_transient_temp() |
| 2-node thermal simulation | thermal_2node_step() |

## L6: Canonical Problems

| Problem | Example File |
|---------|-------------|
| Conveyor belt motor selection | example_conveyor_motor.c |
| Ball screw linear stage selection | example_ball_screw_stage.c |
| Direct-drive rotary table selection | example_direct_drive.c |

## L7: Industrial Applications

| Application | Data |
|------------|------|
| Yaskawa Sigma-7 servos | motor_catalog.c (SGM7J-01A, SGM7J-04A, SGM7G-20A) |
| Siemens SIMOTICS S-1FK7 | motor_catalog.c (1FK7022-5AK71) |
| Kollmorgen AKM series | motor_catalog.c (AKM22C) |
| Parker PM servo series | motor_catalog.c (PM-FB20MBB) |
| Catalog search/filter | motor_catalog_search/filter functions |

## L8: Advanced Topics

| Topic | Status | Implementation |
|-------|--------|---------------|
| Iron-core vs ironless comparison | Partial | motor_types.h (linear_motor_type_t) |
| Cogging force analysis | Partial | linear_mechanical_params_t |
| Thermal insulation life prediction | Complete | thermal_life_factor() |
| Ball screw critical speed | Complete | motor_selection_ballscrew_critical_speed() |
| Ball screw buckling load | Complete | motor_selection_ballscrew_buckling_load() |
| Gearbox life estimation | Complete | motor_selection_gearbox_life() |

## L9: Research Frontiers

| Topic | Status | Details |
|-------|--------|---------|
| Maglev linear motors | Partial | Documented in README, linear_motor_type_t includes induction |
| Monte Carlo motor selection | Partial | Lean formalization: prob_no_suitable_motor theorem |
| Superconducting motors | Partial | Documented only |
| 5G-connected predictive maintenance | Partial | Documented only |
