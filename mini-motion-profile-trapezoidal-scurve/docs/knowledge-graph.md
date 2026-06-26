# Knowledge Graph — Trapezoidal & S-Curve Motion Profiles

## L1 — Definitions

| # | Definition | C Implementation | Lean Formalization |
|---|-----------|-----------------|-------------------|
| 1 | Trapezoidal velocity profile | `mp_trap_profile_t` (trapezoidal_profile.h) | — |
| 2 | S-curve (jerk-limited) profile | `mp_scurve_profile_t` (scurve_profile.h) | `SCurveTiming` |
| 3 | Profile segment types (9 types) | `mp_segment_type_t` (profile_types.h) | `SegmentType` (inductive) |
| 4 | Motion constraints (v/a/j limits) | `mp_constraint_set_t` (motion_constraints.h) | `MotionConstraints` |
| 5 | Trajectory sample point (p,v,a,j) | `mp_trajectory_point_t` (profile_types.h) | — |
| 6 | Phase timing breakdown | `mp_phase_timing_t` (profile_types.h) | — |
| 7 | Feasibility result | `mp_feasibility_result_t` (motion_constraints.h) | — |
| 8 | Profile shape classification | `mp_profile_shape_t` (motion_constraints.h) | `SCurveShape` (inductive) |
| 9 | Trapezoidal phase times | `mp_trap_phase_times_t` (motion_constraints.h) | `TrapezoidalTiming` |
| 10 | S-curve phase times | `mp_scurve_phase_times_t` (motion_constraints.h) | `SCurveTiming` |
| 11 | Asymmetric constraints | `mp_asymmetric_constraints_t` (motion_constraints.h) | — |
| 12 | Motion parameters | `mp_motion_params_t` (motion_constraints.h) | — |
| 13 | Real-time generator | `mp_profile_generator_t` (profile_generator.h) | — |
| 14 | Multi-axis generator | `mp_multi_axis_generator_t` (profile_generator.h) | — |
| 15 | Quintic polynomial profile | `mp_quintic_profile_t` (profile_advanced.h) | — |
| 16 | Septic polynomial profile | `mp_septic_profile_t` (profile_advanced.h) | — |
| 17 | Blended path with via points | `mp_blended_path_t` (profile_advanced.h) | — |
| 18 | Online trajectory modifier | `mp_online_modifier_t` (profile_advanced.h) | — |

## L2 — Core Concepts

| # | Concept | Implementation |
|---|---------|---------------|
| 1 | Acceleration-limited motion | `mp_trap_profile_t` — trapezoidal with constant a |
| 2 | Jerk-limited motion (smoothness) | `mp_scurve_profile_t` — jerk bounded to j_max |
| 3 | Triangular profile degeneration | `mp_trap_compute()` — Case B (v_max unreachable) |
| 4 | Profile shape classification | `mp_classify_trap_shape()` / `mp_classify_scurve_shape()` |
| 5 | Phase collapse (S-curve: 7→4 phases) | `mp_scurve_compute()` — 4 case handlers |
| 6 | Symmetric vs. asymmetric profiles | `mp_trap_asym_compute()` / `mp_scurve_sym_compute()` |
| 7 | Velocity override (feed override) | `mp_gen_set_velocity_override()` |
| 8 | Time-optimal vs. smoothness tradeoff | `mp_scurve_time_penalty_vs_trap()` |
| 9 | Jerk energy as smoothness metric | `mp_scurve_jerk_energy()` |
| 10 | RMS velocity for thermal sizing | `mp_trap_rms_velocity()` |

## L3 — Engineering Structures

| # | Structure | Implementation |
|---|-----------|---------------|
| 1 | Profile state machine (7 states) | `mp_profile_status_t` — IDLE, ACCEL, CONSTANT, DECEL, DWELLING, COMPLETE, STOPPED |
| 2 | Phase boundary array (O(1) lookup) | `mp_scurve_build_phase_boundaries()` — t_phase[0..8] |
| 3 | Generator cycle-by-cycle update | `mp_gen_update()` — elapsed_time tracking |
| 4 | Multi-axis coordinated time base | `mp_multi_axis_generator_t` — common_time |
| 5 | Linear segment with polynomial blend | `mp_linear_blend_segment_t` — entry/exit blends |
| 6 | Polynomial coefficient computation | `mp_quintic_compute()` / `mp_septic_compute()` — Gaussian elimination |

## L4 — Engineering Laws / Kinematic Formulas

| # | Law / Formula | Implementation |
|---|---------------|---------------|
| 1 | v(t) = v₀ + a·t (constant accel) | `mp_trap_evaluate()` Phase 1 |
| 2 | p(t) = p₀ + v₀·t + ½·a·t² | `mp_trap_evaluate()` Phase 1 |
| 3 | a(t) = j·t (constant jerk) | `mp_scurve_evaluate()` Phase 1 |
| 4 | v(t) = v₀ + ½·j·t² | `mp_scurve_evaluate()` Phase 1 |
| 5 | p(t) = p₀ + v₀·t + (1/6)·j·t³ | `mp_scurve_evaluate()` Phase 1 / Lean: `scurvePhase1Position` |
| 6 | Minimum triangular distance: d_min = v_max² / a_max | `trapezoidalMinTriangularDistance` (Lean) |
| 7 | Minimum S-curve jerk-only: d_min = 2·a_max³ / j_max² | `scurveMinJerkOnlyDistance` (Lean) |
| 8 | S-curve full distance: d = v_max·(v_max/a_max + a_max/j_max) | `scurveFullNoCruiseDistance` (Lean) |
| 9 | Time scaling: a_new = a_orig · factor² | `mp_multi_axis_time_align_trap()` |
| 10 | Jerk scaling: j_new = j_orig · factor³ | `mp_multi_axis_time_align_scurve()` |

## L5 — Algorithms / Methods

| # | Algorithm | Implementation |
|---|-----------|---------------|
| 1 | Trapezoidal profile computation | `mp_trap_compute()` — Case A/B handler |
| 2 | S-curve profile computation (7→4 phase) | `mp_scurve_compute()` — 5-case classifier |
| 3 | Phase boundary construction | `mp_scurve_build_phase_boundaries()` |
| 4 | Analytic trajectory evaluation | `mp_trap_evaluate()` / `mp_scurve_evaluate()` |
| 5 | Inverse kinematics (time at position) | `mp_trap_time_at_position()` |
| 6 | Asymmetric trapezoidal computation | `mp_trap_asym_compute()` |
| 7 | Symmetric S-curve computation | `mp_scurve_sym_compute()` |
| 8 | Quintic polynomial (6 constraints) | `mp_quintic_compute()` — Cramer's rule |
| 9 | Septic polynomial (8 constraints) | `mp_septic_compute()` — Gaussian elimination |
| 10 | Blended path computation | `mp_blended_path_compute()` |
| 11 | Multi-axis time alignment | `mp_multi_axis_time_align_trap()` / `_scurve()` |
| 12 | Online trajectory modification | `mp_online_modifier_set_target()` |
| 13 | RMS velocity computation | `mp_trap_rms_velocity()` |
| 14 | Jerk energy computation | `mp_scurve_jerk_energy()` |

## L6 — Canonical Problems

| # | Problem | Example |
|---|---------|---------|
| 1 | Point-to-point rest-to-rest motion | `example_cnc_point_to_point.c` |
| 2 | Servo axis positioning with feed-forward | `example_servo_positioning.c` |
| 3 | Multi-axis coordinated pick-and-place | `example_multi_axis_robot.c` |
| 4 | Velocity matching (conveyor tracking) | `mp_online_modifier_set_target()` |
| 5 | Jerk-limited triangular (no cruise) | `mp_scurve_compute()` Case D |
| 6 | Asymmetric accel/decel (gravity axis) | `mp_trap_asym_compute()` |

## L7 — Industrial Applications

| # | Application | Evidence |
|---|-------------|----------|
| 1 | CNC machining (FANUC, Siemens) | `example_cnc_point_to_point.c` — 250 mm X-axis move |
| 2 | Servo drives (S120, Kinetix) | `example_servo_positioning.c` — PID + feed-forward |
| 3 | SCARA robot (Epson) | `example_multi_axis_robot.c` — 4-axis coordinated |
| 4 | Tesla Gigafactory linear axis | `teslaLinearParams` (Lean) — 2 m/s conveyor |
| 5 | DC motor servo positioning | `mp_profile_generator_t` — cycle-by-cycle update |
| 6 | Pick-and-place automation | `mp_blended_path_t` — via-point path |
| 7 | Semiconductor wafer stage | `mp_septic_profile_t` — snap-limited motion |

## L8 — Advanced Topics

| # | Topic | Implementation |
|---|-------|---------------|
| 1 | Online trajectory modification | `mp_online_modifier_t` — on-the-fly target change |
| 2 | Snap-limited septic polynomial | `mp_septic_compute()` — C³ continuity |
| 3 | Linear segment with quintic blends | `mp_linear_blend_segment_t` — blend_type selection |
| 4 | Time-varying velocity override | `mp_gen_set_velocity_override()` — adaptive speed |
| 5 | Multi-axis time alignment | `mp_multi_axis_time_align_scurve()` — jerk scaling |

## L9 — Research Frontiers

| # | Topic | Status |
|---|-------|--------|
| 1 | AI-optimized motion profiles | Documented (reinforcement learning for parameter tuning) |
| 2 | Digital twin for trajectory optimization | Documented |
| 3 | Predictive maintenance via trajectory analysis | Documented |
| 4 | Edge AI for real-time profile adaptation | Documented |
