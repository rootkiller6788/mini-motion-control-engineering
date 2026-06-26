# Knowledge Graph - mini-electronic-cam-gearing-camming

## L1 Definitions (10 typed)

| # | Concept | C Type | Lean |
|---|---------|--------|------|
| 1 | Electronic Cam | ecam_cam_in_config_t | CamTable |
| 2 | Gear Ratio | ecam_gear_ratio_t | GearRatio |
| 3 | Cam Curve Types | ecam_curve_type_t (10) | CamCurveType |
| 4 | Boundary Conditions | ecam_boundary_t | - |
| 5 | Cam Point | ecam_point_t | CamPoint |
| 6 | Cam Profile | ecam_profile_t | - |
| 7 | PLCOpen States | ecam_plcopen_state_t | PlcOpenState |
| 8 | Jerk Profile | ecam_jerk_profile_t | - |
| 9 | Fourier Analysis | ecam_fourier_t | - |
| 10 | Diagnostics | ecam_diagnostics_t | - |

## L2 Core Concepts (8)
1. Master-Slave Sync
2. Electronic Gearing
3. Cam Table Interpolation
4. Phase Adjustment
5. PLCOpen State Machine
6. Clutch Control
7. Following Error
8. Registration/Touch Probe

## L3 Engineering Structures (8)
1. Polynomial Segment 2. Integer Gear Ratio 3. Cam Table Data
4. Cubic Spline 5. PLCOpen FSM 6. 7-Phase Jerk Profile
7. 3D Coordinated Cam 8. Multi-Segment Profile

## L4 Engineering Laws (5)
1. VDI 2143 Cam Laws 2. PLCOpen Part 1 v2.0 3. IEC 61131-3
4. CiA 402 Homing 5. Neklutin Cam Curves

## L5 Algorithms (15)
1. 3-4-5 Polynomial 2. 4-5-6-7 Polynomial 3. Modified Sine
4. Modified Trapezoid 5. Cycloidal 6. Double Harmonic
7. Cubic Spline 8. Linear Interp 9. Jerk-limited S-curve
10. Fourier DFT 11. Golden Section 12. Gear Ratio Ramp
13. Electronic Diff 14. Cam Ranking 15. Trapezoid Blend

## L6 Canonical Problems (3)
1. Flying Shear 2. Pick-and-Place 3. Gear Ratio Switch

## L7 Industrial Applications (3)
1. Packaging Machinery 2. Assembly Robotics 3. Converting/Printing

## L8 Advanced Topics (4)
1. Residual Vibration 2. Harmonic Analysis 3. Kinematic Envelope 4. Quality Score

## L9 Research Frontiers (3, documented)
1. AI Cam Optimization 2. Digital Twin Wear 3. 5G Remote Tuning
