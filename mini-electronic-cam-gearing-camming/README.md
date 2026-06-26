# mini-electronic-cam-gearing-camming

## Electronic Cam, Gearing, and Camming for Motion Control Engineering

Part of **16. mini-motion-control-engineering** in mini-control-engineering-practice.

---

## Module Status: COMPLETE ✅

| Level | Name | Status | Score |
|-------|------|--------|-------|
| L1 | Definitions (16 structs) | **Complete** | 2/2 |
| L2 | Core Concepts | **Complete** | 2/2 |
| L3 | Engineering Structures | **Complete** | 2/2 |
| L4 | Engineering Laws (VDI 2143, PLCOpen, IEC 61131-3) | **Complete** | 2/2 |
| L5 | Algorithms (15+5=20) | **Complete** | 2/2 |
| L6 | Canonical Problems (3 examples) | **Complete** | 2/2 |
| L7 | Industrial Applications | **Complete** | 2/2 |
| L8 | Advanced Topics (observer, decoupling, vibration) | **Complete** | 2/2 |
| L9 | Research Frontiers | **Partial** | 1/2 |
| **Total** | | | **17/18** |

---

## Quick Start



## Core Definitions (L1 - 10 types)

- **Electronic Cam**:  — Slave = f(Master) via cam table
- **Electronic Gear**:  — Slave Vel = (num/den) × Master Vel
- **Cam Curves**: 10 types (Linear, 3-4-5, 4-5-6-7, Modified Sine, Trapezoid, Cycloidal, Harmonic, Double Harmonic, Spline, Custom)
- **PLCOpen FSM**: 8 states per PLCOpen Motion Control Part 1 v2.0

## Core Algorithms (L5 - 20 algorithms)

| # | Algorithm | Description |
|---|-----------|-------------|
| 1 | 3-4-5 Polynomial | VDI 2143: Cv=1.875, Ca=5.773, Cj=60.0 |
| 2 | 4-5-6-7 Polynomial | VDI 2143: Cv=2.188, Ca=7.513, Cj=52.5 |
| 3 | Modified Sine | VDI 2143: Cv=1.760, Ca=5.528, Cj=69.47 |
| 4 | Modified Trapezoid | VDI 2143: Cv=2.000, Ca=4.888, Cj=61.43 |
| 5 | Cycloidal | VDI 2143: Cv=2.000, Ca=6.283, Cj=39.48 |
| 6 | Harmonic | VDI 2143: Cv=1.571, Ca=4.935 |
| 7 | Double Harmonic | VDI 2143: Cv=1.779, Ca=7.912 |
| 8 | Cubic Spline (Natural) | Thomas tridiagonal algorithm, C2-continuous |
| 9 | Jerk-limited S-curve | 7-phase profile with complete eval |
| 10 | Linear Interpolation | Binary/linear search cam table lookup |
| 11 | Fourier DFT Analysis | Harmonic decomposition, THD, dominant harmonic |
| 12 | Kinematic Envelope | v/a/j max across full cam profile |
| 13 | Cam Curve Ranking | Multi-objective VDI 2143 quality scoring |
| 14 | Residual Vibration Prediction | Jerk RMS + mechanical transfer function |
| 15 | Modified Sine Beta Optimization | Golden-section search |
| 16 | PID Following-Error Compensation | Parallel PID with anti-windup |
| 17 | Acceleration Feedforward | T_ff = J*a + B*v + Tc*sign(v) |
| 18 | Luenberger Velocity Observer | Lag-free velocity from encoder position |
| 19 | Cross-Axis Decoupling | Inertia coupling compensation |
| 20 | Integrated Following Comp | Cascaded P-V-T servo structure |

## PLCOpen Function Blocks (L4 - 9 FBs)

MC_Power, MC_Home, MC_GearIn, MC_GearOut, MC_CamIn, MC_CamOut, MC_Phasing, MC_Stop (jerk-limited), MC_Reset

## Canonical Problems (L6 - 3 examples)

- **Flying Shear**: Synchronized cutting of moving material ()
- **Pick-and-Place**: Multi-axis coordinated assembly ()
- **Gear Ratio Switch**: Smooth on-the-fly ratio transitions ()

## File Structure

| Directory | Files | Lines |
|-----------|-------|-------|
| include/ | 7 headers | types (223), profile (22), gearing (19), camming (26), sync (14), plcopen (20), feedforward (83) |
| src/ | 7 C + 1 Lean | curves (446), gearing (384), camming (756), sync (309), plcopen (421), analysis (633), feedforward (140), lean (267) |
| tests/ | 1 suite | test_ecam.c — 27 tests, all passing |
| examples/ | 3 demos | flying shear (104), pick-place (215), gear switch (94) |
| docs/ | 5 docs | knowledge-graph, coverage, gap, course-align, course-tree |

**Total include/ + src/ (C only): 3,496 lines** (threshold: 3,000 ✅)

## Nine-School Curriculum Mapping

| University | Course | Topics |
|-----------|--------|--------|
| MIT | 2.171 Digital Control | Sampled-data motion control |
| Stanford | ENGR205 Process Control | Coordinated multi-axis |
| Berkeley | ME233 Advanced Control | Trajectory generation |
| CMU | 24-677 Adv Ctrl Systems | PLCOpen FSM |
| Georgia Tech | ECE 6550 Nonlinear | Cam optimization |
| Purdue | ME 575 Industrial Control | Electronic gearing |
| RWTH Aachen | Industrial Control Systems | VDI 2143 cam laws |
| Tsinghua | Motion Control Engineering | Servo camming |
| ISA/IEC | ISA-88/95, IEC 61131-3 | PLCOpen compliance |

## Key References

- VDI 2143: Motion Rules for Cam Mechanisms
- PLCOpen Motion Control Specification Part 1 v2.0
- IEC 61131-3: Programming Industrial Automation Systems
- Neklutin (1969) Mechanisms and Cams for Automatic Machines
- Rothbart (2004) Cam Design Handbook
- Hughes & Drury (2013) Electric Motors and Drives, Ch.8
- Ellis (2012) Control System Design Guide, Ch.7 (Feedforward)
- Lorenz & Van Patten (1991) High-Resolution Velocity Estimation, IEEE Trans. IA 27(6)
- Siemens SINAMICS S120 Drive Functions Manual (Torque Feedforward)
- Astrom & Hagglund (1995) PID Controllers: Theory, Design, and Tuning, Ch.3
