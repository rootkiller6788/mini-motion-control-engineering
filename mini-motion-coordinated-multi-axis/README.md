# Mini Motion Coordinated Multi-Axis

Coordinated multi-axis motion control — kinematics, trajectory generation,
path interpolation, synchronization, and path planning for CNC, robotics,
and industrial automation.

## Module Status: COMPLETE

- L1-L6: Complete
- L7: Partial (5 industrial applications documented)
- L8: Partial (5/5 advanced topics: S-curve implemented, CCC/ILC documented, EtherCAT DC implemented, friction model provided)
- L9: Partial (4 research frontiers identified, documented)

## Line Count
- include/ + src/: 4251 lines (threshold: 3000)

## Nine-Layer Knowledge Coverage

| Level | Name | Status | Key Content |
|-------|------|--------|-------------|
| L1 | Definitions | Complete | Coordinate systems, axis groups, motion profiles, kinematic models, sync types, interpolation types, cam curves |
| L2 | Core Concepts | Complete | Coordinated motion, FK/IK, DC sync, look-ahead, blending, contour error, gearing, camming |
| L3 | Engineering Structures | Complete | 7-segment S-curve, HT matrices, DH tables, Jacobian, trajectory buffer, cam tables |
| L4 | Engineering Laws | Complete | PLCopen Part 4, VDI 2143, IEEE 1588, ISO 6983, IEC 61131-3, DH convention, Lean theorems |
| L5 | Algorithms | Complete | S-curve (7-seg), trapezoidal, quintic, circular interp, Catmull-Rom, B-spline, 2-link/SCARA IK, look-ahead, corner blend, 5 cam laws |
| L6 | Canonical Problems | Complete | XY table circle, SCARA pick-place, CNC contouring with look-ahead |
| L7 | Industrial Applications | Partial | Siemens, Beckhoff, Rockwell, Delta Tau, Fanuc/KUKA/ABB |
| L8 | Advanced Topics | Partial | Time-optimal, CCC, ILC, EtherCAT DC, friction compensation |
| L9 | Research Frontiers | Partial | AI trajectory, digital twin, 5G control, autonomous planning |

## Core Definitions (L1)

### Coordinate Systems
- Cartesian (XYZ), Cylindrical (R,Theta,Z), Spherical, Articulated (joint angles)
- SCARA (J1,J2,Z,Theta), Delta (parallel), Gantry

### Axis Types
- Linear (prismatic), Rotary, Spindle, Virtual (master axis)

### Motion Profiles
- Trapezoidal (constant accel/decel), S-Curve (7-segment jerk-limited VDI 2143)
- Sine-squared, Cubic spline, Quintic polynomial

### Interpolation Types
- Linear (G01), Circular CW/CCW (G02/G03), Helical, Catmull-Rom spline, B-spline

### Synchronization
- Electronic gearing (rational gear ratio), Electronic camming (5 cam laws)
- Flying shear, Registration

## Core Algorithms (L5)

### S-Curve 7-Segment Profile (VDI 2143)
```
Segment I:   +Jmax → acceleration ramps up to +Amax
Segment II:   0 jerk → constant +Amax
Segment III: -Jmax → acceleration ramps down to 0
Segment IV:   0 jerk → constant Vmax velocity
Segment V:   -Jmax → deceleration ramps up (neg. direction)
Segment VI:   0 jerk → constant -Amax
Segment VII: +Jmax → deceleration ramps down to 0
```
Complexity: O(1) for computation, O(num_segments) for evaluation.

### 2-Link Planar Inverse Kinematics
```
cos(q2) = (r^2 - L1^2 - L2^2) / (2 * L1 * L2)
q1 = atan2(y, x) - atan2(L2*sin(q2), L1 + L2*cos(q2))
```
Per Siciliano et al. (2009), Section 2.3.

### Catmull-Rom Spline
```
P(t) = 0.5 * (( -P0 + 3P1 - 3P2 + P3) * t^3
            + ( 2P0 - 5P1 + 4P2 - P3) * t^2
            + ( -P0         + P2     ) * t
            + (        2P1            ))
```
C1 continuity through all control points.

### Look-Ahead Velocity Planning
```
Forward pass:  v_max_corner = sqrt(a_max * d_blend / (2*sin(theta/2)))
Backward pass: v_entry^2 <= v_exit^2 + 2*a_max*distance
```
Per Erkorkmaz & Altintas (2001).

### Electronic Camming — Modified Sine (VDI 2143)
Piecewise: Region I (0-1/8) sinusoidal jerk, Region II (1/8-7/8) modified
sine, Region III (7/8-1) sinusoidal jerk. Zero velocity/accel at endpoints.

### Electronic Camming — Cycloidal
```
s(x) = x - sin(2*pi*x) / (2*pi)
```
Ideal for pick-and-place: zero velocity and acceleration at start/end.

## Code Structure

```
include/
  maxis_coord.h          — Core types, axis groups, HT matrices, DC sync
  maxis_kinematics.h     — FK/IK models, DH parameters, Jacobian
  maxis_trajectory.h     — S-curve, trapezoidal, quintic profiles
  maxis_interpolation.h  — Linear, circular, spline interpolation
  maxis_sync.h           — Electronic gearing and camming
  maxis_path_planning.h  — Look-ahead, corner blending, contour error

src/
  maxis_coord.c          — 417 lines: group mgmt, HT ops, DC sync
  maxis_kinematics.c     — 447 lines: FK/IK for 2-link, SCARA, Cartesian
  maxis_trajectory.c     — 586 lines: 7-segment S-curve, trapezoidal, quintic
  maxis_interpolation.c  — 384 lines: linear, circular, Catmull-Rom, B-spline
  maxis_sync.c           — 557 lines: gearing, 5 cam law implementations
  maxis_path_planning.c  — 472 lines: look-ahead, corner blend, contour error
  maxis_coord.lean       — 273 lines: formal definitions and theorems

tests/                  — 6 test files with assert-based validation (39 tests)
examples/               — 3 end-to-end runnable examples
docs/                   — knowledge-graph, coverage, gap, alignment, tree
```

## Nine-School Course Mapping

| School | Course | Topic |
|--------|--------|-------|
| MIT | 6.302 / 2.171 | MIMO control, digital motion |
| Stanford | ENGR205 | Coordinated process control |
| Berkeley | ME233 / EE C128 | Robot kinematics, mechatronics |
| CMU | 24-677 | CNC control, trajectory |
| Georgia Tech | ECE 6550 | Trajectory optimization |
| Purdue | ME 575 | Industrial gearing/camming |
| RWTH Aachen | ICS | PLCopen Part 4, VDI 2143 |
| Tsinghua | Motion Control | Multi-axis synchronization |

## Build & Test

```bash
make          # Build and run all tests
make test     # Run test suite
make examples # Build examples
make count    # Count lines in include/ + src/
make check    # Safety scan (no TODOs, no fillers)
make clean    # Remove build artifacts
```

## References

| Topic | Reference |
|-------|-----------|
| Robotics kinematics | Siciliano et al. (2009). Robotics: Modelling, Planning and Control |
| Trajectory planning | Biagiotti & Melchiorri (2008). Trajectory Planning for Automatic Machines |
| CNC interpolation | Erkorkmaz & Altintas (2001). High speed CNC system design |
| Cam design | VDI 2143: Motion Design for Cam Mechanisms |
| Coordinated motion | PLCopen Motion Control Part 4 (2011) |
| Distributed clocks | IEEE 1588-2008: Precision Time Protocol |
| G-code | ISO 6983-1:2009: NC machines program format |