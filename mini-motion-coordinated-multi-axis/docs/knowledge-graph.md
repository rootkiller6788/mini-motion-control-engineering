# Knowledge Graph — Mini Motion Coordinated Multi-Axis

## L1 — Definitions (Complete)
| Entry | Type | Location |
|-------|------|----------|
| Coordinate systems (Cartesian, cylindrical, spherical, articulated, SCARA, delta, gantry) | `enum` | `include/maxis_coord.h` |
| Coordinate frames (joint, world, base, tool, workpiece, user) | `enum` | `include/maxis_coord.h` |
| Axis types (linear, rotary, spindle, virtual) | `enum` | `include/maxis_coord.h` |
| Axis configuration (limits, encoder, mechanics) | `struct` | `include/maxis_coord.h` |
| Axis state (position, velocity, torque, status) | `struct` | `include/maxis_coord.h` |
| Axis group (PLCopen Part 4) | `struct` | `include/maxis_coord.h` |
| Group states (idle, moving, stopping, error, standstill, homing) | `enum` | `include/maxis_coord.h` |
| Buffer modes (aborting, buffered, blending) | `enum` | `include/maxis_coord.h` |
| Motion command structure | `struct` | `include/maxis_coord.h` |
| Motion profile types (trapezoidal, S-curve, sin2, spline, quintic) | `enum` | `include/maxis_trajectory.h` |
| Interpolation types (linear, circular, helical, spline) | `enum` | `include/maxis_interpolation.h` |
| Kinematic model types (2-link, 3-link, SCARA, Cartesian, delta, 6DOF) | `enum` | `include/maxis_kinematics.h` |
| DH parameters (Denavit-Hartenberg) | `struct` | `include/maxis_kinematics.h` |
| Synchronization types (gearing, camming, flying shear, registration) | `enum` | `include/maxis_sync.h` |
| Cam curve types (poly3, poly5, modified sine, modified trapezoid, cycloidal) | `enum` | `include/maxis_sync.h` |
| Corner blend types (none, linear, circular, spline) | `enum` | `include/maxis_path_planning.h` |
| Lean definitions (AxisConfig, AxisState, CoordSystem, GroupState, HTMatrix) | `inductive`/`structure` | `src/maxis_coord.lean` |

## L2 — Core Concepts (Complete)
| Entry | Implementation | Location |
|-------|---------------|----------|
| Coordinated vs independent motion | Axis group state machine | `src/maxis_coord.c` |
| Forward kinematics | 2-link, SCARA, Cartesian FK | `src/maxis_kinematics.c` |
| Inverse kinematics | Closed-form IK (2-link, SCARA) | `src/maxis_kinematics.c` |
| Coordinate frame transforms | HT matrix operations | `src/maxis_coord.c` |
| Distributed clock sync | IEEE 1588 offset/delay computation | `src/maxis_coord.c` |
| Path planning (look-ahead) | Forward + backward velocity pass | `src/maxis_path_planning.c` |
| Corner blending | Blend geometry computation | `src/maxis_path_planning.c` |
| Contour error estimation | Linear and circular path error | `src/maxis_path_planning.c` |
| Electronic gearing | Rational gear ratio | `src/maxis_sync.c` |
| Electronic camming | Cam profile with polynomial/custom laws | `src/maxis_sync.c` |
| Path parameterization | Distance-to-lambda mapping | `src/maxis_trajectory.c` |

## L3 — Engineering Structures (Complete)
| Entry | Implementation | Location |
|-------|---------------|----------|
| S-curve 7-segment profile | VDI 2143 jerk-limited profile | `include/maxis_trajectory.h`, `src/maxis_trajectory.c` |
| Homogeneous transform matrix | 4x4 column-major HTM | `include/maxis_coord.h`, `src/maxis_coord.c` |
| DH parameter table | Multi-joint kinematic chain | `include/maxis_kinematics.h`, `src/maxis_kinematics.c` |
| Jacobian matrix (structured) | Geometric Jacobian for 2-link, SCARA | `include/maxis_kinematics.h`, `src/maxis_kinematics.c` |
| Trajectory buffer | Pre-computed path points queue | `include/maxis_coord.h` |
| Motion command queue | Ring buffer for coordinated moves | `include/maxis_coord.h` |
| Cam table data structure | Master-slave interpolation table | `include/maxis_sync.h`, `src/maxis_sync.c` |
| Look-ahead structure | Segment lengths, velocities, angles | `include/maxis_path_planning.h` |
| Profile segment types | Lean inductive type definition | `src/maxis_coord.lean` |

## L4 — Engineering Laws / Standards (Complete)
| Entry | Reference | Verification |
|-------|-----------|-------------|
| PLCopen Motion Control Part 4 | Axis group, buffer modes, states | Code structure follows PLCopen FB model |
| VDI 2143 Cam Motion Design | Modified sine, modified trapezoid cam laws | `src/maxis_sync.c` |
| IEEE 1588-2008 PTP | Distributed clock offset computation | `src/maxis_coord.c` with Lean theorem |
| ISO 6983 (G-code RS-274) | G01 linear, G02/G03 circular interpolation | `src/maxis_interpolation.c` |
| IEC 61131-3 | Motion control function block patterns | Axis group state machine design |
| Denavit-Hartenberg (1955) | Standard DH parameter convention | `src/maxis_kinematics.c` |
| Lean theorems | delay_nonnegative (IEEE 1588), scurve_segment_count_bound | `src/maxis_coord.lean` |

## L5 — Algorithms / Methods (Complete)
| Entry | Complexity | Location |
|-------|-----------|----------|
| 7-segment S-curve computation | O(1) | `src/maxis_trajectory.c: maxis_scurve_compute()` |
| S-curve evaluation (piecewise integration) | O(num_segments) | `src/maxis_trajectory.c: maxis_scurve_evaluate()` |
| Trapezoidal velocity profile | O(1) | `src/maxis_trajectory.c: maxis_trapezoidal_compute()` |
| Quintic polynomial trajectory | O(1) | `src/maxis_trajectory.c: maxis_quintic_compute()` |
| Circle center from 3 points | O(1) | `src/maxis_interpolation.c: maxis_circle_from_3points()` |
| 2D circular interpolation | O(1) | `src/maxis_interpolation.c: maxis_circular_interpolate_2d()` |
| 3D circular interpolation | O(1) | `src/maxis_interpolation.c: maxis_circular_interpolate_3d()` |
| Catmull-Rom spline interpolation | O(dim) | `src/maxis_interpolation.c: maxis_catmull_rom_interpolate()` |
| B-spline basis functions | O(1) | `src/maxis_interpolation.c: maxis_bspline_basis()` |
| Closed-form 2-link IK (cosine law) | O(1) | `src/maxis_kinematics.c: maxis_arm_2link_ik()` |
| SCARA IK (decoupled) | O(1) | `src/maxis_kinematics.c: maxis_arm_scara_ik()` |
| DH forward kinematics | O(n) | `src/maxis_kinematics.c: maxis_dh_forward_kinematics()` |
| Look-ahead velocity planning | O(n*m) | `src/maxis_path_planning.c: maxis_lookahead_compute()` |
| Corner blend geometry | O(dim) | `src/maxis_path_planning.c: maxis_corner_blend_compute()` |
| Cam curve interpolation (5 types) | O(log n) | `src/maxis_sync.c: maxis_cam_evaluate()` |
| Homogeneous transform inversion | O(1) | `src/maxis_coord.c: maxis_ht_invert()` |

## L6 — Canonical Problems (Complete)
| Problem | Example | Location |
|---------|---------|----------|
| XY table circle contouring | Circular interpolation with S-curve profile | `examples/example_xy_table_circle.c` |
| SCARA pick-and-place | Multi-waypoint IK/FK with cycle time estimation | `examples/example_scara_pick_place.c` |
| CNC contouring with look-ahead | Square path with corner blending and velocity optimization | `examples/example_cnc_contouring.c` |

## L7 — Industrial Applications (Partial)
| Application | Reference |
|-------------|-----------|
| Siemens SINUMERIK / SIMOTION | Multi-axis CNC control, coordinate transforms |
| Beckhoff TwinCAT NC PTP / NCI | PLCopen coordinated motion function blocks |
| Rockwell Kinetix / ControlLogix | Electronic gearing and camming |
| Delta Tau PMAC | Advanced multi-axis interpolation |
| Fanuc / KUKA / ABB robotics | Forward/inverse kinematics for 6-DOF |

## L8 — Advanced Topics (Partial)
| Topic | Status |
|-------|--------|
| Jerk-limited time-optimal planning | Implemented: 7-segment S-curve |
| Cross-coupling control (CCC) | Documented in course-alignment |
| Iterative learning control for contouring | Documented |
| Real-time EtherCAT distributed clocks | Implemented: IEEE 1588 DC |
| Friction compensation in multi-axis | Axis config includes Coulomb + viscous friction models |

## L9 — Research Frontiers (Partial)
| Topic | Discussion |
|-------|-----------|
| AI-based trajectory optimization | docs/knowledge-graph.md |
| Digital twin for multi-axis systems | docs/knowledge-graph.md |
| 5G ultra-low latency coordinated control | docs/knowledge-graph.md |
| Autonomous zero-teach path planning | docs/knowledge-graph.md |