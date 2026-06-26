# Course Alignment — Mini Motion Coordinated Multi-Axis

## Nine-School Curriculum Mapping

| School | Course | Topic Mapping | Module Section |
|--------|--------|---------------|----------------|
| **MIT** | 6.302 Feedback Systems | Multi-input/multi-output control | Axis group coordination |
| **MIT** | 2.171 Digital Control | Sampling, discretization of continuous motions | Trajectory discretization |
| **Stanford** | ENGR205 Process Control | Coordinated batch control | Multi-axis path planning |
| **Berkeley** | ME233 Advanced Control | Robot manipulator dynamics | Kinematics (FK/IK) |
| **Berkeley** | EE C128 Mechatronics | Motion control architectures | Interpolation, camming |
| **CMU** | 24-677 Adv Ctrl Systems | CNC control, trajectory generation | S-curve, look-ahead |
| **Georgia Tech** | ECE 6550 Nonlinear Control | Trajectory optimization | Time-optimal profiles |
| **Purdue** | ME 575 Industrial Control | Electronic gearing/camming | Sync module |
| **RWTH Aachen** | Industrial Control Systems | PLCopen Part 4, VDI 2143 | Axis group, cam curves |
| **Tsinghua** | Motion Control | Multi-axis synchronization | Coordinated motion |
| **ISA/IEC** | IEC 61131-3, PLCopen | Motion control function blocks | State machine design |

## Textbook References
| Textbook | Author(s) | Module Coverage |
|----------|-----------|----------------|
| Robotics: Modelling, Planning and Control | Siciliano et al. (2009) | Kinematics (Ch. 2) |
| Trajectory Planning for Automatic Machines | Biagiotti & Melchiorri (2008) | Trajectory (Ch. 3) |
| The NURBS Book | Piegl & Tiller (1997) | Spline interpolation |
| Electric Motors and Drives | Hughes & Drury (2013) | Axis configuration |

## Key Papers
| Paper | Application |
|-------|------------|
| Erkorkmaz & Altintas (2001). High speed CNC system design. IJMTM. | Look-ahead, jerk-limited profiles |
| Tsao & Tomizuka (1988). Adaptive and Repetitive Digital Control for Noncircular Machining. | Multi-axis contouring |
| Koren (1980). Cross-Coupled Biaxial Computer Control. ASME. | Contour error, CCC |
| Lorenz & Schmidt (1989). Synchronized Motion Control. IEEE IAS. | Electronic gearing/camming |
| Hu et al. (2006). Real-time look-ahead. IJMTM. | Look-ahead velocity planning |