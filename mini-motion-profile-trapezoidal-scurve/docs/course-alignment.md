# Course Alignment — mini-motion-profile-trapezoidal-scurve

## Nine-School Curriculum Mapping

| School | Course | Relevant Topics | Implemented |
|--------|--------|----------------|-------------|
| **MIT** | 2.171 Digital Control | Trajectory generation, sampled-data motion planning | ✅ Generator, sample-time handling |
| **Stanford** | ENGR205 Process Control | Motion profile design, feed-forward control | ✅ Feed-forward in servo example |
| **Berkeley** | ME233 Advanced Control | Optimal trajectory, minimum-time control | ✅ Time-optimal trapezoidal |
| **Berkeley** | EE C128 Mechatronics | Motion control, trajectory planning | ✅ Multi-axis coordination |
| **CMU** | 24-677 Adv Ctrl Systems | Multi-axis coordinated motion | ✅ Time-aligned multi-axis |
| **Georgia Tech** | ECE 6550 Nonlinear Control | Jerk-limited planning, optimization | ✅ S-curve with jerk limits |
| **Purdue** | ME 575 Industrial Control | Motion profiles in manufacturing | ✅ CNC example |
| **RWTH Aachen** | Industrial Control Systems | PLCopen motion control, S-curve in drives | ✅ S-curve implementation |
| **Tsinghua** | 运动控制 (Motion Control) | 梯形/S形曲线, 多轴联动 | ✅ Full trapezoidal + S-curve |
| **ISA** | ISA-88 Batch Control | Motion phases in batch processes | ✅ Phase state machine |

## Key Textbook References

| Textbook | Author | Year | Relevant Chapters | Implemented |
|----------|--------|------|-------------------|-------------|
| Trajectory Planning for Automatic Machines | Biagiotti & Melchiorri | 2008 | Ch. 3 (Trapezoidal, S-Curve) | ✅ All profile types |
| Robotics: Modelling, Planning and Control | Siciliano et al. | 2009 | Ch. 4 (Trajectory Planning) | ✅ Multi-axis |
| Electric Motors and Drives | Hughes & Drury | 2013 | Ch. 10 (Motion Control) | ✅ Motor sizing (RMS velocity) |
| Theory and Design of CNC Systems | Suh et al. | 2008 | Ch. 3-4 (Interpolator) | ✅ CNC example |
| Introduction to Robotics | Craig | 2005 | Ch. 7 (Trajectory Generation) | ✅ Quintic/Septic |
| Modern Robotics | Lynch & Park | 2017 | Ch. 9 (Trajectory) | ✅ Point-to-point |
| Control System Design Guide | Ellis | 2004 | Ch. 7-9 (Servo Loops) | ✅ Servo example |
