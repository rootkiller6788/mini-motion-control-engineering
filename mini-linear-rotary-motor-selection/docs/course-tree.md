# Course Tree: Linear & Rotary Motor Selection

## Prerequisites

| Knowledge Point | Why Needed | Where Covered |
|-----------------|-----------|---------------|
| Newton's Laws (F=ma, T=Jα) | Core force/torque computation | motor_dynamics.c §L1 |
| Basic kinematics (v, a, s relations) | Motion profile generation | motion_profile.c §L3 |
| Energy conservation | Inertia reflection, Kt=Ke relation | motor_dynamics.c §L4 |
| Ohm's Law / Joule heating (P=I²R) | Thermal analysis for motor sizing | thermal_model.c §L4 |
| First-order ODE solutions | Thermal transient modeling | thermal_model.c §L5 |
| RMS (root mean square) definition | Duty cycle equivalent torque/force | motor_sizing.c §L5 |
| Basic electromagnetism (Lorentz force) | Motor force/torque generation principle | motor_types.h §L1 |
| Fourier heat conduction | Thermal equivalent circuit model | thermal_model.h §L4 |
| Euler column buckling | Ball screw buckling load limit | motor_selection.c §L8 |
| Bearing fatigue (ISO 281) | Gearbox life estimation | motor_selection.c §L8 |
| Gearing kinematics | Gearbox inertia/speed reflection | motor_dynamics.c §L3 |

## Module Internal Dependencies

```
motor_types.h (L1: Foundation types, enums, structs)
├── motion_profile.h (L3: Trapezoidal, S-curve, duty cycle)
│   └── motion_profile.c (Profile computation, RMS vel/accel)
├── thermal_model.h (L4: 2-node thermal circuit, copper loss, life)
│   └── thermal_model.c (Steady-state, transient, derating)
├── motor_sizing.h (L5: Inertia, force/torque, RMS, verification, ranking)
│   ├── motor_dynamics.c (Force/torque mechanics, inertia reflection)
│   └── motor_sizing.c (RMS computation, evaluation, ranking)
└── motor_selection.h (L6/L7: Catalog management, selection workflow)
    ├── motor_catalog.c (Catalog CRUD, industrial motor database)
    ├── motor_selection.c (Workflow: build duty → evaluate → rank → report)
    └── motor_selection.lean (Formal verification of core theorems)
```

## Learning Pathway

1. **Start with L1**: Read motor_types.h to understand motor parameters (electrical, mechanical, thermal)
2. **L4 Fundamentals**: Study motor_dynamics.c for force/torque equations, Kt=Ke relation, inertia reflection
3. **L3 Structures**: Learn motion profiles in motion_profile.c — trapezoidal, S-curve, duty cycle assembly
4. **L5 Algorithms**: Master motor_sizing.c for RMS torque, speed-torque envelope, motor ranking
5. **L2 Concepts**: Understand inertia matching, peak vs continuous rating, thermal derating principles
6. **L6 Practice**: Run examples (conveyor, ball screw, direct drive) — end-to-end selection workflows
7. **L7 Industry**: Explore real motor data in motor_catalog.c — Yaskawa, Siemens, Kollmorgen, Parker
8. **L8 Advanced**: Thermal life (Montsinger), ball screw critical speed & buckling, gearbox life (ISO 281), iron-core vs ironless comparison
9. **L9 Frontiers**: Review Lean formal proofs, Monte Carlo motor selection probability bound

## Cross-Reference Matrix

| File | L1 | L2 | L3 | L4 | L5 | L6 | L7 | L8 | L9 |
|------|----|----|----|----|----|----|----|----|-----|
| motor_types.h | ● | ○ | | | | | | | |
| motion_profile.h | | | ● | | ● | | | | |
| motor_sizing.h | | ● | | ● | ● | | | | |
| thermal_model.h | | | ● | ● | ● | | | | |
| motor_selection.h | ○ | ● | | | ● | ● | ● | ○ | |
| motion_profile.c | | | ● | | ● | | | | |
| motor_dynamics.c | ● | ● | ● | ● | | | | | |
| motor_sizing.c | | ● | | | ● | | | | |
| thermal_model.c | | | | ● | ● | | | | |
| motor_catalog.c | ● | ● | | | | | ● | | |
| motor_selection.c | | ● | | | | ● | ● | ● | |
| motor_selection.lean | ● | ○ | | ● | | | | | ● |

● = Primary, ○ = Secondary
