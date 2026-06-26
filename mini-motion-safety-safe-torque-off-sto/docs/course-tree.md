# Course Tree — mini-motion-safety-safe-torque-off-sto

## Prerequisites
- mini-safety-instrumented-system (SIS architecture, IEC 61508)
- mini-servo-drive-closed-loop-control (servo fundamentals)
- mini-motion-profile-trapezoidal-scurve (motion basics)

## Dependencies
```
IEC 61508 Functional Safety
  +-> SIL Determination (LOPA, Risk Graph)
  |     +-> PFDavg/PFH Formulas
  |           +-> STO Architecture Design
  |                 +-> 1oo1, 1oo2, 2oo3 Analysis
  |
  +-> IEC 61800-5-2 Drive Safety
        +-> STO Definition
              +-> Dual-Channel Implementation
                    +-> Cross-Monitoring
                    +-> EDM (External Device Monitoring)
                    +-> Test Pulse Diagnostics
```

## Learning Path
1. Understand functional safety fundamentals (IEC 61508, ISO 13849-1)
2. Learn STO definition and requirements (IEC 61800-5-2 §5.2.2)
3. Study dual-channel architecture design (Category 3/4)
4. Master PFDavg/PFH calculations for STO
5. Implement cross-monitoring and diagnostics
6. Verify safety function compliance

## Cross-References
- mini-sis-architecture-1oo1-1oo2-2oo3: Voting architecture theory
- mini-iec61508-functional-safety: SIL determination
- mini-sil-level-determination-lopa: Risk assessment
