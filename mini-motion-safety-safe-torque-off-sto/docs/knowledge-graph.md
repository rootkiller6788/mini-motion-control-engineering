# Knowledge Graph — mini-motion-safety-safe-torque-off-sto

## L1: Definitions (Complete)
- Safe Torque Off (STO) per IEC 61800-5-2 §5.2.2
- Safety Integrity Level (SIL 1-4) per IEC 61508-1
- Performance Level (PL a-e) per ISO 13849-1
- Hardware Fault Tolerance (HFT)
- Diagnostic Coverage (DC)
- Safe Failure Fraction (SFF)
- Proof Test Interval (T1)
- Mean Time To Dangerous Failure (MTTFd)
- Common Cause Failure (CCF) Beta Factor
- B10d for electromechanical components
- De-energize-to-safe principle
- Safe Stop modes: STO, SS1, SS2, SOS, SBC
- Demand modes: low, high, continuous
- Architecture categories: B, 1, 2, 3, 4

## L2: Core Concepts (Complete)
- Dual-channel STO architecture (1oo1, 1oo2, 2oo2)
- Cross-monitoring between channels
- Restart prevention after STO activation
- STO state machine (8 states)
- Channel state tracking
- Test pulse diagnostics
- External Device Monitoring (EDM)
- Safety function specification
- Fault reaction function
- Spurious trip rate trade-off

## L3: Engineering Structures (Complete)
- C struct representations for STO parameters
- Dual-channel state management
- Diagnostic log with circular buffer
- EDM system state machine
- Timing budget computation
- Voting architecture enumeration
- Safety verification data structures
- Lifecycle cost model

## L4: Engineering Laws (Complete)
- IEC 61508-6 PFDavg formulas (1oo1, 1oo2, 2oo3, 2oo2, 2oo4)
- IEC 61508-2 SIL/HFT/SFF architectural constraints
- ISO 13849-1 PL/MTTFd/DC/Category requirements
- IEC 61508-7 diagnostic technique effectiveness
- STO response time per IEC 61800-5-2
- PFH formulas for high-demand/continuous mode
- IEC 61508-6 Annex D CCF checklist method
- ISO 13855 safety distance calculation

## L5: Algorithms/Methods (Complete)
- Generalized MooN PFDavg (binomial model)
- PFDavg with imperfect proof test coverage
- Time-varying PFDavg (Markov model, Euler integration)
- Monte Carlo simulation for PFDavg uncertainty
- Optimal proof test interval (golden-section search)
- Bayesian reliability update (Gamma-Poisson)
- SIL confidence analysis (lognormal CDF)
- FMECA (Failure Mode Effects Criticality Analysis)
- RBD (Reliability Block Diagram) analysis
- Worst-case timing analysis with aging factors
- Diagnostic schedule optimization
- Fault prediction via trend analysis
- Architecture comparison (1oo1 vs 1oo2)
- PFH breakdown by subsystem

## L6: Canonical Problems (Complete)
1. STO Basic Implementation and PFDavg Verification
2. Dual-Channel Architecture with Cross-Monitoring
3. Complete STO Safety Function Verification (IEC 61800-5-2)

## L7: Industrial Applications (Partial - 2)
- Siemens SINAMICS S120 STO via F-DI (SIL 3 / PL e)
- Rockwell Kinetix 5700 STO with GuardLogix (SIL 3 / PL e)

## L8: Advanced Topics (Partial - 7/8)
- Markov chain model for time-varying PFDavg
- Monte Carlo uncertainty quantification
- Bayesian reliability updating
- SIL confidence analysis
- Lifecycle cost optimization
- Pareto-optimal architecture comparison
- Design checklist verification

## L9: Research Frontiers (Partial - documented)
- IT/OT convergence for safety functions
- Industrial 5G for safety-rated communication
- Autonomous safety function optimization
- Zero-trust safety architecture
