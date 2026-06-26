# Course Tree - mini-servo-drive-closed-loop-control

## Prerequisites
```
mini-servo-drive-closed-loop-control
|
+-- mini-pid-control-engineering (PID controllers, anti-windup)
|   +-- mini-pid-structure-p-i-pi-pd-pid (PI forms and tuning)
|   +-- mini-anti-windup-bumpless-transfer (anti-windup strategies)
|   +-- mini-sampling-rate-discretization (discrete implementations)
|
+-- mini-linear-rotary-motor-selection (motor types, Kt/Ke)
|
+-- mini-motion-bus-ethernet-sercos-ethercat (CiA 402, real-time comms)
|
+-- mini-motion-profile-trapezoidal-scurve (profile generation)
|
+-- mini-motion-safety-safe-torque-off-sto (STO/SS1/SS2/SOS)
```

## Dependency Chain
1. Motor fundamentals -> Servo motor electrical/mechanical parameters
2. PID control -> PI current/velocity/position controllers
3. Digital control -> Discrete implementation of PID, anti-windup
4. Power electronics -> SVPWM, dead-time compensation
5. FOC theory -> Clarke/Park transforms, dq current control
6. Motion profiles -> Trapezoidal and S-curve position profiles
7. Safety standards -> STO, SS1, SS2, SOS implementation
