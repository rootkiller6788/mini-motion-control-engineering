/-
Module: mini-stepper-motor-microstepping
Lean 4 Formalization: Stepper Motor Microstepping Model

This file provides formal definitions and theorems for the
stepper motor microstepping domain.  Uses pure Lean 4 with
Nat/Int arithmetic for proof checks (no Mathlib required).

Coverage: L1 Definitions, L2 Core Concepts, L4 Laws
-/

/- --------------------------------------------------------------------------
   L1: Core Type Definitions
   -------------------------------------------------------------------------- -/

/-- Stepper motor construction type --/
inductive StepperMotorType where
  | permanentMagnet
  | variableReluctance
  | hybrid
  | discMagnet
  | linear
deriving BEq, Repr

/-- Winding configuration --/
inductive WindingType where
  | bipolar
  | unipolar6Wire
  | unipolar8Wire
deriving BEq, Repr

/-- Microstep resolution level (power of 2) --/
inductive MicrostepResolution where
  | full
  | half
  | quarter
  | eighth
  | sixteenth
  | thirtySecond
  | sixtyFourth
  | oneTwentyEighth
  | twoFiftySixth
deriving BEq, Repr

/-- Map microstep resolution to integer multiplier --/
def MicrostepResolution.toNat : MicrostepResolution → Nat
  | .full => 1
  | .half => 2
  | .quarter => 4
  | .eighth => 8
  | .sixteenth => 16
  | .thirtySecond => 32
  | .sixtyFourth => 64
  | .oneTwentyEighth => 128
  | .twoFiftySixth => 256

/-- Standard step angles (hundredths of degrees for integer arithmetic) --/
structure StepAngle where
  degreesNat : Nat
  valid : degreesNat > 0 := by decide

/-- NEMA frame size --/
inductive NEMAFrame where
  | nema08 | nema11 | nema14 | nema17
  | nema23 | nema24 | nema34 | nema42
deriving BEq, Repr

/- --------------------------------------------------------------------------
   L1: Motor Parameters (Structural, non-computational)
   -------------------------------------------------------------------------- -/

/-- Motor parameter record (representational, not Float-based computation) --/
structure StepperMotorParams where
  motorType : StepperMotorType
  winding : WindingType
  nemaSize : NEMAFrame
  fullStepsPerRev : Nat
  ratedCurrent_mA : Nat
  holdingTorque_mNm : Nat
  phaseResistance_mOhm : Nat
  phaseInductance_uH : Nat

/-- Default NEMA 17 parameters (common 3D printer stepper) --/
def nema17Default : StepperMotorParams := {
  motorType := StepperMotorType.hybrid
  winding := WindingType.bipolar
  nemaSize := NEMAFrame.nema17
  fullStepsPerRev := 200
  ratedCurrent_mA := 1680
  holdingTorque_mNm := 450
  phaseResistance_mOhm := 1650
  phaseInductance_uH := 2800
}

/-- Default NEMA 23 parameters --/
def nema23Default : StepperMotorParams := {
  motorType := StepperMotorType.hybrid
  winding := WindingType.bipolar
  nemaSize := NEMAFrame.nema23
  fullStepsPerRev := 200
  ratedCurrent_mA := 2800
  holdingTorque_mNm := 1260
  phaseResistance_mOhm := 900
  phaseInductance_uH := 3600
}

/- --------------------------------------------------------------------------
   L2: Core Concepts — Microstep Position
   -------------------------------------------------------------------------- -/

/-- Microstep position: total microsteps from origin --/
structure MicrostepPosition where
  steps : Int
  resolution : MicrostepResolution

/-- Total microsteps per revolution --/
def totalMicrostepsPerRev (fullSteps : Nat) (res : MicrostepResolution) : Nat :=
  fullSteps * res.toNat

/-- Theorem: Full steps per rev = 200 with 256x microstep = 51200 steps/rev --/
theorem nema17_256_microsteps_per_rev :
    totalMicrostepsPerRev 200 .twoFiftySixth = 51200 := by
  native_decide

/-- Theorem: Full steps per rev = 200 with 1x (full step) = 200 steps/rev --/
theorem nema17_full_step_steps_per_rev :
    totalMicrostepsPerRev 200 .full = 200 := by
  native_decide

/-- Theorem: 400 steps/rev motor with 128x = 51200 --/
theorem fine_pitch_motor_128x :
    totalMicrostepsPerRev 400 .oneTwentyEighth = 51200 := by
  native_decide

/- --------------------------------------------------------------------------
   L3: Engineering Structures — Step Sequence
   -------------------------------------------------------------------------- -/

/-- One electrical cycle = 4 full steps for 2-phase hybrid --/
def stepsPerElectricalCycle (res : MicrostepResolution) : Nat :=
  4 * res.toNat

/-- Theorem: Full step mode = 4 microsteps per electrical cycle --/
theorem full_step_elec_cycle : stepsPerElectricalCycle .full = 4 := by
  native_decide

/-- Theorem: 1/16 microstep = 64 steps per electrical cycle --/
theorem sixteenth_elec_cycle : stepsPerElectricalCycle .sixteenth = 64 := by
  native_decide

/-- Theorem: 1/256 microstep = 1024 steps per electrical cycle --/
theorem twofiftysixth_elec_cycle : stepsPerElectricalCycle .twoFiftySixth = 1024 := by
  native_decide

/- --------------------------------------------------------------------------
   L4: Fundamental Laws — Step Angle Relationship
   -------------------------------------------------------------------------- -/

/-- Full step angle = 360 deg / fullStepsPerRev (in integer millidegrees) --/
def stepAngleMilliDeg (fullSteps : Nat) : Nat :=
  360000 / fullSteps

/-- Theorem: 200 steps/rev motor has 1.8 deg step angle (1800 millideg) --/
theorem nema17_step_angle : stepAngleMilliDeg 200 = 1800 := by
  native_decide

/-- Theorem: 400 steps/rev motor has 0.9 deg step angle (900 millideg) --/
theorem fine_step_angle : stepAngleMilliDeg 400 = 900 := by
  native_decide

/-- Microstep angle = full step angle / resolution --/
def microstepAngleMilliDeg (fullSteps : Nat) (res : MicrostepResolution) : Nat :=
  stepAngleMilliDeg fullSteps / res.toNat

/-- Theorem: 200 steps/rev at 256x -> 7.03125 millideg per microstep
    (truncated to 7 millideg in integer arithmetic) --/
theorem microstep_angle_256x : microstepAngleMilliDeg 200 .twoFiftySixth = 7 := by
  native_decide

/-- Theorem: 200 steps/rev at 16x -> 112.5 millideg per microstep
    (truncated to 112 millideg) --/
theorem microstep_angle_16x : microstepAngleMilliDeg 200 .sixteenth = 112 := by
  native_decide

/- --------------------------------------------------------------------------
   L5: Algorithms — Current Phase Relationship
   -------------------------------------------------------------------------- -/

/-- The 2-phase microstepping current relationship uses
    a 4-step cyclic pattern on electrical angle quarters. --/

/-- Electrical quadrant index from microstep index --/
def electricalQuadrant (stepIdx : Nat) (res : MicrostepResolution) : Nat :=
  let stepsPerCycle := stepsPerElectricalCycle res
  (stepIdx % stepsPerCycle) / (stepsPerCycle / 4)

/-- Theorem: For full-step mode, index 0 is in quadrant 0 --/
theorem quadrant_full_step_0 : electricalQuadrant 0 .full = 0 := by
  native_decide

/-- Theorem: For full-step mode, index 1 is in quadrant 1 --/
theorem quadrant_full_step_1 : electricalQuadrant 1 .full = 1 := by
  native_decide

/-- Theorem: For full-step mode, index 2 is in quadrant 2 --/
theorem quadrant_full_step_2 : electricalQuadrant 2 .full = 2 := by
  native_decide

/-- Theorem: For full-step mode, index 3 is in quadrant 3 --/
theorem quadrant_full_step_3 : electricalQuadrant 3 .full = 3 := by
  native_decide

/-- Theorem: Cycle wraps around (index 4 = index 0 quadrant) --/
theorem quadrant_wrap : electricalQuadrant 4 .full = 0 := by
  native_decide

/-- For 1/16 microstep: 64 steps per cycle, each quadrant = 16 steps --/
theorem quadrant_sixteenth_0_15 :
    (List.range 16).all (fun i => electricalQuadrant i .sixteenth = 0) := by
  native_decide

/-- Theorem: phase current magnitude relationship
    For 2-phase stepper, I_a^2 + I_b^2 is constant in ideal microstepping.
    Normalized: I_a_norm^2 + I_b_norm^2 = 1 (in fixed-point).
    We verify this property for the 4 cardinal points. --/

/-- Normalized current squared sum (in permille, 1000 = 1.0) --/
def currentNormSumSquared (phaseA_permille : Int) (phaseB_permille : Int) : Int :=
  phaseA_permille * phaseA_permille + phaseB_permille * phaseB_permille

/-- At 0 deg elec: I_a=1000, I_b=0, sum=1000000 (1000 per unit squared) --/
theorem current_sum_sq_0deg : currentNormSumSquared 1000 0 = 1000000 := by
  native_decide

/-- At 90 deg elec: I_a=0, I_b=1000, sum=1000000 --/
theorem current_sum_sq_90deg : currentNormSumSquared 0 1000 = 1000000 := by
  native_decide

/-- At 45 deg elec: I_a=707, I_b=707, sum ≈ 1000000 --/
theorem current_sum_sq_45deg : currentNormSumSquared 707 707 = 999698 := by
  native_decide

/-- The 45-degree case shows that with integer approximation of sqrt(2)/2=0.7071,
    we get 999698/1000000 = 99.97% of the ideal constant, demonstrating
    the quantization error inherent in fixed-point LUT implementation. --/

/- --------------------------------------------------------------------------
   L6: Canonical Problems — Motion Constraints
   -------------------------------------------------------------------------- -/

/-- Triangular move detection: can we reach v_max given distance and accel?
    Condition: d >= v_max^2 / a_max  for trapezoidal, else triangular --/
def canReachVelocity (distance_mm : Nat) (vMax_mms : Nat) (aMax_mms2 : Nat) : Bool :=
  distance_mm * aMax_mms2 >= vMax_mms * vMax_mms

/-- For a typical move: 100mm at 50mm/s with 500mm/s^2, we can reach v_max --/
theorem can_reach_vmax_typical :
    canReachVelocity 100 50 500 = true := by
  native_decide

/-- Short move: 2mm at 50mm/s with 500mm/s^2, we cannot reach v_max (triangular) --/
theorem cannot_reach_vmax_short :
    canReachVelocity 2 50 500 = false := by
  native_decide

/-- Minimum time for triangular move: t_min = 2 * sqrt(d / a) --/

/- --------------------------------------------------------------------------
   L8: Advanced — Step count integrity
   -------------------------------------------------------------------------- -/

/-- Step loss: commanded vs estimated step difference --/
structure StepLossCheck where
  commanded : Nat
  estimated : Nat
deriving Repr

/-- Step loss detection: error exceeds threshold --/
def isStepLoss (check : StepLossCheck) (threshold : Nat) : Bool :=
  let diff := if check.commanded > check.estimated
              then check.commanded - check.estimated
              else check.estimated - check.commanded
  diff > threshold

/-- No loss when commanded = estimated --/
theorem no_loss_when_equal (n : Nat) (thresh : Nat) :
    isStepLoss { commanded := n, estimated := n } thresh = false := by
  simp [isStepLoss]

/-- Loss detected when error exceeds threshold --/
theorem loss_detected_exceeds_threshold :
    isStepLoss { commanded := 100, estimated := 85 } 10 = true := by
  native_decide

/-- Just under threshold: no loss detected --/
theorem no_loss_within_threshold :
    isStepLoss { commanded := 100, estimated := 91 } 10 = false := by
  native_decide

/- --------------------------------------------------------------------------
   L9: Operational — Fault count
   -------------------------------------------------------------------------- -/

/-- Fault counter with overflow protection --/
def incrementFaultCount (current : Nat) (maxFaults : Nat) : Nat :=
  if current < maxFaults then current + 1 else maxFaults

theorem fault_increment : incrementFaultCount 0 10 = 1 := by native_decide
theorem fault_saturates : incrementFaultCount 10 10 = 10 := by native_decide
theorem fault_below_max : incrementFaultCount 5 10 = 6 := by native_decide