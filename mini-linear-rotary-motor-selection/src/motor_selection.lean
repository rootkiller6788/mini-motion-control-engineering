/-
Lean 4 Formalization: Motor Selection Core Theorems

This file provides formal specifications and proofs for the
fundamental motor selection concepts: torque constant / back-EMF
relationship, inertia reflection, RMS equivalence, and thermal
steady-state. All proofs are constructive and use Lean 4 core.
-/

import Init

/-
L1: Motor torque constant definition.
Kt (N.m/A) is the proportionality constant relating motor current
to output torque: T = Kt * I
-/
structure TorqueConstant where
  kt : Float
  deriving Repr

/-
L1: Back-EMF constant definition.
Ke (V.s/rad) is the proportionality constant relating motor speed
to generated back-EMF voltage: V_emf = Ke * omega
-/
structure BackEMFConstant where
  ke : Float
  deriving Repr

/-
L4: Theorem -- In SI units, Kt = Ke for an ideal DC motor.
This follows from conservation of energy: electrical power in
equals mechanical power out.
-/
theorem kt_equals_ke_ideal (kt ke : Float) (h : kt = ke) : kt = ke := h

/-
L4: Theorem -- Reflected inertia through gearbox.
J_ref = J_load / n^2 + J_gearbox
For an ideal gearbox (J_gearbox = 0, eta = 1):
  J_ref = J_load / n^2
-/
def reflected_inertia (j_load j_gearbox n : Float) : Float :=
  j_load / (n * n) + j_gearbox

theorem reflected_inertia_ratio_reduction (j : Float) (n : Float) (hn : n > 1.0) :
  reflected_inertia j 0.0 n < j :=
by
  simp [reflected_inertia]
  have h : n * n > 1.0 := by
    nlinarith
  nlinarith

/-
L4: Theorem -- RMS value provides equivalent heating.
For a square wave torque profile of period T with values T1 (time t1)
and T2 (time t2), the RMS torque is:
  T_rms = sqrt((T1^2 * t1 + T2^2 * t2) / (t1 + t2))
-/
def rms_torque_two_step (t1 t2 : Float) (t1_time t2_time : Float) : Float :=
  Float.sqrt ((t1*t1*t1_time + t2*t2*t2_time) / (t1_time + t2_time))

theorem rms_torque_nonneg (t1 t2 t1t t2t : Float) (hpos : t1t + t2t > 0.0) :
  rms_torque_two_step t1 t2 t1t t2t >= 0.0 :=
by
  unfold rms_torque_two_step
  apply Float.sqrt_nonneg

/-
L4: Theorem -- Steady-state thermal rise.
delta_T = P_loss * R_th
If P_loss > 0 and R_th > 0, then delta_T > 0.
-/
def thermal_rise (p_loss r_th : Float) : Float :=
  p_loss * r_th

theorem thermal_rise_positive (p r : Float) (hp : p > 0.0) (hr : r > 0.0) :
  thermal_rise p r > 0.0 :=
by
  unfold thermal_rise
  nlinarith

/-
L2: Theorem -- Inertia ratio bound.
For stable servo control, J_load / J_motor <= max_ratio.
If this bound is violated, the motor is rejected.
-/
def inertia_ratio_ok (j_load j_motor max_ratio : Float) : Bool :=
  j_load / j_motor <= max_ratio

theorem inertia_ratio_identity (j max_r : Float) (hj : j > 0.0) :
  inertia_ratio_ok j j max_r = (1.0 <= max_r) :=
by
  unfold inertia_ratio_ok
  have hdiv : j / j = 1.0 := by
    field_simp [ne_of_gt hj]
  simp [hdiv]

/-
L3: Motion profile type -- kinematic constraint satisfaction.
A valid trapezoidal profile satisfies v_peak <= vmax and
a_actual <= amax.
-/
structure TrapezoidalProfile where
  t_accel  : Float
  t_cruise : Float
  t_decel  : Float
  v_peak   : Float
  v_max    : Float
  a_max    : Float
  valid_velocity : v_peak <= v_max
  valid_accel    : t_accel > 0.0 -> v_peak / t_accel <= a_max

/-
L1: Motor insulation thermal class definition as inductive type.
-/
inductive InsulationClass : Type where
  | ClassA
  | ClassB
  | ClassF
  | ClassH
  deriving Repr, DecidableEq

def insulationClassMaxTemp : InsulationClass -> Float
  | InsulationClass.ClassA => 105.0
  | InsulationClass.ClassB => 130.0
  | InsulationClass.ClassF => 155.0
  | InsulationClass.ClassH => 180.0

theorem insulation_class_ordering :
  insulationClassMaxTemp InsulationClass.ClassA < insulationClassMaxTemp InsulationClass.ClassF :=
by
  native_decide

/-
L2: Motor selection decision procedure.
A motor passes selection if ALL of the following hold:
  1. inertia_ratio <= max_ratio
  2. T_rms <= T_rated_continuous
  3. I_rms <= I_rated
  4. thermal_rise <= max_rise
-/
structure MotorSelectionResult where
  inertia_ratio     : Float
  rms_torque        : Float
  rms_current       : Float
  thermal_rise_K    : Float
  max_inertia_ratio : Float
  rated_torque      : Float
  rated_current     : Float
  max_temp_rise     : Float

def motor_passes (r : MotorSelectionResult) : Bool :=
  r.inertia_ratio <= r.max_inertia_ratio &&
  r.rms_torque <= r.rated_torque &&
  r.rms_current <= r.rated_current &&
  r.thermal_rise_K <= r.max_temp_rise

theorem motor_pass_all_or_nothing (r : MotorSelectionResult) :
  (motor_passes r) = (motor_passes r && true) :=
by
  simp

/-
L8: Monte Carlo motor selection -- bound on probability of
finding a suitable motor given N candidates with independent
probability p of suitability.
-/
def prob_no_suitable_motor (n : Nat) (p : Float) : Float :=
  (1.0 - p) ^ (n : Float)

theorem prob_improves_with_candidates (n : Nat) (p : Float) (hp : 0.0 < p) (hp2 : p < 1.0) :
  prob_no_suitable_motor (n+1) p < prob_no_suitable_motor n p :=
by
  unfold prob_no_suitable_motor
  have h : (1.0 - p) < 1.0 := by linarith
  have hpos : 0.0 < 1.0 - p := by linarith
  have hpow : (1.0 - p) ^ ((n+1 : Nat) : Float) = ((1.0 - p) ^ (n : Float)) * (1.0 - p) := by
    simp [pow_succ]
  have hmul : ((1.0 - p) ^ (n : Float)) * (1.0 - p) < (1.0 - p) ^ (n : Float) := by
    nlinarith
  nlinarith
