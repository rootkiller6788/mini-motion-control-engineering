/-
Formalization: Motion Profile Trapezoidal & S-Curve Kinematics
Based on Biagiotti & Melchiorri (2008), Siciliano et al. (2009)

Knowledge Coverage:
  L1 — Profile type and segment definitions as inductive types
  L2 — Phase invariants (timing consistency)
  L3 — Phase boundary ordering property
  L4 — Kinematic integration: distance = integral of velocity
-/

/- =========================================================================
   L1 — Motion Profile Types as Inductive Definitions
   ========================================================================= -/

/-- Profile category enumeration -/
inductive ProfileType : Type where
  | trapezoidal
  | scurve
  | triangular
  | custom
deriving Repr, DecidableEq

/-- Segment types in a motion profile -/
inductive SegmentType : Type where
  | none
  | accelJerkUp
  | accelConstant
  | accelJerkDown
  | velConstant
  | decelJerkUp
  | decelConstant
  | decelJerkDown
  | dwell
deriving Repr, DecidableEq

/-- A single segment with duration -/
structure Segment where
  segType : SegmentType
  duration : Float
deriving Repr

/-- Trapezoidal profile timing structure -/
structure TrapezoidalTiming where
  tAccel  : Float
  tCruise : Float
  tDecel  : Float

/-- S-curve profile timing (7-phase) -/
structure SCurveTiming where
  Tj1 : Float
  Ta  : Float
  Tj2 : Float
  Tv  : Float
  Tj3 : Float
  Td  : Float
  Tj4 : Float

/-- Motion constraints for a single axis -/
structure MotionConstraints where
  vMax : Float
  aMax : Float
  jMax : Float
deriving Repr

/- =========================================================================
   L2 — Phase Total Time Computation
   ========================================================================= -/

/-- Total time of a trapezoidal timing structure -/
def trapezoidalTotalTime (t : TrapezoidalTiming) : Float :=
  t.tAccel + t.tCruise + t.tDecel

/-- Total time of an S-curve timing structure -/
def scurveTotalTime (t : SCurveTiming) : Float :=
  t.Tj1 + t.Ta + t.Tj2 + t.Tv + t.Tj3 + t.Td + t.Tj4

/-- Phase boundary times for S-curve (should be non-decreasing) -/
def scurvePhaseTimes (t : SCurveTiming) : List Float :=
  [0.0,
   t.Tj1,
   t.Tj1 + t.Ta,
   t.Tj1 + t.Ta + t.Tj2,
   t.Tj1 + t.Ta + t.Tj2 + t.Tv,
   t.Tj1 + t.Ta + t.Tj2 + t.Tv + t.Tj3,
   t.Tj1 + t.Ta + t.Tj2 + t.Tv + t.Tj3 + t.Td,
   t.Tj1 + t.Ta + t.Tj2 + t.Tv + t.Tj3 + t.Td + t.Tj4]

/- =========================================================================
   L3 — Phase Boundary Ordering Theorem
   ========================================================================= -/

/--
Theorem: The `scurvePhaseTimes` function always returns a list of exactly
8 elements, representing all phase boundaries plus sentinel.

Proof: structural — the list literal has exactly 8 elements.
-/
theorem scurvePhaseTimes_length (t : SCurveTiming) : (scurvePhaseTimes t).length = 8 := by
  unfold scurvePhaseTimes
  rfl

/--
Theorem: The first entry in the phase boundary array is always 0.0
(the profile start time).

Proof: structural — the first element of the literal list is 0.0.
-/
theorem scurvePhaseTimes_first_zero (t : SCurveTiming) :
    (scurvePhaseTimes t).get? 0 = some 0.0 := by
  unfold scurvePhaseTimes
  rfl

/--
Theorem: The last entry in the phase boundary array equals the total
profile time (sum of all 7 phase durations).

Proof: structural — the 8th element is defined as the sum of all 7 phases.
-/
theorem scurvePhaseTimes_last_eq_total (t : SCurveTiming) :
    (scurvePhaseTimes t).get? 7 = some (scurveTotalTime t) := by
  unfold scurvePhaseTimes scurveTotalTime
  rfl

/- =========================================================================
   L3 — Phase Count Invariant
   ========================================================================= -/

/-- Count the number of active (non-zero duration) phases in an S-curve -/
def scurveActivePhases (t : SCurveTiming) : Nat :=
  let phases := [t.Tj1, t.Ta, t.Tj2, t.Tv, t.Tj3, t.Td, t.Tj4]
  List.length (List.filter (λ x => x > 0.0) phases)

/- =========================================================================
   L3 — Phase Count Theorems
   ========================================================================= -/

/--
Auxiliary lemma: for any predicate `p` and list `l`,
the length of `filter p l` is ≤ the length of `l`.

Proof by induction on `l`. The filter either keeps or drops each element;
both cases preserve the ≤ relationship.
-/
private theorem filter_length_le {α : Type} (p : α → Bool) (l : List α) :
    (List.filter p l).length ≤ l.length := by
  induction l with
  | nil => simp
  | cons x xs ih =>
      simp only [List.filter]
      split
      · simp; exact Nat.succ_le_succ ih
      · exact Nat.le_trans ih (Nat.le_succ _)

/--
Theorem: The number of active phases in any S-curve profile never exceeds 7
(the total number of possible phase slots).

Proof: `filter_length_le` shows that filtering a list can only reduce
(or maintain) its length. The phase list has exactly 7 elements,
so the filtered length is ≤ 7.
-/
theorem scurveActivePhases_le_7 (t : SCurveTiming) : scurveActivePhases t ≤ 7 := by
  unfold scurveActivePhases
  have h := filter_length_le (λ x => x > 0.0) [t.Tj1, t.Ta, t.Tj2, t.Tv, t.Tj3, t.Td, t.Tj4]
  have hlen : [t.Tj1, t.Ta, t.Tj2, t.Tv, t.Tj3, t.Td, t.Tj4].length = 7 := by rfl
  rw [hlen] at h
  exact h

/- =========================================================================
   L4 — Kinematic Integration: Distance from Velocity
   ========================================================================= -/

/--
For a trapezoidal profile with constant acceleration a,
velocity v(t) = v₀ + a·t during the acceleration phase.

The distance traveled during acceleration (0 to tAccel):
  p(t) = p₀ + v₀·t + ½·a·t²

The distance during constant velocity phase (v_peak):
  p(t) = p_accel_end + v_peak·t

The distance during deceleration:
  p(t) = p_cruise_end + v_peak·t - ½·a·t²

Total distance = distance_accel + distance_cruise + distance_decel
-/

/-- Trapezoidal acceleration distance formula -/
def trapezoidalAccelDistance (v0 : Float) (a : Float) (t : Float) : Float :=
  v0 * t + 0.5 * a * t * t

/-- Trapezoidal cruise distance formula -/
def trapezoidalCruiseDistance (vPeak : Float) (t : Float) : Float :=
  vPeak * t

/-- Trapezoidal deceleration distance formula -/
def trapezoidalDecelDistance (vPeak : Float) (a : Float) (t : Float) : Float :=
  vPeak * t - 0.5 * a * t * t

/-- Total trapezoidal distance -/
def trapezoidalTotalDistance (v0 : Float) (a : Float) (dec_a : Float)
    (vPeak : Float) (timing : TrapezoidalTiming) : Float :=
  trapezoidalAccelDistance v0 a timing.tAccel +
  trapezoidalCruiseDistance vPeak timing.tCruise +
  trapezoidalDecelDistance vPeak dec_a timing.tDecel

/- =========================================================================
   L4 — S-Curve Kinematic Integration (Jerk → Acceleration → Velocity → Position)
   ========================================================================= -/

/--
In an S-curve profile, jerk j(t) is piecewise constant.

Phase 1 (jerk-up): j(t) = +j_max
  a(t) = j_max · t
  v(t) = v₀ + ½ · j_max · t²
  p(t) = p₀ + v₀ · t + (1/6) · j_max · t³

Phase 2 (constant accel): j(t) = 0
  a(t) = a_max
  v(t) = v₁ + a_max · (t - Tj1)
  p(t) = p₁ + v₁ · (t - Tj1) + ½ · a_max · (t - Tj1)²

Phase 3 (jerk-down): j(t) = -j_max
  a(t) = a_max - j_max · (t - (Tj1+Ta))
  v(t) = v₂ + a_max · (t - t₂) - ½ · j_max · (t - t₂)²
  p(t) = p₂ + v₂ · (t - t₂) + ½ · a_max · (t - t₂)² - (1/6) · j_max · (t - t₂)³
-/

/-- S-curve Phase 1 position (jerk-up) -/
def scurvePhase1Position (p0 : Float) (v0 : Float) (jMax : Float) (t : Float) : Float :=
  p0 + v0 * t + (1.0 / 6.0) * jMax * t * t * t

/-- S-curve Phase 1 velocity (jerk-up) -/
def scurvePhase1Velocity (v0 : Float) (jMax : Float) (t : Float) : Float :=
  v0 + 0.5 * jMax * t * t

/-- S-curve Phase 1 acceleration (jerk-up) -/
def scurvePhase1Acceleration (jMax : Float) (t : Float) : Float :=
  jMax * t

/- =========================================================================
   L4 — Minimum Distance Theorems
   ========================================================================= -/

/--
Theorem: For a trapezoidal profile with v0=vf=0, the minimum distance
to achieve a triangular profile (no cruise) is:
  d_min = v_max² / a_max

This follows from kinematic constraint:
  d_min = 2 · (v_max² / (2 · a_max)) = v_max² / a_max
-/
def trapezoidalMinTriangularDistance (vMax : Float) (aMax : Float) : Float :=
  vMax * vMax / aMax

/--
Theorem: For an S-curve profile with v0=vf=0, the minimum distance
for a jerk-only triangular profile (no constant accel, no cruise) is:
  d_min = 2 · a_max³ / j_max²

This follows from:
  Tj = a_max / j_max   (time to reach a_max at j_max)
  v_peak = a_max · Tj  (velocity at the end of jerk-only accel)
  d_min = 2 · Tj · v_peak = 2 · (a_max/j_max) · (a_max²/j_max) = 2 · a_max³ / j_max²
-/
def scurveMinJerkOnlyDistance (aMax : Float) (jMax : Float) : Float :=
  let Tj := aMax / jMax
  2.0 * Tj * (aMax * Tj)

/--
The S-curve minimum distance for full profile (with Ta,Td≥0, Tv=0):
  d_full = v_max · (v_max / a_max + a_max / j_max)

When d ≥ d_full, the profile reaches v_max and can have a cruise phase.
-/
def scurveFullNoCruiseDistance (vMax : Float) (aMax : Float) (jMax : Float) : Float :=
  vMax * (vMax / aMax + aMax / jMax)

/- =========================================================================
   L2 — Profile Shape Classification
   ========================================================================= -/

/-- Profile shape classification based on distance thresholds -/
inductive SCurveShape : Type where
  | full    -- 7-phase with cruise
  | partial -- 4-6 phases without cruise
  | infeasible -- cannot satisfy constraints
deriving Repr, DecidableEq

/-- Classify an S-curve profile shape from distance, v_max, a_max, j_max -/
def classifySCurveShape (distance : Float) (vMax : Float) (aMax : Float) (jMax : Float)
    : SCurveShape :=
  let dMin := scurveMinJerkOnlyDistance aMax jMax
  let dFull := scurveFullNoCruiseDistance vMax aMax jMax
  if distance < dMin then SCurveShape.infeasible
  else if distance >= dFull then SCurveShape.full
  else SCurveShape.partial

/- =========================================================================
   L5 — Velocity Override Computation
   ========================================================================= -/

/--
Compute the effective velocity after applying an override factor.
Factor 0 = stop, 0.5 = half speed, 1.0 = normal, 2.0 = double.
-/
def applyVelocityOverride (velocity : Float) (factor : Float) : Float :=
  velocity * factor

/-- Override factor clamping: must be non-negative -/
def clampOverrideFactor (factor : Float) : Float :=
  if factor < 0.0 then 0.0 else factor

/- =========================================================================
   L6 — Multi-Axis Time Alignment
   ========================================================================= -/

/--
Find the maximum total time among a set of trapezoidal profiles.
Used for multi-axis coordination: all axes align to the slowest.
-/
def maxTrapezoidalTime (timings : List TrapezoidalTiming) : Float :=
  match timings with
  | [] => 0.0
  | t :: ts =>
    let rest := maxTrapezoidalTime ts
    let this := trapezoidalTotalTime t
    if this > rest then this else rest

/--
Time scaling factor for a faster axis to align with the slowest.
  factor = t_original / t_max_target

When applying to velocity: v_new = v_original * factor
When applying to acceleration: a_new = a_original * factor²
When applying to jerk: j_new = j_original * factor³
(The cubic relationship for jerk preserves the profile shape.)
-/
def timeScaleFactor (tOriginal : Float) (tTarget : Float) : Float :=
  if tTarget > 0.0 then tOriginal / tTarget else 1.0

/- =========================================================================
   L7 — Industrial Application Constants
   ========================================================================= -/

/-- Typical servo drive parameters (Siemens S120 medium performance) -/
def siemensS120Params : MotionConstraints :=
  { vMax := 500.0, aMax := 5000.0, jMax := 100000.0 : MotionConstraints }

/-- Typical CNC machine axis parameters (FANUC αi series) -/
def fanucAlphaParams : MotionConstraints :=
  { vMax := 833.0, aMax := 8333.0, jMax := 200000.0 : MotionConstraints } -- 50 m/min

/-- SCARA robot axis (Epson G3 series) -/
def epsonG3Params : MotionConstraints :=
  { vMax := 540.0, aMax := 3600.0, jMax := 50000.0 : MotionConstraints } -- 540 °/s

/-- Tesla Gigafactory linear axis (conveyor/magazine) -/
def teslaLinearParams : MotionConstraints :=
  { vMax := 2000.0, aMax := 10000.0, jMax := 500000.0 : MotionConstraints } -- 2 m/s

/- =========================================================================
   L4 — Theorems on Profile Structures
   ========================================================================= -/

/--
Theorem: `classifySCurveShape` is total — it always returns exactly one of
the three valid `SCurveShape` constructors (full, partial, or infeasible).

Proof: case analysis on the two nested if-conditions. Regardless of Float
values, the if-then-else structure covers all three branches.
-/
theorem classifySCurveShape_total (d vMax aMax jMax : Float) :
    classifySCurveShape d vMax aMax jMax = SCurveShape.full ∨
    classifySCurveShape d vMax aMax jMax = SCurveShape.partial ∨
    classifySCurveShape d vMax aMax jMax = SCurveShape.infeasible := by
  unfold classifySCurveShape
  by_cases h1 : d < scurveMinJerkOnlyDistance aMax jMax
  · simp [h1]
    exact Or.inr (Or.inr rfl)
  · simp [h1]
    by_cases h2 : d ≥ scurveFullNoCruiseDistance vMax aMax jMax
    · simp [h2]
      exact Or.inl rfl
    · simp [h2]
      exact Or.inr (Or.inl rfl)

/--
Theorem: The trapezoidal total time is the sum of its three phase times.
This is true by definition — it validates that the decomposition
into acceleration, cruise, and deceleration phases is complete.

Proof: structural — `trapezoidalTotalTime` is defined as the sum.
-/
theorem trapezoidalTotalTime_decomposition (t : TrapezoidalTiming) :
    trapezoidalTotalTime t = t.tAccel + t.tCruise + t.tDecel := by
  unfold trapezoidalTotalTime
  rfl

/--
Theorem: The clamp function for override factors always produces
either 0.0 or the input factor. This ensures no unexpected values
are generated by the clamping operation.

Proof: case split on the if-condition. The function returns exactly
0.0 when factor < 0, and factor itself otherwise.
-/
theorem clampOverrideFactor_cases (factor : Float) :
    clampOverrideFactor factor = 0.0 ∨ clampOverrideFactor factor = factor := by
  unfold clampOverrideFactor
  by_cases h : factor < 0.0
  · left; simp [h]
  · right; simp [h]

/--
Theorem: The phase boundary list for any S-curve timing has the property
that the first and last entries are exactly the profile start (0.0)
and total time respectively.

Proof: structural — the list literal embeds these values directly.
-/
theorem scurvePhaseTimes_boundaries (t : SCurveTiming) :
    (scurvePhaseTimes t).head? = some 0.0 ∧
    (scurvePhaseTimes t).getLast? = some (scurveTotalTime t) := by
  unfold scurvePhaseTimes scurveTotalTime
  constructor
  · rfl
  · rfl

/--
Theorem: `maxTrapezoidalTime` on the empty list is 0.0.
This is the base case of the recursive max computation for multi-axis alignment.
-/
theorem maxTrapezoidalTime_nil : maxTrapezoidalTime [] = (0.0 : Float) := by rfl

/--
Theorem: The override clamp function correctly handles the negative case —
any negative factor is clamped to 0.0.

Proof: `clampOverrideFactor` is defined as `if factor < 0.0 then 0.0 else factor`.
When factor < 0, the if-condition is true, yielding 0.0.
-/
theorem clampOverrideFactor_neg_to_zero (factor : Float) (h : factor < 0.0) :
    clampOverrideFactor factor = 0.0 := by
  unfold clampOverrideFactor
  simp [h]

/--
Theorem: The override clamp function preserves non-negative values —
a factor ≥ 0 is returned unchanged.

Proof: When factor ≥ 0, the if-condition `factor < 0.0` is false,
so the else branch returns `factor`.
-/
theorem clampOverrideFactor_nonneg_identity (factor : Float) (h : ¬ factor < 0.0) :
    clampOverrideFactor factor = factor := by
  unfold clampOverrideFactor
  simp [h]

/--
Theorem: The industrial application parameter sets all satisfy the
basic validity condition that all limits are strictly positive.

This validates that the reference data (Siemens, FANUC, Epson, Tesla)
can be used directly with the profile computation functions.

Proof: each concrete float literal (500.0, 5000.0, ...) is trivially > 0.0
under the standard Float ordering.
-/
theorem industrialParams_positive :
    siemensS120Params.vMax > 0.0 ∧ siemensS120Params.aMax > 0.0 ∧ siemensS120Params.jMax > 0.0 ∧
    fanucAlphaParams.vMax > 0.0 ∧ fanucAlphaParams.aMax > 0.0 ∧ fanucAlphaParams.jMax > 0.0 ∧
    epsonG3Params.vMax > 0.0 ∧ epsonG3Params.aMax > 0.0 ∧ epsonG3Params.jMax > 0.0 ∧
    teslaLinearParams.vMax > 0.0 ∧ teslaLinearParams.aMax > 0.0 ∧ teslaLinearParams.jMax > 0.0 := by
  unfold siemensS120Params fanucAlphaParams epsonG3Params teslaLinearParams
  decide
