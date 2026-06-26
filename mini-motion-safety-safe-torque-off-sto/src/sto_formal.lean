/-
sto_formal.lean - Safe Torque Off (STO) Formal Verification in Lean 4

Domain: Functional Safety for Motion Control
Reference: IEC 61508-6:2010, IEC 61800-5-2:2016
-/

inductive STOState : Type where
  | stoEnabled
  | stoActive
  | stoFaulted
  | stoInit
  | stoSelfTest
deriving Repr, DecidableEq

structure VotingArch where
  m : Nat
  n : Nat
  m_le_n : m <= n := by omega

def voting1oo1 : VotingArch := { m := 1, n := 1, m_le_n := by omega }
def voting1oo2 : VotingArch := { m := 1, n := 2, m_le_n := by omega }
def voting2oo2 : VotingArch := { m := 2, n := 2, m_le_n := by omega }
def voting2oo3 : VotingArch := { m := 2, n := 3, m_le_n := by omega }

def hft (v : VotingArch) : Nat := v.n - v.m

example : hft voting1oo1 = 0 := by unfold hft voting1oo1; omega
example : hft voting1oo2 = 1 := by unfold hft voting1oo2; omega
example : hft voting2oo2 = 0 := by unfold hft voting2oo2; omega
example : hft voting2oo3 = 1 := by unfold hft voting2oo3; omega

inductive ChannelHealth : Type where
  | healthy | faulted_du | faulted_dd | faulted_safe
deriving Repr, DecidableEq

abbrev DemandSignal : Type := Bool

def votingDecision (demands : List DemandSignal) (v : VotingArch) : Bool :=
  (demands.filter id).length >= v.m

example (d1 d2 : DemandSignal) : votingDecision [d1, d2] voting1oo2 = (d1 || d2) := by
  unfold votingDecision voting1oo2; simp

example (d1 d2 : DemandSignal) : votingDecision [d1, d2] voting2oo2 = (d1 && d2) := by
  unfold votingDecision voting2oo2; simp

example (d1 d2 d3 : DemandSignal) :
    votingDecision [d1, d2, d3] voting2oo3 =
    ((d1 && d2) || (d1 && d3) || (d2 && d3)) := by
  unfold votingDecision voting2oo3
  by_cases h1 : d1
  ， simp [h1]
  ， simp [h1]

def pfdavg1oo1 (lambda_du : Float) (t1 : Float) : Float := lambda_du * t1 / 2.0

theorem pfdavg1oo1_positive (lambda_du t1 : Float)
    (h_ldu : lambda_du > 0.0) (h_t1 : t1 > 0.0) : pfdavg1oo1 lambda_du t1 > 0.0 := by
  unfold pfdavg1oo1
  have h_mul : lambda_du * t1 > 0.0 := mul_pos h_ldu h_t1
  apply div_pos h_mul
  norm_num

def pfdavg1oo2 (lambda_du : Float) (t1 : Float) (beta : Float) : Float :=
  let indep := ((1.0 - beta) * lambda_du * t1).pow 2 / 3.0
  let ccf := beta * lambda_du * t1 / 2.0
  indep + ccf

def canProduceTorque (s : STOState) : Bool :=
  match s with
  | STOState.stoEnabled => true
  | _ => false

def isSafe (s : STOState) : Bool :=
  match s with
  | STOState.stoActive | STOState.stoFaulted => true
  | _ => false

theorem faulted_no_torque : forall s : STOState,
  s = STOState.stoFaulted -> canProduceTorque s = false := by
  intro s; intro h; subst h; rfl

theorem active_no_torque : forall s : STOState,
  s = STOState.stoActive -> canProduceTorque s = false := by
  intro s; intro h; subst h; rfl

inductive DualChannelState : Type where
  | bothHealthy (st : STOState)
  | channelADisagree (st : STOState)
  | channelBDisagree (st : STOState)
  | bothFaulted
deriving Repr, DecidableEq

def isDualChannelSafe (dc : DualChannelState) : Bool :=
  match dc with
  | DualChannelState.bothHealthy st => isSafe st
  | DualChannelState.channelADisagree st => isSafe st
  | DualChannelState.channelBDisagree st => isSafe st
  | DualChannelState.bothFaulted => true

theorem disagreement_is_safe (dc : DualChannelState) :
    (match dc with
     | DualChannelState.channelADisagree _ => true
     | DualChannelState.channelBDisagree _ => true
     | _ => false)
    -> isDualChannelSafe dc = true := by
  intro h_situ; cases dc
  ， contradiction
  ， rfl
  ， rfl
  ， contradiction

def motorEnergy (stoState : STOState) (vfdVoltage : Float) : Float :=
  if stoState == STOState.stoEnabled then vfdVoltage else 0.0

theorem sto_active_zero_energy (v : Float) : motorEnergy STOState.stoActive v = 0.0 := by
  unfold motorEnergy; simp

theorem sto_faulted_zero_energy (v : Float) : motorEnergy STOState.stoFaulted v = 0.0 := by
  unfold motorEnergy; simp

inductive SILLevel : Type where
  | SIL0 | SIL1 | SIL2 | SIL3 | SIL4
deriving Repr, DecidableEq, Ord

def silPFDavgMax : SILLevel -> Float
  | SILLevel.SIL0 => 1.0
  | SILLevel.SIL1 => 1e-1
  | SILLevel.SIL2 => 1e-2
  | SILLevel.SIL3 => 1e-3
  | SILLevel.SIL4 => 1e-4

def classifySIL (pfdavg : Float) : SILLevel :=
  if pfdavg <= 1e-4 then SILLevel.SIL4
  else if pfdavg <= 1e-3 then SILLevel.SIL3
  else if pfdavg <= 1e-2 then SILLevel.SIL2
  else if pfdavg <= 1e-1 then SILLevel.SIL1
  else SILLevel.SIL0

def str1oo1 (lambda_s : Float) : Float := lambda_s
def str1oo2 (lambda_s : Float) (beta : Float) : Float :=
  let indep := 2.0 * lambda_s * (1.0 - beta)
  let ccf := beta * lambda_s
  indep + ccf
