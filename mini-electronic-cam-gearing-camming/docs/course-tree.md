# Course Dependency Tree

Prereqs: mini-pid-control -> mini-servo-drive -> THIS MODULE

Internal deps:
  L1 ecam_types.h -> L5 ecam_curves.c, L2 ecam_gearing.c, L2 ecam_camming.c, L2 ecam_sync.c, L4 ecam_plcopen.c, L8 ecam_analysis.c
  L4 ecam_lean.lean -> formal GearRatio, CamTable, PlcOpenState, VDI coeffs

Learning path: types -> curves -> gearing/camming -> plopen -> analysis
