#ifndef ECAM_SYNC_H
#define ECAM_SYNC_H
#include "ecam_types.h"
double ecam_sync_phase_error(const ecam_table_t *table, double master_pos, double slave_pos);
double ecam_sync_phase_correction(double phase_error, double correction_time, double max_correction_vel, double dt);
int ecam_sync_snap(ecam_runtime_t *rt, const ecam_table_t *table, double master_pos);
int ecam_sync_register_probe(ecam_runtime_t *rt, double master_pos);
double ecam_sync_apply_registration(ecam_runtime_t *rt, double expected_master);
void ecam_sync_virtual_master_update(double *master_pos, double velocity, double dt, double modulo);
int ecam_sync_virtual_master_trapezoidal(double *master_pos, double *master_vel, double *t, double dt, double vel_target, double accel, double decel, double move_distance);
double ecam_sync_clutch_ramp(double distance_traveled, double ramp_distance);
double ecam_sync_clutch_ramp_out(double distance_traveled, double ramp_distance);
double ecam_sync_match_velocity(const ecam_table_t *table, double master_pos, double master_vel);
#endif
