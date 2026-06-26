#ifndef ECAM_GEARING_H
#define ECAM_GEARING_H
#include "ecam_types.h"
ecam_gear_ratio_t ecam_gear_ratio_make(int32_t num, int32_t den);
double ecam_gear_ratio_to_double(const ecam_gear_ratio_t *r);
int ecam_gear_ratio_reduce(ecam_gear_ratio_t *r);
void ecam_gear_init(ecam_runtime_t *rt, int32_t id, ecam_gear_ratio_t ratio, uint32_t update_us);
int ecam_gear_engage(ecam_runtime_t *rt, double master_pos, double slave_pos, ecam_gear_ratio_t ratio);
int ecam_gear_disengage(ecam_runtime_t *rt);
int ecam_gear_update(ecam_runtime_t *rt, double master_pos, const ecam_gear_config_t *config, double dt);
int ecam_gear_set_ratio(ecam_runtime_t *rt, ecam_gear_ratio_t target, const ecam_gear_config_t *config);
int ecam_gear_phase_shift(ecam_runtime_t *rt, double delta);
int ecam_gear_slave_offset(ecam_runtime_t *rt, double offset);
double ecam_gear_compute_instantaneous_ratio(const ecam_runtime_t *rt, double dmaster, double dt);
int ecam_gear_differential_update(ecam_runtime_t *rt_out, double m1, double m2, double k1, double k2, double dt);
double ecam_gear_ramp_time_min(const ecam_gear_config_t *config, double current_ratio, double target_ratio);
double ecam_gear_slave_velocity(const ecam_gear_ratio_t *ratio, double master_vel);
double ecam_gear_master_per_slave_rev(const ecam_gear_ratio_t *ratio);
#endif
