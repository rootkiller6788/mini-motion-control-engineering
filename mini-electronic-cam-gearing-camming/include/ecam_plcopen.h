#ifndef ECAM_PLCOPEN_H
#define ECAM_PLCOPEN_H
#include "ecam_types.h"
const char* ecam_plcopen_state_name(ecam_plcopen_state_t state);
int ecam_plcopen_valid_transition(ecam_plcopen_state_t from, ecam_plcopen_state_t to);
int ecam_plcopen_transition(ecam_runtime_t *rt, ecam_plcopen_state_t target);
int ecam_mc_power(ecam_runtime_t *rt, uint8_t enable);
int ecam_mc_home_start(ecam_runtime_t *rt, int method, double home_pos);
int ecam_mc_home_complete(ecam_runtime_t *rt, double home_pos);
int ecam_mc_gear_in(ecam_runtime_t *rt, const ecam_gear_config_t *config, double master_pos, double slave_pos);
int ecam_mc_gear_out(ecam_runtime_t *rt, double deceleration);
int ecam_mc_cam_in(ecam_runtime_t *rt, const ecam_table_t *table, const ecam_cam_in_config_t *config, double master_pos, double slave_pos);
int ecam_mc_cam_out(ecam_runtime_t *rt, double deceleration);
int ecam_mc_phasing(ecam_runtime_t *rt, double phase_shift, double master_distance);
int ecam_mc_stop(ecam_runtime_t *rt, double deceleration, double jerk);
int ecam_mc_reset(ecam_runtime_t *rt);
int ecam_diagnostics_collect(const ecam_runtime_t *rt, ecam_diagnostics_t *diag);
int ecam_check_following_error(const ecam_runtime_t *rt, double error_limit);
int ecam_get_active_fb(const ecam_runtime_t *rt);
#endif
