#ifndef ECAM_CAMMING_H
#define ECAM_CAMMING_H
#include "ecam_types.h"
void ecam_table_init(ecam_table_t *table, uint8_t periodic, uint8_t interp, double master_cycle);
int ecam_table_add_point(ecam_table_t *table, double master_pos, double slave_pos, double slave_vel, double slave_acc);
uint32_t ecam_table_size(const ecam_table_t *table);
void ecam_table_clear(ecam_table_t *table);
int ecam_table_build_linear(ecam_table_t *table, double m_start, double m_end, double s_start, double s_end, uint32_t N);
int ecam_table_build_from_function(ecam_table_t *table, double (*func)(double m, void *ctx), void *ctx, double m_start, double m_end, uint32_t N);
int ecam_table_scale_master(ecam_table_t *table, double scale);
int ecam_table_scale_slave(ecam_table_t *table, double scale);
int ecam_table_phase_shift(ecam_table_t *table, double offset);
int ecam_table_interp_linear(const ecam_table_t *table, double m, double *s, double *v, double *a);
int ecam_table_interp_cubic(const ecam_table_t *table, double m, double *s, double *v, double *a);
int ecam_table_eval(const ecam_table_t *table, double m, double *s, double *v, double *a);
int ecam_cam_engage(ecam_runtime_t *rt, const ecam_table_t *table, const ecam_cam_in_config_t *config, double master_pos, double slave_pos);
int ecam_cam_disengage(ecam_runtime_t *rt);
int ecam_cam_update(ecam_runtime_t *rt, double master_pos, double dt);
int ecam_cam_phase_adjust(ecam_runtime_t *rt, double delta);
int ecam_cam_scale_slave(ecam_runtime_t *rt, double scale);
int ecam_cam_scale_master(ecam_runtime_t *rt, double scale);
int ecam_table_blend(ecam_table_t *out, const ecam_table_t *a, const ecam_table_t *b, double m_blend_start, double m_blend_end);
int ecam_table_kinematics_max(const ecam_table_t *table, double omega, double *v_max, double *a_max, double *j_max);
int ecam_table_verify(const ecam_table_t *table);
double ecam_cam_velocity_ratio(const ecam_table_t *table, double m);
#endif
