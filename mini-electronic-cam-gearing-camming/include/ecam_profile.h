#ifndef ECAM_PROFILE_H
#define ECAM_PROFILE_H
#include "ecam_types.h"
int ecam_vdi_coefficients(ecam_curve_type_t type, double *Cv, double *Ca, double *Cj);
int ecam_gen_linear(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_poly345(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_poly4567(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_modified_sine(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_modified_trapezoid(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_cycloidal(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_harmonic(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_gen_double_harmonic(const ecam_boundary_t *bc, ecam_segment_t *seg);
int ecam_generate_curve(const ecam_boundary_t *bc, ecam_curve_type_t type, ecam_segment_t *seg);
int ecam_eval_segment(const ecam_segment_t *seg, double x, double *s, double *ds, double *d2s, double *d3s);
int ecam_eval_segment_scaled(const ecam_segment_t *seg, double m, double *s, double *v, double *a, double *j);
void ecam_profile_init(ecam_profile_t *profile);
int ecam_profile_add_segment(ecam_profile_t *profile, const ecam_profile_params_t *params);
int ecam_profile_build(ecam_profile_t *profile, ecam_segment_t *segments);
int ecam_profile_eval(const ecam_profile_t *profile, const ecam_segment_t *segments, double m, double *s, double *v, double *a, double *j);
double ecam_optimize_modified_sine_beta(double w_v, double w_a);
double ecam_optimize_trapezoid_blend(double target_Ca, double *blend_ratio);
#endif
