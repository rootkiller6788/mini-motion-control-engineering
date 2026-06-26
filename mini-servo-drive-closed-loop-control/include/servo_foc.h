#ifndef SERVO_FOC_H
#define SERVO_FOC_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct { double a, b, c; } phase_abc_t;
typedef struct { double alpha, beta, zero; } alpha_beta_t;
typedef struct { double d, q; } dq_t;

typedef struct {
    uint8_t sector; double t1, t2, t0, ts, vdc;
    double duty_a, duty_b, duty_c;
} svpwm_state_t;

typedef struct {
    uint8_t state, high_phase, low_phase, open_phase;
    double duty_high, duty_low;
} blcd_commutation_t;

typedef struct {
    blcd_commutation_t table[6];
    double duty_a, duty_b, duty_c;
    uint8_t current_state;
    double electrical_angle;
} blcd_control_t;
alpha_beta_t clarke_transform(const phase_abc_t *abc);
phase_abc_t inverse_clarke_transform(const alpha_beta_t *ab);
dq_t park_transform(const alpha_beta_t *ab, double theta_elec_rad);
alpha_beta_t inverse_park_transform(const dq_t *dq, double theta_elec_rad);
dq_t abc_to_dq(const phase_abc_t *abc, double theta_elec_rad);
phase_abc_t dq_to_abc(const dq_t *dq, double theta_elec_rad);

double elec_angle_normalize(double theta_rad);
double elec_angle_from_encoder(int32_t enc_counts, uint32_t ppr, uint8_t pole_pairs);

uint8_t svpwm_sector(double alpha, double beta);
void svpwm_compute(double valpha, double vbeta, double vdc, double ts,
                   uint8_t *sector, double *t1, double *t2, double *t0);
void svpwm_duty_cycles(uint8_t sector, double t1, double t2, double t0,
                       double ts, double *da, double *db, double *dc);
void svpwm_full(double valpha, double vbeta, double vdc, double ts,
                svpwm_state_t *state);
bool svpwm_overmodulation(svpwm_state_t *state);
void svpwm_overmodulation_clamp(svpwm_state_t *state);

void blcd_commutation_init(blcd_control_t *bldc);
void blcd_commutation_table_build(blcd_control_t *bldc, bool cw);
void blcd_commutation_step(blcd_control_t *bldc, uint8_t hall_state,
                           double duty, double vdc);
uint8_t blcd_hall_to_commutation_state(uint8_t hall);

double dead_time_compensation_voltage(double dt_ns, double ts_ns,
                                      double vdc, double iphase_a);

#endif
