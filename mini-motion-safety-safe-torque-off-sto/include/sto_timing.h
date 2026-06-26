#ifndef STO_TIMING_H
#define STO_TIMING_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double t_input_min_ms, t_input_max_ms, t_input_typical_ms;
    double t_logic_min_ms, t_logic_max_ms, t_logic_typical_ms;
    double t_power_min_ms, t_power_max_ms, t_power_typical_ms;
    double t_total_min_ms, t_total_max_ms, t_total_typical_ms;
    double t_specified_max_ms;
    bool meets_specification;
} STO_TimingBudget;

typedef struct {
    double t_ch1_activation_ms, t_ch2_activation_ms, delta_t_ms;
    bool simultaneous_within_tolerance;
    double tolerance_window_ms;
} STO_ChannelTimingPair;

typedef struct {
    double stop_category_0_time_ms, stop_category_1_time_ms;
    double stop_category_2_time_ms, deceleration_time_ms;
    double coasting_time_ms, braking_time_ms;
    double total_stop_time_ms, safe_distance_mm, approach_speed_mm_s;
} STO_StopTiming;

typedef enum {
    STO_TIMING_CONSTRAINT_RESPONSE = 0,
    STO_TIMING_CONSTRAINT_CROSS_MONITOR = 1,
    STO_TIMING_CONSTRAINT_RESTART = 2,
    STO_TIMING_CONSTRAINT_SAFE_DISTANCE = 3,
    STO_TIMING_CONSTRAINT_SPURIOUS_TRIP = 4
} STO_TimingConstraintType;

typedef struct {
    STO_TimingConstraintType type;
    double limit_ms, measured_ms, margin_ms;
    bool passed;
    const char *description;
} STO_TimingConstraint;

void sto_timing_compute_budget(STO_TimingBudget *budget);
void sto_timing_analyze_skew(double ch1_ms, double ch2_ms, STO_ChannelTimingPair *result);
double sto_timing_safe_distance(double sto_time_s, double brake_time_s, double approach_speed_mm_s, double intrusion_distance_mm);
void sto_timing_compute_stop_sequence(double initial_speed_rpm, double load_inertia_kgm2, double friction_torque_Nm, double brake_torque_Nm, STO_StopTiming *timing);
int sto_timing_verify_constraints(const STO_TimingBudget *budget, const STO_TimingConstraint *constraints, int num_constraints, bool *all_passed);
double sto_timing_max_approach_speed(double safe_distance_mm, double sto_time_s, double brake_time_s, double intrusion_distance_mm);
double sto_timing_worst_case_aged(const STO_TimingBudget *budget, double input_aging, double logic_aging, double power_aging);
double sto_timing_exceedance_probability(double mu_input, double sigma_input, double mu_logic, double sigma_logic, double mu_power, double sigma_power, double threshold_ms);
double sto_timing_optimal_test_pulse_us(double t_input_filter_us, double t_power_response_us);
double sto_timing_slack_ms(const STO_TimingBudget *budget);

/* Additional statistical timing analysis */
double sto_timing_compute_jitter(const double *samples, int n_samples);
double sto_timing_mean_response(const double *samples, int n_samples);
double sto_timing_stddev_response(const double *samples, int n_samples);
bool sto_timing_meets_sil_requirement(const STO_TimingBudget *b, int target_sil);
bool sto_timing_distance_check(double safe_distance_mm, double required_distance_mm);
double sto_timing_coasting_distance_mm(double initial_speed_rpm, double sto_time_ms,
    double inertia_kgm2, double friction_nm);
double sto_timing_aging_acceleration(const STO_TimingBudget *b, double temp_c,
    double humidity_pct, double vibration_g);
double sto_timing_expected_lifetime_h(const STO_TimingBudget *b, double rated_life_h,
    double aging_rate);

#ifdef __cplusplus
}
#endif
#endif
