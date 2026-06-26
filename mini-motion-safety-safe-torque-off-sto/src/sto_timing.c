/** sto_timing.c */
#include "sto_timing.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


void sto_timing_compute_budget(STO_TimingBudget *b) {
    if (!b) return;
    b->t_total_min_ms = b->t_input_min_ms + b->t_logic_min_ms + b->t_power_min_ms;
    b->t_total_max_ms = b->t_input_max_ms + b->t_logic_max_ms + b->t_power_max_ms;
    b->t_total_typical_ms = b->t_input_typical_ms + b->t_logic_typical_ms + b->t_power_typical_ms;
    b->meets_specification = (b->t_total_max_ms <= b->t_specified_max_ms);
}

void sto_timing_analyze_skew(double ch1_ms, double ch2_ms, STO_ChannelTimingPair *r) {
    if (!r) return;
    r->t_ch1_activation_ms = ch1_ms;
    r->t_ch2_activation_ms = ch2_ms;
    r->delta_t_ms = fabs(ch1_ms - ch2_ms);
    r->simultaneous_within_tolerance = (r->delta_t_ms <= r->tolerance_window_ms);
}

double sto_timing_safe_distance(double sto_time_s, double brake_time_s,
                                 double approach_speed_mm_s, double intrusion_distance_mm) {
    return approach_speed_mm_s * (sto_time_s + brake_time_s) + intrusion_distance_mm;
}

void sto_timing_compute_stop_sequence(double initial_speed_rpm, double load_inertia_kgm2,
                                       double friction_torque_Nm, double brake_torque_Nm,
                                       STO_StopTiming *timing) {
    if (!timing) return;
    memset(timing, 0, sizeof(*timing));

    double omega = initial_speed_rpm * 2.0 * M_PI / 60.0;
    double total_torque = friction_torque_Nm + brake_torque_Nm;

    /* STO activation: instantaneous power removal -> coast deceleration */
    timing->stop_category_0_time_ms = 20.0;

    if (total_torque > 0.0 && load_inertia_kgm2 > 0.0) {
        double alpha = total_torque / load_inertia_kgm2;
        timing->coasting_time_ms = omega / alpha * 1000.0;
    } else {
        timing->coasting_time_ms = 5000.0;
    }
    timing->total_stop_time_ms = timing->stop_category_0_time_ms + timing->coasting_time_ms;
}

int sto_timing_verify_constraints(const STO_TimingBudget *budget,
                                   const STO_TimingConstraint *constraints,
                                   int num_constraints, bool *all_passed) {
    if (!budget || !constraints || num_constraints <= 0) { if (all_passed) *all_passed = false; return -1; }
    bool ok = true;
    for (int i = 0; i < num_constraints; i++) {
        if (budget->t_total_max_ms > constraints[i].limit_ms) ok = false;
    }
    if (all_passed) *all_passed = ok;
    return 0;
}

double sto_timing_max_approach_speed(double safe_distance_mm, double sto_time_s,
                                      double brake_time_s, double intrusion_distance_mm) {
    double denom = sto_time_s + brake_time_s;
    if (denom <= 0.0) return 0.0;
    return (safe_distance_mm - intrusion_distance_mm) / denom;
}

double sto_timing_worst_case_aged(const STO_TimingBudget *budget,
                                   double input_aging, double logic_aging, double power_aging) {
    if (!budget) return 0.0;
    return budget->t_input_max_ms * input_aging +
           budget->t_logic_max_ms * logic_aging +
           budget->t_power_max_ms * power_aging;
}

static double normal_cdf_approx(double x) {
    return 0.5 * (1.0 + erf(x / sqrt(2.0)));
}

double sto_timing_exceedance_probability(double mu_input, double sigma_input,
                                          double mu_logic, double sigma_logic,
                                          double mu_power, double sigma_power,
                                          double threshold_ms) {
    double mu_total = mu_input + mu_logic + mu_power;
    double var_total = sigma_input*sigma_input + sigma_logic*sigma_logic + sigma_power*sigma_power;
    double sigma_total = sqrt(var_total);
    if (sigma_total <= 0.0) return (mu_total > threshold_ms) ? 1.0 : 0.0;
    double z = (threshold_ms - mu_total) / sigma_total;
    return 1.0 - normal_cdf_approx(z);
}

double sto_timing_optimal_test_pulse_us(double t_input_filter_us, double t_power_response_us) {
    return (t_input_filter_us + t_power_response_us) / 2.0;
}

double sto_timing_slack_ms(const STO_TimingBudget *budget) {
    if (!budget) return 0.0;
    return budget->t_specified_max_ms - budget->t_total_max_ms;
}


/* Additional timing analysis functions */

double sto_timing_compute_jitter(const double *samples, int n_samples) {
    if (!samples || n_samples < 2) return 0.0;
    double min_val = samples[0], max_val = samples[0];
    for (int i = 1; i < n_samples; i++) {
        if (samples[i] < min_val) min_val = samples[i];
        if (samples[i] > max_val) max_val = samples[i];
    }
    return max_val - min_val;
}

double sto_timing_mean_response(const double *samples, int n_samples) {
    if (!samples || n_samples <= 0) return 0.0;
    double sum = 0.0;
    for (int i = 0; i < n_samples; i++) sum += samples[i];
    return sum / (double)n_samples;
}

double sto_timing_stddev_response(const double *samples, int n_samples) {
    if (!samples || n_samples <= 1) return 0.0;
    double mean = sto_timing_mean_response(samples, n_samples);
    double sum_sq = 0.0;
    for (int i = 0; i < n_samples; i++) {
        double diff = samples[i] - mean;
        sum_sq += diff * diff;
    }
    return sqrt(sum_sq / (double)(n_samples - 1));
}

bool sto_timing_meets_sil_requirement(const STO_TimingBudget *b, int target_sil) {
    if (!b) return false;
    switch (target_sil) {
        case 4: return b->t_total_max_ms <= 5.0;
        case 3: return b->t_total_max_ms <= 10.0;
        case 2: return b->t_total_max_ms <= 50.0;
        case 1: return b->t_total_max_ms <= 100.0;
        default: return true;
    }
}

/* Compute coasting distance due to STO activation */


/* Determine if STO response time acceptable for given safety distance */
bool sto_timing_distance_check(double safe_distance_mm, double required_distance_mm) {
    return safe_distance_mm >= required_distance_mm;
}





double sto_timing_coasting_distance_mm(double initial_speed_rpm, double sto_time_ms,
                                        double inertia_kgm2, double friction_nm) {
    if (initial_speed_rpm <= 0.0) return 0.0;
    double omega = initial_speed_rpm * 2.0 * 3.141592653589793 / 60.0;
    double t_sto_s = sto_time_ms / 1000.0;
    double dist_during_sto = omega * t_sto_s * 1000.0;
    double alpha = (friction_nm > 0.0 && inertia_kgm2 > 0.0) ?
                    friction_nm / inertia_kgm2 : 0.1;
    double t_coast = omega / alpha;
    double dist_coast = omega * t_coast * 0.5 * 1000.0;
    return dist_during_sto + dist_coast;
}


double sto_timing_aging_acceleration(const STO_TimingBudget *b, double temp_c,
                                      double humidity_pct, double vibration_g) {
    if (!b) return 0.0;
    double temp_factor = exp(0.05 * (temp_c - 25.0));
    if (temp_factor < 1.0) temp_factor = 1.0;
    double humidity_factor = 1.0 + 0.01 * (humidity_pct - 50.0);
    if (humidity_factor < 1.0) humidity_factor = 1.0;
    double vibration_factor = 1.0 + 0.1 * vibration_g;
    return temp_factor * humidity_factor * vibration_factor;
}

double sto_timing_expected_lifetime_h(const STO_TimingBudget *b, double rated_life_h,
                                       double aging_rate) {
    if (!b || rated_life_h <= 0.0 || aging_rate <= 0.0) return rated_life_h;
    double acc = sto_timing_aging_acceleration(b, 35.0, 60.0, 1.0);
    if (acc <= 0.0) acc = 1.0;
    return rated_life_h / (acc * aging_rate);
}
