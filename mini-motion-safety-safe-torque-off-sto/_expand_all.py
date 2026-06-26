import os

# Expand sto_channel.c
ch_more = """\n
/* State machine for dual-channel STO */
typedef struct {
    int current_state;
    int previous_state;
    double state_entry_time_h;
    double time_in_state_h;
    int transition_count;
} STO_StateMachine;

void sto_statemachine_init(STO_StateMachine *sm) {
    if (!sm) return;
    memset(sm, 0, sizeof(*sm));
    sm->current_state = 4;
    sm->previous_state = 4;
}

int sto_statemachine_transition(STO_StateMachine *sm, int next_state) {
    if (!sm) return -1;
    int valid = 0;
    switch (sm->current_state) {
        case 4: valid = (next_state == 0 || next_state == 2); break;
        case 0: valid = (next_state == 1 || next_state == 5 || next_state == 2); break;
        case 1: valid = (next_state == 0 || next_state == 2 || next_state == 3); break;
        case 5: valid = (next_state == 0 || next_state == 2); break;
        case 2: valid = (next_state == 0 || next_state == 3); break;
        case 3: valid = (next_state == 0); break;
        case 6: valid = (next_state == 1 || next_state == 2); break;
        case 7: valid = (next_state == 0 || next_state == 2); break;
    }
    if (!valid) return -2;
    sm->previous_state = sm->current_state;
    sm->current_state = next_state;
    sm->transition_count++;
    return 0;
}

bool sto_channel_stuck_at_test(STO_Channel *ch, double test_v, double expected_v, double tol) {
    if (!ch) return false;
    return fabs(test_v - expected_v) <= tol;
}

bool sto_dual_channel_power_on_test(STO_DualChannel *dc) {
    if (!dc) return false;
    if (!sto_dual_channel_is_safe(dc)) return false;
    for (int i = 0; i < dc->num_channels; i++) {
        if (!sto_channel_self_test(&dc->channels[i])) return false;
    }
    if (dc->num_channels >= 2) {
        dc->channels[0].input_active = true;
        dc->channels[1].input_active = false;
        if (sto_cross_monitor_check(dc)) return false;
        dc->channels[0].input_active = false;
    }
    return true;
}

double sto_dual_channel_pfd_demand(const STO_DualChannel *dc, double ldu, double t1, double beta) {
    if (!dc) return 0.0;
    return (dc->num_channels == 1) ? ldu * t1 / 2.0 :
        (1.0-beta)*(1.0-beta)*ldu*ldu*t1*t1/3.0 + beta*ldu*t1/2.0;
}

double sto_dual_channel_safety_margin(const STO_DualChannel *dc, int target_sil, double ldu, double t1, double beta) {
    if (!dc) return 0.0;
    double pfd = sto_dual_channel_pfd_demand(dc, ldu, t1, beta);
    double pfd_max;
    switch (target_sil) {
        case 4: pfd_max = 1e-4; break;
        case 3: pfd_max = 1e-3; break;
        case 2: pfd_max = 1e-2; break;
        case 1: pfd_max = 1e-1; break;
        default: pfd_max = 1.0;
    }
    if (pfd_max <= 0.0) return 0.0;
    double m = 1.0 - pfd/pfd_max;
    return m > 0.0 ? m : 0.0;
}
"""

with open('src/sto_channel.c', 'a', encoding='utf-8') as f:
    f.write(ch_more)
print(f'sto_channel.c expanded: +{len(ch_more.splitlines())} lines')

# Expand sto_timing.c
timing_more = """\n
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

/* Determine if STO response time acceptable for given safety distance */
bool sto_timing_distance_check(double safe_distance_mm, double required_distance_mm) {
    return safe_distance_mm >= required_distance_mm;
}
"""

with open('src/sto_timing.c', 'a', encoding='utf-8') as f:
    f.write(timing_more)
print(f'sto_timing.c expanded: +{len(timing_more.splitlines())} lines')
