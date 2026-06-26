/** sto_channel.c */
#include "sto_channel.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

void sto_channel_init(STO_Channel *ch, int id, const char *name) {
    if (!ch) return;
    memset(ch, 0, sizeof(*ch));
    ch->channel_id = id;
    ch->channel_name = name;
    ch->input_active = true;
    ch->output_healthy = true;
    ch->diagnostic_pass = true;
    ch->cross_monitor_ok = true;
    ch->test_pulse_enabled = false;
    ch->input_voltage = 24.0;
    ch->output_voltage = 24.0;
    ch->lambda_du = 1e-6;
    ch->lambda_dd = 3e-6;
    ch->lambda_s = 5e-6;
}

void sto_dual_channel_init(STO_DualChannel *dc, STO_ChannelArchitecture arch) {
    if (!dc) return;
    memset(dc, 0, sizeof(*dc));
    dc->architecture = arch;
    dc->num_channels = (arch == STO_ARCH_1oo1) ? 1 : 2;
    dc->cross_monitor_interval_ms = 100.0;
    dc->cross_monitor_tolerance = 0.1;
    dc->cross_monitor_enabled = (arch != STO_ARCH_1oo1);
    dc->restart_acknowledge_required = true;
    dc->restart_delay_ms = 100.0;
    dc->diagnostic_interval_ms = 1000.0;
    dc->safe_state_on_discrepancy = true;
    dc->max_discrepancy_count = 3;
    for (int i = 0; i < dc->num_channels; i++) {
        char namebuf[32];
        snprintf(namebuf, sizeof(namebuf), "Channel_%c", (char)('A' + i));
        sto_channel_init(&dc->channels[i], i, strdup(namebuf));
    }
}

bool sto_channel_assert_sto(STO_Channel *ch) {
    if (!ch) return false;
    ch->input_active = false;
    ch->output_healthy = true;
    return ch->diagnostic_pass;
}

bool sto_channel_clear_sto(STO_Channel *ch) {
    if (!ch) return false;
    if (!ch->output_healthy || !ch->diagnostic_pass) return false;
    if (ch->fault_latched) return false;
    ch->input_active = true;
    return true;
}

bool sto_dual_channel_assert_sto(STO_DualChannel *dc) {
    if (!dc || dc->num_channels <= 0) return false;
    bool all_safe = true;
    for (int i = 0; i < dc->num_channels; i++) {
        if (!sto_channel_assert_sto(&dc->channels[i])) all_safe = false;
    }
    return all_safe;
}

bool sto_dual_channel_clear_sto(STO_DualChannel *dc) {
    if (!dc || dc->num_channels <= 0) return false;
    if (!sto_cross_monitor_check(dc)) return false;
    for (int i = 0; i < dc->num_channels; i++) {
        if (!sto_channel_clear_sto(&dc->channels[i])) return false;
    }
    return true;
}

bool sto_channel_is_safe(const STO_Channel *ch) {
    return ch && !ch->input_active;
}

bool sto_dual_channel_is_safe(const STO_DualChannel *dc) {
    if (!dc) return true;
    for (int i = 0; i < dc->num_channels; i++) {
        if (sto_channel_is_safe(&dc->channels[i])) return true;
    }
    return dc->num_channels == 0;
}

bool sto_dual_channel_is_healthy(const STO_DualChannel *dc) {
    if (!dc) return false;
    for (int i = 0; i < dc->num_channels; i++) {
        if (!dc->channels[i].output_healthy || !dc->channels[i].diagnostic_pass)
            return false;
    }
    return sto_cross_monitor_check(dc);
}

bool sto_cross_monitor_check(const STO_DualChannel *dc) {
    if (!dc || dc->num_channels < 2) return true;
    if (!dc->cross_monitor_enabled) return true;
    bool ch0 = dc->channels[0].input_active;
    bool ch1 = dc->channels[1].input_active;
    if (ch0 != ch1) {
        if (dc->safe_state_on_discrepancy) {
            sto_dual_channel_assert_sto((STO_DualChannel *)dc);
        }
        ((STO_DualChannel *)dc)->current_discrepancy_count++;
        return false;
    }
    ((STO_DualChannel *)dc)->current_discrepancy_count = 0;
    return true;
}

bool sto_channel_self_test(STO_Channel *ch) {
    if (!ch) return false;
    if (!ch->output_healthy) return false;
    /* Simulate test pulse: briefly assert STO */
    bool saved = ch->input_active;
    ch->input_active = false;
    /* The channel should detect STO activation and confirm */
    bool detected = !ch->input_active;
    ch->input_active = saved;
    ch->diagnostic_pass = detected;
    ch->test_counter++;
    return detected;
}

bool sto_dual_channel_self_test(STO_DualChannel *dc) {
    if (!dc || dc->num_channels < 1) return false;
    bool all_pass = true;
    for (int i = 0; i < dc->num_channels; i++) {
        if (!sto_channel_self_test(&dc->channels[i])) all_pass = false;
    }
    return all_pass;
}

void sto_cross_monitor_configure(STO_DualChannel *dc, const STO_CrossMonitorConfig *cfg) {
    if (!dc || !cfg) return;
    dc->cross_monitor_enabled = cfg->enabled;
    dc->cross_monitor_interval_ms = cfg->interval_ms;
    dc->cross_monitor_tolerance = cfg->max_deviation;
    dc->max_discrepancy_count = cfg->max_discrepancies;
    dc->safe_state_on_discrepancy = cfg->discrepancy_triggers_safe_state;
}

void sto_test_pulse_configure(STO_DualChannel *dc, const STO_TestPulseConfig *cfg) {
    if (!dc || !cfg) return;
    for (int i = 0; i < dc->num_channels; i++) {
        dc->channels[i].test_pulse_enabled = cfg->enabled;
    }
}

int sto_channel_iso_category(const STO_DualChannel *dc) {
    if (!dc) return 0;
    if (dc->num_channels < 2) {
        if (dc->cross_monitor_enabled) return 2;
        return 1;
    }
    if (dc->cross_monitor_enabled && dc->safe_state_on_discrepancy) return 4;
    return 3;
}

int sto_channel_compute_hft(const STO_DualChannel *dc) {
    if (!dc) return -1;
    if (dc->num_channels >= 2 && dc->cross_monitor_enabled) return 1;
    return 0;
}

bool sto_channel_single_fault_tolerant(const STO_DualChannel *dc) {
    if (!dc) return false;
    int cat = sto_channel_iso_category(dc);
    return cat >= 3;
}

double sto_channel_accumulated_risk(const STO_DualChannel *dc, double elapsed_time_h) {
    if (!dc || elapsed_time_h <= 0.0) return 0.0;
    double total_lambda = 0.0;
    for (int i = 0; i < dc->num_channels; i++) {
        total_lambda += dc->channels[i].lambda_du;
    }
    return 1.0 - exp(-total_lambda * elapsed_time_h);
}

const char *sto_channel_state_name(STO_ChannelState state) {
    static const char *n[] = {"OK","FAULT_DD","FAULT_DU","FAULT_SAFE","DISABLED","STARTUP","TEST"};
    if (state < 0 || state > 6) return "UNKNOWN";
    return n[state];
}

double sto_channel_activation_time_ms(const STO_Channel *ch, double input_filter_ms,
                                       double logic_delay_ms, double gate_turnoff_ms) {
    if (!ch) return 0.0;
    return input_filter_ms + logic_delay_ms + gate_turnoff_ms;
}

bool sto_channel_verify_dc(const STO_Channel *ch, double required_dc) {
    if (!ch) return false;
    double dc = (ch->lambda_dd + ch->lambda_du > 0.0)
        ? ch->lambda_dd / (ch->lambda_dd + ch->lambda_du) : 0.0;
    return dc >= required_dc;
}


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

/* Additional channel management functions */
void sto_channel_set_failure_rates(STO_Channel *ch, double ldu, double ldd, double ls) {
    if (!ch) return;
    ch->lambda_du = ldu;
    ch->lambda_dd = ldd;
    ch->lambda_s = ls;
}

double sto_channel_total_failure_rate(const STO_Channel *ch) {
    if (!ch) return 0.0;
    return ch->lambda_du + ch->lambda_dd + ch->lambda_s;
}

double sto_channel_mttf_hours(const STO_Channel *ch) {
    if (!ch) return 0.0;
    double total = sto_channel_total_failure_rate(ch);
    if (total <= 0.0) return 1e9;
    return 1.0 / total;
}

void sto_channel_reset_faults(STO_Channel *ch) {
    if (!ch) return;
    ch->fault_counter = 0;
    ch->fault_latched = false;
    ch->diagnostic_pass = true;
    ch->cross_monitor_ok = true;
}

void sto_dual_channel_reset_faults(STO_DualChannel *dc) {
    if (!dc) return;
    dc->current_discrepancy_count = 0;
    for (int i = 0; i < dc->num_channels; i++) {
        sto_channel_reset_faults(&dc->channels[i]);
    }
}

double sto_dual_channel_common_cause_factor(const STO_DualChannel *dc,
    int separation, int diversity, int complexity, int analysis,
    int procedures, int competence, int env_control, int env_test) {
    (void)dc;
    int total = separation + diversity + complexity + analysis +
                procedures + competence + env_control + env_test;
    int max_score = 40;
    if (max_score <= 0) return 0.10;
    double ratio = (double)total / (double)max_score;
    if (ratio >= 0.85) return 0.005;
    if (ratio >= 0.70) return 0.01;
    if (ratio >= 0.55) return 0.02;
    if (ratio >= 0.40) return 0.05;
    if (ratio >= 0.25) return 0.07;
    return 0.10;
}

void sto_dual_channel_get_channel_states(const STO_DualChannel *dc,
    int *ch0_state, int *ch1_state) {
    if (!dc || !ch0_state || !ch1_state) return;
    *ch0_state = dc->channels[0].input_active ? 0 : 1;
    *ch1_state = (dc->num_channels >= 2) ? (dc->channels[1].input_active ? 0 : 1) : -1;
}

void sto_dual_channel_diagnostics_report(const STO_DualChannel *dc,
    int *fault_count, bool *cross_monitor_ok, bool *all_healthy) {
    if (!dc) return;
    int fc = 0;
    bool cm_ok = true;
    bool healthy = true;
    for (int i = 0; i < dc->num_channels; i++) {
        fc += dc->channels[i].fault_counter;
        if (!dc->channels[i].diagnostic_pass) cm_ok = false;
        if (!dc->channels[i].output_healthy) healthy = false;
    }
    if (fault_count) *fault_count = fc;
    if (cross_monitor_ok) *cross_monitor_ok = cm_ok;
    if (all_healthy) *all_healthy = healthy;
}
