import os

# Update sto_core.h with new declarations
new_decls = """
/*===========================================================================
 * L5: CCF Assessment & Markov Model Functions
 *===========================================================================*/
void sto_ccf_assess(const STO_CCF_Assessment *assess, double *beta_out);
void sto_ccf_init_typical(STO_CCF_Assessment *assess);
double sto_pfdavg_1oo2_markov(double lambda_du, double proof_test_interval_h, double t_final_h, double dt_h);
double sto_pfd_1oo2_instantaneous(double lambda_du, double t_h, double proof_test_interval_h);
double sto_str_1oo1(double lambda_s);
double sto_str_1oo2(double lambda_s, double lambda_dd, double beta);
double sto_str_2oo3(double lambda_s, double lambda_dd, double beta);
double sto_pfh_2oo3(double lambda_du, double mttr_h, double beta);
double sto_pfh_2oo4(double lambda_du, double mttr_h, double beta);
double sto_bayesian_update_failure_rate(double prior_lambda_du, double prior_uncertainty_factor, int observed_demands, int observed_failures, double observation_period_h);
double sto_sil_confidence(double pfdavg, double pfdavg_sigma, STO_SIL_Level target_sil);
double sto_optimal_proof_test_interval(double lambda_du, double beta, int n_channels, double cost_per_proof_test, double cost_per_dangerous_failure, double t_min_h, double t_max_h);
"""

# Read sto_core.h
with open('include/sto_core.h', 'r') as f:
    content = f.read()

# Insert before the closing #endif
insert_pos = content.rfind('#endif')
content = content[:insert_pos] + new_decls + '\n' + content[insert_pos:]

with open('include/sto_core.h', 'w') as f:
    f.write(content)
print(f'Updated sto_core.h')

# Expand sto_channel.c with more functions
more_channel = """\n
/*===========================================================================
 * State machine for dual-channel STO with transitions
 *===========================================================================*/

typedef struct {
    STO_State current_state;
    STO_State previous_state;
    double state_entry_time_h;
    double time_in_state_h;
    int transition_count;
} STO_StateMachine;

void sto_statemachine_init(STO_StateMachine *sm) {
    if (!sm) return;
    memset(sm, 0, sizeof(*sm));
    sm->current_state = STO_STATE_INIT;
    sm->previous_state = STO_STATE_INIT;
}

bool sto_statemachine_transition(STO_StateMachine *sm, STO_State next_state) {
    if (!sm) return false;
    /* Define valid transitions per IEC 61800-5-2 state machine */
    bool valid = false;
    switch (sm->current_state) {
        case STO_STATE_INIT:
            valid = (next_state == STO_STATE_IDLE || next_state == STO_STATE_FAULTED);
            break;
        case STO_STATE_IDLE:
            valid = (next_state == STO_STATE_ACTIVE || next_state == STO_STATE_SELF_TEST || next_state == STO_STATE_FAULTED);
            break;
        case STO_STATE_ACTIVE:
            valid = (next_state == STO_STATE_IDLE || next_state == STO_STATE_FAULTED || next_state == STO_STATE_SAFE);
            break;
        case STO_STATE_SELF_TEST:
            valid = (next_state == STO_STATE_IDLE || next_state == STO_STATE_FAULTED);
            break;
        case STO_STATE_FAULTED:
            valid = (next_state == STO_STATE_IDLE || next_state == STO_STATE_SAFE);
            break;
        case STO_STATE_SAFE:
            valid = (next_state == STO_STATE_IDLE);
            break;
        case STO_STATE_DEGRADED:
            valid = (next_state == STO_STATE_ACTIVE || next_state == STO_STATE_FAULTED);
            break;
        case STO_STATE_RESTART_INHIBIT:
            valid = (next_state == STO_STATE_IDLE || next_state == STO_STATE_FAULTED);
            break;
    }
    if (!valid) return false;
    sm->previous_state = sm->current_state;
    sm->current_state = next_state;
    sm->transition_count++;
    return true;
}

/* Channel diagnostics: detect stuck-at faults by comparing
 * expected vs actual channel response to test pulse */
bool sto_channel_stuck_at_test(STO_Channel *ch, double test_voltage, double expected_voltage, double tolerance) {
    if (!ch) return false;
    double diff = fabs(test_voltage - expected_voltage);
    return diff <= tolerance;
}

/* Dual-channel power-on self-test sequence */
bool sto_dual_channel_power_on_test(STO_DualChannel *dc) {
    if (!dc) return false;
    /* Step 1: Verify both channels start in safe state */
    if (!sto_dual_channel_is_safe(dc)) return false;
    /* Step 2: Test each channel individually */
    for (int i = 0; i < dc->num_channels; i++) {
        if (!sto_channel_self_test(&dc->channels[i])) return false;
    }
    /* Step 3: Cross-monitoring test */
    if (dc->num_channels >= 2) {
        dc->channels[0].input_active = true;
        dc->channels[1].input_active = false;
        if (sto_cross_monitor_check(dc)) return false; /* should fail */
        dc->channels[0].input_active = false;
    }
    return true;
}

/* Compute the probability of dangerous failure on demand for dual channel */
double sto_dual_channel_pfd_demand(const STO_DualChannel *dc, double lambda_du,
                                    double proof_test_interval_h, double beta) {
    if (!dc) return 0.0;
    if (dc->num_channels == 1)
        return sto_pfdavg_1oo1(lambda_du, proof_test_interval_h);
    else
        return sto_pfdavg_1oo2(lambda_du, proof_test_interval_h, beta);
}

/* Estimate remaining safety margin for a dual-channel system */
double sto_dual_channel_safety_margin(const STO_DualChannel *dc, STO_SIL_Level target_sil,
                                       double lambda_du, double proof_test_interval_h, double beta) {
    if (!dc) return 0.0;
    double pfdavg = sto_dual_channel_pfd_demand(dc, lambda_du, proof_test_interval_h, beta);
    double pfd_max = sto_sil_to_pfdavg_max(target_sil);
    if (pfd_max <= 0.0) return 0.0;
    double margin = 1.0 - pfdavg / pfd_max;
    return margin > 0.0 ? margin : 0.0;
}
"""

with open('src/sto_channel.c', 'a') as f:
    f.write(more_channel)
print(f'Appended {len(more_channel)} chars to sto_channel.c')
