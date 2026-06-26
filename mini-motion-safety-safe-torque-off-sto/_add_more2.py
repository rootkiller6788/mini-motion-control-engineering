import os

# Update sto_core.h with new declarations using utf-8
new_decls = """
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
double sto_optimal_proof_test_interval(double lambda_du, double beta, int n_channels, double cost_per_proof_test, double cost_per_dangerous_failure, double t_min_h, double t_max_h)
"""

with open('include/sto_core.h', 'r', encoding='utf-8', errors='replace') as f:
    content = f.read()

insert_pos = content.rfind('#endif')
content = content[:insert_pos] + new_decls + '\n' + content[insert_pos:]

with open('include/sto_core.h', 'w', encoding='utf-8') as f:
    f.write(content)
print('Updated sto_core.h')
