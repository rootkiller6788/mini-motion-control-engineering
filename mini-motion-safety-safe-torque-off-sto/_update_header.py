new_decls = """

typedef struct {
    double capex_per_channel;
    double opex_per_year_per_channel;
    double cost_per_proof_test;
    double cost_per_dangerous_failure;
    double cost_per_spurious_trip;
    double discount_rate;
    int lifecycle_years;
} STO_LifecycleCostParams;

typedef struct {
    double pfdavg_mean;
    double pfdavg_stddev;
    double pfdavg_70pct_upper;
    double pfdavg_90pct_upper;
    double pfdavg_95pct_upper;
    double sil_achieved_90pct_confidence;
} STO_MonteCarloResult;

double sto_lifecycle_total_cost(const STO_LifecycleCostParams *p, int n_channels, double pfdavg, double str, double proof_test_interval_h);
void sto_lifecycle_params_init(STO_LifecycleCostParams *p);
int sto_monte_carlo_pfdavg(double lambda_du_nominal, double lambda_du_sigma, double proof_test_interval_h, double beta_nominal, double beta_sigma, int n_channels, int n_samples, STO_MonteCarloResult *result);
"""

with open('include/sto_core.h', 'r', encoding='utf-8', errors='replace') as f:
    content = f.read()

pos = content.rfind('#endif')
content = content[:pos] + new_decls + '\n' + content[pos:]

with open('include/sto_core.h', 'w', encoding='utf-8') as f:
    f.write(content)
print('Updated sto_core.h')
