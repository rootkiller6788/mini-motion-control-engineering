import os

# Append CCF init and Markov to sto_core.c
more_core = """\nvoid sto_ccf_init_typical(STO_CCF_Assessment *assess) {
    if (!assess) return;
    memset(assess, 0, sizeof(*assess));
    assess->separation_score = 3;
    assess->diversity_score = 2;
    assess->complexity_score = 3;
    assess->analysis_score = 4;
    assess->procedures_score = 3;
    assess->competence_score = 2;
    assess->environmental_control_score = 3;
    assess->environmental_testing_score = 2;
    assess->max_possible_score = 40;
    assess->beta_intrinsic = 0.10;
    assess->total_score = 22;
    assess->beta_estimated = 0.05;
}

double sto_pfdavg_1oo2_markov(double lambda_du, double proof_test_interval_h,
                               double t_final_h, double dt_h) {
    if (lambda_du <= 0.0 || proof_test_interval_h <= 0.0 ||
        t_final_h <= 0.0 || dt_h <= 0.0) return 0.0;
    if (dt_h > t_final_h) dt_h = t_final_h / 100.0;
    double mu = 2.0 / proof_test_interval_h;
    double P0 = 1.0, P1 = 0.0, P2 = 0.0;
    double pfdavg_sum = 0.0;
    int steps = (int)(t_final_h / dt_h);
    if (steps > 1000000) steps = 1000000;
    if (steps < 1) steps = 1;
    double actual_dt = t_final_h / (double)steps;
    for (int i = 0; i < steps; i++) {
        double dP0 = -2.0 * lambda_du * P0 + mu * P1;
        double dP1 = 2.0 * lambda_du * P0 - (lambda_du + mu) * P1;
        double dP2 = lambda_du * P1;
        P0 += dP0 * actual_dt; P1 += dP1 * actual_dt; P2 += dP2 * actual_dt;
        if (P0 < 0.0) P0 = 0.0; if (P0 > 1.0) P0 = 1.0;
        if (P1 < 0.0) P1 = 0.0; if (P1 > 1.0) P1 = 1.0;
        if (P2 < 0.0) P2 = 0.0; if (P2 > 1.0) P2 = 1.0;
        double sum = P0 + P1 + P2;
        if (sum > 0.0) { P0 /= sum; P1 /= sum; P2 /= sum; }
        pfdavg_sum += P2 * actual_dt;
    }
    return pfdavg_sum / t_final_h;
}

double sto_pfd_1oo2_instantaneous(double lambda_du, double t_h,
                                   double proof_test_interval_h) {
    if (lambda_du <= 0.0 || t_h <= 0.0 || proof_test_interval_h <= 0.0) return 0.0;
    double lt = lambda_du * t_h;
    if (lt > 10.0) return 1.0;
    double pfd = lt * lt;
    if (pfd > 1.0) pfd = 1.0;
    return pfd;
}

double sto_str_1oo1(double lambda_s) { return lambda_s; }

double sto_str_1oo2(double lambda_s, double lambda_dd, double beta) {
    if (lambda_s < 0.0) lambda_s = 0.0;
    if (lambda_dd < 0.0) lambda_dd = 0.0;
    if (beta < 0.0) beta = 0.0; if (beta > 1.0) beta = 1.0;
    double indep = 2.0 * (lambda_s + lambda_dd) * (1.0 - beta);
    double ccf = beta * (lambda_s + lambda_dd);
    return indep + ccf;
}

double sto_str_2oo3(double lambda_s, double lambda_dd, double beta) {
    if (lambda_s < 0.0) lambda_s = 0.0;
    if (lambda_dd < 0.0) lambda_dd = 0.0;
    if (beta < 0.0) beta = 0.0; if (beta > 1.0) beta = 1.0;
    double l = lambda_s + lambda_dd;
    double indep = 6.0 * l * l * 8.0;
    double ccf = beta * l;
    return ccf + indep;
}

double sto_pfh_2oo3(double lambda_du, double mttr_h, double beta) {
    if (lambda_du <= 0.0) return 0.0;
    if (beta < 0.0) beta = 0.0; if (beta > 1.0) beta = 1.0;
    if (mttr_h <= 0.0) mttr_h = 8.0;
    double indep = 6.0 * pow((1.0 - beta) * lambda_du, 2.0) * mttr_h;
    double ccf = beta * lambda_du;
    return indep + ccf;
}

double sto_pfh_2oo4(double lambda_du, double mttr_h, double beta) {
    if (lambda_du <= 0.0) return 0.0;
    if (beta < 0.0) beta = 0.0; if (beta > 1.0) beta = 1.0;
    if (mttr_h <= 0.0) mttr_h = 8.0;
    double indep = 24.0 * pow((1.0 - beta) * lambda_du, 3.0) * mttr_h * mttr_h;
    double ccf = beta * lambda_du;
    return indep + ccf;
}

double sto_bayesian_update_failure_rate(double prior_lambda_du,
    double prior_uncertainty_factor, int observed_demands,
    int observed_failures, double observation_period_h) {
    if (prior_lambda_du <= 0.0 || prior_uncertainty_factor <= 0.0)
        return prior_lambda_du;
    double a_prior = 1.0 / (prior_uncertainty_factor * prior_uncertainty_factor);
    double b_prior = a_prior / prior_lambda_du;
    double a_post = a_prior + (double)observed_failures;
    double b_post = b_prior + observation_period_h;
    if (b_post <= 0.0) return prior_lambda_du;
    return a_post / b_post;
}

double sto_sil_confidence(double pfdavg, double pfdavg_sigma,
                           STO_SIL_Level target_sil) {
    if (pfdavg <= 0.0) return 1.0;
    double target = sto_sil_to_pfdavg_max(target_sil);
    if (target <= 0.0 || target >= 1.0) return 0.0;
    if (pfdavg_sigma <= 0.0)
        return (pfdavg <= target) ? 1.0 : 0.0;
    double mu = log(pfdavg);
    double sigma = pfdavg_sigma / pfdavg;
    if (sigma <= 0.0) sigma = 0.1;
    double z = (log(target) - mu) / sigma;
    return 0.5 * (1.0 + erf(z / sqrt(2.0)));
}

double sto_optimal_proof_test_interval(double lambda_du, double beta,
    int n_channels, double cost_per_proof_test,
    double cost_per_dangerous_failure, double t_min_h, double t_max_h) {
    if (lambda_du <= 0.0 || t_min_h <= 0.0 || t_max_h <= t_min_h)
        return t_min_h;
    const double phi = 0.618033988749895;
    double a = t_min_h, b = t_max_h;
    double c = b - phi * (b - a);
    double d = a + phi * (b - a);
    for (int iter = 0; iter < 100; iter++) {
        if (fabs(b - a) < 1.0) break;
        double pfdc = (n_channels >= 2) ? sto_pfdavg_1oo2(lambda_du, c, beta) : sto_pfdavg_1oo1(lambda_du, c);
        double pfdd = (n_channels >= 2) ? sto_pfdavg_1oo2(lambda_du, d, beta) : sto_pfdavg_1oo1(lambda_du, d);
        double fc = cost_per_proof_test / c + cost_per_dangerous_failure * pfdc;
        double fd = cost_per_proof_test / d + cost_per_dangerous_failure * pfdd;
        if (fc < fd) { b = d; d = c; c = b - phi * (b - a); }
        else { a = c; c = d; d = a + phi * (b - a); }
    }
    return (a + b) / 2.0;
}
"""

with open('src/sto_core.c', 'a') as f:
    f.write(more_core)
print(f'Appended {len(more_core)} chars to sto_core.c')
