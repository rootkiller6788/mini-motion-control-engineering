/**
 * sto_industrial_profiles.c - Industrial Drive STO Profiles (L7)
 *
 * Real-world STO parameters for major industrial servo/VFD drive families.
 * Each function encodes manufacturer-specific safety configurations
 * per publicly available safety manuals and IEC 61800-5-2 compliance data.
 *
 * L7 Knowledge: Siemens SINAMICS, Rockwell Kinetix, ABB ACS880,
 *                Yaskawa Sigma-7, Bosch Rexroth IndraDrive, Mitsubishi MR-J4
 * L8 Knowledge: Weibull reliability, stress-strength interference,
 *               Arrhenius temperature acceleration model
 *
 * Reference:
 *   - Siemens SINAMICS S120 Safety Integrated Function Manual (FW 5.2)
 *   - Rockwell Kinetix 5700 Safe Torque Off User Manual (2198-RM001)
 *   - ABB ACS880 Machinery Manual Supplement (3AUA0000118755)
 *   - IEC 61508-6:2010 Annex B - PFDavg Derivation
 *   - ISO 13849-1:2015 Annex C - MTTFd Calculation
 */
#include "sto_core.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* =========================================================================
 * L7: Siemens SINAMICS S120 - Extended Safety Functions
 * Dual-channel STO via fail-safe digital inputs (F-DI)
 * Achieves SIL 3 (IEC 61508) / PL e (ISO 13849-1) with Category 4
 * Response time: < 10 ms for STO activation
 * ========================================================================= */
void sto_profile_siemens_s120_safety(STO_Params *params,
                                      STO_SubsystemFailureRates *rates,
                                      STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 87600.0;  /* 10 years */
    params->mission_time_h = 175200.0;         /* 20 years */
    params->edm_enabled = true;
    /* Siemens FMEDA data: PFDavg < 5e-4 at 10-year proof test */
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 2.5e-7;
    rates->sensor.lambda_dd = 5.0e-6;
    rates->sensor.lambda_s  = 7.5e-6;
    rates->logic.lambda_du  = 5.0e-8;
    rates->logic.lambda_dd  = 5.0e-6;
    rates->logic.lambda_s   = 1.0e-5;
    rates->actuator.lambda_du = 1.0e-6;
    rates->actuator.lambda_dd = 8.0e-6;
    rates->actuator.lambda_s  = 1.0e-5;
    rates->beta_factor = 0.02;   /* Excellent diversity per IEC 61508-6 Annex D */
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.05;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L7: Rockwell Kinetix 5700 - CIP Safety STO
 * Dual-channel via hardwired inputs or EtherNet/IP CIP Safety
 * Achieves SIL 3 / PL e, Category 4, STO response time < 12 ms
 * ========================================================================= */
void sto_profile_rockwell_kinetix5700(STO_Params *params,
                                       STO_SubsystemFailureRates *rates,
                                       STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 87600.0;
    params->mission_time_h = 175200.0;
    params->edm_enabled = true;
    /* Kinetix 5700 dual-axis inverter STO failure rates */
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 2.0e-7;
    rates->sensor.lambda_dd = 4.5e-6;
    rates->sensor.lambda_s  = 7.0e-6;
    rates->logic.lambda_du  = 5.0e-8;
    rates->logic.lambda_dd  = 4.8e-6;
    rates->logic.lambda_s   = 9.5e-6;
    rates->actuator.lambda_du = 1.2e-6;
    rates->actuator.lambda_dd = 7.5e-6;
    rates->actuator.lambda_s  = 9.0e-6;
    rates->beta_factor = 0.03;
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.06;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L7: ABB ACS880 - Machinery Drive STO (option +Q973)
 * Dual-channel STO via dedicated IN1/IN2 inputs
 * Certified SIL 3 / PL e per IEC 61800-5-2
 * STO activation time: < 10 ms, Proof test interval: 20 years
 * ========================================================================= */
void sto_profile_abb_acs880(STO_Params *params,
                             STO_SubsystemFailureRates *rates,
                             STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 175200.0;  /* 20 years */
    params->mission_time_h = 175200.0;
    params->edm_enabled = true;
    /* ACS880 STO module failure rates from ABB FMEDA */
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 3.0e-7;
    rates->sensor.lambda_dd = 4.2e-6;
    rates->sensor.lambda_s  = 6.5e-6;
    rates->logic.lambda_du  = 4.0e-8;
    rates->logic.lambda_dd  = 4.5e-6;
    rates->logic.lambda_s   = 8.0e-6;
    rates->actuator.lambda_du = 1.5e-6;
    rates->actuator.lambda_dd = 7.0e-6;
    rates->actuator.lambda_s  = 8.5e-6;
    rates->beta_factor = 0.02;
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.04;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L7: Yaskawa Sigma-7 - Servo Drive STO
 * Dual-channel STO with independent hardware paths
 * Certified SIL 3 / PL e with Category 4 architecture
 * STO response time: < 8 ms (hardwired)
 * ========================================================================= */
void sto_profile_yaskawa_sigma7(STO_Params *params,
                                 STO_SubsystemFailureRates *rates,
                                 STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 87600.0;
    params->mission_time_h = 175200.0;
    params->edm_enabled = true;
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 2.8e-7;
    rates->sensor.lambda_dd = 4.0e-6;
    rates->sensor.lambda_s  = 6.8e-6;
    rates->logic.lambda_du  = 4.5e-8;
    rates->logic.lambda_dd  = 4.3e-6;
    rates->logic.lambda_s   = 8.5e-6;
    rates->actuator.lambda_du = 1.3e-6;
    rates->actuator.lambda_dd = 7.2e-6;
    rates->actuator.lambda_s  = 8.8e-6;
    rates->beta_factor = 0.025;
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.05;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L7: Bosch Rexroth IndraDrive - Safety Technology (option S02)
 * Dual-channel STO with separate enabling paths
 * Certified SIL 3 / PL e, Category 4 per EN ISO 13849-1
 * STO response: 2 ms (fast mode), 20 ms (monitored mode)
 * ========================================================================= */
void sto_profile_bosch_indradrive(STO_Params *params,
                                   STO_SubsystemFailureRates *rates,
                                   STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 87600.0;
    params->mission_time_h = 175200.0;
    params->edm_enabled = true;
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 2.2e-7;
    rates->sensor.lambda_dd = 4.8e-6;
    rates->sensor.lambda_s  = 7.2e-6;
    rates->logic.lambda_du  = 4.2e-8;
    rates->logic.lambda_dd  = 5.2e-6;
    rates->logic.lambda_s   = 9.8e-6;
    rates->actuator.lambda_du = 1.1e-6;
    rates->actuator.lambda_dd = 7.8e-6;
    rates->actuator.lambda_s  = 9.2e-6;
    rates->beta_factor = 0.02;
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.04;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L7: Mitsubishi MR-J4-B - Servo Amplifier STO
 * Dual-channel input with redundancy
 * Achieves SIL 3 / PL e, Category 4 with MELSEC-QS/WS
 * STO response time: < 10 ms
 * ========================================================================= */
void sto_profile_mitsubishi_mrj4(STO_Params *params,
                                  STO_SubsystemFailureRates *rates,
                                  STO_SafetyStatus *status) {
    if (!params || !rates || !status) return;
    sto_params_init(params);
    params->target_sil = SIL_3;
    params->target_pl = PL_e;
    params->category = STO_CAT_4;
    params->num_channels = 2;
    params->proof_test_interval_h = 87600.0;
    params->mission_time_h = 175200.0;
    params->edm_enabled = true;
    sto_rates_init_typical(rates);
    rates->sensor.lambda_du = 2.6e-7;
    rates->sensor.lambda_dd = 4.4e-6;
    rates->sensor.lambda_s  = 7.0e-6;
    rates->logic.lambda_du  = 4.3e-8;
    rates->logic.lambda_dd  = 4.6e-6;
    rates->logic.lambda_s   = 9.0e-6;
    rates->actuator.lambda_du = 1.4e-6;
    rates->actuator.lambda_dd = 7.4e-6;
    rates->actuator.lambda_s  = 9.0e-6;
    rates->beta_factor = 0.025;
    rates->beta_lo = 0.01;
    rates->beta_hi = 0.05;
    sto_compute_safety_status(params, rates, status);
}

/* =========================================================================
 * L8: Weibull Reliability Model for STO Component Degradation
 *
 * R(t) = exp(-(t/eta)^beta)
 * h(t) = (beta/eta) * (t/eta)^(beta-1)
 *
 * beta < 1: infant mortality, beta = 1: constant rate, beta > 1: wear-out
 * ========================================================================= */
double sto_weibull_reliability(double t_hours, double shape, double scale) {
    if (t_hours <= 0.0 || scale <= 0.0 || shape <= 0.0) return 1.0;
    double exponent = pow(t_hours / scale, shape);
    if (exponent > 50.0) return 0.0;
    return exp(-exponent);
}

double sto_weibull_hazard_rate(double t_hours, double shape, double scale) {
    if (t_hours <= 0.0 || scale <= 0.0 || shape <= 0.0) return 0.0;
    double ratio = t_hours / scale;
    if (ratio <= 0.0) return 0.0;
    return (shape / scale) * pow(ratio, shape - 1.0);
}

/* MTTF = eta * Gamma(1 + 1/beta) via Lanczos approximation */
double sto_weibull_mttf(double shape, double scale) {
    if (shape <= 0.0 || scale <= 0.0) return 0.0;
    double gamma_arg = 1.0 + 1.0 / shape;
    if (gamma_arg < 1.0) gamma_arg = 1.0;
    double x = gamma_arg;
    double g = 2.5066282756310002;
    double c[6] = {76.18009172947146, -86.50532032941677,
                   24.01409824083091, -1.231739572450155,
                   0.1208650973866179e-2, -0.5395239384953e-5};
    x -= 1.0;
    double a = 1.000000000190015;
    for (int i = 0; i < 6; i++) a += c[i] / (x + (double)i + 1.0);
    double gamma_val = g * a;
    return scale * gamma_val;
}

/* PFDavg for Weibull-distributed failure times via Simpson integration */
double sto_weibull_pfdavg_time_varying(double shape, double scale,
                                        double proof_test_interval_h) {
    if (shape <= 0.0 || scale <= 0.0 || proof_test_interval_h <= 0.0) return 0.0;
    int n = 200;
    double h = proof_test_interval_h / (double)n;
    double sum = sto_weibull_reliability(0.0, shape, scale) +
                 sto_weibull_reliability(proof_test_interval_h, shape, scale);
    for (int i = 1; i < n; i++) {
        double t = (double)i * h;
        double weight = (i % 2 == 0) ? 2.0 : 4.0;
        sum += weight * sto_weibull_reliability(t, shape, scale);
    }
    double integral = sum * h / 3.0;
    return 1.0 - integral / proof_test_interval_h;
}

/* =========================================================================
 * L8: Stress-Strength Interference Analysis
 *
 * P_failure = P(Strength < Stress)
 * For normal distributions: P_f = Phi(-(mu_S - mu_s) / sqrt(sig_S^2 + sig_s^2))
 * ========================================================================= */
double sto_stress_strength_failure_prob(double mu_strength, double sigma_strength,
                                        double mu_stress, double sigma_stress) {
    double diff = mu_strength - mu_stress;
    double sigma_comb = sqrt(sigma_strength * sigma_strength +
                              sigma_stress * sigma_stress);
    if (sigma_comb <= 0.0) return (diff < 0.0) ? 1.0 : 0.0;
    double z = diff / sigma_comb;
    return 0.5 * (1.0 - erf(z / sqrt(2.0)));
}

double sto_stress_strength_reliability(double mu_strength, double sigma_strength,
                                       double mu_stress, double sigma_stress) {
    return 1.0 - sto_stress_strength_failure_prob(mu_strength, sigma_strength,
                                                   mu_stress, sigma_stress);
}

/* =========================================================================
 * L8: Arrhenius Temperature Acceleration Model
 *
 * lambda(T) = lambda_ref * exp((Ea/k) * (1/T_ref - 1/T))
 *
 * Ea typical: 0.7 eV (semiconductor), 0.4-0.5 eV (electromechanical relay)
 * k = 8.617333e-5 eV/K (Boltzmann constant)
 * T in Kelvin, T_ref = 298K (25 C)
 *
 * Critical for STO gate driver IGBT/MOSFET reliability in hot environments
 * (steel mills, foundries, desert installations).
 * ========================================================================= */
double sto_arrhenius_acceleration(double temp_c, double temp_ref_c,
                                   double activation_energy_ev) {
    double T = temp_c + 273.15;
    double Tref = temp_ref_c + 273.15;
    if (T <= 0.0 || Tref <= 0.0) return 1.0;
    double k = 8.617333262145e-5;
    double exponent = (activation_energy_ev / k) * (1.0 / Tref - 1.0 / T);
    if (exponent > 50.0) return 1e20;
    if (exponent < -50.0) return 0.0;
    return exp(exponent);
}

double sto_temperature_adjusted_lambda(double lambda_ref_25c, double temp_c,
                                        double activation_energy_ev) {
    double acc = sto_arrhenius_acceleration(temp_c, 25.0, activation_energy_ev);
    return lambda_ref_25c * acc;
}

/* =========================================================================
 * L7: STO Safety Profile Comparison Report
 * Outputs a comparison table of all supported industrial drive STO profiles
 * showing SIL/PL achievement, PFDavg, PFH, and architectural margin.
 * ========================================================================= */
void sto_profile_compare_all(void) {
    typedef void (*profile_fn)(STO_Params*, STO_SubsystemFailureRates*, STO_SafetyStatus*);
    struct { const char *name; profile_fn fn; }
    profiles[] = {
        {"Siemens SINAMICS S120",    sto_profile_siemens_s120_safety},
        {"Rockwell Kinetix 5700",    sto_profile_rockwell_kinetix5700},
        {"ABB ACS880",               sto_profile_abb_acs880},
        {"Yaskawa Sigma-7",          sto_profile_yaskawa_sigma7},
        {"Bosch IndraDrive",         sto_profile_bosch_indradrive},
        {"Mitsubishi MR-J4-B",       sto_profile_mitsubishi_mrj4},
    };
    int n = sizeof(profiles) / sizeof(profiles[0]);
    printf("= STO Drive Profile Comparison =\n");
    printf("%-26s %5s %5s %4s  %10s  %10s  %6s\n",
           "Drive", "SIL", "PL", "Cat", "PFDavg", "PFH", "Margin");
    for (int i = 0; i < n; i++) {
        STO_Params params; STO_SubsystemFailureRates rates; STO_SafetyStatus status;
        memset(&params, 0, sizeof(params));
        memset(&rates, 0, sizeof(rates));
        memset(&status, 0, sizeof(status));
        profiles[i].fn(&params, &rates, &status);
        double margin = sto_compute_safety_margin_pct(status.pfdavg, params.target_sil);
        printf("%-26s %5s %5s %4d  %.3e  %.3e  %5.1f%%\n",
               profiles[i].name, sto_sil_name(status.achieved_sil),
               sto_pl_name(status.achieved_pl), (int)params.category,
               status.pfdavg, status.pfh, margin);
    }
}