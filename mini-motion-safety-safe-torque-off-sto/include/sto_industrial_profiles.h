/**
 * sto_industrial_profiles.h - Industrial Drive STO Safety Profiles (L7/L8)
 *
 * Provides pre-configured STO safety parameters for major industrial
 * servo/VFD drive families. Each profile embeds manufacturer-specific
 * failure rate data from publicly available FMEDA reports.
 *
 * Reference:
 *   - IEC 61800-5-2:2016 (PDS Safety Requirements)
 *   - IEC 61508-6:2010 Annex B (PFDavg Formulas)
 *   - ISO 13849-1:2015 (Safety-related Parts of Control Systems)
 */

#ifndef STO_INDUSTRIAL_PROFILES_H
#define STO_INDUSTRIAL_PROFILES_H

#include "sto_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* L7: Industrial Drive STO Profiles */
void sto_profile_siemens_s120_safety(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_rockwell_kinetix5700(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_abb_acs880(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_yaskawa_sigma7(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_bosch_indradrive(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_mitsubishi_mrj4(STO_Params *params,
    STO_SubsystemFailureRates *rates, STO_SafetyStatus *status);
void sto_profile_compare_all(void);

/* L8: Weibull Reliability Model */
double sto_weibull_reliability(double t_hours, double shape, double scale);
double sto_weibull_hazard_rate(double t_hours, double shape, double scale);
double sto_weibull_mttf(double shape, double scale);
double sto_weibull_pfdavg_time_varying(double shape, double scale,
    double proof_test_interval_h);

/* L8: Stress-Strength Interference Analysis */
double sto_stress_strength_failure_prob(double mu_strength, double sigma_strength,
    double mu_stress, double sigma_stress);
double sto_stress_strength_reliability(double mu_strength, double sigma_strength,
    double mu_stress, double sigma_stress);

/* L8: Arrhenius Temperature Acceleration Model */
double sto_arrhenius_acceleration(double temp_c, double temp_ref_c,
    double activation_energy_ev);
double sto_temperature_adjusted_lambda(double lambda_ref_25c, double temp_c,
    double activation_energy_ev);

#ifdef __cplusplus
}
#endif

#endif /* STO_INDUSTRIAL_PROFILES_H */
