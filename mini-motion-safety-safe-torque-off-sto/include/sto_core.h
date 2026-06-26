#ifndef STO_CORE_H
#define STO_CORE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/* L1: Core type definitions for Safe Torque Off (STO) */
typedef enum { STO_ACTIVATION_HARDWARE_INPUT=0, STO_ACTIVATION_NETWORK_SAFE=1, STO_ACTIVATION_INTERNAL_FAULT=2, STO_ACTIVATION_MANUAL_SWITCH=3, STO_ACTIVATION_SAFETY_CPU=4 } STO_ActivationMode;
typedef enum { STO_STATE_IDLE=0, STO_STATE_ACTIVE=1, STO_STATE_FAULTED=2, STO_STATE_SAFE=3, STO_STATE_INIT=4, STO_STATE_SELF_TEST=5, STO_STATE_DEGRADED=6, STO_STATE_RESTART_INHIBIT=7 } STO_State;
typedef enum { SIL_NONE=0, SIL_1=1, SIL_2=2, SIL_3=3, SIL_4=4 } STO_SIL_Level;
typedef enum { PL_NONE=0, PL_a=1, PL_b=2, PL_c=3, PL_d=4, PL_e=5 } STO_PL_Level;
typedef enum { STO_CAT_B=0, STO_CAT_1=1, STO_CAT_2=2, STO_CAT_3=3, STO_CAT_4=4 } STO_Category;
typedef enum { DC_NONE=0, DC_LOW=1, DC_MEDIUM=2, DC_HIGH=3, DC_VERY_HIGH=4 } STO_DiagnosticCoverageClass;
typedef enum { SUBSYSTEM_TYPE_A=0, SUBSYSTEM_TYPE_B=1 } STO_SubsystemType;
typedef enum { SAFE_STOP_MODE_STO=0, SAFE_STOP_MODE_SS1=1, SAFE_STOP_MODE_SS2=2, SAFE_STOP_MODE_SOS=3, SAFE_STOP_MODE_SBC=4 } STO_SafeStopMode;

/* L1: Core data structures */
typedef struct { STO_SIL_Level target_sil; STO_PL_Level target_pl; STO_Category category; int num_channels; double proof_test_interval_h; double mission_time_h; bool demand_mode_high; bool has_electromechanical_components; bool edm_enabled; } STO_Params;
typedef struct { double lambda_du,lambda_dd,lambda_s,diagnostic_coverage,mttfd_hours,proof_test_coverage,mttr_hours; } STO_ChannelParams;
typedef struct { STO_ChannelParams sensor,logic,actuator; double beta_factor,beta_lo,beta_hi; } STO_SubsystemFailureRates;
typedef struct { double t_input_ms,t_logic_ms,t_gate_driver_ms,t_total_ms,t_measured_ms; bool within_tolerance; } STO_ResponseTime;
typedef struct { STO_State state; STO_ActivationMode last_activation; double activation_timestamp_h,deactivation_timestamp_h,accumulated_sto_time_h; uint32_t demand_count,successful_stops,fault_count; bool healthy,restart_inhibited; double pfdavg,pfh; STO_SIL_Level achieved_sil; STO_PL_Level achieved_pl; } STO_SafetyStatus;
typedef struct { int separation_score,diversity_score,complexity_score,analysis_score,procedures_score,competence_score,environmental_control_score,environmental_testing_score,total_score,max_possible_score; double beta_estimated,beta_intrinsic; } STO_CCF_Assessment;

/* L4: SIL/PL mapping functions */
double sto_sil_to_pfdavg_max(STO_SIL_Level sil);
double sto_sil_to_pfh_max(STO_SIL_Level sil);
double sto_sil_to_rrf(STO_SIL_Level sil);
STO_SIL_Level sto_pfdavg_to_sil(double pfdavg);
STO_SIL_Level sto_pfh_to_sil(double pfh);
double sto_pl_to_mttfd_min_years(STO_PL_Level pl);
double sto_pl_to_dcavg_min(STO_PL_Level pl);
STO_Category sto_pl_to_min_category(STO_PL_Level pl);
STO_SIL_Level sto_pl_to_equivalent_sil(STO_PL_Level pl);
STO_PL_Level sto_sil_to_equivalent_pl(STO_SIL_Level sil);

/* L4: SFF, DC, HFT/SIL architectural constraints */
double sto_compute_sff(double ls,double ldd,double ldu);
double sto_compute_dc(double ldd,double ldu);
STO_SIL_Level sto_max_sil_for_hft_sff(int hft,double sff,STO_SubsystemType t);
int sto_min_hft_for_sil(STO_SIL_Level target,double sff,STO_SubsystemType t);

/* L5: PFDavg formulas for all voting architectures */
double sto_pfdavg_1oo1(double ldu,double t1);
double sto_pfdavg_1oo2(double ldu,double t1,double beta);
double sto_pfdavg_2oo3(double ldu,double t1,double beta);
double sto_pfdavg_2oo2(double ldu,double t1);
double sto_pfdavg_2oo4(double ldu,double t1,double beta);
double sto_pfdavg_3oo4(double ldu,double t1,double beta);
double sto_pfdavg_general(int m,int n,double ldu,double t1,double beta);
double sto_pfdavg_with_proof_test_coverage(double ldu,double t1,double pct,double tm);

/* L5: PFH formulas for high-demand/continuous mode */
double sto_pfh_1oo1(double ldu);
double sto_pfh_1oo2(double ldu,double mttr,double beta);
double sto_pfh_2oo3(double ldu,double mttr,double beta);
double sto_pfh_2oo4(double ldu,double mttr,double beta);

/* L4: MTTFd computation */
double sto_compute_mttfd(const STO_ChannelParams *ch);
double sto_hft_equivalent_failure_rate(double lambda_du, int hft);
double sto_mttfd_system_symmetric(double mttfd_ch, int n_ch, double beta);

/* L2: Name/string functions */
const char *sto_state_name(STO_State s);
const char *sto_sil_name(STO_SIL_Level sil);
const char *sto_pl_name(STO_PL_Level pl);
const char *sto_category_name(STO_Category cat);
const char *sto_safe_stop_mode_name(STO_SafeStopMode mode);
const char *sto_activation_mode_name(STO_ActivationMode mode);

/* L2/L5: Parameter validation and safety status */
bool sto_validate_parameters(const STO_Params *p);
int sto_compute_safety_status(const STO_Params *p,const STO_SubsystemFailureRates *r,STO_SafetyStatus *s);
void sto_params_init(STO_Params *p);
void sto_rates_init_typical(STO_SubsystemFailureRates *r);

/* L5: CCF assessment (IEC 61508-6 Annex D) */
void sto_ccf_assess(const STO_CCF_Assessment *a,double *beta);
void sto_ccf_init_typical(STO_CCF_Assessment *a);

/* L8: Markov model and time-varying analysis */
double sto_pfdavg_1oo2_markov(double ldu,double t1,double tf,double dt);
double sto_pfd_1oo2_instantaneous(double ldu,double t,double t1);
double sto_pfdavg_time_varying_1oo1(double lambda_du, double t);

/* L5: Spurious Trip Rate (STR) */
double sto_str_1oo1(double ls);
double sto_str_1oo2(double ls,double ldd,double beta);
double sto_str_2oo3(double ls,double ldd,double beta);

/* L8: Bayesian reliability update */
double sto_bayesian_update_failure_rate(double prior,double uncert,int n,int k,double T);

/* L8: SIL confidence analysis */
double sto_sil_confidence(double pfd,double sigma,STO_SIL_Level target);

/* L5: Optimal proof test interval (golden-section search) */
double sto_optimal_proof_test_interval(double ldu,double beta,int n,double cpt,double cdf,double tmin,double tmax);

/* L8: Lifecycle cost analysis */
typedef struct { double capex_per_channel,opex_per_year_per_channel,cost_per_proof_test,cost_per_dangerous_failure,cost_per_spurious_trip,discount_rate; int lifecycle_years; } STO_LifecycleCostParams;
typedef struct { double pfdavg_mean,pfdavg_stddev,pfdavg_70pct_upper,pfdavg_90pct_upper,pfdavg_95pct_upper,sil_achieved_90pct_confidence; } STO_MonteCarloResult;
double sto_lifecycle_total_cost(const STO_LifecycleCostParams *p,int n,double pfda,double str,double t1);
void sto_lifecycle_params_init(STO_LifecycleCostParams *p);
int sto_monte_carlo_pfdavg(double ldun,double ldus,double t1,double bn,double bs,int nc,int ns,STO_MonteCarloResult *r);

/* L8: Design verification */
typedef struct { bool hft_sufficient,dc_sufficient,proof_test_interval_ok,channel_independence,response_time_ok,restart_prevention_ok,edm_if_required,documentation_complete; int num_checks_passed,num_checks_total; } STO_DesignChecklist;
int sto_design_verify_checklist(const STO_Params *p,const STO_SubsystemFailureRates *r,double art,double pst,STO_DesignChecklist *c);
int sto_verify_pfh_continuous(const STO_SubsystemFailureRates *r,int nc,STO_SIL_Level tsil,double *margin);

/* L5: PFH helper */
double sto_pfh_total_from_components(double pfh_s, double pfh_l, double pfh_a);

#ifdef __cplusplus
}
#endif


/* Utility helpers */
const char *sto_format_pfdavg(double pfd, char *buf, int sz);
double sto_compute_target_pfdavg_for_sil(STO_SIL_Level sil);
bool sto_check_sil_achieved(double pfd, STO_SIL_Level t);
double sto_compute_safety_margin_pct(double pfd, STO_SIL_Level t);


/*
 * STO Safety Function Overview:
 *
 * Safe Torque Off (STO) is a safety sub-function defined in IEC 61800-5-2:2016
 * that prevents the drive from producing torque-generating energy to the motor.
 * It operates on the de-energize-to-safe principle.
 *
 * Key standards referenced:
 *   - IEC 61800-5-2:2016 (PDS Safety Requirements)
 *   - IEC 61508:2010 Parts 1-7 (Functional Safety)
 *   - IEC 61511:2016 (Process Industry SIS)
 *   - ISO 13849-1:2015 (Safety-related Parts of Control Systems)
 *   - IEC 60204-1:2016 (Safety of Machinery - Electrical Equipment)
 *   - IEC 62061:2021 (Safety of Machinery - Functional Safety)
 *
 * STO is typically implemented as a dual-channel architecture with
 * cross-monitoring (ISO 13849-1 Category 3 or 4). Common applications
 * include servo drives, VFDs, and integrated motor-drive safety systems.
 *
 * The de-energize-to-trip (DETT) principle ensures that even in the
 * event of a power supply failure, torque is removed from the motor.
 * This is the fundamental fail-safe behavior of the STO function.
 */

#endif
