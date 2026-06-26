#ifndef STO_SAFETY_FUNCTION_H
#define STO_SAFETY_FUNCTION_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STO_SF_STO = 0, STO_SF_SS1 = 1, STO_SF_SS2 = 2,
    STO_SF_SOS = 3, STO_SF_SBC = 4, STO_SF_SLS = 5,
    STO_SF_SDI = 6, STO_SF_SSM = 7, STO_SF_SLA = 8, STO_SF_CUSTOM = 9
} STO_SafetyFunctionType;

typedef enum {
    DEMAND_MODE_LOW = 0, DEMAND_MODE_HIGH = 1, DEMAND_MODE_CONTINUOUS = 2
} STO_DemandMode;

typedef enum {
    VERIFICATION_ANALYTICAL = 0, VERIFICATION_FMECA = 1,
    VERIFICATION_MARKOV = 2, VERIFICATION_FAULT_TREE = 3,
    VERIFICATION_RELIABILITY_BLOCK = 4, VERIFICATION_EMPIRICAL = 5,
    VERIFICATION_HYBRID = 6
} STO_VerificationMethod;

typedef struct {
    STO_SafetyFunctionType type;
    const char *name, *description;
    STO_SIL_Level required_sil;
    STO_PL_Level required_pl;
    STO_DemandMode demand_mode;
    double max_response_time_ms, max_restart_time_ms;
    bool requires_manual_reset, requires_edm;
    int min_channels, min_hft;
    double min_dc, min_sff;
    double proof_test_interval_h, mission_time_h;
    bool fault_reaction_required;
    double process_safety_time_ms;
} STO_SafetyFunctionSpec;

typedef struct {
    double pfdavg, pfh, rrf, mttfd_years, dc_avg, sff;
    int hft;
    STO_SIL_Level achieved_sil;
    STO_PL_Level achieved_pl;
    bool sil_met, pl_met, response_time_met, all_requirements_met;
    int num_channels_used;
    STO_Category category_achieved;
    double safety_availability;
} STO_SafetyVerification;

typedef struct {
    STO_SafetyFunctionSpec spec;
    STO_SubsystemFailureRates rates;
    STO_VerificationMethod method;
    STO_SafetyVerification verification;
    bool verified;
    double verification_timestamp_h;
    const char *verifier_notes;
} STO_SafetyFunction;

typedef struct {
    int num_functions;
    STO_SafetyFunction *functions;
    double overall_pfdavg, overall_pfh;
    STO_SIL_Level overall_sil;
    bool all_functions_verified;
    double weakest_function_margin;
    int function_with_least_margin_index;
} STO_SafetyFunctionSet;

void sto_sf_spec_init_sto(STO_SafetyFunctionSpec *spec);
void sto_sf_spec_init_ss1(STO_SafetyFunctionSpec *spec);
void sto_sf_spec_init_sbc(STO_SafetyFunctionSpec *spec);
int sto_sf_verify(const STO_SafetyFunctionSpec *spec, const STO_SubsystemFailureRates *rates, int num_channels, double actual_response_time_ms, STO_SafetyVerification *result);
int sto_sf_verify_set(STO_SafetyFunctionSet *set);
int sto_sf_fmeca(const STO_SafetyFunctionSpec *spec, const STO_SubsystemFailureRates *rates, double *rpn_per_failure_mode, const char **failure_mode_names, int max_modes);
double sto_sf_rbd_reliability(const STO_SafetyFunctionSpec *spec, double elapsed_time_h, int num_channels, const double *channel_reliabilities);
double sto_sf_safety_availability(double lambda_spurious, double mttr_h);
double sto_sf_required_proof_test_interval(const STO_SafetyFunctionSpec *spec, const STO_ChannelParams *channel, int n_channels, double beta);
double sto_sf_max_demand_rate(double proof_test_interval_h);
double sto_sf_combined_sif_pfdavg(double pfd_sensor, double pfd_logic, double pfd_sto_actuator);
void sto_sf_siemens_sinamics_sto(STO_SafetyFunctionSpec *spec);
void sto_sf_rockwell_kinetix_sto(STO_SafetyFunctionSpec *spec);

#ifdef __cplusplus
}
#endif
#endif
