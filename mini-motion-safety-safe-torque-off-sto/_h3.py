import os
def w(p,c):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p,'w') as f: f.write(c)
    print(f'Ok {p} ({len(c)} chars)')

w('include/sto_safety_function.h', r'''#ifndef STO_SAFETY_FUNCTION_H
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
''')

w('include/sto_edm.h', r'''#ifndef STO_EDM_H
#define STO_EDM_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EDM_STATE_IDLE = 0, EDM_STATE_WAITING_OPEN = 1,
    EDM_STATE_OPEN_CONFIRMED = 2, EDM_STATE_WAITING_CLOSE = 3,
    EDM_STATE_CLOSED_CONFIRMED = 4, EDM_STATE_FAULT_WELDED = 5,
    EDM_STATE_FAULT_TIMEOUT = 6, EDM_STATE_FAULT_WIRING = 7,
    EDM_STATE_DISABLED = 8
} STO_EDM_State;

typedef enum { EDM_NORMALLY_OPEN = 0, EDM_NORMALLY_CLOSED = 1 } STO_EDM_ContactType;

typedef struct {
    int num_contactors;
    STO_EDM_ContactType contact_type;
    double open_timeout_ms, close_timeout_ms, debounce_ms;
    bool enable_on_sto_activation, enable_on_sto_clearing;
    bool latch_on_fault;
    int max_consecutive_faults;
} STO_EDM_Config;

typedef struct {
    int contactor_id;
    const char *name;
    double rated_current_a, rated_voltage_v;
    double mechanical_life_cycles, electrical_life_cycles;
    double b10d_cycles, cycles_accumulated, last_maintenance_h;
    bool feedback_healthy;
} STO_EDM_Contactor;

typedef struct {
    STO_EDM_State state;
    STO_EDM_Config config;
    STO_EDM_Contactor *contactors;
    int num_contactors;
    double sto_activation_timestamp_h;
    double feedback_received_timestamp_h;
    double open_response_ms, close_response_ms;
    bool all_feedback_healthy;
    int consecutive_fault_count;
    double accumulated_on_time_h;
    uint32_t cycle_count;
} STO_EDM_System;

void sto_edm_init(STO_EDM_System *edm, const STO_EDM_Config *config, STO_EDM_Contactor *contactors, int num_contactors);
void sto_edm_on_sto_activated(STO_EDM_System *edm);
void sto_edm_on_sto_cleared(STO_EDM_System *edm);
STO_EDM_State sto_edm_process_feedback(STO_EDM_System *edm, const bool *feedback_signals);
bool sto_edm_is_faulted(const STO_EDM_System *edm);
bool sto_edm_reset(STO_EDM_System *edm);
double sto_edm_contactor_life_remaining_pct(const STO_EDM_Contactor *c);
double sto_edm_contactor_b10d_effective(const STO_EDM_Contactor *c, double load_factor, double freq_factor, double env_factor);
double sto_edm_proof_test_interval(const STO_EDM_Contactor *c, double annual_operations);
double sto_edm_contactor_pfdavg(const STO_EDM_Contactor *c, double cycles_per_hour, double proof_test_interval_h);
bool sto_edm_is_required(STO_Category category, bool has_external_contactors);
const char *sto_edm_state_name(STO_EDM_State state);
const char *sto_edm_contact_type_name(STO_EDM_ContactType type);

#ifdef __cplusplus
}
#endif
#endif
''')
