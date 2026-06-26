#include "sto_safety_function.h"
#include "sto_core.h"
#include <math.h>
#include <string.h>

void sto_sf_spec_init_sto(STO_SafetyFunctionSpec *spec) {
    if (!spec) return;
    memset(spec, 0, sizeof(*spec));
    spec->type = STO_SF_STO;
    spec->name = "Safe Torque Off (STO)";
    spec->description = "Immediate removal of motor torque. Motor coasts to stop.";
    spec->required_sil = SIL_2;
    spec->required_pl = PL_d;
    spec->demand_mode = DEMAND_MODE_LOW;
    spec->max_response_time_ms = 10.0;
    spec->max_restart_time_ms = 500.0;
    spec->requires_manual_reset = false;
    spec->requires_edm = false;
    spec->min_channels = 1;
    spec->min_hft = 0;
    spec->min_dc = 0.60;
    spec->min_sff = 0.60;
    spec->proof_test_interval_h = 8760.0;
    spec->mission_time_h = 175200.0;
    spec->fault_reaction_required = true;
    spec->process_safety_time_ms = 100.0;
}

void sto_sf_spec_init_ss1(STO_SafetyFunctionSpec *spec) {
    sto_sf_spec_init_sto(spec);
    spec->type = STO_SF_SS1;
    spec->name = "Safe Stop 1 (SS1)";
    spec->description = "Controlled deceleration followed by STO after time delay.";
    spec->max_response_time_ms = 2000.0;
    spec->requires_edm = true;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.90;
}

void sto_sf_spec_init_sbc(STO_SafetyFunctionSpec *spec) {
    sto_sf_spec_init_sto(spec);
    spec->type = STO_SF_SBC;
    spec->name = "Safe Brake Control (SBC)";
    spec->description = "Control of external holding brake for safety purposes.";
    spec->requires_edm = true;
    spec->min_channels = 2;
    spec->min_hft = 1;
}

int sto_sf_verify(const STO_SafetyFunctionSpec *spec,
                   const STO_SubsystemFailureRates *rates,
                   int num_channels, double actual_response_time_ms,
                   STO_SafetyVerification *result) {
    if (!spec || !rates || !result) return -1;
    memset(result, 0, sizeof(*result));

    double ldu = rates->sensor.lambda_du + rates->logic.lambda_du + rates->actuator.lambda_du;
    double ldd = rates->sensor.lambda_dd + rates->logic.lambda_dd + rates->actuator.lambda_dd;
    double ls = rates->sensor.lambda_s + rates->logic.lambda_s + rates->actuator.lambda_s;
    double beta = rates->beta_factor;

    int hft = (num_channels >= 2) ? 1 : 0;
    result->hft = hft;
    result->sff = sto_compute_sff(ls, ldd, ldu);
    result->dc_avg = sto_compute_dc(ldd, ldu);

    if (spec->demand_mode == DEMAND_MODE_HIGH || spec->demand_mode == DEMAND_MODE_CONTINUOUS) {
        if (num_channels == 1) {
            result->pfh = sto_pfh_1oo1(ldu);
        } else {
            double mttr = (rates->sensor.mttr_hours + rates->logic.mttr_hours +
                           rates->actuator.mttr_hours) / 3.0;
            result->pfh = sto_pfh_1oo2(ldu, mttr, beta);
        }
        result->pfdavg = result->pfh * spec->proof_test_interval_h;
    } else {
        if (num_channels == 1) {
            result->pfdavg = sto_pfdavg_1oo1(ldu, spec->proof_test_interval_h);
        } else {
            result->pfdavg = sto_pfdavg_1oo2(ldu, spec->proof_test_interval_h, beta);
        }
        result->pfh = result->pfdavg / spec->proof_test_interval_h;
    }

    result->rrf = (result->pfdavg > 0.0) ? 1.0 / result->pfdavg : 1e10;
    if (ldu > 0.0) result->mttfd_years = 1.0 / ldu / 8760.0;
    else result->mttfd_years = 1e6;

    STO_SIL_Level computed_sil;
    if (spec->demand_mode == DEMAND_MODE_HIGH || spec->demand_mode == DEMAND_MODE_CONTINUOUS)
        computed_sil = sto_pfh_to_sil(result->pfh);
    else
        computed_sil = sto_pfdavg_to_sil(result->pfdavg);

    STO_SIL_Level arch_max = sto_max_sil_for_hft_sff(hft, result->sff, SUBSYSTEM_TYPE_B);
    result->achieved_sil = (computed_sil < arch_max) ? computed_sil : arch_max;
    result->achieved_pl = sto_sil_to_equivalent_pl(result->achieved_sil);

    if (num_channels >= 2 && result->dc_avg >= 0.99) result->category_achieved = STO_CAT_4;
    else if (num_channels >= 2 && result->dc_avg >= 0.90) result->category_achieved = STO_CAT_3;
    else if (num_channels >= 2) result->category_achieved = STO_CAT_2;
    else if (result->dc_avg >= 0.60) result->category_achieved = STO_CAT_2;
    else result->category_achieved = STO_CAT_1;

    result->sil_met = (result->achieved_sil >= spec->required_sil);
    result->pl_met = (result->achieved_pl >= spec->required_pl);
    result->response_time_met = (actual_response_time_ms <= spec->max_response_time_ms);
    result->num_channels_used = num_channels;

    double lambda_spurious = ls + ldd;
    if (lambda_spurious > 0.0) {
        double mttr = (rates->sensor.mttr_hours + rates->logic.mttr_hours +
                       rates->actuator.mttr_hours) / 3.0;
        result->safety_availability = 1.0 / (1.0 + lambda_spurious * mttr);
    } else {
        result->safety_availability = 1.0;
    }

    result->all_requirements_met = result->sil_met && result->pl_met &&
                                    result->response_time_met;
    return 0;
}

int sto_sf_verify_set(STO_SafetyFunctionSet *set) {
    if (!set || !set->functions || set->num_functions <= 0) return -1;
    set->overall_pfdavg = 0.0;
    set->overall_pfh = 0.0;
    set->all_functions_verified = true;
    set->weakest_function_margin = 1e10;

    for (int i = 0; i < set->num_functions; i++) {
        set->overall_pfdavg += set->functions[i].verification.pfdavg;
        set->overall_pfh += set->functions[i].verification.pfh;
        if (!set->functions[i].verified) set->all_functions_verified = false;
        double margin = set->functions[i].verification.pfdavg /
                        sto_sil_to_pfdavg_max(set->functions[i].spec.required_sil);
        if (margin < set->weakest_function_margin) {
            set->weakest_function_margin = margin;
            set->function_with_least_margin_index = i;
        }
    }
    set->overall_sil = sto_pfdavg_to_sil(set->overall_pfdavg);
    return 0;
}

int sto_sf_fmeca(const STO_SafetyFunctionSpec *spec,
                  const STO_SubsystemFailureRates *rates,
                  double *rpn_per_failure_mode, const char **failure_mode_names,
                  int max_modes) {
    if (!spec || !rates || !rpn_per_failure_mode || max_modes <= 0) return -1;

    const char *modes[] = {
        "Relay contact weld (sensor)",
        "Relay coil open circuit (sensor)",
        "Logic processor failure (safety CPU)",
        "Gate driver IGBT short circuit",
        "Gate driver MOSFET open circuit",
        "STO input signal loss",
        "Power supply failure (gate drive)",
        "Cross-monitoring discrepancy",
        "EDM feedback timeout",
        "Firmware watchdog timeout"
    };
    double severity[] = {9,8,10,8,7,6,7,7,8,9};
    double occurrence[] = {2,4,1,2,3,3,4,3,5,2};
    double detection[] = {1,2,1,2,3,4,3,2,3,1};

    int n = (max_modes < 10) ? max_modes : 10;
    for (int i = 0; i < n; i++) {
        rpn_per_failure_mode[i] = severity[i] * occurrence[i] * detection[i];
        if (failure_mode_names) failure_mode_names[i] = modes[i];
    }
    return n;
}

double sto_sf_rbd_reliability(const STO_SafetyFunctionSpec *spec,
                               double elapsed_time_h, int num_channels,
                               const double *channel_reliabilities) {
    if (!spec || !channel_reliabilities || num_channels <= 0) return 0.0;
    double fail_prob = 1.0;
    for (int i = 0; i < num_channels; i++) {
        fail_prob *= (1.0 - channel_reliabilities[i]);
    }
    (void)elapsed_time_h;
    return 1.0 - fail_prob;
}

double sto_sf_safety_availability(double lambda_spurious, double mttr_h) {
    if (lambda_spurious <= 0.0) return 1.0;
    if (mttr_h <= 0.0) return 0.0;
    double mttf = 1.0 / lambda_spurious;
    return mttf / (mttf + mttr_h);
}

double sto_sf_required_proof_test_interval(const STO_SafetyFunctionSpec *spec,
                                            const STO_ChannelParams *channel,
                                            int n_channels, double beta) {
    if (!spec || !channel || channel->lambda_du <= 0.0) return 0.0;
    double pfd_target = sto_sil_to_pfdavg_max(spec->required_sil);

    if (n_channels >= 2) {
        double ldu = channel->lambda_du;
        double num = 3.0 * (pfd_target - beta * ldu);
        double denom = (1.0 - beta) * (1.0 - beta) * ldu * ldu;
        if (denom <= 0.0 || num <= 0.0) return 0.0;
        return sqrt(num / denom);
    } else {
        return 2.0 * pfd_target / channel->lambda_du;
    }
}

double sto_sf_max_demand_rate(double proof_test_interval_h) {
    if (proof_test_interval_h <= 0.0) return 0.0;
    return 2.0 / proof_test_interval_h;
}

double sto_sf_combined_sif_pfdavg(double pfd_sensor, double pfd_logic,
                                    double pfd_sto_actuator) {
    return pfd_sensor + pfd_logic + pfd_sto_actuator;
}

void sto_sf_siemens_sinamics_sto(STO_SafetyFunctionSpec *spec) {
    sto_sf_spec_init_sto(spec);
    spec->name = "SINAMICS S120 STO via F-DI (Siemens)";
    spec->description = "SINAMICS S120 Extended Safety Functions: STO with fail-safe digital inputs. Dual-channel, SIL 3 / PL e capable. Response time < 10 ms.";
    spec->required_sil = SIL_3;
    spec->required_pl = PL_e;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.99;
    spec->max_response_time_ms = 10.0;
}

void sto_sf_rockwell_kinetix_sto(STO_SafetyFunctionSpec *spec) {
    sto_sf_spec_init_sto(spec);
    spec->name = "Kinetix 5700 STO with GuardLogix (Rockwell)";
    spec->description = "Kinetix 5700 Safe Torque Off via hardwired safety inputs or GuardLogix CIP Safety. SIL 3 / PL e with dual-channel architecture. Response time < 12 ms.";
    spec->required_sil = SIL_3;
    spec->required_pl = PL_e;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.99;
    spec->max_response_time_ms = 12.0;
}

void sto_sf_spec_init_sls(STO_SafetyFunctionSpec *spec) {
    if (!spec) return;
    sto_sf_spec_init_sto(spec);
    spec->type = STO_SF_SLS;
    spec->name = "Safely-Limited Speed (SLS)";
    spec->description = "Monitors motor speed and triggers STO if speed exceeds safe limit.";
    spec->requires_edm = false;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.90;
    spec->max_response_time_ms = 50.0;
}

void sto_sf_spec_init_sdi(STO_SafetyFunctionSpec *spec) {
    if (!spec) return;
    sto_sf_spec_init_sto(spec);
    spec->type = STO_SF_SDI;
    spec->name = "Safe Direction (SDI)";
    spec->description = "Prevents motor motion in the unsafe direction.";
    spec->requires_edm = false;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.90;
}

void sto_sf_spec_init_ssm(STO_SafetyFunctionSpec *spec) {
    if (!spec) return;
    sto_sf_spec_init_sto(spec);
    spec->type = STO_SF_SSM;
    spec->name = "Safe Speed Monitor (SSM)";
    spec->description = "Outputs a safe signal when motor speed is below a safe limit.";
    spec->requires_edm = false;
    spec->min_channels = 2;
    spec->min_hft = 1;
    spec->min_dc = 0.90;
}

bool sto_sf_verify_pl_requirements(const STO_SafetyVerification *ver, STO_PL_Level target) {
    if (!ver) return false;
    double dc_req = 0.0, mttfd_req = 0.0;
    switch (target) {
        case PL_e: dc_req = 0.90; mttfd_req = 30.0; break;
        case PL_d: dc_req = 0.60; mttfd_req = 10.0; break;
        case PL_c: dc_req = 0.60; mttfd_req = 10.0; break;
        case PL_b: dc_req = 0.0; mttfd_req = 3.0; break;
        case PL_a: return true;
        default: return false;
    }
    return ver->dc_avg >= dc_req && ver->mttfd_years >= mttfd_req && ver->pl_met;
}

void sto_sf_pfh_breakdown(const STO_SubsystemFailureRates *rates, int n_channels,
                           double *pfh_sensor, double *pfh_logic, double *pfh_actuator,
                           double *pfh_total) {
    if (!rates || !pfh_sensor || !pfh_logic || !pfh_actuator || !pfh_total) return;
    double beta = rates->beta_factor;
    if (n_channels >= 2) {
        double mttr = (rates->sensor.mttr_hours + rates->logic.mttr_hours +
                       rates->actuator.mttr_hours) / 3.0;
        *pfh_sensor = 2.0 * pow((1.0 - beta) * rates->sensor.lambda_du, 2.0) * mttr
                      + beta * rates->sensor.lambda_du;
        *pfh_logic = 2.0 * pow((1.0 - beta) * rates->logic.lambda_du, 2.0) * mttr
                     + beta * rates->logic.lambda_du;
        *pfh_actuator = 2.0 * pow((1.0 - beta) * rates->actuator.lambda_du, 2.0) * mttr
                        + beta * rates->actuator.lambda_du;
    } else {
        *pfh_sensor = rates->sensor.lambda_du;
        *pfh_logic = rates->logic.lambda_du;
        *pfh_actuator = rates->actuator.lambda_du;
    }
    *pfh_total = *pfh_sensor + *pfh_logic + *pfh_actuator;
}

void sto_sf_subsystem_sil_alloc(double pfd_system, STO_SIL_Level system_sil,
                                 double *pfd_sensor, double *pfd_logic, double *pfd_actuator) {
    double pfd_max = sto_sil_to_pfdavg_max(system_sil);
    double pfd_per = pfd_max / 3.0;
    if (pfd_sensor) *pfd_sensor = pfd_per;
    if (pfd_logic) *pfd_logic = pfd_per;
    if (pfd_actuator) *pfd_actuator = pfd_per;
    (void)pfd_system;
}

int sto_sf_validate_iso13849(const STO_SafetyFunctionSpec *spec,
                              const STO_SafetyVerification *ver, bool *basic_safety,
                              bool *well_tried, bool *single_fault, bool *fault_accumulation) {
    if (!spec || !ver || !basic_safety || !well_tried || !single_fault || !fault_accumulation)
        return -1;
    *basic_safety = (ver->category_achieved >= STO_CAT_B);
    *well_tried = (ver->category_achieved >= STO_CAT_1);
    *single_fault = (ver->category_achieved >= STO_CAT_3);
    *fault_accumulation = (ver->category_achieved >= STO_CAT_4);
    return 0;
}
