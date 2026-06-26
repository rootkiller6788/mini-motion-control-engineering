#include <stdio.h>
#include "sto_core.h"
#include "sto_safety_function.h"

int main(void) {
    printf("=== STO Safety Verification Example ===\n\n");

    STO_SubsystemFailureRates rates;
    sto_rates_init_typical(&rates);

    printf("Subsystem Failure Rates:\n");
    printf("  Sensor:  lambda_DU=%.1e, lambda_DD=%.1e, MTTR=%.0f h\n",
           rates.sensor.lambda_du, rates.sensor.lambda_dd, rates.sensor.mttr_hours);
    printf("  Logic:   lambda_DU=%.1e, lambda_DD=%.1e, MTTR=%.0f h\n",
           rates.logic.lambda_du, rates.logic.lambda_dd, rates.logic.mttr_hours);
    printf("  Actuator:lambda_DU=%.1e, lambda_DD=%.1e, MTTR=%.0f h\n",
           rates.actuator.lambda_du, rates.actuator.lambda_dd, rates.actuator.mttr_hours);
    printf("  Beta factor: %.3f (range %.3f-%.3f)\n\n",
           rates.beta_factor, rates.beta_lo, rates.beta_hi);

    /* Compare 1oo1 vs 1oo2 */
    double ldu = rates.sensor.lambda_du + rates.logic.lambda_du + rates.actuator.lambda_du;
    double t1 = 8760.0;
    double pfda_1oo1 = sto_pfdavg_1oo1(ldu, t1);
    double pfda_1oo2 = sto_pfdavg_1oo2(ldu, t1, rates.beta_factor);

    printf("Architecture Comparison (Proof Test = 1 year):\n");
    printf("  1oo1 PFDavg: %.2e  -> %s\n", pfda_1oo1, sto_sil_name(sto_pfdavg_to_sil(pfda_1oo1)));
    printf("  1oo2 PFDavg: %.2e  -> %s\n", pfda_1oo2, sto_sil_name(sto_pfdavg_to_sil(pfda_1oo2)));
    printf("  Safety improvement factor: %.0fx\n\n", pfda_1oo1 / pfda_1oo2);

    /* Verify STO safety function */
    STO_SafetyFunctionSpec sf_spec;
    sto_sf_spec_init_sto(&sf_spec);
    STO_SafetyVerification ver;
    sto_sf_verify(&sf_spec, &rates, 2, 8.0, &ver);

    printf("STO Safety Function Verification:\n");
    printf("  Target SIL: %s  ->  Achieved: %s (%s)\n",
           sto_sil_name(sf_spec.required_sil), sto_sil_name(ver.achieved_sil),
           ver.sil_met ? "MET" : "NOT MET");
    printf("  Target PL: %s  ->  Achieved: %s (%s)\n",
           sto_pl_name(sf_spec.required_pl), sto_pl_name(ver.achieved_pl),
           ver.pl_met ? "MET" : "NOT MET");
    printf("  Response time: 8.0 ms (req <= %.0f ms): %s\n",
           sf_spec.max_response_time_ms, ver.response_time_met ? "MET" : "NOT MET");
    printf("  All requirements: %s\n", ver.all_requirements_met ? "MET" : "NOT MET");
    printf("  Safety Availability: %.4f\n", ver.safety_availability);
    printf("  MTTFd: %.0f years\n", ver.mttfd_years);

    return 0;
}
