/**
 * example_sto_basic.c — STO Basic PFDavg/SIL/PL Verification
 *
 * Demonstrates the complete STO safety function design workflow:
 *   1. Define target safety requirements (SIL, PL)
 *   2. Select subsystem failure rates
 *   3. Compute PFDavg/PFH for selected voting architecture
 *   4. Verify SIL/PL compliance against architectural constraints
 *   5. Output a structured safety verification report
 *
 * Reference: IEC 61800-5-2:2016 §5.2.2, IEC 61508-6:2010 Annex B
 */
#include <stdio.h>
#include <math.h>
#include "sto_core.h"

int main(void) {
    printf("=== STO Basic PFDavg Verification ===\n");
    printf("Reference: IEC 61800-5-2 / IEC 61508-6 / ISO 13849-1\n\n");

    /* --- Step 1: Configure STO parameters --- */
    STO_Params params;
    sto_params_init(&params);
    params.target_sil = SIL_2;
    params.target_pl = PL_d;
    params.category = STO_CAT_3;
    params.num_channels = 2;
    params.proof_test_interval_h = 8760.0;  /* 1 year */

    /* --- Step 2: Initialize typical subsystem failure rates --- */
    STO_SubsystemFailureRates rates;
    sto_rates_init_typical(&rates);

    /* --- Step 3: Compute safety status --- */
    STO_SafetyStatus status;
    int rc = sto_compute_safety_status(&params, &rates, &status);
    if (rc != 0) {
        printf("ERROR: safety status computation failed (code %d)\n", rc);
        return 1;
    }

    /* --- Step 4: Display results --- */
    printf("--- STO Configuration ---\n");
    printf("  Architecture: %d-channel, Category %s\n",
           params.num_channels, sto_category_name(params.category));
    printf("  Proof test interval: %.0f h (%.1f years)\n",
           params.proof_test_interval_h,
           params.proof_test_interval_h / 8760.0);

    printf("\n--- Safety Metrics ---\n");
    printf("  PFDavg = %.3e  |  Target SIL %s  ->  Achieved SIL %s\n",
           status.pfdavg,
           sto_sil_name(params.target_sil),
           sto_sil_name(status.achieved_sil));
    printf("  PFH    = %.3e /h\n", status.pfh);
    printf("  Target PL %s  ->  Achieved PL %s\n",
           sto_pl_name(params.target_pl),
           sto_pl_name(status.achieved_pl));

    /* Step 5: Compute key supporting metrics */
    double ldu = rates.sensor.lambda_du + rates.logic.lambda_du
               + rates.actuator.lambda_du;
    double ldd = rates.sensor.lambda_dd + rates.logic.lambda_dd
               + rates.actuator.lambda_dd;
    double ls  = rates.sensor.lambda_s + rates.logic.lambda_s
               + rates.actuator.lambda_s;
    double sff = sto_compute_sff(ls, ldd, ldu);
    double dc  = sto_compute_dc(ldd, ldu);

    printf("\n--- Supporting Metrics ---\n");
    printf("  SFF = %.2f  (Safe Failure Fraction)\n", sff);
    printf("  DC  = %.2f  (Diagnostic Coverage)\n", dc);
    printf("  HFT = %d     (Hardware Fault Tolerance)\n",
           (params.num_channels >= 2) ? 1 : 0);

    /* Step 6: Compare 1oo1 vs 1oo2 architectures */
    double pfda_1oo1 = sto_pfdavg_1oo1(ldu, params.proof_test_interval_h);
    double pfda_1oo2 = sto_pfdavg_1oo2(ldu, params.proof_test_interval_h,
                                        rates.beta_factor);
    printf("\n--- Architecture Comparison ---\n");
    printf("  1oo1  PFDavg = %.3e  -> SIL %s\n",
           pfda_1oo1, sto_sil_name(sto_pfdavg_to_sil(pfda_1oo1)));
    printf("  1oo2  PFDavg = %.3e  -> SIL %s\n",
           pfda_1oo2, sto_sil_name(sto_pfdavg_to_sil(pfda_1oo2)));
    printf("  Improvement factor = %.1fx\n",
           pfda_1oo1 / (pfda_1oo2 > 0.0 ? pfda_1oo2 : 1e-12));

    /* Step 7: Display architecture constraint check */
    STO_SIL_Level arch_max = sto_max_sil_for_hft_sff(
        (params.num_channels >= 2) ? 1 : 0, sff, SUBSYSTEM_TYPE_B);
    printf("\n--- Architectural Constraint Check (IEC 61508-2) ---\n");
    printf("  Max SIL allowed by HFT+SFF: %s\n", sto_sil_name(arch_max));
    printf("  Achieved SIL after clamping: %s\n",
           sto_sil_name(status.achieved_sil));

    /* Step 8: Safety margin */
    double margin = sto_compute_safety_margin_pct(
        status.pfdavg, params.target_sil);
    printf("\n  Safety margin: %.1f%% below target SIL %s limit\n",
           margin, sto_sil_name(params.target_sil));

    printf("\n=== Verification Complete: %s ===\n",
           status.healthy ? "PASS" : "FAIL (degraded state)");
    return 0;
}
