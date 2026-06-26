/**
 * sto_demo_activation.c — STO Activation Time Sequence Demo
 *
 * Demonstrates the complete timing sequence of an STO activation event:
 *   t=0:      Safety demand signal received
 *   t=t_in:   Input filtering complete
 *   t=t_log:  Logic processing (dual-channel cross-check)
 *   t=t_gate: Gate driver power stage turn-off
 *   t=t_total: Torque removed — motor coasts to stop
 *
 * The demo simulates 10 repetitive STO activation/clear cycles to
 * illustrate worst-case timing analysis and safe distance computation
 * per ISO 13855:2010 formulae.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "sto_core.h"
#include "sto_channel.h"
#include "sto_timing.h"

#define NUM_CYCLES 10
#define APPROACH_SPEED_MM_S 200.0
#define INTRUSION_DIST_MM 100.0

static void print_timing_header(void) {
    printf("%-6s %8s %8s %8s %10s %12s %8s\n",
           "Cycle", "T_in", "T_log", "T_gate", "T_total", "SafeDist", "Pass");
    printf("%-6s %8s %8s %8s %10s %12s %8s\n",
           "-----", "------", "------", "------", "--------", "----------", "-----");
}

static void print_timing_row(int cycle, const STO_TimingBudget *b,
                              double safe_dist, bool pass) {
    printf("%-6d %7.1f %7.1f %7.1f %9.1f %11.0f %7s\n",
           cycle,
           b->t_input_typical_ms,
           b->t_logic_typical_ms,
           b->t_power_typical_ms,
           b->t_total_typical_ms,
           safe_dist,
           pass ? "YES" : "NO");
}

int main(void) {
    printf("=== STO Activation Timing Sequence Demo ===\n");
    printf("Reference: ISO 13855:2010, IEC 61800-5-2:2016 §5.2.2\n\n");

    /* Configure STO timing budget — typical servo drive parameters */
    STO_TimingBudget budget;
    memset(&budget, 0, sizeof(budget));
    budget.t_input_min_ms   = 0.5;
    budget.t_input_max_ms   = 2.0;
    budget.t_input_typical_ms = 1.0;
    budget.t_logic_min_ms   = 1.0;
    budget.t_logic_max_ms   = 5.0;
    budget.t_logic_typical_ms = 3.0;
    budget.t_power_min_ms   = 0.1;
    budget.t_power_max_ms   = 1.0;
    budget.t_power_typical_ms = 0.5;
    budget.t_specified_max_ms = 10.0;  /* per IEC 61800-5-2: < 10 ms for STO */

    sto_timing_compute_budget(&budget);

    printf("STO Timing Budget Configuration:\n");
    printf("  Input filter:   %.1f -- %.1f ms (typ %.1f)\n",
           budget.t_input_min_ms, budget.t_input_max_ms,
           budget.t_input_typical_ms);
    printf("  Logic delay:    %.1f -- %.1f ms (typ %.1f)\n",
           budget.t_logic_min_ms, budget.t_logic_max_ms,
           budget.t_logic_typical_ms);
    printf("  Gate turn-off:  %.1f -- %.1f ms (typ %.1f)\n",
           budget.t_power_min_ms, budget.t_power_max_ms,
           budget.t_power_typical_ms);
    printf("  Specified max:  %.1f ms\n\n", budget.t_specified_max_ms);

    /* Initialize dual-channel STO system */
    STO_DualChannel dc;
    sto_dual_channel_init(&dc, STO_ARCH_1oo2);

    /* Configure cross-monitoring */
    STO_CrossMonitorConfig cm_cfg;
    memset(&cm_cfg, 0, sizeof(cm_cfg));
    cm_cfg.enabled = true;
    cm_cfg.interval_ms = 10.0;
    cm_cfg.discrepancy_triggers_safe_state = true;
    cm_cfg.max_discrepancies = 3;
    sto_cross_monitor_configure(&dc, &cm_cfg);

    /* Run timing analysis cycles */
    print_timing_header();

    double samples_ms[NUM_CYCLES];
    for (int cycle = 0; cycle < NUM_CYCLES; cycle++) {
        /* Simulate STO assertion and measure response */
        sto_dual_channel_assert_sto(&dc);

        /* Worst-case jitter simulation */
        double jitter_in  = 0.5 * ((double)((cycle * 7) % 11) / 10.0);
        double jitter_log = 0.3 * ((double)((cycle * 13) % 7) / 6.0);
        double jitter_pwr = 0.2 * ((double)((cycle * 5) % 9) / 8.0);

        budget.t_input_typical_ms  = budget.t_input_min_ms + jitter_in;
        budget.t_logic_typical_ms  = budget.t_logic_min_ms + jitter_log;
        budget.t_power_typical_ms  = budget.t_power_min_ms + jitter_pwr;

        sto_timing_compute_budget(&budget);
        samples_ms[cycle] = budget.t_total_typical_ms;

        /* Safe distance per ISO 13855: S = K * (t1 + t2) + C */
        double sto_time_s = budget.t_total_typical_ms / 1000.0;
        double safe_dist = sto_timing_safe_distance(
            sto_time_s, 0.050, APPROACH_SPEED_MM_S, INTRUSION_DIST_MM);

        print_timing_row(cycle + 1, &budget, safe_dist,
                         budget.meets_specification);

        /* Clear STO for next cycle */
        sto_dual_channel_clear_sto(&dc);
    }

    /* Summary statistics */
    double mean_ms = sto_timing_mean_response(samples_ms, NUM_CYCLES);
    double std_ms  = sto_timing_stddev_response(samples_ms, NUM_CYCLES);
    double jitter  = sto_timing_compute_jitter(samples_ms, NUM_CYCLES);

    printf("\n--- Timing Statistics ---\n");
    printf("  Mean response:  %.2f ms\n", mean_ms);
    printf("  Std deviation:  %.2f ms\n", std_ms);
    printf("  Jitter (pk-pk): %.2f ms\n", jitter);
    printf("  SIL 3 requirement (<10ms): %s\n",
           mean_ms + 3.0 * std_ms <= 10.0 ? "MET" : "NOT MET");

    /* Compute worst-case safe distance */
    double worst_case_s = budget.t_total_max_ms / 1000.0;
    double worst_dist = sto_timing_safe_distance(
        worst_case_s, 0.050, APPROACH_SPEED_MM_S, INTRUSION_DIST_MM);
    printf("\n--- Safe Distance Calculation (ISO 13855) ---\n");
    printf("  Approach speed:  %.0f mm/s\n", APPROACH_SPEED_MM_S);
    printf("  Stopping time:   %.1f ms (worst case)\n", budget.t_total_max_ms);
    printf("  Intrusion dist:  %.0f mm (ISO 13855 Table 1)\n", INTRUSION_DIST_MM);
    printf("  Safe distance:   %.0f mm (%.2f m)\n", worst_dist, worst_dist/1000.0);
    printf("  Max approach:    %.0f mm/s at %.0f mm safety distance\n",
           sto_timing_max_approach_speed(worst_dist,
               worst_case_s, 0.050, INTRUSION_DIST_MM),
           worst_dist);

    /* Channel skew analysis */
    STO_ChannelTimingPair skew;
    memset(&skew, 0, sizeof(skew));
    skew.tolerance_window_ms = 2.0;  /* set tolerance window before analysis */
    sto_timing_analyze_skew(4.2, 5.1, &skew);
    printf("\n--- Channel Skew Analysis ---\n");
    printf("  Ch A activation: %.1f ms\n", skew.t_ch1_activation_ms);
    printf("  Ch B activation: %.1f ms\n", skew.t_ch2_activation_ms);
    printf("  Delta: %.1f ms (tolerance: %.1f ms): %s\n",
           skew.delta_t_ms, skew.tolerance_window_ms,
           skew.simultaneous_within_tolerance ? "OK" : "FAIL");

    printf("\n=== Demo Complete ===\n");
    return 0;
}
