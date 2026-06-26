/**
 * @example example_cnc_point_to_point.c
 * @brief CNC Point-to-Point Positioning — Trapezoidal and S-Curve Comparison
 *
 * Demonstrates trajectory planning for a CNC machine axis performing
 * a point-to-point move. Compares trapezoidal vs. S-curve profiles
 * for vibration reduction in high-precision machining.
 *
 * L6 — Canonical Problem: Point-to-Point Rest-to-Rest Motion
 * L7 — Industrial Application: CNC Machining (FANUC, Siemens Sinumerik)
 *
 * Reference:
 *   Suh, S.H. et al. (2008). Theory and Design of CNC Systems, Ch. 3.
 *   Siemens Sinumerik 840D — Motion Control Function Manual
 */

#include "trapezoidal_profile.h"
#include "scurve_profile.h"
#include "profile_generator.h"
#include <stdio.h>
#include <math.h>

int main(void) {
    printf("==========================================================\n");
    printf("  CNC Point-to-Point Positioning Demo\n");
    printf("  Trapezoidal vs S-Curve Profile Comparison\n");
    printf("==========================================================\n\n");

    /*
     * Scenario: CNC X-axis moves from X=0 to X=250 mm
     *
     * Axis parameters (simulating a mid-size CNC machine):
     *   v_max = 500 mm/s  (30 m/min rapid traverse)
     *   a_max = 2000 mm/s² (≈ 0.2G)
     *   j_max = 50000 mm/s³ (jerk limit for smooth motion)
     */

    double start_pos = 0.0;
    double target_pos = 250.0;  /* 250 mm move */
    double v_max = 500.0;       /* 500 mm/s */
    double a_max = 2000.0;      /* 2000 mm/s² */
    double j_max = 50000.0;     /* 50000 mm/s³ */

    /* ====================================================================
     * Profile 1: Trapezoidal
     * ==================================================================== */
    printf("--- Trapezoidal Profile ---\n");

    mp_trap_profile_t trap;
    mp_trap_init(&trap);
    mp_trap_set_motion(&trap, start_pos, target_pos, 0.0, 0.0, v_max, a_max, a_max);
    mp_trap_compute(&trap);

    char dump_buf[1024];
    mp_trap_dump(&trap, dump_buf, sizeof(dump_buf));
    printf("%s\n", dump_buf);

    /* Evaluate trajectory at sample points */
    printf("\nTrapezoidal trajectory samples:\n");
    printf("  Time [s]  Position [mm]  Velocity [mm/s]  Accel [mm/s²]\n");
    printf("  --------  -------------  ---------------  --------------\n");

    int n_samples = 20;
    for (int i = 0; i <= n_samples; i++) {
        double t = (double)i / n_samples * trap.t_total;
        mp_trajectory_point_t pt = mp_trap_evaluate(&trap, t);
        printf("  %8.4f  %13.2f  %15.2f  %14.2f\n",
               t, pt.position, pt.velocity, pt.acceleration);
    }

    /* ====================================================================
     * Profile 2: S-Curve (Jerk-Limited)
     * ==================================================================== */
    printf("\n\n--- S-Curve Profile ---\n");

    mp_scurve_profile_t scurve;
    mp_scurve_init(&scurve);
    mp_scurve_set_motion(&scurve, start_pos, target_pos, 0.0, 0.0,
                          v_max, a_max, a_max, j_max);
    mp_scurve_compute(&scurve);

    char dump_buf2[2048];
    mp_scurve_dump(&scurve, dump_buf2, sizeof(dump_buf2));
    printf("%s\n", dump_buf2);

    /* Evaluate S-curve trajectory */
    printf("\nS-Curve trajectory samples:\n");
    printf("  Time [s]  Position [mm]  Velocity [mm/s]  Accel [mm/s²]  Jerk [mm/s³]\n");
    printf("  --------  -------------  ---------------  --------------  ------------\n");

    for (int i = 0; i <= n_samples; i++) {
        double t = (double)i / n_samples * scurve.t_total;
        mp_trajectory_point_t pt = mp_scurve_evaluate(&scurve, t);
        printf("  %8.4f  %13.2f  %15.2f  %14.2f  %12.2f\n",
               t, pt.position, pt.velocity, pt.acceleration, pt.jerk);
    }

    /* ====================================================================
     * Comparison Analysis
     * ==================================================================== */
    printf("\n\n--- Comparison Analysis ---\n");
    printf("  Parameter              Trapezoidal    S-Curve        Ratio\n");
    printf("  ---------------------- -------------- -------------- ------\n");
    printf("  Total time [s]         %14.4f %14.4f %6.2f\n",
           trap.t_total, scurve.t_total,
           scurve.t_total / trap.t_total);
    printf("  Peak velocity [mm/s]   %14.2f %14.2f\n",
           trap.v_peak, scurve.v_peak);
    printf("  Peak accel [mm/s²]     %14.2f %14.2f\n",
           trap.acceleration, scurve.a_peak);
    printf("  RMS velocity [mm/s]    %14.2f %14.2f\n",
           mp_trap_rms_velocity(&trap),
           sqrt(mp_scurve_total_distance(&scurve) / scurve.t_total));  /* avg velocity */
    printf("  Jerk energy [mm²/s⁵]  %14.2f %14.2f\n",
           0.0, mp_scurve_jerk_energy(&scurve));

    printf("\n");
    printf("  Analysis:\n");
    printf("  - S-curve adds %.1f%% time penalty for jerk-limited smoothness.\n",
           (scurve.t_total / trap.t_total - 1.0) * 100.0);
    printf("  - S-curve jerk energy = %.0f mm²/s⁵ (zero for trapezoidal).\n",
           mp_scurve_jerk_energy(&scurve));
    printf("  - For CNC finish passes, S-curve reduces vibration and improves\n");
    printf("    surface quality. For roughing, trapezoidal minimizes cycle time.\n");

    printf("\n==========================================================\n");
    printf("  CNC Demo Complete\n");
    printf("==========================================================\n");

    return 0;
}
