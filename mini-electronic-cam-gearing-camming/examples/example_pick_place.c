/**
 * @file example_pick_place.c
 * @brief Pick-and-Place Electronic Cam — L6 Canonical Problem
 *
 * Knowledge Level: L6 — Canonical Engineering Problem
 *
 * Pick-and-place is one of the most common electronic cam applications
 * in packaging and assembly. A multi-axis system uses a master encoder
 * to coordinate vertical and horizontal slave axes.
 *
 * Cam profile (one cycle):
 *   Segment 1: Vertical rise (lift part)      — modified sine
 *   Segment 2: Horizontal move (transport)    — 3-4-5 polynomial
 *   Segment 3: Vertical drop (place part)     — modified sine
 *   Segment 4: Horizontal return              — 3-4-5 polynomial
 *   Segment 5: Dwell (grip/release time)
 *
 * @see PLCOpen Application Note: Pick and Place
 * @see Rockwell Automation Motion Control Applications
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ecam_types.h"
#include "ecam_profile.h"
#include "ecam_camming.h"

int main(void)
{
    printf("=== Pick-and-Place Electronic Cam ===\n\n");

    /* Machine parameters */
    double lift_height = 50.0;    /* mm vertical lift */
    double travel_dist = 200.0;   /* mm horizontal travel */
    double dwell_angle = 30.0;    /* degrees for dwell (grip/release) */

    /* Build multi-segment cam profile using ecam_profile */
    ecam_profile_t profile;
    ecam_profile_init(&profile);

    /* Segment 1: Lift (modified sine, 0-30 deg -> 0-50mm) */
    ecam_profile_params_t seg1 = {
        .curve_type = ECAM_CURVE_MODIFIED_SINE,
        .master_len = 60.0,
        .slave_rise = lift_height,
        .v_max = 500.0,
        .a_max = 5000.0,
        .j_max = 100000.0
    };
    seg1.boundary.m_start = 0.0;
    seg1.boundary.m_end = 60.0;
    seg1.boundary.s_start = 0.0;
    seg1.boundary.s_end = lift_height;
    seg1.boundary.v_start = 0.0;
    seg1.boundary.v_end = 0.0;
    seg1.boundary.a_start = 0.0;
    seg1.boundary.a_end = 0.0;

    /* Segment 2: Transport (3-4-5, 60-210 deg -> 0-200mm horizontal) */
    ecam_profile_params_t seg2 = {
        .curve_type = ECAM_CURVE_POLY345,
        .master_len = 150.0,
        .slave_rise = travel_dist,
        .v_max = 1000.0,
        .a_max = 10000.0,
        .j_max = 200000.0
    };
    seg2.boundary.m_start = 60.0;
    seg2.boundary.m_end = 210.0;
    seg2.boundary.s_start = 0.0;
    seg2.boundary.s_end = travel_dist;
    seg2.boundary.v_start = 0.0;
    seg2.boundary.v_end = 0.0;
    seg2.boundary.a_start = 0.0;
    seg2.boundary.a_end = 0.0;

    /* Segment 3: Lower (modified sine, 210-270 -> 50-0mm) */
    ecam_profile_params_t seg3 = {
        .curve_type = ECAM_CURVE_MODIFIED_SINE,
        .master_len = 60.0,
        .slave_rise = -lift_height,
        .v_max = 500.0,
        .a_max = 5000.0,
        .j_max = 100000.0
    };
    seg3.boundary.m_start = 210.0;
    seg3.boundary.m_end = 270.0;
    seg3.boundary.s_start = lift_height;
    seg3.boundary.s_end = 0.0;
    seg3.boundary.v_start = 0.0;
    seg3.boundary.v_end = 0.0;
    seg3.boundary.a_start = 0.0;
    seg3.boundary.a_end = 0.0;

    /* Segment 4: Return (3-4-5, 270-330 -> 200-0mm) */
    ecam_profile_params_t seg4 = {
        .curve_type = ECAM_CURVE_POLY345,
        .master_len = 60.0,
        .slave_rise = -travel_dist,
        .v_max = 1000.0,
        .a_max = 10000.0,
        .j_max = 200000.0
    };
    seg4.boundary.m_start = 270.0;
    seg4.boundary.m_end = 330.0;
    seg4.boundary.s_start = travel_dist;
    seg4.boundary.s_end = 0.0;
    seg4.boundary.v_start = 0.0;
    seg4.boundary.v_end = 0.0;
    seg4.boundary.a_start = 0.0;
    seg4.boundary.a_end = 0.0;

    /* Segment 5: Dwell */
    ecam_profile_params_t seg5 = {
        .curve_type = ECAM_CURVE_LINEAR,
        .master_len = dwell_angle,
        .slave_rise = 0.0,
        .v_max = 0.0,
        .a_max = 0.0,
        .j_max = 0.0
    };
    seg5.boundary.m_start = 330.0;
    seg5.boundary.m_end = 360.0;
    seg5.boundary.s_start = 0.0;
    seg5.boundary.s_end = 0.0;
    seg5.boundary.v_start = 0.0;
    seg5.boundary.v_end = 0.0;
    seg5.boundary.a_start = 0.0;
    seg5.boundary.a_end = 0.0;

    ecam_profile_add_segment(&profile, &seg1);
    ecam_profile_add_segment(&profile, &seg2);
    ecam_profile_add_segment(&profile, &seg3);
    ecam_profile_add_segment(&profile, &seg4);
    ecam_profile_add_segment(&profile, &seg5);

    printf("Profile: %u segments, master cycle: %.1f deg\n",
           profile.num_segments, profile.total_master_len);

    /* Build cam table from profile */
    ecam_table_t cam_table;
    ecam_table_init(&cam_table, 1, 0, 360.0);

    int N_pts = 72;  /* 5-degree resolution */
    for (int i = 0; i <= N_pts; i++) {
        double m = (double)i * 360.0 / (double)N_pts;
        double s;

        /* Determine which segment and compute slave position */
        if (m <= 60.0) {
            double x = m / 60.0;
            double poly = 10.0*x*x*x - 15.0*x*x*x*x + 6.0*x*x*x*x*x;
            s = lift_height * poly;  /* Modified sine approx */
        } else if (m <= 210.0) {
            double x = (m - 60.0) / 150.0;
            double poly = 10.0*x*x*x - 15.0*x*x*x*x + 6.0*x*x*x*x*x;
            s = travel_dist * poly;
        } else if (m <= 270.0) {
            double x = (m - 210.0) / 60.0;
            double poly = 10.0*x*x*x - 15.0*x*x*x*x + 6.0*x*x*x*x*x;
            s = lift_height * (1.0 - poly);
        } else if (m <= 330.0) {
            double x = (m - 270.0) / 60.0;
            double poly = 10.0*x*x*x - 15.0*x*x*x*x + 6.0*x*x*x*x*x;
            s = travel_dist * (1.0 - poly);
        } else {
            s = 0.0;  /* Dwell */
        }

        ecam_table_add_point(&cam_table, m, s, 0.0, 0.0);
    }

    printf("Cam table: %u points\n", ecam_table_size(&cam_table));

    /* Simulate at 120 cycles/minute (2 Hz) -> 720 deg/s master */
    double omega = 720.0;  /* deg/s */
    printf("\nSimulation at %.0f deg/s (120 cycles/min):\n", omega);
    printf("  Master(deg)  Vertical(mm)  Horizontal(mm)\n");
    printf("  -----------  ------------  -------------\n");

    for (int i = 0; i <= 12; i++) {
        double m = (double)i * 30.0;  /* Every 30 degrees */
        double s;
        ecam_table_eval(&cam_table, m, &s, NULL, NULL);

        /* Determine which axis is moving */
        const char *v_axis, *h_axis_txt;
        double v_pos, h_pos;
        if (m <= 60.0 || (m > 210.0 && m <= 270.0)) {
            v_pos = s;
            h_pos = (m > 210.0) ? travel_dist : 0.0;
            v_axis = "LIFT";
            (void)h_axis_txt;
        } else if ((m > 60.0 && m <= 210.0) || (m > 270.0 && m <= 330.0)) {
            h_pos = s;
            v_pos = (m <= 210.0) ? lift_height : 0.0;
            h_axis_txt = "MOVE";
            (void)v_axis;
        }
        (void)v_pos; (void)h_pos;

        printf("  %11.1f  %12.1f  %13.1f\n", m,
               (m <= 60.0) ? s : ((m > 210.0 && m <= 270.0) ? s : lift_height),
               ((m > 60.0 && m <= 210.0) ? s : ((m > 270.0 && m <= 330.0) ? s : 0.0)));
        (void)v_axis; (void)h_axis_txt;
    }

    /* Estimated production rate */
    double cycles_per_min = 60.0 * omega / 360.0;
    printf("\nProduction rate: %.0f cycles/min\n", cycles_per_min);
    printf("Parts per hour (theoretical): %.0f\n", cycles_per_min * 60.0);

    return 0;
}
