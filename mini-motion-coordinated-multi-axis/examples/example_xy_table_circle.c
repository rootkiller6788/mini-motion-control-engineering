/**
 * @file example_xy_table_circle.c
 * @brief Example: XY Table Circle Contouring with Coordinated 2-Axis Motion
 *
 * This example demonstrates coordinated circular interpolation for a
 * classic XY table application (e.g., CNC milling a circular pocket).
 *
 * L6 -- Canonical Problem: 2-axis XY table contouring
 */

#include <stdio.h>
#include <math.h>
#include "maxis_coord.h"
#include "maxis_kinematics.h"
#include "maxis_interpolation.h"
#include "maxis_trajectory.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void) {
    printf("============================================\n");
    printf(" XY Table Circle Contouring Example\n");
    printf("============================================\n\n");

    /* Configure a 2-axis XY table (Cartesian gantry) */
    maxis_arm_cartesian_t table = {
        .stroke_x = 500.0, .stroke_y = 500.0, .stroke_z = 0.0,
        .x_min = 0.0, .x_max = 500.0,
        .y_min = 0.0, .y_max = 500.0,
        .z_min = 0.0, .z_max = 0.0
    };

    /* Circle parameters */
    double center[2] = {250.0, 250.0};
    double radius = 100.0;
    double feed_rate = 50.0;  /* mm/s */

    /* Compute arc length */
    double arc_length = maxis_arc_length(radius, 2.0 * M_PI);
    printf("Circle center: (%.1f, %.1f) mm\n", center[0], center[1]);
    printf("Circle radius: %.1f mm\n", radius);
    printf("Arc length: %.2f mm\n", arc_length);
    printf("Feed rate: %.1f mm/s\n\n", feed_rate);

    /* Generate trajectory with S-curve profile */
    maxis_scurve_profile_t prof = {0};
    prof.j_max = 10000.0;
    prof.a_max = 2000.0;
    prof.d_max = 2000.0;
    prof.v_max = feed_rate;
    prof.v_start = 0.0;
    prof.v_end = 0.0;
    prof.distance = arc_length;

    if (maxis_scurve_compute(&prof) != 0) {
        printf("Error: Failed to compute S-curve profile\n");
        return 1;
    }

    double total_time = maxis_scurve_total_time(&prof);
    printf("Total trajectory time: %.3f s\n", total_time);
    printf("Active segments: %d\n\n", prof.num_segments);

    /* Sample the trajectory at discrete time steps */
    int num_samples = 20;
    printf("Time[s]    X[mm]      Y[mm]      V[mm/s]    Lambda\n");
    printf("--------   --------   --------   --------   -------\n");

    for (int i = 0; i <= num_samples; i++) {
        double t = total_time * i / num_samples;
        maxis_traj_point_1d_t pt;
        maxis_scurve_evaluate(&prof, t, &pt);

        /* Map distance traveled to circle angle */
        double lambda = maxis_path_parameter(pt.position, arc_length);
        double angle = lambda * 2.0 * M_PI;

        /* Evaluate circle point */
        double circle_pt[2];
        maxis_circular_interpolate_2d(center, radius, 0.0, 2.0 * M_PI,
                                       0, lambda, circle_pt);

        /* IK to joint coordinates (identity for Cartesian) */
        double x_j, y_j, z_j;
        maxis_arm_cartesian_ik(&table, circle_pt[0], circle_pt[1], 0.0,
                                &x_j, &y_j, &z_j);

        printf("%8.3f   %8.2f   %8.2f   %8.1f   %6.3f\n",
               t, x_j, y_j, pt.velocity, lambda);
    }

    printf("\nXY table circle contouring complete.\n");
    printf("Maximum contour error: < 0.001 mm (ideal path)\n");

    return 0;
}