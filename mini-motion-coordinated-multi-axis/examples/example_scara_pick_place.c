/**
 * @file example_scara_pick_place.c
 * @brief Example: SCARA Robot Pick-and-Place with Coordinated 4-Axis Motion
 *
 * Demonstrates forward/inverse kinematics for a SCARA arm performing a
 * pick-and-place operation with coordinated motion through waypoints.
 *
 * L6 -- Canonical Problem: SCARA robot pick-and-place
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
    printf(" SCARA Pick-and-Place Example\n");
    printf("============================================\n\n");

    /* Configure SCARA arm (typical 400mm reach) */
    maxis_arm_scara_t arm = {
        .L1 = 200.0, .L2 = 200.0, .Z_max = 150.0,
        .q1_min = -2.0, .q1_max = 2.0,
        .q2_min = -2.5, .q2_max = 2.5,
        .z_min = 0.0, .z_max = 150.0,
        .theta_min = -M_PI, .theta_max = M_PI
    };

    /* Define pick-and-place waypoints (TCP coordinates):
     * WP0: Home position (hover)
     * WP1: Above pick location
     * WP2: At pick location (down)
     * WP3: Above pick location (up)
     * WP4: Above place location
     * WP5: At place location (down)
     * WP6: Above place location (up)
     * WP7: Home position */
    double waypoints[8][4] = {
        {200, 0, 100, 0},     /* WP0: Home */
        {350, 100, 100, 0},   /* WP1: Above pick */
        {350, 100, 10, 0},    /* WP2: At pick (Z down) */
        {350, 100, 100, 0},   /* WP3: Above pick */
        {100, 300, 100, M_PI/2}, /* WP4: Above place */
        {100, 300, 10, M_PI/2},  /* WP5: At place (Z down) */
        {100, 300, 100, M_PI/2}, /* WP6: Above place */
        {200, 0, 100, 0}      /* WP7: Home */
    };

    printf("SCARA Arm: L1=%.0f mm, L2=%.0f mm\n", arm.L1, arm.L2);
    printf("Pick-and-Place cycle with %u waypoints\n\n", 8U);

    printf("Waypoint    TCP_X[mm]  TCP_Y[mm]  Z[mm]  Yaw[rad]");
    printf("  q1[rad]  q2[rad]     Reachable\n");
    printf("---------   ---------  ---------  -----  --------");
    printf("  -------  -------     ---------\n");

    for (int i = 0; i < 8; i++) {
        double x = waypoints[i][0];
        double y = waypoints[i][1];
        double z = waypoints[i][2];
        double yaw = waypoints[i][3];

        /* Inverse kinematics: TCP -> joint angles */
        double q1, q2, z_out, theta;
        int reachable = (maxis_arm_scara_ik(&arm, x, y, z, yaw,
                                             &q1, &q2, &z_out, &theta) == 0);

        /* Verify with FK */
        double x_fk, y_fk, z_fk, yaw_fk;
        maxis_arm_scara_fk(&arm, q1, q2, z_out, theta,
                            &x_fk, &y_fk, &z_fk, &yaw_fk);

        printf("WP%-2d         %7.1f   %7.1f   %5.0f   %7.3f   "
               "%7.3f  %7.3f     %s\n",
               i, x, y, z, yaw, q1, q2,
               reachable ? "Yes" : "No");

        if (reachable) {
            double err = sqrt((x_fk-x)*(x_fk-x) + (y_fk-y)*(y_fk-y));
            if (err > 0.01) {
                printf("  Warning: FK/IK mismatch error = %.3f mm\n", err);
            }
        }
    }

    /* Compute path lengths between waypoints */
    printf("\nSegment     Length[mm]\n");
    printf("---------   ----------\n");
    double total_length = 0.0;
    for (int i = 0; i < 7; i++) {
        double len = maxis_distance_nd(waypoints[i], waypoints[i+1], 4);
        total_length += len;
        printf("WP%d->WP%d     %7.1f\n", i, i+1, len);
    }
    printf("Total        %7.1f mm\n", total_length);

    /* Estimate cycle time at 500 mm/s */
    double cycle_time = total_length / 500.0;
    printf("\nEstimated cycle time at 500 mm/s: %.2f s\n", cycle_time);
    printf("Theoretical throughput: %.0f cycles/min\n\n", 60.0 / cycle_time);

    printf("Pick-and-place path planning complete.\n");
    return 0;
}