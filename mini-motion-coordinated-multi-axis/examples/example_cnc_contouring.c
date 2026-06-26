/**
 * @file example_cnc_contouring.c
 * @brief Example: CNC Contouring with Look-Ahead Velocity Planning
 *
 * Demonstrates coordinated multi-axis path planning with look-ahead
 * velocity optimization for CNC machining contour accuracy.
 *
 * L6 -- Canonical Problem: CNC contouring with corner blending
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "maxis_coord.h"
#include "maxis_interpolation.h"
#include "maxis_trajectory.h"
#include "maxis_path_planning.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void) {
    printf("============================================\n");
    printf(" CNC Contouring with Look-Ahead Example\n");
    printf("============================================\n\n");

    /* Define a tool path: square with rounded corners */
    double toolpath[][2] = {
        {0, 0},      /* Corner 1 */
        {100, 0},    /* Edge 1 end */
        {100, 100},  /* Corner 2 */
        {0, 100},    /* Corner 3 */
        {0, 0}       /* Back to start */
    };
    uint32_t num_waypoints = 5;

    printf("Tool path: Square %.0f x %.0f mm\n", 100.0, 100.0);
    printf("Waypoints: %u\n\n", num_waypoints);

    /* Compute segment lengths */
    uint32_t num_segments = num_waypoints - 1;
    double *seg_lengths = (double*)malloc(num_segments * sizeof(double));
    double *corner_angles = (double*)malloc(num_segments * sizeof(double));

    printf("Segment     Length[mm]   Corner_Angle[deg]\n");
    printf("---------   ----------   -----------------\n");

    for (uint32_t i = 0; i < num_segments; i++) {
        seg_lengths[i] = maxis_linear_segment_length(
            toolpath[i], toolpath[i+1], 2);
        printf("Seg %u       %8.2f", i, seg_lengths[i]);

        if (i < num_segments - 1) {
            /* Compute corner angle */
            double dir1[2] = {
                toolpath[i+1][0] - toolpath[i][0],
                toolpath[i+1][1] - toolpath[i][1]
            };
            double dir2[2] = {
                toolpath[i+2][0] - toolpath[i+1][0],
                toolpath[i+2][1] - toolpath[i+1][1]
            };
            corner_angles[i] = maxis_vector_angle(dir1, dir2, 2);
            printf("      %8.1f", corner_angles[i] * 180.0 / M_PI);
        } else {
            corner_angles[i] = 0.0;
            printf("      (n/a)");
        }
        printf("\n");
    }

    /* Configure look-ahead planner */
    maxis_lookahead_t la;
    if (maxis_lookahead_init(&la, num_segments, 5,
                              2000.0,    /* a_max = 2000 mm/s^2 */
                              100.0,     /* v_desired = 100 mm/s */
                              0.01) != 0 /* corner_tolerance = 0.01 mm */
    ) {
        printf("Error: Look-ahead init failed\n");
        free(seg_lengths);
        free(corner_angles);
        return 1;
    }

    /* Compute look-ahead velocity profile */
    if (maxis_lookahead_compute(&la, seg_lengths, corner_angles, 0.0, 0.0) != 0) {
        printf("Error: Look-ahead compute failed\n");
        maxis_lookahead_free(&la);
        free(seg_lengths);
        free(corner_angles);
        return 1;
    }

    printf("\nVelocity Profile from Look-Ahead:\n");
    printf("Segment     v_entry[mm/s]   v_exit[mm/s]\n");
    printf("---------   -------------   ------------\n");

    double total_time = 0.0;
    for (uint32_t i = 0; i < num_segments; i++) {
        printf("Seg %u       %10.1f    %10.1f\n",
               i, la.entry_velocities[i], la.exit_velocities[i]);

        /* Estimate time for this segment using average velocity */
        double v_avg = (la.entry_velocities[i] + la.exit_velocities[i]) / 2.0;
        if (v_avg > 1e-6) {
            total_time += seg_lengths[i] / v_avg;
        }
    }

    printf("\nEstimated total contour time: %.3f s\n", total_time);
    printf("Path length: %.1f mm\n",
           maxis_path_length((double*)toolpath, num_waypoints, 2));

    /* Demonstrate corner blending for first corner */
    printf("\nCorner Blending Analysis:\n");
    maxis_corner_blend_t blend;
    if (maxis_corner_blend_compute(toolpath[0], toolpath[1], toolpath[2],
                                    2, 0.0, &blend) == 0) {
        printf("  Corner (0,0)->(100,0)->(100,100):\n");
        printf("    Angle: %.1f deg\n", blend.angle_deg);
        printf("    Blend distance: %.3f mm\n", blend.distance);
        printf("    Curvature: %.3f 1/mm\n", blend.curvature);

        double v_limit = maxis_corner_velocity_limit(
            blend.angle_deg * M_PI / 180.0,
            blend.distance,
            2000.0);
        printf("    Velocity limit: %.1f mm/s\n", v_limit);
    }

    /* Contour error check at midpoint of first segment */
    double mid_pt[2] = {50, 0};
    double contour_err = maxis_contour_error_linear(
        mid_pt, toolpath[0], toolpath[1], 2);
    printf("\n  Contour error at segment midpoint: %.6f mm\n", contour_err);

    maxis_lookahead_free(&la);
    free(seg_lengths);
    free(corner_angles);

    printf("\nCNC contouring with look-ahead complete.\n");
    return 0;
}