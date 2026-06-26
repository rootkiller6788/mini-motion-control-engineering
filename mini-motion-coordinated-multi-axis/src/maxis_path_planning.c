/**
 * @file maxis_path_planning.c
 * @brief Path Planning -- Look-Ahead, Corner Blending, Contour Error
 *
 * Knowledge Coverage:
 *   L5: Look-ahead velocity planning (forward + backward pass)
 *   L5: Corner blend geometry computation
 *   L2: Contour error estimation for linear and circular paths
 *
 * Reference:
 *   Erkorkmaz & Altintas (2001). High speed CNC system design.
 *   Hu et al. (2006). Real-time look-ahead algorithm for multi-axis CNC.
 */

#include "maxis_path_planning.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Enumeration to String
 * ========================================================================= */

const char* maxis_corner_blend_name(maxis_corner_blend_type_t cb) {
    switch (cb) {
        case MAXIS_CORNER_NONE:          return "No Blend (Exact Stop)";
        case MAXIS_CORNER_BLEND_LINEAR:  return "Linear Blend";
        case MAXIS_CORNER_BLEND_CIRCULAR: return "Circular Blend";
        case MAXIS_CORNER_SPLINE:         return "Spline Blend";
        default:                          return "Unknown";
    }
}

/* =========================================================================
 * L2 -- Contour Error Estimation
 * ========================================================================= */

double maxis_contour_error_linear(const double *point,
                                   const double *seg_start,
                                   const double *seg_end,
                                   uint32_t dim) {
    if (point == NULL || seg_start == NULL || seg_end == NULL || dim == 0) {
        return 0.0;
    }

    /* Vector AB = end - start */
    double ab_len2 = 0.0;
    double *ab = (double*)malloc(dim * sizeof(double));
    double *ap = (double*)malloc(dim * sizeof(double));

    if (ab == NULL || ap == NULL) {
        free(ab);
        free(ap);
        return 0.0;
    }

    for (uint32_t i = 0; i < dim; i++) {
        ab[i] = seg_end[i] - seg_start[i];
        ab_len2 += ab[i] * ab[i];
        ap[i] = point[i] - seg_start[i];
    }

    double error;

    if (ab_len2 < 1e-15) {
        /* Degenerate segment: start and end are the same */
        double err2 = 0.0;
        for (uint32_t i = 0; i < dim; i++) {
            err2 += ap[i] * ap[i];
        }
        error = sqrt(err2);
    } else {
        /* Project AP onto AB: t = dot(AP, AB) / |AB|^2 */
        double dot = 0.0;
        for (uint32_t i = 0; i < dim; i++) {
            dot += ap[i] * ab[i];
        }
        double t = dot / ab_len2;

        if (t <= 0.0) {
            /* Closest point is A */
            double err2 = 0.0;
            for (uint32_t i = 0; i < dim; i++) {
                err2 += ap[i] * ap[i];
            }
            error = sqrt(err2);
        } else if (t >= 1.0) {
            /* Closest point is B */
            double err2 = 0.0;
            for (uint32_t i = 0; i < dim; i++) {
                double d = point[i] - seg_end[i];
                err2 += d * d;
            }
            error = sqrt(err2);
        } else {
            /* Closest point is projection */
            double err2 = 0.0;
            for (uint32_t i = 0; i < dim; i++) {
                double proj = seg_start[i] + t * ab[i];
                double d = point[i] - proj;
                err2 += d * d;
            }
            error = sqrt(err2);
        }
    }

    free(ab);
    free(ap);
    return error;
}

double maxis_contour_error_circular(const double *point,
                                     const double *center,
                                     double radius) {
    if (point == NULL || center == NULL) return 0.0;
    if (radius <= 0.0) return 0.0;

    /* Distance from point to center */
    double dx = point[0] - center[0];
    double dy = point[1] - center[1];
    double dist = sqrt(dx * dx + dy * dy);

    /* Contour error = |dist - radius| */
    return fabs(dist - radius);
}

/* =========================================================================
 * L5 -- Look-Ahead Velocity Planning
 * ========================================================================= */

int maxis_lookahead_init(maxis_lookahead_t *la,
                          uint32_t num_segments,
                          uint32_t look_ahead,
                          double a_max,
                          double v_desired,
                          double corner_tol) {
    if (la == NULL) return -1;
    if (num_segments == 0) return -1;
    if (a_max <= 0.0) return -1;

    memset(la, 0, sizeof(*la));

    la->num_segments = num_segments;
    la->look_ahead_count = (look_ahead > 0) ? look_ahead : 10;
    la->acceleration_max = a_max;
    la->corner_tolerance = corner_tol;
    la->path_velocity_desired = v_desired;

    la->segment_lengths = (double*)calloc(num_segments, sizeof(double));
    la->corner_angles = (double*)calloc(num_segments, sizeof(double));
    la->entry_velocities = (double*)calloc(num_segments, sizeof(double));
    la->exit_velocities = (double*)calloc(num_segments, sizeof(double));

    if (la->segment_lengths == NULL || la->corner_angles == NULL
        || la->entry_velocities == NULL || la->exit_velocities == NULL) {
        maxis_lookahead_free(la);
        return -1;
    }

    return 0;
}

void maxis_lookahead_free(maxis_lookahead_t *la) {
    if (la == NULL) return;

    free(la->segment_lengths);
    free(la->corner_angles);
    free(la->entry_velocities);
    free(la->exit_velocities);

    la->segment_lengths = NULL;
    la->corner_angles = NULL;
    la->entry_velocities = NULL;
    la->exit_velocities = NULL;
    la->num_segments = 0;
}

int maxis_lookahead_compute(maxis_lookahead_t *la,
                             const double *segment_lengths,
                             const double *corner_angles,
                             double v_start,
                             double v_end) {
    if (la == NULL || segment_lengths == NULL || corner_angles == NULL) {
        return -1;
    }

    uint32_t n = la->num_segments;
    double a_max = la->acceleration_max;
    double v_desired = la->path_velocity_desired;
    double tol = la->corner_tolerance;

    if (v_start < 0.0) v_start = 0.0;
    if (v_end < 0.0) v_end = 0.0;

    /* Copy input data */
    memcpy(la->segment_lengths, segment_lengths, n * sizeof(double));
    memcpy(la->corner_angles, corner_angles, n * sizeof(double));

    /* =====================================================================
     * Forward Pass: Compute max entry velocity at each corner based on
     * corner geometry (centripetal acceleration limit).
     *
     * For corner with angle theta:
     *   v_max = sqrt(a_max * d_blend / (2 * sin(theta/2)))
     *
     * Also consider segment length limit:
     *   v_max = sqrt(2 * a_max * segment_length)
     * ===================================================================== */

    /* First segment entry velocity */
    la->entry_velocities[0] = v_start;

    for (uint32_t i = 0; i < n; i++) {
        /* Max speed through current segment based on its length */
        double v_seg_max = sqrt(2.0 * a_max * segment_lengths[i]);
        if (v_seg_max > v_desired) v_seg_max = v_desired;

        /* Max speed through corner at end of this segment */
        double v_corner_max = v_desired;
        if (i < n - 1) {
            double theta = corner_angles[i];
            if (theta > 1e-6) {
                double sin_half = sin(theta / 2.0);
                if (sin_half > 1e-6) {
                    v_corner_max = sqrt(a_max * tol / sin_half);
                }
            }
            if (v_corner_max > v_desired) v_corner_max = v_desired;
            if (v_corner_max > v_seg_max) v_corner_max = v_seg_max;
        }

        /* Entry velocity for current segment */
        double v_entry = la->entry_velocities[i];

        /* Compute exit velocity: the minimum of:
         *   - corner velocity limit
         *   - what we can reach within segment length
         */
        double v_exit_reachable = sqrt(v_entry * v_entry + 2.0 * a_max * segment_lengths[i]);
        if (v_exit_reachable > v_desired) v_exit_reachable = v_desired;

        double v_exit = (v_corner_max < v_exit_reachable) ? v_corner_max : v_exit_reachable;
        if (v_exit < v_entry) v_exit = v_entry;  /* Must not decelerate if too short */

        la->exit_velocities[i] = v_exit;

        /* Next segment's entry = this segment's exit */
        if (i < n - 1) {
            la->entry_velocities[i + 1] = v_exit;
        }
    }

    /* =====================================================================
     * Backward Pass: Enforce deceleration constraint.
     *
     * Starting from the last segment (which must reach v_end), work
     * backwards and ensure that each previous segment's exit velocity
     * does not exceed what can be decelerated within the remaining
     * distance.
     * ===================================================================== */

    la->exit_velocities[n - 1] = v_end;

    for (int i_signed = (int)n - 1; i_signed >= 0; i_signed--) {
        uint32_t i = (uint32_t)i_signed;
        double v_exit_i = la->exit_velocities[i];

        /* For each previous segment j < i, check if we can decelerate
         * from v_exit_j to v_entry_i within the distance between them */
        double v_curr = v_exit_i;  /* Must be able to reach this from prev */

        /* Scan backward through the look-ahead buffer */
        uint32_t scan_limit = (i > la->look_ahead_count) ? (i - la->look_ahead_count) : 0;

        double dist_accum = 0.0;
        for (int j_signed = (int)i - 1; j_signed >= (int)scan_limit; j_signed--) {
            uint32_t j = (uint32_t)j_signed;
            dist_accum += segment_lengths[j + 1];

            /* Maximum velocity at segment j that allows decelerating to v_curr
             * within dist_accum:
             *   v_exit_j_max = sqrt(v_curr^2 + 2*a_max*dist_accum) */
            double v_exit_j_max = sqrt(v_curr * v_curr + 2.0 * a_max * dist_accum);

            /* But also consider deceleration at the corner */
            double theta_j = (j < n - 1) ? corner_angles[j] : 0.0;
            double v_corner_j_max = v_desired;
            if (theta_j > 1e-6) {
                double sin_half = sin(theta_j / 2.0);
                if (sin_half > 1e-6) {
                    v_corner_j_max = sqrt(a_max * tol / sin_half);
                }
            }
            if (v_corner_j_max > v_desired) v_corner_j_max = v_desired;

            /* The exit velocity of segment j is constrained by both */
            double v_exit_j_limit = (v_exit_j_max < v_corner_j_max)
                                    ? v_exit_j_max : v_corner_j_max;

            if (la->exit_velocities[j] > v_exit_j_limit) {
                la->exit_velocities[j] = v_exit_j_limit;
            }

            /* Update entry velocities for consistency */
            if (j > 0) {
                double v_entry_j = la->entry_velocities[j];
                double v_exit_j_new = la->exit_velocities[j];
                if (v_exit_j_new < v_entry_j) {
                    /* Need to start decelerating earlier */
                    la->entry_velocities[j] = v_exit_j_new;
                }
            }

            v_curr = la->entry_velocities[j];
        }
    }

    /* Final pass: ensure velocities never exceed desired */
    for (uint32_t i = 0; i < n; i++) {
        if (la->entry_velocities[i] > v_desired) {
            la->entry_velocities[i] = v_desired;
        }
        if (la->exit_velocities[i] > v_desired) {
            la->exit_velocities[i] = v_desired;
        }
    }

    return 0;
}

/* =========================================================================
 * L5 -- Corner Blending
 * ========================================================================= */

int maxis_corner_blend_compute(const double *pa, const double *pb,
                                const double *pc, uint32_t dim,
                                double distance,
                                maxis_corner_blend_t *blend) {
    if (pa == NULL || pb == NULL || pc == NULL || blend == NULL || dim == 0) {
        return -1;
    }

    memset(blend, 0, sizeof(*blend));

    /* Compute direction vectors */
    double *dir_a = (double*)malloc(dim * sizeof(double));
    double *dir_b = (double*)malloc(dim * sizeof(double));

    if (dir_a == NULL || dir_b == NULL) {
        free(dir_a);
        free(dir_b);
        return -1;
    }

    double len_a = 0.0, len_b = 0.0;
    for (uint32_t i = 0; i < dim; i++) {
        dir_a[i] = pb[i] - pa[i];
        len_a += dir_a[i] * dir_a[i];
        dir_b[i] = pc[i] - pb[i];
        len_b += dir_b[i] * dir_b[i];
    }

    len_a = sqrt(len_a);
    len_b = sqrt(len_b);

    if (len_a < 1e-12 || len_b < 1e-12) {
        /* Degenerate segment */
        free(dir_a);
        free(dir_b);
        return -1;
    }

    /* Normalize direction vectors */
    for (uint32_t i = 0; i < dim; i++) {
        dir_a[i] /= len_a;
        dir_b[i] /= len_b;
    }

    /* Compute angle between segments (via dot product) */
    double dot = 0.0;
    for (uint32_t i = 0; i < dim; i++) {
        dot += dir_a[i] * dir_b[i];
    }

    /* Clamp dot product to valid range */
    if (dot > 1.0) dot = 1.0;
    if (dot < -1.0) dot = -1.0;

    double angle = acos(dot);
    blend->angle_deg = angle * 180.0 / M_PI;

    /* If segments are collinear (angle ~ 0 or ~ pi), no blend needed */
    if (fabs(dot - 1.0) < 1e-6) {
        /* Straight line, no corner */
        blend->valid = 1;
        blend->distance = 0.0;
        blend->type = MAXIS_CORNER_NONE;
        blend->curvature = 0.0;
        blend->velocity_max = 1e12;
        free(dir_a);
        free(dir_b);
        return 0;
    }

    /* Compute blend distance */
    if (distance <= 0.0) {
        /* Auto-compute based on segment lengths and angle */
        double max_blend = (len_a < len_b ? len_a : len_b) * 0.2;
        distance = max_blend * sin(angle / 2.0);
    }

    /* Clamp blend distance to segment lengths */
    if (distance > len_a * 0.8) distance = len_a * 0.8;
    if (distance > len_b * 0.8) distance = len_b * 0.8;

    blend->distance = distance;
    blend->type = MAXIS_CORNER_BLEND_LINEAR;
    blend->valid = 1;

    /* Compute curvature of the blend */
    if (distance > 1e-12 && angle > 1e-6) {
        blend->curvature = 2.0 * sin(angle / 2.0) / distance;
    } else {
        blend->curvature = 0.0;
    }

    blend->velocity_max = 1e12;  /* Will be set by velocity planner */

    free(dir_a);
    free(dir_b);
    return 0;
}

double maxis_corner_velocity_limit(double angle_rad, double blend_distance,
                                    double accel_max) {
    if (blend_distance <= 0.0 || accel_max <= 0.0) return 1e12;
    if (angle_rad < 1e-6) return 1e12;  /* Straight line -- no limit */

    double sin_half = sin(angle_rad / 2.0);
    if (sin_half < 1e-12) return 0.0;  /* Reversal -- must stop */

    /* v_max = sqrt(a_max * d_blend / (2 * sin(theta/2))) */
    return sqrt(accel_max * blend_distance / (2.0 * sin_half));
}

double maxis_vector_angle(const double *v1, const double *v2, uint32_t dim) {
    if (v1 == NULL || v2 == NULL || dim == 0) return 0.0;

    double dot = 0.0;
    double len1_2 = 0.0;
    double len2_2 = 0.0;

    for (uint32_t i = 0; i < dim; i++) {
        dot += v1[i] * v2[i];
        len1_2 += v1[i] * v1[i];
        len2_2 += v2[i] * v2[i];
    }

    double len_prod = sqrt(len1_2) * sqrt(len2_2);
    if (len_prod < 1e-15) return 0.0;

    double cos_theta = dot / len_prod;
    if (cos_theta > 1.0) cos_theta = 1.0;
    if (cos_theta < -1.0) cos_theta = -1.0;

    return acos(cos_theta);
}