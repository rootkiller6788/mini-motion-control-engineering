/**
 * @file maxis_path_planning.h
 * @brief Multi-Axis Path Planning -- Look-Ahead, Blending, and Corner Smoothing
 *
 * Reference:
 *   Erkorkmaz, K. & Altintas, Y. (2001). "High speed CNC system design.
 *     Part I: jerk limited trajectory generation and quintic spline
 *     interpolation." Int. J. Machine Tools and Manufacture.
 *   Hu, J. et al. (2006). "A real-time look-ahead algorithm for multi-axis
 *     CNC machines." Int. J. Machine Tools and Manufacture.
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: look-ahead, corner blending, contour error
 *   L2 -- Core Concepts: velocity blending, corner smoothing, path overlap
 *   L3 -- Engineering Structures: segment queue, blend buffer
 *   L5 -- Algorithms: look-ahead velocity planning, corner blend geometry
 *
 * Course Alignment:
 *   Georgia Tech ECE 6550: Nonlinear Control -- Path tracking
 *   CMU 24-677: Advanced Mechatronics -- CNC path planning
 *   Tsinghua: Motion Control -- High-speed contouring
 */

#ifndef MAXIS_PATH_PLANNING_H
#define MAXIS_PATH_PLANNING_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Path Planning Types
 * ========================================================================= */

typedef enum {
    MAXIS_CORNER_NONE        = 0,
    MAXIS_CORNER_BLEND_LINEAR = 1,
    MAXIS_CORNER_BLEND_CIRCULAR = 2,
    MAXIS_CORNER_SPLINE      = 3,
    MAXIS_CORNER_COUNT       = 4
} maxis_corner_blend_type_t;

/* =========================================================================
 * L1 -- Path Node (Waypoint + Constraints)
 * ========================================================================= */

typedef struct {
    double position[9];
    double velocity_max;
    double corner_distance;
    int    stop_point;  /**< 1 = exact stop required at this point */
    int    active;
} maxis_path_node_t;

/* =========================================================================
 * L1 -- Corner Blend Geometry
 * ========================================================================= */

/**
 * Corner blend parameters defining the smooth transition between
 * two consecutive path segments.
 *
 * The blend distance d defines where the transition begins before
 * the corner point and ends after the corner point.
 *
 *   Segment A: -----(blend start)----->|corner point|<--(blend end)--- Segment B
 *
 * During the blend region, the path follows a smooth curve (linear blend,
 * circular arc, or spline) that connects the two segments.
 */
typedef struct {
    maxis_corner_blend_type_t type;
    double               distance;       /**< Blend distance (symmetric about corner) */
    double               angle_deg;      /**< Angle between segments at corner */
    double               curvature;      /**< Curvature of blend curve */
    double               velocity_max;   /**< Max velocity through corner */
    int                  valid;
} maxis_corner_blend_t;

/* =========================================================================
 * L2 -- Look-Ahead Buffer
 * ========================================================================= */

/**
 * Look-ahead velocity planner state.
 *
 * Scans ahead through N upcoming path segments to determine the
 * maximum safe entry velocity at each corner, respecting:
 *   - Centripetal acceleration limit: v_max = sqrt(a_max * R)
 *   - Corner angle constraint: v_max = sqrt(a_max * d_blend / (2*sin(theta/2)))
 *   - Deceleration distance: v_entry^2 <= 2*a_max*d_remaining
 */
typedef struct {
    double       *segment_lengths;
    double       *corner_angles;
    double       *entry_velocities;
    double       *exit_velocities;
    uint32_t      num_segments;
    uint32_t      look_ahead_count;
    double        acceleration_max;
    double        corner_tolerance;
    double        path_velocity_desired;
} maxis_lookahead_t;

/* =========================================================================
 * L2 -- Contour Error Estimation
 * ========================================================================= */

/**
 * Estimate contour error (shortest distance from actual position to
 * the desired path) for a linear segment.
 *
 * For a point P and line segment AB:
 *   t = dot(P-A, B-A) / |B-A|^2
 *   If 0 <= t <= 1: error = |P - (A + t*(B-A))|
 *   If t < 0: error = |P - A|
 *   If t > 1: error = |P - B|
 *
 * Complexity: O(1).
 */
double maxis_contour_error_linear(const double *point,
                                   const double *seg_start,
                                   const double *seg_end,
                                   uint32_t dim);

/**
 * Estimate contour error for a circular arc path.
 *
 * error = | ||P - C|| - R |
 *
 * where C is the arc center and R is the arc radius.
 *
 * Complexity: O(1).
 */
double maxis_contour_error_circular(const double *point,
                                     const double *center,
                                     double radius);

/* =========================================================================
 * L5 -- Look-Ahead Velocity Planning
 * ========================================================================= */

/**
 * Initialize the look-ahead planner.
 *
 * @param la             Look-ahead state to initialize
 * @param num_segments   Number of path segments in the queue
 * @param look_ahead     Number of segments to scan ahead (typically 10-100)
 * @param a_max          Maximum path acceleration [mm/s^2]
 * @param v_desired      Desired path velocity [mm/s]
 * @param corner_tol     Corner tolerance [mm]
 * @return 0 on success, -1 on allocation failure.
 */
int maxis_lookahead_init(maxis_lookahead_t *la,
                          uint32_t num_segments,
                          uint32_t look_ahead,
                          double a_max,
                          double v_desired,
                          double corner_tol);

void maxis_lookahead_free(maxis_lookahead_t *la);

/**
 * Compute the velocity profile for all segments using look-ahead.
 *
 * Algorithm:
 * 1. Forward pass: compute max entry velocity at each corner based
 *    on corner geometry and centripetal acceleration limit.
 * 2. Backward pass: enforce deceleration constraint (must be able to
 *    stop within remaining distance using a_max).
 * 3. The final v_entry[i] is the minimum of forward and backward limits.
 *
 * Complexity: O(n * m) where n = num_segments, m = look_ahead_count.
 *
 * @param la              Initialized look-ahead state
 * @param segment_lengths Array of segment lengths [num_segments]
 * @param corner_angles   Array of corner angles [num_segments] (last = 0)
 * @param v_start         Initial velocity at first segment
 * @param v_end           Required velocity at last segment
 * @return 0 on success, -1 on error.
 */
int maxis_lookahead_compute(maxis_lookahead_t *la,
                             const double *segment_lengths,
                             const double *corner_angles,
                             double v_start,
                             double v_end);

/* =========================================================================
 * L5 -- Corner Blending
 * ========================================================================= */

/**
 * Compute corner blend parameters for two consecutive linear segments
 * A = P_{i-1} -> P_i and B = P_i -> P_{i+1}.
 *
 * @param pa       Start of segment A
 * @param pb       Corner point (end of A, start of B)
 * @param pc       End of segment B
 * @param dim      Dimension
 * @param distance Desired blend distance (0 = compute automatically)
 * @param blend    Output blend parameters
 * @return 0 on success, -1 if segments are collinear.
 */
int maxis_corner_blend_compute(const double *pa, const double *pb,
                                const double *pc, uint32_t dim,
                                double distance,
                                maxis_corner_blend_t *blend);

/**
 * Compute the maximum velocity allowed through a corner given the
 * blend distance and acceleration limit.
 *
 * Formula: v_max = sqrt(a_max * d_blend / (2 * sin(theta/2)))
 *
 * where theta is the angle between the two segments at the corner.
 * For theta -> 0 (straight line), v_max -> infinity.
 * For theta -> pi (reversal), v_max -> sqrt(a_max * d_blend / 2).
 *
 * Complexity: O(1).
 */
double maxis_corner_velocity_limit(double angle_rad, double blend_distance,
                                    double accel_max);

/**
 * Compute the angle between two vectors in N-D space.
 *
 * cos(theta) = dot(v1, v2) / (|v1| * |v2|)
 *
 * Complexity: O(dim).
 */
double maxis_vector_angle(const double *v1, const double *v2, uint32_t dim);

const char* maxis_corner_blend_name(maxis_corner_blend_type_t cb);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_PATH_PLANNING_H */