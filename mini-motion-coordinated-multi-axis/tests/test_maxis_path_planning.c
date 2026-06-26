/**
 * @file test_maxis_path_planning.c
 * @brief Tests for path planning -- look-ahead, corner blending, contour error
 *
 * Knowledge Coverage:
 *   L2: Contour error estimation (linear and circular)
 *   L5: Look-ahead velocity planning (forward + backward pass)
 *   L5: Corner blend geometry computation
 *   L5: Vector angle computation
 *
 * Reference:
 *   Erkorkmaz & Altintas (2001). High speed CNC system design.
 */

#include "maxis_path_planning.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0;
static int tests_passed = 0;

#define TEST(name) do { tests_run++; printf("  %s ... ", name); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)
#define FAIL(msg) do { printf("FAIL: %s\n", msg); } while(0)

#define ASSERT_NEAR(a, b, tol) do { \
    if (fabs((a) - (b)) > (tol)) { \
        FAIL(#a " = " #b " within " #tol); \
        return; \
    } \
} while(0)

/* =========================================================================
 * L1 -- Enum name tests
 * ========================================================================= */

static void test_corner_blend_names(void) {
    TEST("corner blend enum names non-NULL");
    assert(maxis_corner_blend_name(MAXIS_CORNER_NONE) != NULL);
    assert(maxis_corner_blend_name(MAXIS_CORNER_BLEND_LINEAR) != NULL);
    assert(maxis_corner_blend_name(MAXIS_CORNER_BLEND_CIRCULAR) != NULL);
    assert(maxis_corner_blend_name(MAXIS_CORNER_SPLINE) != NULL);
    assert(maxis_corner_blend_name(99) != NULL);
    PASS();
}

/* =========================================================================
 * L2 -- Contour Error: Linear Segment
 * ========================================================================= */

static void test_contour_error_linear_on_segment(void) {
    TEST("contour error linear point on segment");
    double point[2] = {1.5, 0.0};
    double start[2] = {0.0, 0.0};
    double end[2]   = {3.0, 0.0};
    double err = maxis_contour_error_linear(point, start, end, 2);
    ASSERT_NEAR(err, 0.0, 1e-9);
    PASS();
}

static void test_contour_error_linear_off_segment(void) {
    TEST("contour error linear point off segment");
    double point[2] = {1.0, 2.0};
    double start[2] = {0.0, 0.0};
    double end[2]   = {3.0, 0.0};
    double err = maxis_contour_error_linear(point, start, end, 2);
    ASSERT_NEAR(err, 2.0, 1e-9);
    PASS();
}

static void test_contour_error_linear_before_start(void) {
    TEST("contour error linear point before segment start");
    double point[2] = {-2.0, 1.0};
    double start[2] = {0.0, 0.0};
    double end[2]   = {3.0, 0.0};
    double err = maxis_contour_error_linear(point, start, end, 2);
    ASSERT_NEAR(err, sqrt(5.0), 1e-9);
    PASS();
}

static void test_contour_error_linear_after_end(void) {
    TEST("contour error linear point after segment end");
    double point[2] = {5.0, 2.0};
    double start[2] = {0.0, 0.0};
    double end[2]   = {3.0, 0.0};
    double err = maxis_contour_error_linear(point, start, end, 2);
    ASSERT_NEAR(err, sqrt(8.0), 1e-9);
    PASS();
}

static void test_contour_error_linear_3d(void) {
    TEST("contour error linear 3D point projection");
    double point[3] = {2.0, 0.0, 0.0};
    double start[3] = {0.0, 0.0, 0.0};
    double end[3]   = {2.0, 2.0, 2.0};
    double err = maxis_contour_error_linear(point, start, end, 3);
    ASSERT_NEAR(err, sqrt(8.0/3.0), 1e-9);
    PASS();
}

static void test_contour_error_linear_degenerate(void) {
    TEST("contour error linear degenerate segment (zero length)");
    double point[2] = {3.0, 4.0};
    double start[2] = {0.0, 0.0};
    double end[2]   = {0.0, 0.0};
    double err = maxis_contour_error_linear(point, start, end, 2);
    ASSERT_NEAR(err, 5.0, 1e-9);
    PASS();
}

static void test_contour_error_linear_null(void) {
    TEST("contour error linear null pointers return 0");
    double p[2] = {1.0, 1.0};
    assert(maxis_contour_error_linear(NULL, p, p, 2) == 0.0);
    assert(maxis_contour_error_linear(p, NULL, p, 2) == 0.0);
    assert(maxis_contour_error_linear(p, p, NULL, 2) == 0.0);
    assert(maxis_contour_error_linear(p, p, p, 0) == 0.0);
    PASS();
}

/* =========================================================================
 * L2 -- Contour Error: Circular Arc
 * ========================================================================= */

static void test_contour_error_circular_on_circle(void) {
    TEST("contour error circular point exactly on circle");
    double point[2]  = {3.0, 4.0};
    double center[2] = {0.0, 0.0};
    double err = maxis_contour_error_circular(point, center, 5.0);
    ASSERT_NEAR(err, 0.0, 1e-9);
    PASS();
}

static void test_contour_error_circular_inside(void) {
    TEST("contour error circular point inside circle");
    double point[2]  = {1.0, 4.0};
    double center[2] = {1.0, 1.0};
    double err = maxis_contour_error_circular(point, center, 5.0);
    ASSERT_NEAR(err, 2.0, 1e-9);
    PASS();
}

static void test_contour_error_circular_outside(void) {
    TEST("contour error circular point outside circle");
    double point[2]  = {4.0, 0.0};
    double center[2] = {0.0, 0.0};
    double err = maxis_contour_error_circular(point, center, 3.0);
    ASSERT_NEAR(err, 1.0, 1e-9);
    PASS();
}

static void test_contour_error_circular_null_or_invalid(void) {
    TEST("contour error circular null/invalid params");
    double p[2] = {1.0, 1.0};
    assert(maxis_contour_error_circular(NULL, p, 1.0) == 0.0);
    assert(maxis_contour_error_circular(p, NULL, 1.0) == 0.0);
    assert(maxis_contour_error_circular(p, p, 0.0) == 0.0);
    assert(maxis_contour_error_circular(p, p, -1.0) == 0.0);
    PASS();
}

/* =========================================================================
 * L5 -- Look-Ahead Initialization
 * ========================================================================= */

static void test_lookahead_init_basic(void) {
    TEST("lookahead init basic parameters");
    maxis_lookahead_t la;
    int rc = maxis_lookahead_init(&la, 10, 5, 2000.0, 100.0, 0.01);
    assert(rc == 0);
    assert(la.num_segments == 10);
    assert(la.look_ahead_count == 5);
    assert(la.acceleration_max == 2000.0);
    assert(la.path_velocity_desired == 100.0);
    assert(la.corner_tolerance == 0.01);
    assert(la.segment_lengths != NULL);
    assert(la.corner_angles != NULL);
    assert(la.entry_velocities != NULL);
    assert(la.exit_velocities != NULL);
    maxis_lookahead_free(&la);
    assert(la.segment_lengths == NULL);
    assert(la.num_segments == 0);
    PASS();
}

static void test_lookahead_init_zero_lookahead(void) {
    TEST("lookahead init zero look_ahead defaults to 10");
    maxis_lookahead_t la;
    int rc = maxis_lookahead_init(&la, 5, 0, 1000.0, 50.0, 0.1);
    assert(rc == 0);
    assert(la.look_ahead_count == 10);
    maxis_lookahead_free(&la);
    PASS();
}

static void test_lookahead_init_invalid(void) {
    TEST("lookahead init null pointer fails");
    assert(maxis_lookahead_init(NULL, 5, 2, 1000.0, 50.0, 0.1) == -1);
    PASS();

    TEST("lookahead init zero segments fails");
    maxis_lookahead_t la;
    assert(maxis_lookahead_init(&la, 0, 2, 1000.0, 50.0, 0.1) == -1);
    PASS();

    TEST("lookahead init non-positive acceleration fails");
    assert(maxis_lookahead_init(&la, 5, 2, 0.0, 50.0, 0.1) == -1);
    assert(maxis_lookahead_init(&la, 5, 2, -100.0, 50.0, 0.1) == -1);
    PASS();
}

/* =========================================================================
 * L5 -- Look-Ahead Compute
 * ========================================================================= */

static void test_lookahead_compute_straight_line(void) {
    TEST("lookahead compute straight line (no corners)");
    maxis_lookahead_t la;
    assert(maxis_lookahead_init(&la, 3, 3, 2000.0, 100.0, 1.0) == 0);

    double lengths[3]     = {100.0, 100.0, 100.0};
    double angles[3]      = {0.0, 0.0, 0.0};
    double v_start = 0.0;
    double v_end   = 0.0;

    int rc = maxis_lookahead_compute(&la, lengths, angles, v_start, v_end);
    assert(rc == 0);

    for (uint32_t i = 0; i < la.num_segments; i++) {
        assert(la.entry_velocities[i] >= 0.0);
        assert(la.exit_velocities[i] >= 0.0);
    }
    ASSERT_NEAR(la.exit_velocities[2], v_end, 1e-9);

    maxis_lookahead_free(&la);
    PASS();
}

static void test_lookahead_compute_with_corner(void) {
    TEST("lookahead compute with corner constraint");
    maxis_lookahead_t la;
    assert(maxis_lookahead_init(&la, 3, 3, 2000.0, 1000.0, 0.1) == 0);

    double lengths[3] = {10.0, 10.0, 10.0};
    double angles[3]  = {M_PI / 2.0, 0.0, 0.0};
    double v_start = 0.0;
    double v_end   = 0.0;

    int rc = maxis_lookahead_compute(&la, lengths, angles, v_start, v_end);
    assert(rc == 0);

    double expected_v_corner = sqrt(2000.0 * 0.1 / sin(M_PI / 4.0));
    assert(la.exit_velocities[0] <= expected_v_corner + 1e-6);

    for (uint32_t i = 0; i < la.num_segments; i++) {
        assert(la.entry_velocities[i] <= 1000.0 + 1e-9);
        assert(la.exit_velocities[i] <= 1000.0 + 1e-9);
    }

    maxis_lookahead_free(&la);
    PASS();
}

static void test_lookahead_compute_null(void) {
    TEST("lookahead compute null params fail");
    maxis_lookahead_t la;
    assert(maxis_lookahead_init(&la, 3, 2, 1000.0, 50.0, 1.0) == 0);

    double lengths[3] = {10.0, 10.0, 10.0};
    double angles[3]  = {0.0, 0.0, 0.0};

    assert(maxis_lookahead_compute(NULL, lengths, angles, 0.0, 0.0) == -1);
    assert(maxis_lookahead_compute(&la, NULL, angles, 0.0, 0.0) == -1);
    assert(maxis_lookahead_compute(&la, lengths, NULL, 0.0, 0.0) == -1);

    maxis_lookahead_free(&la);
    PASS();
}

/* =========================================================================
 * L5 -- Corner Blend Computation
 * ========================================================================= */

static void test_corner_blend_right_angle_2d(void) {
    TEST("corner blend right angle 2D");
    double pa[2] = {0.0, 0.0};
    double pb[2] = {10.0, 0.0};
    double pc[2] = {10.0, 10.0};

    maxis_corner_blend_t blend;
    int rc = maxis_corner_blend_compute(pa, pb, pc, 2, 0.0, &blend);
    assert(rc == 0);
    assert(blend.valid == 1);
    ASSERT_NEAR(blend.angle_deg, 90.0, 1e-6);
    assert(blend.distance > 0.0);
    assert(blend.distance <= 10.0 * 0.8);
    assert(blend.curvature > 0.0);
    PASS();
}

static void test_corner_blend_custom_distance(void) {
    TEST("corner blend custom distance (within segment limits)");
    /* Use segments long enough that 0.8*min(len_a,len_b) > custom_d */
    double pa[2] = {0.0, 0.0};
    double pb[2] = {100.0, 0.0};
    double pc[2] = {104.0, 10.0};

    maxis_corner_blend_t blend;
    double custom_d = 2.5;
    int rc = maxis_corner_blend_compute(pa, pb, pc, 2, custom_d, &blend);
    assert(rc == 0);
    assert(blend.valid == 1);
    ASSERT_NEAR(blend.distance, custom_d, 1e-9);
    assert(blend.type == MAXIS_CORNER_BLEND_LINEAR);
    PASS();
}

static void test_corner_blend_straight_line(void) {
    TEST("corner blend straight line (collinear)");
    double pa[2] = {0.0, 0.0};
    double pb[2] = {5.0, 5.0};
    double pc[2] = {10.0, 10.0};

    maxis_corner_blend_t blend;
    int rc = maxis_corner_blend_compute(pa, pb, pc, 2, 0.0, &blend);
    assert(rc == 0);
    assert(blend.valid == 1);
    assert(blend.type == MAXIS_CORNER_NONE);
    assert(blend.distance == 0.0);
    ASSERT_NEAR(blend.curvature, 0.0, 1e-9);
    PASS();
}

static void test_corner_blend_180_reversal(void) {
    TEST("corner blend 180-degree reversal");
    double pa[2] = {0.0, 0.0};
    double pb[2] = {10.0, 0.0};
    double pc[2] = {0.0, 0.0};

    maxis_corner_blend_t blend;
    int rc = maxis_corner_blend_compute(pa, pb, pc, 2, 0.0, &blend);
    assert(rc == 0);
    assert(blend.valid == 1);
    ASSERT_NEAR(blend.angle_deg, 180.0, 1e-6);
    assert(blend.distance > 0.0);
    PASS();
}

static void test_corner_blend_3d(void) {
    TEST("corner blend 3D path");
    double pa[3] = {0.0, 0.0, 0.0};
    double pb[3] = {5.0, 0.0, 0.0};
    double pc[3] = {5.0, 3.0, 4.0};

    maxis_corner_blend_t blend;
    int rc = maxis_corner_blend_compute(pa, pb, pc, 3, 0.0, &blend);
    assert(rc == 0);
    assert(blend.valid == 1);
    ASSERT_NEAR(blend.angle_deg, 90.0, 1e-6);
    PASS();
}

static void test_corner_blend_null(void) {
    TEST("corner blend null params fail");
    double p[2] = {0.0, 0.0};
    maxis_corner_blend_t blend;
    assert(maxis_corner_blend_compute(NULL, p, p, 2, 0.0, &blend) == -1);
    assert(maxis_corner_blend_compute(p, NULL, p, 2, 0.0, &blend) == -1);
    assert(maxis_corner_blend_compute(p, p, NULL, 2, 0.0, &blend) == -1);
    assert(maxis_corner_blend_compute(p, p, p, 2, 0.0, NULL) == -1);
    assert(maxis_corner_blend_compute(p, p, p, 0, 0.0, &blend) == -1);
    PASS();

    TEST("corner blend degenerate segment fails");
    double pa[2] = {10.0, 0.0};
    double pb[2] = {10.0, 0.0};
    double pc[2] = {10.0, 0.0};
    assert(maxis_corner_blend_compute(pa, pb, pc, 2, 0.0, &blend) == -1);
    PASS();
}

/* =========================================================================
 * L5 -- Corner Velocity Limit
 * ========================================================================= */

static void test_corner_velocity_limit_90deg(void) {
    TEST("corner velocity limit 90-degree corner");
    double v = maxis_corner_velocity_limit(M_PI / 2.0, 1.0, 2000.0);
    double expected = sqrt(2000.0 * 1.0 / (2.0 * sin(M_PI / 4.0)));
    ASSERT_NEAR(v, expected, 1e-6);
    PASS();
}

static void test_corner_velocity_limit_straight(void) {
    TEST("corner velocity limit straight line (no limit)");
    double v = maxis_corner_velocity_limit(1e-7, 1.0, 1000.0);
    assert(v > 1e10);
    PASS();
}

static void test_corner_velocity_limit_invalid(void) {
    TEST("corner velocity limit zero blend distance");
    assert(maxis_corner_velocity_limit(M_PI / 4.0, 0.0, 1000.0) > 1e10);
    PASS();

    TEST("corner velocity limit zero acceleration");
    assert(maxis_corner_velocity_limit(M_PI / 4.0, 1.0, 0.0) > 1e10);
    PASS();

    TEST("corner velocity limit reversal");
    double v_rev = maxis_corner_velocity_limit(M_PI, 1.0, 2000.0);
    assert(v_rev > 0.0);
    PASS();
}

/* =========================================================================
 * L5 -- Vector Angle Computation
 * ========================================================================= */

static void test_vector_angle_orthogonal(void) {
    TEST("vector angle orthogonal 2D");
    double v1[2] = {1.0, 0.0};
    double v2[2] = {0.0, 1.0};
    double angle = maxis_vector_angle(v1, v2, 2);
    ASSERT_NEAR(angle, M_PI / 2.0, 1e-9);
    PASS();
}

static void test_vector_angle_parallel(void) {
    TEST("vector angle parallel vectors");
    double v1[3] = {2.0, 0.0, 0.0};
    double v2[3] = {5.0, 0.0, 0.0};
    double angle = maxis_vector_angle(v1, v2, 3);
    ASSERT_NEAR(angle, 0.0, 1e-9);
    PASS();
}

static void test_vector_angle_anti_parallel(void) {
    TEST("vector angle anti-parallel vectors (180 deg)");
    double v1[2] = {1.0, 0.0};
    double v2[2] = {-1.0, 0.0};
    double angle = maxis_vector_angle(v1, v2, 2);
    ASSERT_NEAR(angle, M_PI, 1e-9);
    PASS();
}

static void test_vector_angle_45deg(void) {
    TEST("vector angle 45 degrees");
    double v1[2] = {1.0, 0.0};
    double v2[2] = {1.0, 1.0};
    double angle = maxis_vector_angle(v1, v2, 2);
    ASSERT_NEAR(angle, M_PI / 4.0, 1e-9);
    PASS();
}

static void test_vector_angle_null(void) {
    TEST("vector angle null pointers");
    double v[2] = {1.0, 0.0};
    assert(maxis_vector_angle(NULL, v, 2) == 0.0);
    assert(maxis_vector_angle(v, NULL, 2) == 0.0);
    assert(maxis_vector_angle(v, v, 0) == 0.0);
    PASS();
}

static void test_vector_angle_zero_length(void) {
    TEST("vector angle zero-length vector");
    double v1[2] = {0.0, 0.0};
    double v2[2] = {1.0, 1.0};
    double angle = maxis_vector_angle(v1, v2, 2);
    assert(angle == 0.0);
    PASS();
}

/* =========================================================================
 * L6 -- Canonical Problem: Look-ahead for CNC path with corners
 * ========================================================================= */

static void test_cnc_path_with_corners(void) {
    TEST("lookahead CNC path with multiple corners");
    maxis_lookahead_t la;
    assert(maxis_lookahead_init(&la, 5, 10, 5000.0, 500.0, 0.05) == 0);

    double lengths[5] = {50.0, 50.0, 50.0, 50.0, 50.0};
    double angles[5]  = {M_PI/2.0, M_PI/2.0, M_PI/2.0, M_PI/2.0, 0.0};

    int rc = maxis_lookahead_compute(&la, lengths, angles, 0.0, 0.0);
    assert(rc == 0);

    double v_corner_max = sqrt(5000.0 * 0.05 / sin(M_PI / 4.0));
    for (uint32_t i = 1; i < la.num_segments; i++) {
        assert(la.entry_velocities[i] <= v_corner_max + 1e-6);
    }

    maxis_lookahead_free(&la);
    PASS();
}

/* =========================================================================
 * Main
 * ========================================================================= */

int main(void) {
    printf("=== test_maxis_path_planning ===\n");

    test_corner_blend_names();

    test_contour_error_linear_on_segment();
    test_contour_error_linear_off_segment();
    test_contour_error_linear_before_start();
    test_contour_error_linear_after_end();
    test_contour_error_linear_3d();
    test_contour_error_linear_degenerate();
    test_contour_error_linear_null();

    test_contour_error_circular_on_circle();
    test_contour_error_circular_inside();
    test_contour_error_circular_outside();
    test_contour_error_circular_null_or_invalid();

    test_lookahead_init_basic();
    test_lookahead_init_zero_lookahead();
    test_lookahead_init_invalid();

    test_lookahead_compute_straight_line();
    test_lookahead_compute_with_corner();
    test_lookahead_compute_null();

    test_corner_blend_right_angle_2d();
    test_corner_blend_custom_distance();
    test_corner_blend_straight_line();
    test_corner_blend_180_reversal();
    test_corner_blend_3d();
    test_corner_blend_null();

    test_corner_velocity_limit_90deg();
    test_corner_velocity_limit_straight();
    test_corner_velocity_limit_invalid();

    test_vector_angle_orthogonal();
    test_vector_angle_parallel();
    test_vector_angle_anti_parallel();
    test_vector_angle_45deg();
    test_vector_angle_null();
    test_vector_angle_zero_length();

    test_cnc_path_with_corners();

    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}
