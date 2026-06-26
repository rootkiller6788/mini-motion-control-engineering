/**
 * @file test_maxis_interpolation.c
 * @brief Tests for path interpolation algorithms
 */

#include "maxis_interpolation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0, tests_passed = 0;
#define TEST(n) do { tests_run++; printf("  %s ... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)

static void test_linear_interp(void) {
    TEST("linear interpolate midpoint");
    double p0[] = {0, 0, 0};
    double p1[] = {10, 20, 30};
    double out[3];
    maxis_linear_interpolate(p0, p1, 3, 0.5, out);
    assert(fabs(out[0] - 5.0) < 1e-12);
    assert(fabs(out[1] - 10.0) < 1e-12);
    assert(fabs(out[2] - 15.0) < 1e-12);
    PASS();

    TEST("linear segment length");
    double len = maxis_linear_segment_length(p0, p1, 3);
    assert(fabs(len - sqrt(10.0*10.0 + 20.0*20.0 + 30.0*30.0)) < 1e-12);
    PASS();
}

static void test_circle_3points(void) {
    TEST("circle from 3 points");
    double p0[] = {1, 0};
    double p1[] = {0, 1};
    double p2[] = {-1, 0};
    double center[2], radius;
    int r = maxis_circle_from_3points(p0, p1, p2, center, &radius);
    assert(r == 0);
    assert(fabs(center[0]) < 1e-12);
    assert(fabs(center[1]) < 1e-12);
    assert(fabs(radius - 1.0) < 1e-9);
    PASS();

    TEST("circle from 3 collinear points");
    double c0[] = {0, 0};
    double c1[] = {1, 1};
    double c2[] = {2, 2};
    r = maxis_circle_from_3points(c0, c1, c2, center, &radius);
    assert(r == -1);
    PASS();
}

static void test_circular_interp_2d(void) {
    TEST("circular interp 2D CCW 90 degrees");
    double center[] = {0, 0};
    double out[2];
    maxis_circular_interpolate_2d(center, 10.0, 0.0, M_PI/2.0, 0, 1.0, out);
    assert(fabs(out[0] - 0.0) < 1e-9);
    assert(fabs(out[1] - 10.0) < 1e-9);
    PASS();
}

static void test_spline(void) {
    TEST("Catmull-Rom interpolate midpoint");
    double p0[] = {0, 0};
    double p1[] = {1, 1};
    double p2[] = {2, 0};
    double p3[] = {3, 1};
    double out[2];
    maxis_catmull_rom_interpolate(p0, p1, p2, p3, 2, 0.5, out);
    /* At t=0.5, Catmull-Rom should be between p1 and p2 */
    assert(out[0] > 1.0 && out[0] < 2.0);
    PASS();

    TEST("Catmull-Rom derivative");
    double deriv[2];
    maxis_catmull_rom_derivative(p0, p1, p2, p3, 2, 0.5, deriv);
    assert(deriv[0] != 0.0);
    PASS();

    TEST("B-spline basis sum to 1");
    double N[4];
    maxis_bspline_basis(0.5, N);
    double sum = N[0] + N[1] + N[2] + N[3];
    assert(fabs(sum - 1.0) < 1e-12);
    PASS();
}

static void test_arc_length(void) {
    TEST("arc length");
    assert(fabs(maxis_arc_length(10.0, M_PI) - 10.0*M_PI) < 1e-12);
    PASS();
}

int main(void) {
    printf("=== test_maxis_interpolation ===\n");
    test_linear_interp();
    test_circle_3points();
    test_circular_interp_2d();
    test_spline();
    test_arc_length();
    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}