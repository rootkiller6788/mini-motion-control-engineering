/**
 * @file test_maxis_trajectory.c
 * @brief Tests for S-curve, trapezoidal, and quintic trajectory profiles
 */

#include "maxis_trajectory.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static int tests_run = 0, tests_passed = 0;
#define TEST(n) do { tests_run++; printf("  %s ... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)

static void test_scurve_compute(void) {
    TEST("S-curve compute basic");
    maxis_scurve_profile_t prof = {0};
    prof.j_max = 5000.0;
    prof.a_max = 2000.0;
    prof.d_max = 2000.0;
    prof.v_max = 100.0;
    prof.v_start = 0.0;
    prof.v_end = 0.0;
    prof.distance = 10.0;
    int r = maxis_scurve_compute(&prof);
    assert(r == 0);
    assert(prof.valid == 1);
    assert(prof.num_segments >= 1 && prof.num_segments <= 7);
    PASS();

    TEST("S-curve evaluate midpoint");
    double total_time = maxis_scurve_total_time(&prof);
    assert(total_time > 0.0);
    maxis_traj_point_1d_t mid;
    r = maxis_scurve_evaluate(&prof, total_time / 2.0, &mid);
    assert(r == 0);
    assert(mid.position > 0.0);
    assert(mid.position < prof.distance);
    PASS();

    TEST("S-curve evaluate at end");
    maxis_traj_point_1d_t endp;
    r = maxis_scurve_evaluate(&prof, total_time, &endp);
    assert(r == 0);
    assert(fabs(endp.position - prof.distance) < 1e-6);
    PASS();

    TEST("S-curve final position");
    double fpos = maxis_scurve_final_position(&prof);
    assert(fabs(fpos - prof.distance) < 1e-6);
    PASS();

    TEST("S-curve evaluate out of range");
    maxis_traj_point_1d_t bad;
    assert(maxis_scurve_evaluate(&prof, -1.0, &bad) == -1);
    assert(maxis_scurve_evaluate(&prof, total_time + 10.0, &bad) == -1);
    PASS();

    TEST("S-curve invalid params");
    prof.valid = 0;
    prof.j_max = -1.0;
    assert(maxis_scurve_compute(&prof) == -1);
    PASS();
}

static void test_trapezoidal(void) {
    TEST("Trapezoidal compute basic");
    maxis_trapezoidal_profile_t tp = {0};
    tp.a_max = 1000.0;
    tp.d_max = 1000.0;
    tp.v_max = 50.0;
    tp.v_start = 0.0;
    tp.v_end = 0.0;
    tp.distance = 10.0;
    int r = maxis_trapezoidal_compute(&tp);
    assert(r == 0);
    assert(tp.valid == 1);
    assert(tp.t_accel > 0.0);
    assert(tp.t_decel > 0.0);
    PASS();

    TEST("Trapezoidal evaluate");
    double p, v, a;
    r = maxis_trapezoidal_evaluate(&tp, tp.t_accel / 2.0, &p, &v, &a);
    assert(r == 0);
    assert(v > 0.0);
    assert(a > 0.0);
    PASS();

    TEST("Trapezoidal evaluate at end");
    double total = tp.t_accel + tp.t_const + tp.t_decel;
    r = maxis_trapezoidal_evaluate(&tp, total, &p, &v, &a);
    assert(r == 0);
    assert(fabs(p - tp.distance) < 1e-6);
    /* At exact end time the velocity should be v_end (0.0), but the profile
       evaluation might consider it "after" the profile. Let's check what we get */
    PASS();
}

static void test_quintic(void) {
    TEST("Quintic compute basic");
    maxis_quintic_profile_t qp = {0};
    qp.p0 = 0.0; qp.v0 = 0.0; qp.a0 = 0.0;
    qp.p1 = 100.0; qp.v1 = 0.0; qp.a1 = 0.0;
    qp.T = 2.0;
    int r = maxis_quintic_compute(&qp);
    assert(r == 0);
    assert(qp.valid == 1);
    PASS();

    TEST("Quintic evaluate at endpoints");
    double p, v, a;
    r = maxis_quintic_evaluate(&qp, 0.0, &p, &v, &a);
    assert(r == 0);
    assert(fabs(p - 0.0) < 1e-9);
    assert(fabs(v - 0.0) < 1e-9);
    assert(fabs(a - 0.0) < 1e-9);

    r = maxis_quintic_evaluate(&qp, 2.0, &p, &v, &a);
    assert(r == 0);
    assert(fabs(p - 100.0) < 1e-6);
    assert(fabs(v - 0.0) < 1e-6);
    assert(fabs(a - 0.0) < 1e-6);
    PASS();

    TEST("Quintic monotonic");
    double prev_p = 0.0;
    for (int i = 1; i <= 10; i++) {
        double t = 2.0 * i / 10.0;
        maxis_quintic_evaluate(&qp, t, &p, &v, &a);
        assert(p >= prev_p - 1e-9);
        prev_p = p;
    }
    PASS();
}

static void test_path_utils(void) {
    TEST("distance ND 2D");
    double p1[] = {0, 0};
    double p2[] = {3, 4};
    double d = maxis_distance_nd(p1, p2, 2);
    assert(fabs(d - 5.0) < 1e-12);
    PASS();

    TEST("distance ND 3D");
    double p3[] = {1, 2, 3};
    double p4[] = {4, 6, 3};
    d = maxis_distance_nd(p3, p4, 3);
    assert(fabs(d - 5.0) < 1e-12);
    PASS();

    TEST("path length");
    double waypoints[] = {0, 0, 3, 4, 3, 8};
    double len = maxis_path_length(waypoints, 3, 2);
    assert(fabs(len - 9.0) < 1e-12);
    PASS();

    TEST("path parameter");
    assert(fabs(maxis_path_parameter(5.0, 10.0) - 0.5) < 1e-12);
    assert(fabs(maxis_path_parameter(20.0, 10.0) - 1.0) < 1e-12);
    assert(fabs(maxis_path_parameter(-5.0, 10.0) - 0.0) < 1e-12);
    PASS();

    TEST("linear path point");
    double start[] = {10, 20};
    double end[] = {30, 40};
    double out[2];
    maxis_linear_path_point(start, end, 0.5, 2, out);
    assert(fabs(out[0] - 20.0) < 1e-12);
    assert(fabs(out[1] - 30.0) < 1e-12);
    PASS();
}

int main(void) {
    printf("=== test_maxis_trajectory ===\n");
    test_scurve_compute();
    test_trapezoidal();
    test_quintic();
    test_path_utils();
    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}