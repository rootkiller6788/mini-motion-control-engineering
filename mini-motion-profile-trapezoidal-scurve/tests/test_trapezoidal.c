/**
 * @file test_trapezoidal.c
 * @brief Tests for Trapezoidal Velocity Profile
 *
 * Covers: L1 validation, L2 triangular degeneration,
 *         L3 evaluation at boundary times, L4 kinematic consistency,
 *         L5 profile computation with asymmetric accel/decel.
 */

#include "trapezoidal_profile.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int tests_run = 0;
static int tests_passed = 0;

#define TEST(name) do { tests_run++; printf("  TEST: %s ... ", name); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)
#define FAIL(msg) do { printf("FAIL: %s\n", msg); } while(0)

#define EPS 1e-9

/* =========================================================================
 * L1 — Initialization and Validation
 * ========================================================================= */

static void test_init_defaults(void) {
    TEST("Trap init sets defaults");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    assert(p.status == MP_STATUS_IDLE);
    assert(p.is_computed == 0);
    assert(p.is_triangular == 1);
    assert(p.acceleration > 0.0);
    assert(p.deceleration > 0.0);
    assert(p.velocity_max > 0.0);
    PASS();
}

static void test_init_null(void) {
    TEST("Trap init with NULL (no crash)");
    mp_trap_init(NULL);
    PASS();
}

static void test_set_motion(void) {
    TEST("Trap set_motion");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    assert(p.start_position == 0.0);
    assert(p.target_position == 100.0);
    assert(p.distance == 100.0);
    assert(p.start_velocity == 0.0);
    assert(p.end_velocity == 0.0);
    assert(p.velocity_max == 10.0);
    assert(p.acceleration == 5.0);
    assert(p.deceleration == 5.0);
    PASS();
}

/* =========================================================================
 * L2 & L5 — Profile Computation
 * ========================================================================= */

static void test_compute_trapezoidal(void) {
    TEST("Trap compute — trapezoidal (reaches v_max)");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_OK);
    assert(p.is_computed == 1);
    assert(p.is_triangular == 0);
    assert(p.v_peak == 100.0);
    assert(p.t_accel > 0.0);
    assert(p.t_cruise > 0.0);  /* Should have cruise phase */
    assert(p.t_decel > 0.0);
    assert(p.t_total > 0.0);
    /* Verify distance consistency */
    double d_check = mp_trap_total_distance(&p);
    assert(fabs(d_check - fabs(p.distance)) < 1e-6);
    PASS();
}

static void test_compute_triangular(void) {
    TEST("Trap compute — triangular (cannot reach v_max)");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    /* Short distance: 5 units, v_max=100, a=20 → triangular */
    mp_trap_set_motion(&p, 0.0, 5.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_OK);
    assert(p.is_computed == 1);
    assert(p.is_triangular == 1);
    assert(p.v_peak < 100.0);
    assert(p.t_cruise == 0.0);
    assert(p.t_total > 0.0);
    double d_check = mp_trap_total_distance(&p);
    assert(fabs(d_check - 5.0) < 1e-6);
    PASS();
}

static void test_compute_zero_distance(void) {
    TEST("Trap compute — zero distance fails");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 0.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_ERR_INVALID_DISTANCE);
    PASS();
}

static void test_compute_zero_accel(void) {
    TEST("Trap compute — zero acceleration fails");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 100.0, 0.0, 5.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_ERR_ACCEL_UNSATISFIABLE);
    PASS();
}

static void test_compute_zero_vmax(void) {
    TEST("Trap compute — zero v_max fails");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 0.0, 5.0, 5.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret != MP_OK);
    PASS();
}

/* =========================================================================
 * L3 — Evaluation
 * ========================================================================= */

static void test_evaluate_at_start(void) {
    TEST("Trap evaluate at t=0");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    mp_trajectory_point_t pt = mp_trap_evaluate(&p, 0.0);
    assert(fabs(pt.position - 0.0) < EPS);
    assert(fabs(pt.velocity - 0.0) < EPS);
    assert(fabs(pt.acceleration) < EPS);
    PASS();
}

static void test_evaluate_at_end(void) {
    TEST("Trap evaluate at t=t_total");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    mp_trajectory_point_t pt = mp_trap_evaluate(&p, p.t_total);
    assert(fabs(pt.position - 100.0) < EPS);
    assert(fabs(pt.velocity) < EPS);
    assert(fabs(pt.acceleration) < EPS);
    PASS();
}

static void test_evaluate_at_midpoint_time(void) {
    TEST("Trap evaluate at t_total/2");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_trap_compute(&p);

    double t_mid = p.t_total / 2.0;
    mp_trajectory_point_t pt = mp_trap_evaluate(&p, t_mid);

    /* Position should be roughly halfway */
    double half = 500.0;
    assert(fabs(pt.position - half) < 50.0);  /* Allow some asymmetry */
    printf("(pos=%.2f at t=%.4f/%.4f) ", pt.position, t_mid, p.t_total);
    PASS();
}

static void test_evaluate_beyond_end(void) {
    TEST("Trap evaluate beyond t_total — clamps to end");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    mp_trajectory_point_t pt = mp_trap_evaluate(&p, p.t_total + 10.0);
    assert(fabs(pt.position - 100.0) < EPS);
    assert(fabs(pt.velocity) < EPS);
    PASS();
}

static void test_evaluate_negative_time(void) {
    TEST("Trap evaluate negative time — clamps to start");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    mp_trajectory_point_t pt = mp_trap_evaluate(&p, -5.0);
    assert(fabs(pt.position - 0.0) < EPS);
    assert(fabs(pt.velocity - 0.0) < EPS);
    PASS();
}

/* =========================================================================
 * L3 — Phase Detection
 * ========================================================================= */

static void test_phase_detection(void) {
    TEST("Trap phase detection");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_trap_compute(&p);

    assert(mp_trap_current_phase(&p, -1.0) == MP_SEGMENT_NONE);
    assert(mp_trap_current_phase(&p, p.t_accel / 2.0) == MP_SEGMENT_ACCEL_CONSTANT);
    if (p.t_cruise > 0) {
        assert(mp_trap_current_phase(&p, p.t_accel + p.t_cruise / 2.0) == MP_SEGMENT_VEL_CONSTANT);
    }
    assert(mp_trap_current_phase(&p, p.t_total + 1.0) == MP_SEGMENT_NONE);
    PASS();
}

/* =========================================================================
 * L4 — Kinematic Consistency
 * ========================================================================= */

static void test_kinematic_integration(void) {
    TEST("Trap kinematic integration — v=dp/dt consistency");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    /* Numerical derivative check: v ≈ Δp/Δt */
    double dt = 0.001;
    for (double t = 0.001; t < p.t_total - 0.001; t += 0.01) {
        mp_trajectory_point_t pt_prev = mp_trap_evaluate(&p, t - dt);
        mp_trajectory_point_t pt_next = mp_trap_evaluate(&p, t + dt);
        double v_numerical = (pt_next.position - pt_prev.position) / (2.0 * dt);
        mp_trajectory_point_t pt = mp_trap_evaluate(&p, t);
        assert(fabs(v_numerical - pt.velocity) < 0.01);
    }
    PASS();
}

static void test_acceleration_phase_sign(void) {
    TEST("Trap acceleration sign matches direction");
    mp_trap_profile_t p;
    mp_trap_init(&p);

    /* Positive direction */
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);
    mp_trajectory_point_t pt_accel = mp_trap_evaluate(&p, p.t_accel * 0.5);
    assert(pt_accel.acceleration > 0.0);

    /* Negative direction */
    mp_trap_profile_t p2;
    mp_trap_init(&p2);
    mp_trap_set_motion(&p2, 100.0, 0.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p2);
    mp_trajectory_point_t pt_accel2 = mp_trap_evaluate(&p2, p2.t_accel * 0.5);
    assert(pt_accel2.acceleration < 0.0);
    PASS();
}

/* =========================================================================
 * L5 — Time at Position
 * ========================================================================= */

static void test_time_at_position(void) {
    TEST("Trap time-at-position inverse kinematics");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    /* Forward: evaluate; Inverse: find time — should match */
    double targets[] = {0.0, 25.0, 50.0, 75.0, 100.0};
    for (int i = 0; i < 5; i++) {
        double t_found = mp_trap_time_at_position(&p, targets[i]);
        if (t_found >= 0.0) {
            mp_trajectory_point_t pt = mp_trap_evaluate(&p, t_found);
            assert(fabs(pt.position - targets[i]) < 0.1);
        }
    }

    /* Outside range */
    double t_bad = mp_trap_time_at_position(&p, -10.0);
    assert(t_bad < 0.0);

    t_bad = mp_trap_time_at_position(&p, 200.0);
    assert(t_bad < 0.0);

    PASS();
}

/* =========================================================================
 * L5 — RMS Velocity and Power Factor
 * ========================================================================= */

static void test_rms_velocity(void) {
    TEST("Trap RMS velocity");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    double v_rms = mp_trap_rms_velocity(&p);
    /* RMS should be positive and <= v_peak */
    assert(v_rms > 0.0);
    assert(v_rms <= p.v_peak);
    printf("(v_rms=%.4f, v_peak=%.4f) ", v_rms, p.v_peak);
    PASS();
}

static void test_peak_power_factor(void) {
    TEST("Trap peak power factor");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&p);

    double ppf = mp_trap_peak_power_factor(&p);
    assert(ppf > 0.0);
    assert(fabs(ppf - p.acceleration * p.v_peak) < EPS);
    PASS();
}

/* =========================================================================
 * L5 — Asymmetric Trapezoidal
 * ========================================================================= */

static void test_asymmetric_profile(void) {
    TEST("Trap asymmetric — different accel/decel");
    mp_trap_asymmetric_t ap;
    memset(&ap, 0, sizeof(ap));
    mp_trap_init(&ap.base);
    mp_trap_set_motion(&ap.base, 0.0, 200.0, 0.0, 0.0, 10.0, 5.0, 8.0);
    ap.accel_rate = 5.0;
    ap.decel_rate = 8.0;

    mp_result_code_t ret = mp_trap_asym_compute(&ap);
    assert(ret == MP_OK);
    assert(ap.base.t_accel != ap.base.t_decel);  /* Asymmetric */
    assert(ap.base.is_computed == 1);
    PASS();
}

/* =========================================================================
 * L5 — Edge Cases
 * ========================================================================= */

static void test_nonzero_start_velocity(void) {
    TEST("Trap with nonzero start velocity");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    /* Start at 2 m/s, target 100 m away */
    mp_trap_set_motion(&p, 0.0, 100.0, 2.0, 0.0, 10.0, 5.0, 5.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_OK);
    assert(p.v_peak > 2.0);
    PASS();
}

static void test_nonzero_end_velocity(void) {
    TEST("Trap with nonzero end velocity");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 100.0, 0.0, 2.0, 10.0, 5.0, 5.0);
    mp_result_code_t ret = mp_trap_compute(&p);
    assert(ret == MP_OK);
    /* Final velocity at end should be 2 m/s */
    mp_trajectory_point_t pt = mp_trap_evaluate(&p, p.t_total);
    assert(fabs(pt.velocity - 2.0) < EPS);
    PASS();
}

static void test_dump_not_null(void) {
    TEST("Trap dump produces output");
    mp_trap_profile_t p;
    mp_trap_init(&p);
    mp_trap_set_motion(&p, 0.0, 10.0, 0.0, 0.0, 1.0, 2.0, 2.0);
    mp_trap_compute(&p);

    char buf[1024];
    mp_trap_dump(&p, buf, sizeof(buf));
    assert(strlen(buf) > 0);
    PASS();
}

/* =========================================================================
 * Main
 * ========================================================================= */

int main(void) {
    printf("============================================\n");
    printf("  Trapezoidal Profile Test Suite\n");
    printf("============================================\n\n");

    test_init_defaults();
    test_init_null();
    test_set_motion();
    test_compute_trapezoidal();
    test_compute_triangular();
    test_compute_zero_distance();
    test_compute_zero_accel();
    test_compute_zero_vmax();
    test_evaluate_at_start();
    test_evaluate_at_end();
    test_evaluate_at_midpoint_time();
    test_evaluate_beyond_end();
    test_evaluate_negative_time();
    test_phase_detection();
    test_kinematic_integration();
    test_acceleration_phase_sign();
    test_time_at_position();
    test_rms_velocity();
    test_peak_power_factor();
    test_asymmetric_profile();
    test_nonzero_start_velocity();
    test_nonzero_end_velocity();
    test_dump_not_null();

    printf("\n============================================\n");
    printf("  Results: %d/%d tests passed\n", tests_passed, tests_run);
    printf("============================================\n");

    return (tests_passed == tests_run) ? 0 : 1;
}
