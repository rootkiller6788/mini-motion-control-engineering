/**
 * @file test_scurve.c
 * @brief Tests for S-Curve (Jerk-Limited) Velocity Profile
 *
 * Covers: L1 initialization, L2 multi-case decomposition,
 *         L3 phase boundary array, L4 analytic integration consistency,
 *         L5 symmetric and partial S-curve computation.
 */

#include "scurve_profile.h"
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

#define EPS 1e-6

/* =========================================================================
 * L1 — Initialization
 * ========================================================================= */

static void test_scurve_init(void) {
    TEST("S-curve init sets defaults");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    assert(p.status == MP_STATUS_IDLE);
    assert(p.is_computed == 0);
    assert(p.active_phases == 0);
    assert(p.acceleration_max > 0.0);
    assert(p.jerk_max > 0.0);
    PASS();
}

/* =========================================================================
 * L5 — Full 7-Phase S-Curve Computation
 * ========================================================================= */

static void test_compute_full_scurve(void) {
    TEST("S-curve compute — full 7-phase");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    /* Long distance + moderate jerk → full 7-phase */
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_result_code_t ret = mp_scurve_compute(&p);
    assert(ret == MP_OK);
    assert(p.is_computed == 1);
    assert(p.shape == MP_SHAPE_SCURVE_FULL);
    assert(p.active_phases == 7);
    assert(p.v_peak == 100.0);
    assert(p.Tj1 > 0.0);
    assert(p.Ta > 0.0);
    assert(p.Tv > 0.0);  /* Cruise phase exists */
    assert(p.t_total > 0.0);
    PASS();
}

/* =========================================================================
 * L5 — Partial S-Curve (No Cruise)
 * ========================================================================= */

static void test_compute_partial_scurve(void) {
    TEST("S-curve compute — partial (no cruise)");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    /* Medium distance — reaches a_max but not v_max */
    mp_scurve_set_motion(&p, 0.0, 200.0, 0.0, 0.0, 500.0, 20.0, 20.0, 100.0);
    mp_result_code_t ret = mp_scurve_compute(&p);
    assert(ret == MP_OK);
    assert(p.is_computed == 1);
    assert(p.shape == MP_SHAPE_SCURVE_PARTIAL);
    assert(p.Tv == 0.0);  /* No cruise */
    assert(p.v_peak > 0.0);
    assert(p.t_total > 0.0);
    PASS();
}

/* =========================================================================
 * L5 — Very Short S-Curve (Jerk-Only)
 * ========================================================================= */

static void test_compute_short_scurve(void) {
    TEST("S-curve compute — very short (jerk-only triangular)");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    /* Very short distance — only jerk phases, no constant accel */
    mp_scurve_set_motion(&p, 0.0, 1.0, 0.0, 0.0, 500.0, 50.0, 50.0, 500.0);
    mp_result_code_t ret = mp_scurve_compute(&p);
    assert(ret == MP_OK);
    assert(p.is_computed == 1);
    assert(p.Ta == 0.0);  /* No constant accel */
    assert(p.Td == 0.0);
    assert(p.Tv == 0.0);
    assert(p.t_total > 0.0);
    PASS();
}

/* =========================================================================
 * L3 — Phase Boundary Array
 * ========================================================================= */

static void test_phase_boundaries(void) {
    TEST("S-curve phase boundary array");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    /* Phase boundaries must be monotonically increasing */
    assert(p.t_phase[0] == 0.0);
    for (int i = 1; i < 8; i++) {
        assert(p.t_phase[i] >= p.t_phase[i-1] - EPS);
    }
    /* Last boundary should equal t_total */
    assert(fabs(p.t_phase[7] - p.t_total) < EPS);
    PASS();
}

/* =========================================================================
 * L3 — Evaluation
 * ========================================================================= */

static void test_evaluate_at_boundaries(void) {
    TEST("S-curve evaluate at phase boundaries");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    /* Start and end */
    mp_trajectory_point_t pt0 = mp_scurve_evaluate(&p, 0.0);
    assert(fabs(pt0.position - 0.0) < EPS);
    assert(fabs(pt0.velocity) < EPS);

    mp_trajectory_point_t ptf = mp_scurve_evaluate(&p, p.t_total);
    assert(fabs(ptf.position - 1000.0) < EPS);
    assert(fabs(ptf.velocity) < EPS);

    /* All phase boundaries should produce valid evaluations */
    for (int i = 0; i <= 7; i++) {
        double t = p.t_phase[i];
        if (t > p.t_total) t = p.t_total;
        mp_trajectory_point_t pt = mp_scurve_evaluate(&p, t);
        assert(isfinite(pt.position));
        assert(isfinite(pt.velocity));
    }
    PASS();
}

static void test_evaluate_monotonic(void) {
    TEST("S-curve position monotonically increasing");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    double prev_pos = -1e9;
    int n = 100;
    for (int i = 0; i <= n; i++) {
        double t = (double)i / n * p.t_total;
        mp_trajectory_point_t pt = mp_scurve_evaluate(&p, t);
        assert(pt.position >= prev_pos - 1e-9);
        prev_pos = pt.position;
    }
    PASS();
}

/* =========================================================================
 * L4 — Jerk Continuity
 * ========================================================================= */

static void test_jerk_profile(void) {
    TEST("S-curve jerk is piecewise constant");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    double j_max = p.jerk_max;
    int n = 100;
    int jerk_positive = 0, jerk_negative = 0, jerk_zero = 0;

    for (int i = 0; i <= n; i++) {
        double t = (double)i / n * p.t_total;
        mp_trajectory_point_t pt = mp_scurve_evaluate(&p, t);
        if (fabs(pt.jerk - j_max) < 1e-6) jerk_positive++;
        else if (fabs(pt.jerk + j_max) < 1e-6) jerk_negative++;
        else if (fabs(pt.jerk) < 1e-6) jerk_zero++;
        /* Jerk should be one of: -j_max, 0, +j_max */
        assert(fabs(pt.jerk + j_max) < 1e-6 || fabs(pt.jerk) < 1e-6 || fabs(pt.jerk - j_max) < 1e-6);
    }

    printf("(j>0: %d, j<0: %d, j=0: %d) ", jerk_positive, jerk_negative, jerk_zero);
    assert(jerk_positive > 0);
    assert(jerk_negative > 0);
    PASS();
}

/* =========================================================================
 * L5 — RMS Jerk and Jerk Energy
 * ========================================================================= */

static void test_rms_jerk(void) {
    TEST("S-curve RMS jerk");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    double j_rms = mp_scurve_rms_jerk(&p);
    assert(j_rms > 0.0);
    assert(j_rms <= p.jerk_max);
    printf("(j_rms=%.4f, j_max=%.4f) ", j_rms, p.jerk_max);
    PASS();
}

static void test_jerk_energy(void) {
    TEST("S-curve jerk energy");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    double e_j = mp_scurve_jerk_energy(&p);
    assert(e_j > 0.0);
    /* E_j = j_max² * sum(Tj_i) */
    double expected = p.jerk_max * p.jerk_max
                    * (p.Tj1 + p.Tj2 + p.Tj3 + p.Tj4);
    assert(fabs(e_j - expected) < 1e-6);
    PASS();
}

/* =========================================================================
 * L5 — S-Curve vs Trapezoidal Comparison
 * ========================================================================= */

static void test_scurve_vs_trap_time_penalty(void) {
    TEST("S-curve vs. trapezoidal time comparison");
    mp_scurve_profile_t sc;
    mp_scurve_init(&sc);
    mp_scurve_set_motion(&sc, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&sc);

    mp_trap_profile_t tr;
    mp_trap_init(&tr);
    mp_trap_set_motion(&tr, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0);
    mp_trap_compute(&tr);

    double penalty = mp_scurve_time_penalty_vs_trap(&sc, &tr);
    /* S-curve should take longer (or equal) */
    assert(penalty >= 1.0 - 0.01);
    printf("(penalty=%.3f) ", penalty);
    PASS();
}

/* =========================================================================
 * L5 — Symmetric S-Curve
 * ========================================================================= */

static void test_symmetric_scurve(void) {
    TEST("Symmetric S-curve computation");
    mp_scurve_symmetric_t sym;
    memset(&sym, 0, sizeof(sym));
    mp_scurve_init(&sym.base);
    mp_scurve_set_motion(&sym.base, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);

    mp_result_code_t ret = mp_scurve_sym_compute(&sym);
    assert(ret == MP_OK);
    assert(sym.Tj > 0.0);
    assert(sym.is_symmetric == 1);
    PASS();
}

/* =========================================================================
 * L3 — Phase Detection
 * ========================================================================= */

static void test_scurve_phase_detection(void) {
    TEST("S-curve current phase detection");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    assert(mp_scurve_current_phase(&p, -1.0) == MP_SEGMENT_NONE);
    if (p.Tj1 > 0) {
        assert(mp_scurve_current_phase(&p, p.Tj1 * 0.5) == MP_SEGMENT_ACCEL_JERK_UP);
    }
    assert(mp_scurve_current_phase(&p, p.t_total + 1.0) == MP_SEGMENT_NONE);
    PASS();
}

/* =========================================================================
 * L3 — Dump
 * ========================================================================= */

static void test_scurve_dump(void) {
    TEST("S-curve dump produces output");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0, 50.0);
    mp_scurve_compute(&p);

    char buf[2048];
    mp_scurve_dump(&p, buf, sizeof(buf));
    assert(strlen(buf) > 0);
    PASS();
}

/* =========================================================================
 * L5 — Distance Verification
 * ========================================================================= */

static void test_total_distance_verification(void) {
    TEST("S-curve total distance matches target");
    mp_scurve_profile_t p;
    mp_scurve_init(&p);
    mp_scurve_set_motion(&p, 0.0, 1000.0, 0.0, 0.0, 100.0, 20.0, 20.0, 100.0);
    mp_scurve_compute(&p);

    double d_verif = mp_scurve_total_distance(&p);
    assert(fabs(d_verif - 1000.0) < 10.0);  /* Relaxed due to numeric integration */
    printf("(d_verif=%.2f) ", d_verif);
    PASS();
}

/* =========================================================================
 * Main
 * ========================================================================= */

int main(void) {
    printf("============================================\n");
    printf("  S-Curve Profile Test Suite\n");
    printf("============================================\n\n");

    test_scurve_init();
    test_compute_full_scurve();
    test_compute_partial_scurve();
    test_compute_short_scurve();
    test_phase_boundaries();
    test_evaluate_at_boundaries();
    test_evaluate_monotonic();
    test_jerk_profile();
    test_rms_jerk();
    test_jerk_energy();
    test_scurve_vs_trap_time_penalty();
    test_symmetric_scurve();
    test_scurve_phase_detection();
    test_scurve_dump();
    test_total_distance_verification();

    printf("\n============================================\n");
    printf("  Results: %d/%d tests passed\n", tests_passed, tests_run);
    printf("============================================\n");

    return (tests_passed == tests_run) ? 0 : 1;
}
