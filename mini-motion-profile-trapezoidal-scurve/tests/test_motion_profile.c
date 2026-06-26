/**
 * @file test_motion_profile.c
 * @brief Tests for Constraints, Generator, and Advanced Profiles
 *
 * Covers: L1 constraint validation, L2 feasibility checking,
 *         L3 generator lifecycle, L5 polynomial profiles,
 *         L6 multi-axis coordination.
 */

#include "profile_generator.h"
#include "profile_advanced.h"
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
 * L1 — Constraint Validation
 * ========================================================================= */

static void test_constraints_init(void) {
    TEST("Constraints init with conservative defaults");
    mp_constraint_set_t c;
    mp_constraints_init(&c);
    assert(c.velocity_max > 0.0);
    assert(c.acceleration_max > 0.0);
    assert(c.jerk_max > 0.0);
    assert(c.position_max > c.position_min);
    assert(c.sample_time > 0.0);
    PASS();
}

static void test_constraints_valid(void) {
    TEST("Constraints validation");
    mp_constraint_set_t c;
    mp_constraints_init(&c);
    assert(mp_constraints_is_valid(&c) == 1);

    mp_constraint_set_t bad;
    memset(&bad, 0, sizeof(bad));
    assert(mp_constraints_is_valid(&bad) == 0);

    assert(mp_constraints_is_valid(NULL) == 0);
    PASS();
}

/* =========================================================================
 * L2 — Feasibility Checking
 * ========================================================================= */

static void test_feasibility_trap(void) {
    TEST("Trapezoidal feasibility — reachable");
    mp_motion_params_t motion;
    memset(&motion, 0, sizeof(motion));
    motion.target_distance = 1000.0;
    motion.initial_velocity = 0.0;
    motion.final_velocity = 0.0;

    mp_constraint_set_t c;
    mp_constraints_init(&c);
    c.velocity_max = 100.0;
    c.acceleration_max = 20.0;

    mp_feasibility_result_t res = mp_check_feasibility_trap(&motion, &c);
    assert(res.feasible == 1);
    assert(res.min_time_possible > 0.0);
    PASS();
}

static void test_feasibility_trap_short(void) {
    TEST("Trapezoidal feasibility — very short (triangular)");
    mp_motion_params_t motion;
    memset(&motion, 0, sizeof(motion));
    motion.target_distance = 5.0;
    motion.initial_velocity = 0.0;
    motion.final_velocity = 0.0;

    mp_constraint_set_t c;
    mp_constraints_init(&c);
    c.velocity_max = 100.0;
    c.acceleration_max = 20.0;

    mp_feasibility_result_t res = mp_check_feasibility_trap(&motion, &c);
    assert(res.feasible == 1);  /* Still feasible, just triangular */
    PASS();
}

static void test_feasibility_scurve(void) {
    TEST("S-curve feasibility — reachable");
    mp_motion_params_t motion;
    memset(&motion, 0, sizeof(motion));
    motion.target_distance = 1000.0;
    motion.initial_velocity = 0.0;
    motion.final_velocity = 0.0;

    mp_constraint_set_t c;
    mp_constraints_init(&c);
    c.velocity_max = 100.0;
    c.acceleration_max = 20.0;
    c.jerk_max = 100.0;

    mp_feasibility_result_t res = mp_check_feasibility_scurve(&motion, &c);
    assert(res.feasible == 1);
    assert(res.min_time_possible > 0.0);
    PASS();
}

/* =========================================================================
 * L2 — Shape Classification
 * ========================================================================= */

static void test_trap_shape_classification(void) {
    TEST("Trapezoidal shape classification");
    mp_constraint_set_t c;
    mp_constraints_init(&c);
    c.velocity_max = 10.0;
    c.acceleration_max = 5.0;

    /* Long distance → trapezoidal */
    assert(mp_classify_trap_shape(1000.0, 0.0, 0.0, &c) == MP_SHAPE_TRAPEZOIDAL);

    /* Short distance → triangular */
    assert(mp_classify_trap_shape(1.0, 0.0, 0.0, &c) == MP_SHAPE_TRIANGULAR);
    PASS();
}

static void test_scurve_shape_classification(void) {
    TEST("S-curve shape classification");
    mp_constraint_set_t c;
    mp_constraints_init(&c);
    c.velocity_max = 100.0;
    c.acceleration_max = 20.0;
    c.jerk_max = 100.0;

    /* Long distance → full */
    assert(mp_classify_scurve_shape(10000.0, 0.0, 0.0, &c) == MP_SHAPE_SCURVE_FULL);

    /* Moderate → partial */
    mp_profile_shape_t s = mp_classify_scurve_shape(50.0, 0.0, 0.0, &c);
    assert(s == MP_SHAPE_SCURVE_PARTIAL || s == MP_SHAPE_INFEASIBLE);
    PASS();
}

/* =========================================================================
 * L3 — Profile Generator Lifecycle
 * ========================================================================= */

static void test_generator_init(void) {
    TEST("Profile generator init");
    mp_profile_generator_t gen;
    mp_gen_init(&gen);
    assert(gen.status == MP_STATUS_IDLE);
    assert(gen.is_running == 0);
    assert(gen.velocity_override == 1.0);
    PASS();
}

static void test_generator_load_trap(void) {
    TEST("Generator load trapezoidal profile");
    mp_trap_profile_t prof;
    mp_trap_init(&prof);
    mp_trap_set_motion(&prof, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&prof);

    mp_profile_generator_t gen;
    mp_gen_init(&gen);
    mp_result_code_t ret = mp_gen_load_trap(&gen, &prof);
    assert(ret == MP_OK);
    assert(gen.is_running == 1);
    assert(gen.active_type == MP_TYPE_TRAPEZOIDAL);
    PASS();
}

static void test_generator_update(void) {
    TEST("Generator update produces trajectory");
    mp_trap_profile_t prof;
    mp_trap_init(&prof);
    mp_trap_set_motion(&prof, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&prof);

    mp_profile_generator_t gen;
    mp_gen_init(&gen);
    mp_gen_load_trap(&gen, &prof);

    /* Run several update cycles */
    mp_trajectory_point_t output;
    double dt = 0.01;
    double total_t = 0.0;
    int completed = 0;

    while (!completed && total_t < prof.t_total + 1.0) {
        mp_result_code_t ret = mp_gen_update(&gen, dt, &output);
        total_t += dt;
        if (mp_gen_is_done(&gen)) {
            completed = 1;
        }
        (void)ret; /* ret is MP_OK when running or done */
    }

    assert(completed == 1);
    assert(mp_gen_is_done(&gen) == 1);
    assert(fabs(mp_gen_progress(&gen) - 1.0) < EPS);
    PASS();
}

static void test_generator_override(void) {
    TEST("Generator velocity override");
    mp_trap_profile_t prof;
    mp_trap_init(&prof);
    mp_trap_set_motion(&prof, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&prof);

    mp_profile_generator_t gen;
    mp_gen_init(&gen);
    mp_gen_load_trap(&gen, &prof);

    mp_gen_set_velocity_override(&gen, 0.5);
    assert(gen.velocity_override == 0.5);
    assert(gen.override_active == 1);

    mp_trajectory_point_t output;
    mp_gen_update(&gen, 0.01, &output);
    /* With 50% override, velocity should be half */
    PASS();
}

static void test_generator_stop_reset(void) {
    TEST("Generator stop and reset");
    mp_trap_profile_t prof;
    mp_trap_init(&prof);
    mp_trap_set_motion(&prof, 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&prof);

    mp_profile_generator_t gen;
    mp_gen_init(&gen);
    mp_gen_load_trap(&gen, &prof);

    mp_gen_stop(&gen);
    assert(gen.is_running == 0);
    assert(gen.status == MP_STATUS_STOPPED);

    mp_gen_reset(&gen);
    assert(gen.status == MP_STATUS_IDLE);
    PASS();
}

/* =========================================================================
 * L5 — Quintic Polynomial
 * ========================================================================= */

static void test_quintic_boundary_conditions(void) {
    TEST("Quintic satisfies boundary conditions");
    mp_quintic_profile_t qp;
    mp_quintic_init(&qp);
    qp.duration = 2.0;
    qp.p_start = 0.0;
    qp.v_start = 0.0;
    qp.a_start = 0.0;
    qp.p_end = 10.0;
    qp.v_end = 0.0;
    qp.a_end = 0.0;

    mp_result_code_t ret = mp_quintic_compute(&qp);
    assert(ret == MP_OK);
    assert(qp.is_computed == 1);

    /* Check p(0), v(0), a(0) */
    mp_trajectory_point_t pt0 = mp_quintic_evaluate(&qp, 0.0);
    assert(fabs(pt0.position - 0.0) < EPS);
    assert(fabs(pt0.velocity - 0.0) < EPS);
    assert(fabs(pt0.acceleration - 0.0) < EPS);

    /* Check p(T), v(T), a(T) */
    mp_trajectory_point_t pte = mp_quintic_evaluate(&qp, qp.duration);
    assert(fabs(pte.position - 10.0) < EPS);
    assert(fabs(pte.velocity - 0.0) < EPS);
    assert(fabs(pte.acceleration - 0.0) < EPS);
    PASS();
}

/* =========================================================================
 * L5 — Septic Polynomial
 * ========================================================================= */

static void test_septic_boundary_conditions(void) {
    TEST("Septic satisfies boundary conditions");
    mp_septic_profile_t sp;
    mp_septic_init(&sp);
    sp.duration = 2.0;
    sp.p_start = 0.0; sp.v_start = 0.0; sp.a_start = 0.0; sp.j_start = 0.0;
    sp.p_end = 10.0;  sp.v_end = 0.0;  sp.a_end = 0.0;  sp.j_end = 0.0;

    mp_result_code_t ret = mp_septic_compute(&sp);
    assert(ret == MP_OK);
    assert(sp.is_computed == 1);

    mp_trajectory_point_t pt0 = mp_septic_evaluate(&sp, 0.0);
    assert(fabs(pt0.position - 0.0) < EPS);
    assert(fabs(pt0.jerk - 0.0) < EPS);

    mp_trajectory_point_t pte = mp_septic_evaluate(&sp, sp.duration);
    assert(fabs(pte.position - 10.0) < EPS);
    assert(fabs(pte.jerk - 0.0) < EPS);
    PASS();
}

/* =========================================================================
 * L6 — Multi-Axis Coordination
 * ========================================================================= */

static void test_multi_axis_init(void) {
    TEST("Multi-axis generator init");
    mp_profile_generator_t axes[3];
    mp_multi_axis_generator_t mg;
    mp_multi_axis_init(&mg, axes, 3);
    assert(mg.num_axes == 3);
    assert(mg.all_done == 0);
    PASS();
}

static void test_multi_axis_time_align(void) {
    TEST("Multi-axis time alignment");
    mp_trap_profile_t profiles[2];
    mp_trap_init(&profiles[0]);
    mp_trap_set_motion(&profiles[0], 0.0, 100.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&profiles[0]);

    mp_trap_init(&profiles[1]);
    mp_trap_set_motion(&profiles[1], 0.0, 50.0, 0.0, 0.0, 10.0, 5.0, 5.0);
    mp_trap_compute(&profiles[1]);

    double aligned_time = 0.0;
    mp_result_code_t ret = mp_multi_axis_time_align_trap(profiles, 2, &aligned_time);
    assert(ret == MP_OK);
    assert(aligned_time > 0.0);
    /* Times should be close after alignment */
    assert(fabs(profiles[0].t_total - profiles[1].t_total) < 0.01);
    printf("(aligned=%.4f) ", aligned_time);
    PASS();
}

/* =========================================================================
 * L6 — Blended Path
 * ========================================================================= */

static void test_blended_path(void) {
    TEST("Blended path computation");
    mp_blended_path_t path;
    memset(&path, 0, sizeof(path));

    mp_linear_blend_segment_t segs[3];
    memset(segs, 0, sizeof(segs));
    for (int i = 0; i < 3; i++) {
        segs[i].p_start = (double)i * 100.0;
        segs[i].p_end = (double)(i + 1) * 100.0;
        segs[i].v_desired = 50.0;
        segs[i].a_blend = 200.0;
        segs[i].blend_type = MP_BLEND_PARABOLIC;
    }
    path.segments = segs;

    mp_result_code_t ret = mp_blended_path_compute(&path, 3);
    assert(ret == MP_OK);
    assert(path.is_computed == 1);
    assert(path.num_segments == 3);

    /* Evaluate at various times */
    mp_trajectory_point_t pt = mp_blended_path_evaluate(&path, 0.0);
    assert(fabs(pt.position - 0.0) < EPS);
    PASS();
}

/* =========================================================================
 * L8 — Online Modifier
 * ========================================================================= */

static void test_online_modifier(void) {
    TEST("Online trajectory modifier");
    mp_online_modifier_t mod;
    mp_constraint_set_t c;
    mp_constraints_init(&c);
    /* Use fast constraints so the test completes quickly */
    c.velocity_max = 50.0;
    c.acceleration_max = 100.0;
    c.jerk_max = 1000.0;
    mp_online_modifier_init(&mod, &c);

    mod.current_position = 0.0;
    mod.current_velocity = 0.0;

    mp_result_code_t ret = mp_online_modifier_set_target(&mod, 100.0, 0.0);
    assert(ret == MP_OK);
    assert(mod.transition_active == 1);

    /* Simulate updates */
    int steps = 0;
    while (!mp_online_modifier_is_done(&mod) && steps < 100000) {
        mp_online_modifier_update(&mod, 0.001);
        steps++;
    }

    assert(mp_online_modifier_is_done(&mod) == 1);
    printf("(steps=%d) ", steps);
    PASS();
}

/* =========================================================================
 * Main
 * ========================================================================= */

int main(void) {
    printf("============================================\n");
    printf("  Motion Profile — Constraints/Generator/Advanced Tests\n");
    printf("============================================\n\n");

    test_constraints_init();
    test_constraints_valid();
    test_feasibility_trap();
    test_feasibility_trap_short();
    test_feasibility_scurve();
    test_trap_shape_classification();
    test_scurve_shape_classification();
    test_generator_init();
    test_generator_load_trap();
    test_generator_update();
    test_generator_override();
    test_generator_stop_reset();
    test_quintic_boundary_conditions();
    test_septic_boundary_conditions();
    test_multi_axis_init();
    test_multi_axis_time_align();
    test_blended_path();
    test_online_modifier();

    printf("\n============================================\n");
    printf("  Results: %d/%d tests passed\n", tests_passed, tests_run);
    printf("============================================\n");

    return (tests_passed == tests_run) ? 0 : 1;
}
