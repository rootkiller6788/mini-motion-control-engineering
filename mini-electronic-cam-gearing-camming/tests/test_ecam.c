/**
 * @file test_ecam.c
 * @brief Comprehensive test suite for Electronic Cam, Gearing, and Camming
 *
 * Tests all core APIs with mathematical assertions.
 * Uses standard assert() for validation.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include "ecam_types.h"
#include "ecam_profile.h"
#include "ecam_gearing.h"
#include "ecam_camming.h"
#include "ecam_sync.h"
#include "ecam_plcopen.h"
#include "ecam_feedforward.h"

static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) do { printf("  TEST: %s ... ", name); } while(0)
#define PASS() do { printf("PASS\n"); tests_passed++; } while(0)
#define FAIL(msg) do { printf("FAIL: %s\n", msg); tests_failed++; } while(0)
#define ASSERT_EQ(a, b, msg) do { \
    if (fabs((a)-(b)) > 1e-6) { FAIL(msg); return; } } while(0)
#define ASSERT_TRUE(cond, msg) do { \
    if (!(cond)) { FAIL(msg); return; } } while(0)

/* ================================================================
 * L1: VDI 2143 Coefficients
 * ================================================================ */
static void test_vdi_coefficients(void)
{
    TEST("VDI 2143 coefficients");
    double Cv, Ca, Cj;

    assert(ecam_vdi_coefficients(ECAM_CURVE_POLY345, &Cv, &Ca, &Cj) == 0);
    ASSERT_EQ(Cv, 1.875, "Cv for 3-4-5");
    ASSERT_EQ(Ca, 5.773, "Ca for 3-4-5");
    ASSERT_EQ(Cj, 60.0, "Cj for 3-4-5");

    assert(ecam_vdi_coefficients(ECAM_CURVE_MODIFIED_SINE, &Cv, &Ca, &Cj) == 0);
    ASSERT_EQ(Cv, 1.760, "Cv for modified sine");
    ASSERT_EQ(Ca, 5.528, "Ca for modified sine");

    assert(ecam_vdi_coefficients(ECAM_CURVE_CYCLOIDAL, &Cv, &Ca, &Cj) == 0);
    ASSERT_EQ(Cv, 2.000, "Cv for cycloidal");
    ASSERT_EQ(Ca, 6.283, "Ca for cycloidal");

    /* Unknown type */
    assert(ecam_vdi_coefficients((ecam_curve_type_t)999, &Cv, &Ca, &Cj) == -1);

    PASS();
}

/* ================================================================
 * L5: Cam Curve Generation — 3-4-5 Polynomial
 * ================================================================ */
static void test_poly345(void)
{
    TEST("3-4-5 polynomial cam curve");

    ecam_boundary_t bc = {
        .m_start = 0.0, .m_end = 360.0,
        .s_start = 0.0, .s_end = 100.0,
        .v_start = 0.0, .v_end = 0.0,
        .a_start = 0.0, .a_end = 0.0
    };
    ecam_segment_t seg;
    assert(ecam_gen_poly345(&bc, &seg) == 0);

    /* Check boundary conditions */
    double s, v, a;
    ecam_eval_segment_scaled(&seg, 0.0, &s, &v, &a, NULL);
    ASSERT_EQ(s, 0.0, "s(0) should be 0");
    ASSERT_EQ(v, 0.0, "v(0) should be 0");
    ASSERT_EQ(a, 0.0, "a(0) should be 0");

    ecam_eval_segment_scaled(&seg, 360.0, &s, &v, &a, NULL);
    ASSERT_EQ(s, 100.0, "s(1) should be 100");
    ASSERT_EQ(v, 0.0, "v(1) should be 0");
    ASSERT_EQ(a, 0.0, "a(1) should be 0");

    /* Midpoint: velocity should be maximum at x=0.5 */
    ecam_eval_segment_scaled(&seg, 180.0, &s, &v, &a, NULL);
    ASSERT_TRUE(v > 0.0, "velocity at midpoint should be positive");
    ASSERT_TRUE(fabs(a) < 1e-6, "accel at x=0.5 should be zero");

    PASS();
}

/* ================================================================
 * L5: Cycloidal Cam Curve
 * ================================================================ */
static void test_cycloidal(void)
{
    TEST("Cycloidal cam curve");

    ecam_boundary_t bc = {
        .m_start = 0.0, .m_end = 1.0,
        .s_start = 0.0, .s_end = 1.0,
        .v_start = 0.0, .v_end = 0.0,
        .a_start = 0.0, .a_end = 0.0
    };
    ecam_segment_t seg;
    assert(ecam_gen_cycloidal(&bc, &seg) == 0);

    double s, v;
    /* s(0) = 0, s(1) = 1 */
    ecam_eval_segment_scaled(&seg, 0.0, &s, &v, NULL, NULL);
    ASSERT_EQ(s, 0.0, "cycloidal s(0)");
    ecam_eval_segment_scaled(&seg, 1.0, &s, NULL, NULL, NULL);
    ASSERT_EQ(s, 1.0, "cycloidal s(1)");

    /* Maximum velocity at x=0.5: s'(0.5) = 1-cos(pi) = 2 */
    ecam_eval_segment_scaled(&seg, 0.5, &s, &v, NULL, NULL);
    ASSERT_TRUE(v > 1.9, "v_max near 2.0");

    PASS();
}

/* ================================================================
 * L2: Gear Ratio Operations
 * ================================================================ */
static void test_gear_ratio(void)
{
    TEST("Gear ratio operations");

    ecam_gear_ratio_t r = ecam_gear_ratio_make(3, 7);
    double val = ecam_gear_ratio_to_double(&r);
    ASSERT_EQ(val, 3.0/7.0, "3/7 ratio");

    /* Reduction */
    ecam_gear_ratio_t r2 = ecam_gear_ratio_make(6, 14);
    ecam_gear_ratio_reduce(&r2);
    ASSERT_EQ((double)r2.numerator, 3.0, "reduced num");
    ASSERT_EQ((double)r2.denominator, 7.0, "reduced den");

    /* Zero denominator */
    ecam_gear_ratio_t r_inf = ecam_gear_ratio_make(1, 0);
    double v_inf = ecam_gear_ratio_to_double(&r_inf);
    ASSERT_TRUE(isinf(v_inf), "infinite ratio");

    PASS();
}

/* ================================================================
 * L3: Cam Table Linear Interpolation
 * ================================================================ */
static void test_cam_table_linear(void)
{
    TEST("Cam table linear interpolation");

    ecam_table_t table;
    ecam_table_init(&table, 0, 0, 0.0);
    ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 5);

    double s, v;
    /* Midpoint */
    assert(ecam_table_interp_linear(&table, 180.0, &s, &v, NULL) == 0);
    ASSERT_EQ(s, 50.0, "linear mid s");
    ASSERT_TRUE(fabs(v - 100.0/360.0) < 1e-6, "linear mid v");

    /* Endpoints */
    assert(ecam_table_interp_linear(&table, 0.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 0.0, "linear start");
    assert(ecam_table_interp_linear(&table, 360.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 100.0, "linear end");

    PASS();
}

/* ================================================================
 * L3: Periodic Cam Table
 * ================================================================ */
static void test_periodic_cam_table(void)
{
    TEST("Periodic cam table");

    ecam_table_t table;
    ecam_table_init(&table, 1, 0, 360.0);
    ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 5);

    double s;
    /* Position beyond cycle should wrap */
    assert(ecam_table_interp_linear(&table, 540.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 50.0, "periodic wrap should give midpoint");

    PASS();
}

/* ================================================================
 * L5: Cam Table from Function
 * ================================================================ */
static double test_func_sine(double m, void *ctx)
{
    (void)ctx;
    return 50.0 * sin(2.0 * M_PI * m / 360.0) + 50.0;
}

static void test_cam_table_from_function(void)
{
    TEST("Cam table from function");

    ecam_table_t table;
    ecam_table_init(&table, 0, 0, 0.0);
    assert(ecam_table_build_from_function(&table, test_func_sine, NULL,
                                           0.0, 360.0, 37) == 0);

    /* Check midpoint */
    double s;
    assert(ecam_table_interp_linear(&table, 180.0, &s, NULL, NULL) == 0);
    ASSERT_TRUE(fabs(s - 50.0) < 1.0, "sine table midpoint near 50");

    PASS();
}

/* ================================================================
 * L2: Electronic Gear Update
 * ================================================================ */
static void test_gear_update(void)
{
    TEST("Electronic gear update");

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(2, 1);  /* 2:1 ratio */
    ecam_gear_init(&rt, 0, ratio, 1000);

    ecam_gear_config_t config = {
        .ratio = ratio,
        .ratio_change_rate = 1.0,
        .max_acc = 100.0,
        .max_dec = 100.0,
        .max_jerk = 500.0,
        .master_offset = 0.0,
        .slave_offset = 0.0
    };

    assert(ecam_gear_engage(&rt, 0.0, 0.0, ratio) == 0);

    /* Master moves 100 units -> slave moves 200 */
    assert(ecam_gear_update(&rt, 100.0, &config, 0.001) == 0);
    ASSERT_EQ(rt.slave_pos, 200.0, "2:1 gear slave pos");

    PASS();
}

/* ================================================================
 * L2: PLCOpen State Machine
 * ================================================================ */
static void test_plcopen_state_machine(void)
{
    TEST("PLCOpen state machine");

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);

    /* Initial state: STANDSTILL */
    ASSERT_TRUE(rt.state == ECAM_PLCOPEN_STANDSTILL, "init standstill");

    /* Valid transition */
    assert(ecam_plcopen_valid_transition(ECAM_PLCOPEN_STANDSTILL,
           ECAM_PLCOPEN_SYNCHRONIZED) == 1);

    /* Invalid transition */
    assert(ecam_plcopen_valid_transition(ECAM_PLCOPEN_DISABLED,
           ECAM_PLCOPEN_SYNCHRONIZED) == 0);

    /* MC_Power disable from synchronized should fail */
    rt.state = ECAM_PLCOPEN_SYNCHRONIZED;
    assert(ecam_mc_power(&rt, 0) == -1);

    /* Error stop from any state is valid */
    assert(ecam_plcopen_valid_transition(ECAM_PLCOPEN_SYNCHRONIZED,
           ECAM_PLCOPEN_ERROR_STOP) == 1);

    /* Reset from error */
    rt.state = ECAM_PLCOPEN_ERROR_STOP;
    assert(ecam_mc_reset(&rt) == 0);
    ASSERT_TRUE(rt.state == ECAM_PLCOPEN_STANDSTILL, "reset to standstill");

    PASS();
}

/* ================================================================
 * L2: Cam Engagement and Update
 * ================================================================ */
static void test_cam_engagement(void)
{
    TEST("Cam engagement and update");

    ecam_table_t table;
    ecam_table_init(&table, 0, 0, 0.0);
    ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 5);

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);

    ecam_cam_in_config_t config = {
        .curve_type = ECAM_CURVE_LINEAR,
        .master_source = ECAM_MASTER_ACTUAL,
        .direction = ECAM_DIR_BOTH,
        .mode = ECAM_MODE_ABSOLUTE,
        .phase_offset = 0.0,
        .master_scaling = 1.0,
        .slave_scaling = 1.0,
        .ramp_in_distance = 0.0,
        .immediate = 1
    };

    assert(ecam_mc_cam_in(&rt, &table, &config, 0.0, 0.0) == 0);
    ASSERT_TRUE(rt.state == ECAM_PLCOPEN_SYNCHRONIZED, "sync after cam in");

    /* Update with master at 180 -> slave at 50 */
    assert(ecam_cam_update(&rt, 180.0, 0.001) == 0);
    ASSERT_EQ(rt.slave_pos, 50.0, "cam slave at mid");

    /* Disengage */
    assert(ecam_cam_disengage(&rt) == 0);
    ASSERT_TRUE(rt.state == ECAM_PLCOPEN_STANDSTILL, "standstill after disengage");

    PASS();
}

/* ================================================================
 * L5: Phase Error and Correction
 * ================================================================ */
static void test_phase_sync(void)
{
    TEST("Phase synchronization");

    ecam_table_t table;
    ecam_table_init(&table, 1, 0, 360.0);
    ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 5);

    /* Phase error: master at 90, slave at 25 (expected at 90) -> error = 0 */
    double err = ecam_sync_phase_error(&table, 90.0, 25.0);
    ASSERT_TRUE(fabs(err) < 1.0, "phase error near zero when aligned");

    /* Phase error: master at 180, slave at 25 (expected 50) -> error */
    double err2 = ecam_sync_phase_error(&table, 180.0, 25.0);
    ASSERT_TRUE(fabs(err2) > 1.0, "phase error nonzero when misaligned");

    /* Phase correction */
    double v_corr = ecam_sync_phase_correction(10.0, 1.0, 100.0, 0.001);
    ASSERT_EQ(v_corr, 10.0, "phase correction velocity = err/T");

    /* Snap to cam */
    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);
    rt.slave_pos = 999.0;  /* Wrong position */
    assert(ecam_sync_snap(&rt, &table, 180.0) == 0);
    ASSERT_EQ(rt.slave_pos, 50.0, "snap to correct pos");

    PASS();
}

/* ================================================================
 * L5: Clutch Ramp
 * ================================================================ */
static void test_clutch_ramp(void)
{
    TEST("Clutch ramp profile");

    /* Halfway through ramp */
    double r = ecam_sync_clutch_ramp(5.0, 10.0);
    ASSERT_EQ(r, 0.5, "clutch ramp at 50%");

    /* Start */
    r = ecam_sync_clutch_ramp(0.0, 10.0);
    ASSERT_EQ(r, 0.0, "clutch ramp at start");

    /* End */
    r = ecam_sync_clutch_ramp(10.0, 10.0);
    ASSERT_EQ(r, 1.0, "clutch ramp at end");

    /* Ramp out */
    r = ecam_sync_clutch_ramp_out(5.0, 10.0);
    ASSERT_EQ(r, 0.5, "clutch ramp out at 50%");

    PASS();
}

/* ================================================================
 * L5: Virtual Master
 * ================================================================ */
static void test_virtual_master(void)
{
    TEST("Virtual master");

    double pos = 0.0;
    ecam_sync_virtual_master_update(&pos, 100.0, 0.001, 360.0);
    ASSERT_EQ(pos, 0.1, "virtual master pos after 1ms");

    /* Modulo */
    pos = 359.9;
    ecam_sync_virtual_master_update(&pos, 100.0, 0.001, 360.0);
    ASSERT_EQ(pos, 0.0, "virtual master modulo wrap");

    /* Trapezoidal profile: accelerate to 100, move 200 */
    double t = 0.0, vel = 0.0;
    pos = 0.0;
    int done = 0;
    for (int i = 0; i < 1000; i++) {
        done = ecam_sync_virtual_master_trapezoidal(
            &pos, &vel, &t, 0.001, 100.0, 200.0, 200.0, 200.0);
        if (done) break;
    }
    ASSERT_TRUE(done || pos > 5.0, "trapezoidal master moved or completed");

    PASS();
}

/* ================================================================
 * L5: Curve Optimization
 * ================================================================ */
static void test_curve_optimization(void)
{
    TEST("Curve optimization");

    double beta = ecam_optimize_modified_sine_beta(0.0, 1.0);
    ASSERT_TRUE(beta >= 0.125 && beta <= 0.5, "beta in search bounds");

    double blend;
    double Cj = ecam_optimize_trapezoid_blend(5.0, &blend);
    ASSERT_TRUE(blend > 0.0 && blend < 0.6, "trapezoid blend valid");
    ASSERT_TRUE(Cj > 0.0, "Cj positive");

    PASS();
}

/* ================================================================
 * L3: Cam Table Verification
 * ================================================================ */
static void test_table_verify(void)
{
    TEST("Cam table verification");

    ecam_table_t table;
    ecam_table_init(&table, 0, 0, 0.0);
    assert(ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 5) == 0);

    int issues = ecam_table_verify(&table);
    ASSERT_TRUE(issues == 0, "clean table has no issues");

    /* Test empty table */
    ecam_table_clear(&table);
    issues = ecam_table_verify(&table);
    ASSERT_TRUE(issues > 0, "empty table has issues");

    PASS();
}

/* ================================================================
 * L5: Fourier Analysis
 * ================================================================ */
static void test_fourier_analysis(void)
{
    TEST("Fourier analysis");

    /* We test the external analysis functions forwarded from ecam_analysis.c */
    extern int ecam_fourier_analyze(const ecam_table_t*, uint32_t, ecam_fourier_t*);
    extern double ecam_fourier_reconstruct(const ecam_fourier_t*, double);
    extern uint32_t ecam_fourier_dominant_harmonic(const ecam_fourier_t*);

    ecam_table_t table;
    ecam_table_init(&table, 1, 0, 360.0);
    ecam_table_build_linear(&table, 0.0, 360.0, 0.0, 100.0, 100);

    ecam_fourier_t fourier;
    assert(ecam_fourier_analyze(&table, 16, &fourier) == 0);

    /* DC component should be near 50 (average of linear 0-100) */
    /* Linear ramp 0->100: average ~50, a0 is sample mean */
    ASSERT_TRUE(fabs(fourier.a0 - 50.0) < 10.0, "linear DC near 50");

    /* Reconstruct and verify at endpoints */
    double s0 = ecam_fourier_reconstruct(&fourier, 0.0);
    double s1 = ecam_fourier_reconstruct(&fourier, 360.0);
    ASSERT_TRUE(s0 > -100 && s0 < 100, "reconstruct s0 reasonable");
    ASSERT_TRUE(s1 > -100 && s1 < 100, "reconstruct s1 reasonable");

    /* Find dominant harmonic */
    uint32_t dom = ecam_fourier_dominant_harmonic(&fourier);
    ASSERT_TRUE(dom > 0, "dominant harmonic exists");

    PASS();
}

/* ================================================================
 * L2: Diagnostics
 * ================================================================ */
static void test_diagnostics(void)
{
    TEST("Diagnostics collection");

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);
    rt.peak_vel = 50.0;
    rt.peak_acc = 200.0;
    rt.peak_error = 0.5;

    ecam_diagnostics_t diag;
    assert(ecam_diagnostics_collect(&rt, &diag) == 0);
    ASSERT_EQ(diag.max_vel, 50.0, "diag max vel");
    ASSERT_EQ(diag.max_acc, 200.0, "diag max acc");
    ASSERT_EQ(diag.max_following_error, 0.5, "diag max error");

    PASS();
}

/* ================================================================
 * L4: Gear Differential
 * ================================================================ */
static void test_differential_gear(void)
{
    TEST("Differential gearing");

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);

    /* K1=1.0, K2=0.5: slave = 1.0*m1 + 0.5*m2 */
    assert(ecam_gear_differential_update(&rt, 100.0, 50.0, 1.0, 0.5, 0.001) == 0);

    /* After one update with zero initial: slave moves to 100 + 25 = 125? */
    /* Actually the function uses static variables, so first call initializes */
    /* Second call will compute the delta */
    assert(ecam_gear_differential_update(&rt, 200.0, 100.0, 1.0, 0.5, 0.001) == 0);

    /* dM1=100, dM2=50: slave = 1.0*100 + 0.5*50 = 125 */
    ASSERT_EQ(rt.slave_pos, 125.0, "differential slave pos");

    PASS();
}

/* ================================================================
 * L5: Gear Ramp Time
 * ================================================================ */
static void test_ramp_time(void)
{
    TEST("Gear ramp time");

    ecam_gear_config_t config = {
        .ratio = {1, 1},
        .ratio_change_rate = 10.0,
        .max_acc = 100.0,
        .max_dec = 100.0,
        .max_jerk = 500.0,
        .master_offset = 0.0,
        .slave_offset = 0.0
    };

    /* Small ratio change: triangular accel profile */
    double t = ecam_gear_ramp_time_min(&config, 1.0, 1.1);
    ASSERT_TRUE(t > 0.0, "ramp time positive");
    ASSERT_TRUE(t < 1.0, "small change fast");

    /* Large ratio change */
    double t2 = ecam_gear_ramp_time_min(&config, 1.0, 5.0);
    ASSERT_TRUE(t2 > t, "larger change takes longer");

    PASS();
}

/* ================================================================
 * L5: Jerk Profile
 * ================================================================ */
static void test_jerk_profile(void)
{
    TEST("Jerk-limited profile");

    extern int ecam_jerk_profile_compute(ecam_jerk_profile_t*);
    extern int ecam_jerk_profile_eval(const ecam_jerk_profile_t*, double,
                                       double*, double*, double*, double*);

    ecam_jerk_profile_t jp = {
        .j_max = 1000.0,
        .a_max = 100.0,
        .v_max = 50.0,
        .v_start = 0.0,
        .v_end = 0.0,
        .displacement = 100.0
    };

    assert(ecam_jerk_profile_compute(&jp) == 0);
    ASSERT_TRUE(jp.total_time > 0.0, "jerk profile time positive");

    /* Evaluate at t=0 */
    double p, v, a, j;
    assert(ecam_jerk_profile_eval(&jp, 0.0, &p, &v, &a, &j) == 0);
    ASSERT_EQ(v, 0.0, "v(0)=0");
    ASSERT_EQ(a, 0.0, "a(0)=0");

    PASS();
}

/* ================================================================
 * L5: Cam Ranking
 * ================================================================ */
static void test_cam_ranking(void)
{
    TEST("Cam curve ranking");

    extern void ecam_rank_curves(double, double, double,
                                  ecam_curve_type_t*, double*);
    ecam_curve_type_t ranked[ECAM_CURVE_COUNT];
    double scores[ECAM_CURVE_COUNT];

    ecam_rank_curves(1.0, 0.0, 0.0, ranked, scores);
    /* With w_v=1: linear (Cv=1.000) has lowest peak velocity */
    ASSERT_TRUE(ranked[0] == ECAM_CURVE_LINEAR, "linear best for min Cv");

    ecam_rank_curves(0.0, 1.0, 0.0, ranked, scores);
    /* With w_a=1: modified trapezoid (Ca=4.888) should be best */
    ASSERT_TRUE(ranked[0] == ECAM_CURVE_MODIFIED_TRAPEZOID ||
                ranked[1] == ECAM_CURVE_MODIFIED_TRAPEZOID,
                "mod trapezoid best for min Ca");

    PASS();
}

/* ================================================================
 * L3: Cubic Spline Interpolation
 * ================================================================ */
static void test_cubic_spline(void)
{
    TEST("Cubic spline interpolation");

    ecam_table_t table;
    ecam_table_init(&table, 0, 1, 0.0);  /* Natural cubic spline */

    /* Create a simple curve: 5 points through a sine-like shape */
    ecam_table_add_point(&table, 0.0, 0.0, 0.0, 0.0);
    ecam_table_add_point(&table, 90.0, 25.0, 0.0, 0.0);
    ecam_table_add_point(&table, 180.0, 50.0, 0.0, 0.0);
    ecam_table_add_point(&table, 270.0, 75.0, 0.0, 0.0);
    ecam_table_add_point(&table, 360.0, 100.0, 0.0, 0.0);

    double s;
    /* Natural cubic should be C2-continuous */
    assert(ecam_table_interp_cubic(&table, 180.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 50.0, "spline through midpoint");

    assert(ecam_table_interp_cubic(&table, 0.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 0.0, "spline start");

    assert(ecam_table_interp_cubic(&table, 360.0, &s, NULL, NULL) == 0);
    ASSERT_EQ(s, 100.0, "spline end");

    PASS();
}

/* ================================================================
 * L5: PID Following-Error Compensation
 * ================================================================ */
static void test_pid_controller(void)
{
    TEST("PID following-error controller");
    extern void ecam_pid_init(ecam_pid_t*, double, double, double, double);
    extern double ecam_pid_update(ecam_pid_t*, double, double);
    extern void ecam_pid_reset(ecam_pid_t*);

    ecam_pid_t pid;
    ecam_pid_init(&pid, 10.0, 2.0, 0.5, 100.0);

    /* Step response: error=1.0 for 1ms.
     * P=10, I=2*1.0*0.001=0.002, D=0.5*(1.0-0)/0.001=500. Total ~510. */
    double u1 = ecam_pid_update(&pid, 1.0, 0.001);
    ASSERT_TRUE(u1 > 500.0, "PID D term dominates on step (de/dt=1000)");

    /* Second step: error=0.5, D=(0.5-1.0)/0.001=-500, D*Kd=-250.
     * P=5, I from integral=1*0.001*2=0.002. Total ~ -245. */
    double u2 = ecam_pid_update(&pid, 0.5, 0.001);
    ASSERT_TRUE(u2 < u1, "PID output changes with different error");

    /* Reset clears integral and prev_error */
    ecam_pid_reset(&pid);
    double u3 = ecam_pid_update(&pid, 0.1, 0.001);
    /* P=1.0, I~0, D=0.5*(0.1-0)/0.001=50. Total ~51. */
    ASSERT_TRUE(u3 > 40.0, "PID after reset D dominates again");

    PASS();
}

/* ================================================================
 * L5: Feedforward Torque Computation
 * ================================================================ */
static void test_feedforward_torque(void)
{
    TEST("Feedforward torque computation");
    extern void ecam_feedforward_init(ecam_feedforward_cfg_t*, double, double, double);
    extern double ecam_feedforward_torque(const ecam_feedforward_cfg_t*, double, double);

    ecam_feedforward_cfg_t ff;
    ecam_feedforward_init(&ff, 0.01, 0.001, 0.05);

    /* T = J * alpha + B * omega + Tc * sign(omega) */
    double T1 = ecam_feedforward_torque(&ff, 100.0, 500.0);
    /* J*alpha = 0.01*500 = 5.0, B*omega = 0.001*100 = 0.1, Tc=0.05 */
    ASSERT_TRUE(fabs(T1 - 5.15) < 0.1, "feedforward torque J*a+B*w+Tc");

    /* Negative velocity: Tc sign flips */
    double T2 = ecam_feedforward_torque(&ff, -100.0, -200.0);
    /* J*a = -2.0, B*w = -0.1, Tc*sign = -0.05 */
    ASSERT_TRUE(T2 < -2.0, "feedforward torque negative direction");

    PASS();
}

/* ================================================================
 * L8: Velocity Observer
 * ================================================================ */
static void test_velocity_observer(void)
{
    TEST("Luenberger velocity observer");
    extern void ecam_velocity_observer_init(ecam_velocity_observer_t*, double, double);
    extern double ecam_velocity_observer_update(ecam_velocity_observer_t*, double, double);

    ecam_velocity_observer_t obs;
    ecam_velocity_observer_init(&obs, 0.001, 100.0);

    /* Initial state: position=0, velocity=0 */
    ASSERT_TRUE(fabs(obs.pos_hat) < 1e-9, "observer init pos");
    ASSERT_TRUE(fabs(obs.vel_hat) < 1e-9, "observer init vel");

    /* Feed constant-velocity motion: pos increases by 0.01 per step */
    double vel_est = 0.0;
    for (int i = 0; i < 50; i++) {
        double pos_meas = 0.01 * (double)(i + 1);
        vel_est = ecam_velocity_observer_update(&obs, pos_meas, 0.0);
    }
    /* After 50 steps at 0.01/step=10 units/s, observer should converge */
    ASSERT_TRUE(fabs(vel_est - 10.0) < 1.0, "observer converges to 10 units/s");

    PASS();
}

/* ================================================================
 * L8: Cross-Axis Decoupling
 * ================================================================ */
static void test_decoupling(void)
{
    TEST("Cross-axis decoupling compensation");
    extern double ecam_decoupling_compensate(const ecam_decoupling_t*, double);

    ecam_decoupling_t dec = {1.0, 0.3, 0.3, 1.0, 1.0};

    /* T_dec = (J12/J11) * coupling_factor * T_other = (0.3/1.0)*1.0*10 = 3.0 */
    double T_dec = ecam_decoupling_compensate(&dec, 10.0);
    ASSERT_EQ(T_dec, 3.0, "decoupling torque proportional to other axis");

    /* Zero torque from other axis -> zero decoupling */
    double T_zero = ecam_decoupling_compensate(&dec, 0.0);
    ASSERT_EQ(T_zero, 0.0, "zero decoupling for zero other torque");

    PASS();
}

/* ================================================================
 * L5: Integrated Following-Error Compensation
 * ================================================================ */
static void test_following_compensation(void)
{
    TEST("Integrated following-error compensation");
    extern int ecam_cam_following_compensate(ecam_runtime_t*, const ecam_feedforward_cfg_t*, ecam_pid_t*, double);
    extern void ecam_pid_init(ecam_pid_t*, double, double, double, double);
    extern void ecam_feedforward_init(ecam_feedforward_cfg_t*, double, double, double);

    ecam_runtime_t rt;
    ecam_gear_ratio_t ratio = ecam_gear_ratio_make(1, 1);
    ecam_gear_init(&rt, 0, ratio, 1000);
    rt.active = 1;
    rt.slave_pos = 50.0;
    rt.slave_actual = 48.0;  /* 2mm following error */
    rt.slave_vel = 100.0;
    rt.slave_acc = 500.0;

    ecam_pid_t pid;
    ecam_pid_init(&pid, 5.0, 1.0, 0.2, 50.0);

    ecam_feedforward_cfg_t ff;
    ecam_feedforward_init(&ff, 0.01, 0.001, 0.0);

    /* Compensate: error = 50-48 = 2mm, PID should correct */
    int ret = ecam_cam_following_compensate(&rt, &ff, &pid, 0.001);
    ASSERT_TRUE(ret == 0, "compensation succeeds");
    ASSERT_TRUE(rt.slave_actual > 48.0, "actual position corrected toward command");
    ASSERT_TRUE(fabs(rt.following_error) < 2.1, "following error updated");

    PASS();
}

/* ================================================================
 * Main
 * ================================================================ */
int main(void)
{
    printf("=== Electronic Cam / Gearing / Camming Test Suite ===\n\n");

    test_vdi_coefficients();
    test_poly345();
    test_cycloidal();
    test_gear_ratio();
    test_cam_table_linear();
    test_periodic_cam_table();
    test_cam_table_from_function();
    test_gear_update();
    test_plcopen_state_machine();
    test_cam_engagement();
    test_phase_sync();
    test_clutch_ramp();
    test_virtual_master();
    test_curve_optimization();
    test_table_verify();
    test_fourier_analysis();
    test_diagnostics();
    test_differential_gear();
    test_ramp_time();
    test_jerk_profile();
    test_cam_ranking();
    test_cubic_spline();
    test_pid_controller();
    test_feedforward_torque();
    test_velocity_observer();
    test_decoupling();
    test_following_compensation();

    printf("\n=== Results: %d passed, %d failed ===\n",
           tests_passed, tests_failed);
    return (tests_failed > 0) ? 1 : 0;
}
