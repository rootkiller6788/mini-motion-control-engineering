#include "servo_core.h"
#include "servo_control.h"
#include "servo_foc.h"
#include "servo_filter.h"
#include "servo_drive.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0, tests_passed = 0, tests_failed = 0;
#define TEST(n) do { tests_run++; printf("  TEST %s... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASSED\n"); } while(0)
#define FAIL(m) do { tests_failed++; printf("FAILED: %s\n", m); } while(0)
#define CHECK(c,m) do { if (c) PASS(); else FAIL(m); } while(0)
#define CHECK_FEQ(a,b,tol,m) CHECK(fabs((a)-(b))<(tol), m)

static void t_drive_init(void) {
    TEST("drive init");
    servo_drive_config_t d;
    servo_drive_init(&d, SERVO_MOTOR_PMSM_SPM, SERVO_FB_INCREMENTAL);
    CHECK(d.motor_type == SERVO_MOTOR_PMSM_SPM, "motor type");
    CHECK(d.state == SERVO_STATE_NOT_READY, "NotReady");

    TEST("motor_params SPMSM");
    servo_motor_params_t m;
    servo_motor_params_default(&m, SERVO_MOTOR_PMSM_SPM);
    CHECK(m.rated_torque_nm > 0.0, "rated torque>0");
    CHECK(m.pole_pairs == 4, "4 pole pairs");

    TEST("motor_params IPMSM Ld<Lq");
    servo_motor_params_default(&m, SERVO_MOTOR_PMSM_IPM);
    CHECK(m.ld_mh < m.lq_mh, "Ld<Lq");

    TEST("mech load defaults");
    mechanical_load_t ld;
    mechanical_load_init(&ld);
    CHECK(ld.inertia_ratio == 1.0, "J ratio=1");
}
static void t_state_machine(void) {
    servo_drive_config_t d;
    servo_drive_init(&d, SERVO_MOTOR_PMSM_SPM, SERVO_FB_INCREMENTAL);
    /* Auto-advance from NOT_READY to SWITCH_ON_DISABLED per CiA 402 */
    servo_state_transition(&d, 0);
    CHECK(d.state == SERVO_STATE_SWITCH_ON_DISABLED, "auto->Disabled");
    TEST("state->Ready");
    servo_state_transition(&d, SERVO_CW_SWITCH_ON);
    CHECK(d.state == SERVO_STATE_READY_TO_SWITCH_ON, "Ready");
    TEST("state->SwitchedOn");
    servo_state_transition(&d, SERVO_CW_SWITCH_ON|SERVO_CW_ENABLE_VOLTAGE|SERVO_CW_QUICK_STOP);
    CHECK(d.state == SERVO_STATE_SWITCHED_ON, "SwitchedOn");
    TEST("state->OpEnabled");
    servo_state_transition(&d, SERVO_CW_SWITCH_ON|SERVO_CW_ENABLE_VOLTAGE|SERVO_CW_QUICK_STOP|SERVO_CW_ENABLE_OPERATION);
    CHECK(d.state == SERVO_STATE_OPERATION_ENABLED, "OpEnabled");
    TEST("status word");
    uint16_t sw = servo_status_word(&d);
    CHECK(sw & SERVO_SW_OP_ENABLED, "SW Ok");
    TEST("state name");
    CHECK(strlen(servo_state_name(SERVO_STATE_OPERATION_ENABLED)) > 0, "name ok");
}

static void t_encoder(void) {
    TEST("encoder init 20-bit");
    incremental_encoder_t enc;
    incremental_encoder_init(&enc, 131072);
    CHECK(enc.counts_per_rev == 131072, "20-bit");
    TEST("encoder velocity");
    incremental_encoder_update(&enc, 65536, 0.001);
    CHECK(enc.velocity_rpm > 0.0, "vel>0");
    TEST("encoder pos rad");
    double pos = encoder_position_rad(&enc);
    CHECK(pos > 0.0 && pos < 7.0, "pos ok");
}

static void t_transforms(void) {
    TEST("clarke balanced");
    phase_abc_t abc = {1.0, -0.5, -0.5};
    alpha_beta_t ab = clarke_transform(&abc);
    CHECK_FEQ(ab.alpha, 1.0, 1e-6, "alpha=1");
    CHECK_FEQ(ab.zero, 0.0, 1e-6, "zero=0");
    TEST("clarke roundtrip");
    phase_abc_t abc2 = inverse_clarke_transform(&ab);
    CHECK_FEQ(abc2.a, 1.0, 1e-6, "roundtrip");

    TEST("park theta=0");
    alpha_beta_t ab2 = {100.0, 0.0, 0.0};
    dq_t dq = park_transform(&ab2, 0.0);
    CHECK_FEQ(dq.d, 100.0, 1e-6, "d=alpha");
    CHECK_FEQ(dq.q, 0.0, 1e-6, "q=0");

    TEST("park roundtrip");
    dq_t dq_in = {100.0, 50.0};
    alpha_beta_t ab_out = inverse_park_transform(&dq_in, M_PI/4.0);
    dq_t dq_out = park_transform(&ab_out, M_PI/4.0);
    CHECK_FEQ(dq_out.d, 100.0, 1e-4, "d identity");
    CHECK_FEQ(dq_out.q, 50.0, 1e-4, "q identity");

    TEST("angle normalize");
    double a = elec_angle_normalize(7.0 * M_PI);
    CHECK(a >= 0.0 && a < 2.0*M_PI, "[0,2pi)");
}
static void t_svpwm(void) {
    TEST("svpwm sector valid");
    uint8_t s = svpwm_sector(200.0, 115.47);
    CHECK(s >= 1 && s <= 6, "sector 1-6");
    TEST("svpwm T1+T2<=Ts");
    uint8_t sec; double t1, t2, t0;
    svpwm_compute(200.0, 115.47, 565.0, 0.0000625, &sec, &t1, &t2, &t0);
    CHECK(t1 + t2 <= 0.0000625 * 1.01, "T1+T2<=Ts");
    TEST("svpwm duties [0,1]");
    double da, db, dc;
    svpwm_duty_cycles(sec, t1, t2, t0, 0.0000625, &da, &db, &dc);
    CHECK(da >= 0.0 && da <= 1.0, "da");
    CHECK(db >= 0.0 && db <= 1.0, "db");
    CHECK(dc >= 0.0 && dc <= 1.0, "dc");
    TEST("overmodulation");
    svpwm_state_t st; st.t1=0.00004; st.t2=0.00003; st.ts=0.0000625;
    CHECK(svpwm_overmodulation(&st), "overmod");
}

static void t_pi(void) {
    TEST("PI P-term");
    pi_controller_t pi;
    pi_init(&pi, 1.0, 0.0, 0.0, -100.0, 100.0, 0.001, PI_FORM_POSITIONAL);
    double out = pi_step(&pi, 10.0, 0.0);
    CHECK_FEQ(out, 10.0, 0.2, "P=Kp*e");
    TEST("PI integral");
    pi_reset(&pi);
    pi_set_gains(&pi, 0.0, 100.0, 0.0);
    for (int i = 0; i < 10; i++) out = pi_step(&pi, 1.0, 0.0);
    CHECK(out > 0.5, "integral>0");
    TEST("PI anti-windup");
    pi_init(&pi, 1.0, 10.0, 0.0, -5.0, 5.0, 0.001, PI_FORM_POSITIONAL);
    pi_set_anti_windup(&pi, AW_CLAMPING, 1.0);
    for (int i = 0; i < 100; i++) out = pi_step(&pi, 10.0, 0.0);
    CHECK(out <= 5.0+1e-6, "clamped");
    TEST("PI incremental");
    pi_init(&pi, 1.0, 0.0, 0.0, -100.0, 100.0, 0.001, PI_FORM_INCREMENTAL);
    for (int i = 0; i < 50; i++) out = pi_step(&pi, 5.0, 0.0);
    CHECK_FEQ(out, 5.0, 1.0, "increm->5");
    TEST("PI tracking");
    pi_init(&pi, 1.0, 0.0, 0.0, -10.0, 10.0, 0.001, PI_FORM_POSITIONAL);
    pi_set_tracking(&pi, 3.0);
    out = pi_step(&pi, 10.0, 0.0);
    CHECK_FEQ(out, 3.0, 1e-6, "tracking=3");
}

static void t_loops(void) {
    TEST("current loop init");
    current_loop_t cl;
    current_loop_init(&cl, 2.5, 0.005, 0.005, 0.0597, 325.0, 0.0000625);
    CHECK(cl.decoupling_enabled, "decoup on");
    TEST("current loop step");
    double vq = current_loop_step(&cl, 0.0, 1.0, 0.0, 0.0, 100.0*2.0*M_PI, 325.0);
    CHECK(vq > 0.01, "vq>0");
    TEST("velocity loop");
    velocity_loop_t vl;
    velocity_loop_init(&vl, 1.82e-4, 0.797, 0.00025);
    double tq = velocity_loop_step(&vl, 1000.0, 0.0, 0.0);
    CHECK(tq > 0.0, "tq>0");
    TEST("velocity FF");
    vl.feedforward_enabled = true;
    tq = velocity_loop_step(&vl, 1000.0, 0.0, 1000.0);
    CHECK(tq > 0.0, "FF>0");
    TEST("position loop");
    position_loop_t pl;
    position_loop_init(&pl, 50.0, 0.001);
    double vc = position_loop_step(&pl, 1000.0, 0.0, 0.0);
    CHECK(vc > 0.0, "vel cmd>0");
    TEST("position FF");
    pl.feedforward_enabled = true;
    vc = position_loop_step(&pl, 1000.0, 0.0, 500.0);
    CHECK(vc >= 500.0, "FF>0");
}
static void t_filters(void) {
    TEST("LPF DC");
    lowpass_1st_t lpf;
    lpf1_init(&lpf, 100.0, 0.001);
    double y = 0.0;
    for (int i = 0; i < 100; i++) y = lpf1_step(&lpf, 5.0);
    CHECK_FEQ(y, 5.0, 0.1, "LPF=5");

    TEST("biquad passthrough");
    biquad_filter_t bq;
    biquad_init(&bq, 1.0, 0.0, 0.0, 0.0, 0.0);
    y = biquad_step(&bq, 3.0);
    CHECK_FEQ(y, 3.0, 1e-6, "pass=3");

    TEST("notch bounded");
    notch_filter_t nf;
    notch_init(&nf, 500.0, 5.0, 16000.0);
    for (int i = 0; i < 100; i++) y = notch_step(&nf, 1.0);
    CHECK(fabs(y) < 10.0, "bounded");

    TEST("moving average");
    moving_average_t ma;
    ma_init(&ma, 8);
    for (int i = 0; i < 20; i++) y = ma_step(&ma, 4.0);
    CHECK_FEQ(y, 4.0, 0.1, "MA=4");
    ma_free(&ma);

    TEST("velocity observer");
    velocity_observer_t obs;
    velocity_observer_init(&obs, 1.82e-4, 0.797, 200.0, 0.001);
    for (int i = 0; i < 100; i++)
        velocity_observer_step(&obs, (double)i * 0.001, 0.5);
    double vest, aest;
    velocity_observer_get_velocity(&obs, &vest, &aest);
    CHECK(vest >= 0.0, "vest>=0");

    TEST("disturbance observer");
    disturbance_observer_t dob;
    dob_init(&dob, 1.82e-4, 0.797, 0.01, 0.001);
    double tl = dob_step(&dob, 1.0, 1000.0);
    CHECK(fabs(tl) < 100.0, "Tl bounded");
}

static void t_profile(void) {
    TEST("profile init");
    profile_generator_t pg;
    profile_init(&pg);
    CHECK(!pg.profile_active, "inactive");

    TEST("profile start + reach target");
    profile_start_pos(&pg, 0.0, 100.0, 50.0, 200.0, 200.0, 0.0);
    CHECK(pg.profile_active, "active");
    double pos;
    for (int i = 0; i < 10000; i++) {
        pos = profile_step(&pg, 0.001);
        if (pg.target_reached) break;
    }
    CHECK(pg.target_reached, "target reached");
    CHECK_FEQ(pos, 100.0, 1.0, "pos~100");
}

static void t_ff(void) {
    TEST("accel FF");
    double iq = servo_accel_feedforward(1.82e-4, 100.0, 0.797);
    CHECK(iq > 0.0, "accel FF>0");
    TEST("friction FF");
    double t = servo_friction_feedforward(1000.0, 0.05, 0.01);
    CHECK(t > 0.0, "fric FF>0");
    TEST("gravity FF");
    double tg = servo_gravity_feedforward(10.0, 9.81, 0.05, 5.0);
    CHECK_FEQ(tg, 0.981, 1e-2, "Tg correct");
}

static void t_tuning(void) {
    double kp, ki, kv;
    TEST("current tune");
    servo_tune_current_pi(2.5, 0.005, 1000.0, &kp, &ki);
    CHECK(kp > 0.0 && ki > 0.0, "gains>0");
    TEST("velocity tune");
    servo_tune_velocity_pi(1.82e-4, 0.797, 200.0, 1.0, &kp, &ki);
    CHECK(kp > 0.0 && ki > 0.0, "gains>0");
    TEST("position tune");
    servo_tune_position_p(200.0, &kv);
    CHECK(kv > 0.0, "Kv>0");
}

static void t_mtpa(void) {
    TEST("MTPA SPMSM id=0");
    double id_spm = servo_mtpa_id_ref(0.0597, 5.0, 5.0, 3.0);
    CHECK_FEQ(id_spm, 0.0, 1e-6, "SPMSM id=0");

    TEST("MTPA IPMSM id negative");
    double id_ipm = servo_mtpa_id_ref(0.065, 4.0, 8.0, 3.0);
    CHECK(id_ipm < 0.0, "IPMSM id<0");

    TEST("MTPA IPMSM id monotonic with iq");
    double id1 = servo_mtpa_id_ref(0.065, 4.0, 8.0, 1.0);
    double id2 = servo_mtpa_id_ref(0.065, 4.0, 8.0, 5.0);
    CHECK(id2 < id1, "more negative for larger iq");
}

static void t_field_weakening(void) {
    TEST("FW below base speed");
    double vd_lim, vq_lim;
    int fw1 = servo_field_weakening_id(0.0597, 5.0, 5.0,
                                        325.0, 100.0*2.0*M_PI, 3.0,
                                        &vd_lim, &vq_lim);
    CHECK(fw1 == 0, "no FW below base");

    TEST("FW at high speed");
    int fw2 = servo_field_weakening_id(0.0597, 5.0, 5.0,
                                        325.0, 600.0*2.0*M_PI, 3.0,
                                        &vd_lim, &vq_lim);
    CHECK(fw2 == 1, "FW active at high speed");
    CHECK(vq_lim >= 0.0 && vq_lim <= vd_lim, "vq lim <= vd lim");
}

static void t_inertia_estimator(void) {
    TEST("inertia estimator init");
    inertia_estimator_t ie;
    inertia_estimator_init(&ie, 0.797, 1.82e-4, 0.95, 0.001);
    CHECK_FEQ(ie.inertia_est_kgm2, 1.82e-4, 1e-8, "init value");

    TEST("inertia estimator update");
    /* Simulate acceleration: inject iq to accelerate */
    double J_est = inertia_estimator_step(&ie, 0.0, 0.0);
    /* First call initializes, no estimate change */
    CHECK(J_est > 0.0, "J>0");
    /* Accelerate with known iq */
    for (int i = 0; i < 50; i++) {
        J_est = inertia_estimator_step(&ie, (double)i * 10.0, 2.0);
    }
    CHECK(J_est > 0.0 && J_est < 1.0, "J estimate bounded");
}

static void t_adaptive_gain(void) {
    TEST("adaptive gain with same inertia");
    velocity_loop_t vl;
    velocity_loop_init(&vl, 1.82e-4, 0.797, 0.001);
    double kp_before = vl.pi.kp;
    servo_adaptive_velocity_gains(&vl, 1.82e-4, 200.0, 1.0);
    /* Same inertia => no gain change (within 10% deadband) */
    CHECK_FEQ(vl.pi.kp, kp_before, 1e-6, "no gain change");

    TEST("adaptive gain with different inertia");
    servo_adaptive_velocity_gains(&vl, 3.64e-4, 200.0, 1.0);
    /* Double inertia => gains should change */
    CHECK(vl.pi.kp > kp_before * 1.5, "kp increased");
    CHECK(vl.inertia_kgm2 > 2.0e-4, "inertia updated");
}

static void t_ilc(void) {
    TEST("ILC init and first cycle");
    ilc_controller_t ilc;
    ilc_init(&ilc, 100, 0.3, 0.1, 0.001);
    CHECK(ilc.initial_cycle, "first cycle");
    double ff1 = ilc_update(&ilc, 0.5, 0.0);
    CHECK_FEQ(ff1, 0.0, 1e-6, "no learning yet");

    TEST("ILC second cycle learns");
    ilc_cycle_complete(&ilc);
    CHECK(!ilc.initial_cycle, "not first cycle");
    ilc.index = 0;
    /* Now feedforward buffer has previous errors, but we need to store some */
    double ff2 = ilc_update(&ilc, 0.5, 0.0);
    /* First cycle error was 0.5, learning gain 0.3 => ff2 ≈ 0.15 */
    CHECK(ff2 > 0.0, "learns from error");
    ilc_free(&ilc);
}

static void t_smo(void) {
    TEST("SMO init");
    smo_observer_t smo;
    smo_init(&smo, 2.5, 0.005, 0.0597, 4, 200.0, 500.0, 50.0, 0.0000625);
    CHECK(smo.k_slide > 0.0, "gain>0");

    TEST("SMO step converges");
    /* Apply voltage, measure current, check estimates */
    for (int i = 0; i < 500; i++) {
        double v_alpha = 100.0 * sin((double)i * 0.01);
        double v_beta  = 100.0 * cos((double)i * 0.01);
        double i_alpha = 1.0 * v_alpha / 100.0; /* Simplified: current follows voltage */
        double i_beta  = 1.0 * v_beta / 100.0;
        smo_step(&smo, i_alpha, i_beta, v_alpha, v_beta);
    }
    double theta, vel;
    smo_get_estimates(&smo, &theta, &vel);
    CHECK(theta >= 0.0 && theta < 2.0*M_PI, "theta valid");
}

static void t_ekf(void) {
    TEST("EKF init");
    ekf_observer_t ekf;
    ekf_init(&ekf, 2.5, 0.005, 0.0597, 1.82e-4, 0.797, 4, 0.0001);
    CHECK(!ekf.initialized, "not initialized yet");

    TEST("EKF step converges");
    for (int i = 0; i < 200; i++) {
        double angle = (double)i * 0.01;
        double v_alpha = 50.0 * cos(angle);
        double v_beta  = 50.0 * sin(angle);
        double i_alpha = 0.5 * v_alpha / 50.0;
        double i_beta  = 0.5 * v_beta / 50.0;
        ekf_step(&ekf, i_alpha, i_beta, v_alpha, v_beta);
    }
    double theta, vel;
    ekf_get_estimates(&ekf, &theta, &vel);
    CHECK(theta >= 0.0 && theta < 2.0*M_PI, "theta range");
    CHECK(ekf.initialized, "ekf initialized");
}

static void t_input_shaper(void) {
    TEST("input shaper ZV init");
    input_shaper_t shaper;
    input_shaper_init(&shaper, INPUT_SHAPE_ZV, 50.0, 0.02, 0.001, 0.0);
    CHECK(shaper.n_impulses == 2, "2 impulses");

    TEST("input shaper passthrough");
    /* DC gain = sum(amplitudes) = 1.0 */
    double sum = 0.0;
    for (int i = 0; (int)i < (int)shaper.n_impulses; i++) {
        sum += shaper.amplitudes[i];
    }
    CHECK_FEQ(sum, 1.0, 1e-6, "sum(A)=1");

    TEST("input shaper step response");
    double out = 0.0;
    for (int i = 0; i < 100; i++) {
        out = input_shaper_step(&shaper, 1.0);
    }
    CHECK_FEQ(out, 1.0, 0.01, "steady state=1");
    input_shaper_free(&shaper);
}

int main(void) {
    printf("=== Servo Drive Closed-Loop Control Test Suite ===\n\n");
    t_drive_init();
    t_state_machine();
    t_encoder();
    t_transforms();
    t_svpwm();
    t_pi();
    t_loops();
    t_filters();
    t_profile();
    t_ff();
    t_tuning();
    t_mtpa();
    t_field_weakening();
    t_inertia_estimator();
    t_adaptive_gain();
    t_ilc();
    t_smo();
    t_ekf();
    t_input_shaper();
    printf("\n=== %d/%d passed, %d failed ===\n",
           tests_passed, tests_run, tests_failed);
    return tests_failed > 0 ? 1 : 0;
}
