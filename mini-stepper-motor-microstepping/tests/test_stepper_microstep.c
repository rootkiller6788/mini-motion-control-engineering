/**
 * @file test_stepper_microstep.c
 * @brief Assert-based test suite for mini-stepper-motor-microstepping
 * Module: mini-stepper-motor-microstepping
 *
 * Tests cover: motor model, microstepping, current control,
 * motion profiles, diagnostics, and driver interface.
 */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <assert.h>
#include <string.h>

#include "stepper_motor.h"
#include "microstep_control.h"
#include "current_chopper.h"
#include "motion_profile.h"
#include "stepper_diagnostics.h"
#include "stepper_driver.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TEST_EPSILON 1e-6

static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) do { printf("  TEST: %s ... ", name); } while(0)
#define PASS() do { printf("PASS\n"); tests_passed++; } while(0)
#define FAIL(msg) do { printf("FAIL: %s\n", msg); tests_failed++; } while(0)
#define ASSERT_NEAR(a, b, eps) do { \
    if (fabs((a)-(b)) > (eps)) { FAIL("value mismatch"); } else { PASS(); } \
} while(0)
#define ASSERT_TRUE(cond) do { \
    if (!(cond)) { FAIL("assertion false"); } else { PASS(); } \
} while(0)
#define ASSERT_EQ(a, b) do { \
    if ((a) != (b)) { FAIL("equality failed"); } else { PASS(); } \
} while(0)

/* ========================================================================
 * L1: Motor Model Tests
 * ======================================================================== */

static void test_steps_per_revolution(void)
{
    TEST("steps_per_revolution(1.8 deg)");
    ASSERT_EQ(stepper_steps_per_revolution(1.8), 200);

    TEST("steps_per_revolution(0.9 deg)");
    ASSERT_EQ(stepper_steps_per_revolution(0.9), 400);

    TEST("steps_per_revolution(invalid)");
    ASSERT_EQ(stepper_steps_per_revolution(-1.0), -1);

    TEST("steps_per_revolution(zero)");
    ASSERT_EQ(stepper_steps_per_revolution(0.0), -1);
}

static void test_angle_conversion(void)
{
    TEST("mech to elec angle (50 teeth)");
    double elec = stepper_mech_to_elec_angle(M_PI/2.0, 50);
    ASSERT_NEAR(elec, fmod(50.0 * M_PI/2.0, 2.0*M_PI), TEST_EPSILON);

    TEST("elec to mech angle (50 teeth)");
    double mech = stepper_elec_to_mech_angle(M_PI, 50);
    ASSERT_NEAR(mech, M_PI/50.0, TEST_EPSILON);

    TEST("mech to elec (zero teeth guard)");
    double elec2 = stepper_mech_to_elec_angle(1.0, 0);
    ASSERT_NEAR(elec2, 0.0, TEST_EPSILON);
}

static void test_back_emf(void)
{
    TEST("back EMF at 100 rad/s");
    double bemf_a, bemf_b;
    int ret = stepper_compute_back_emf(100.0, 0.0, 0.045, &bemf_a, &bemf_b);
    ASSERT_TRUE(ret == 0);
    ASSERT_NEAR(bemf_a, 0.0, TEST_EPSILON);   /* sin(0)=0 */
    ASSERT_NEAR(bemf_b, 4.5, 0.01);           /* cos(0)=1 */

    TEST("back EMF NULL pointer");
    ret = stepper_compute_back_emf(1.0, 0.0, 1.0, NULL, &bemf_b);
    ASSERT_TRUE(ret == -1);
}

static void test_torque_computation(void)
{
    TEST("torque at 90 deg elec");
    double t = stepper_compute_torque(0.0, 1.0, M_PI/2.0, 0.045);
    ASSERT_NEAR(t, 0.0, TEST_EPSILON);  /* T = Kt*(-0*sin(pi/2)+1*cos(pi/2)) = 0 */

    TEST("torque at 0 deg elec (max)");
    double t2 = stepper_compute_torque(0.0, 1.0, 0.0, 0.045);
    ASSERT_NEAR(t2, 0.045, 0.001);  /* T = Kt*(-0*0+1*1) = Kt */

    TEST("holding torque");
    double th = stepper_holding_torque(0.045, 1.68);
    ASSERT_NEAR(th, 0.045 * 1.68 * sqrt(2.0), 0.001);
}

static void test_phase_voltage(void)
{
    TEST("phase voltage equation");
    double v = stepper_phase_voltage(1.0, 100.0, 1.65, 2.8e-3, 4.5);
    ASSERT_NEAR(v, 1.65 + 0.28 + 4.5, 0.001);
}

static void test_thermal_estimation(void)
{
    TEST("winding temp from resistance");
    double temp = stepper_estimate_winding_temp(2.0, 1.65, 25.0);
    ASSERT_NEAR(temp, 25.0 + (2.0-1.65)/(0.00393*1.65), 1.0);
}

static void test_max_speed(void)
{
    TEST("max speed calculation");
    double w_max = stepper_max_speed_rads(24.0, 0.045, 1.65, 1.68);
    /* v_available = 24 - 1.68*1.65 = 21.228, w = 21.228/0.045 = 471.7 */
    ASSERT_TRUE(w_max > 400.0 && w_max < 500.0);
}

static void test_pullout_torque(void)
{
    TEST("pullout torque at zero speed");
    double t0 = stepper_pullout_torque(0.0, 0.45, 500.0, 2.8e-3, 1.65);
    ASSERT_NEAR(t0, 0.45, 0.01);

    TEST("pullout torque at half speed");
    double t_half = stepper_pullout_torque(250.0, 0.45, 500.0, 2.8e-3, 1.65);
    ASSERT_TRUE(t_half < 0.45 && t_half > 0.0);
}

static void test_microsteps_per_rev(void)
{
    TEST("microsteps per revolution");
    uint32_t n = stepper_microsteps_per_revolution(200, 16);
    ASSERT_EQ((int)n, 200 * 16);
}

static void test_param_init(void)
{
    TEST("NEMA 17 init");
    stepper_motor_params_t params;
    stepper_motor_params_init_nema17(&params);
    ASSERT_EQ(params.full_steps_per_rev, 200);
    ASSERT_NEAR(params.step_angle_deg, 1.8, 0.01);

    TEST("NEMA 23 init");
    stepper_motor_params_init_nema23(&params);
    ASSERT_EQ(params.full_steps_per_rev, 200);
    ASSERT_NEAR(params.holding_torque_nm, 1.26, 0.01);

    TEST("validate NEMA 17 params");
    stepper_motor_params_init_nema17(&params);
    int valid = stepper_validate_params(&params);
    ASSERT_TRUE(valid == 0);
}

static void test_state_init(void)
{
    TEST("state initialization");
    stepper_motor_state_t state;
    stepper_motor_state_init(&state, 16, 200);
    ASSERT_EQ((int)state.microstep_resolution, 16);
    ASSERT_EQ((int)state.microsteps_per_rev, 200 * 16);
    ASSERT_NEAR(state.rotor_angle_rad, 0.0, TEST_EPSILON);
}

/* ========================================================================
 * L2/L5: Microstepping Tests
 * ======================================================================== */

static void test_microstep_currents(void)
{
    TEST("microstep currents at 0 deg");
    microstep_current_cmd_t cmd;
    microstep_compute_currents(0.0, 1.0, &cmd);
    ASSERT_NEAR(cmd.phase_a_current_a, 1.0, TEST_EPSILON);
    ASSERT_NEAR(cmd.phase_b_current_a, 0.0, TEST_EPSILON);

    TEST("microstep currents at 90 deg elec");
    microstep_compute_currents(M_PI/2.0, 1.0, &cmd);
    ASSERT_NEAR(cmd.phase_a_current_a, 0.0, 0.001);
    ASSERT_NEAR(cmd.phase_b_current_a, 1.0, 0.001);

    TEST("microstep currents NULL guard");
    int ret = microstep_compute_currents(0.0, 1.0, NULL);
    ASSERT_EQ(ret, -1);
}

static void test_microstep_index(void)
{
    TEST("microstep index to currents (full step 0)");
    microstep_current_cmd_t cmd;
    microstep_index_to_currents(0, 1, 1.0, &cmd);
    ASSERT_NEAR(cmd.phase_a_current_a, 1.0, TEST_EPSILON);
    ASSERT_NEAR(cmd.phase_b_current_a, 0.0, TEST_EPSILON);

    TEST("microstep index: full step 1 (90 deg elec)");
    microstep_index_to_currents(1, 1, 1.0, &cmd);
    ASSERT_NEAR(cmd.phase_a_current_a, 0.0, 0.001);
    ASSERT_NEAR(cmd.phase_b_current_a, 1.0, 0.001);

    TEST("half-step: index 1 (45 deg elec)");
    microstep_index_to_currents(1, 2, 1.0, &cmd);
    double expected = cos(M_PI/4.0);
    ASSERT_NEAR(cmd.phase_a_current_a, expected, 0.001);
    ASSERT_NEAR(cmd.phase_b_current_a, expected, 0.001);
}

static void test_microstep_lut(void)
{
    TEST("LUT creation (16 microsteps)");
    microstep_lut_t lut;
    int ret = microstep_lut_create(16, &lut);
    ASSERT_TRUE(ret == 0);
    ASSERT_EQ((int)lut.lut_size, 64); /* 16*4 */
    ASSERT_TRUE(lut.sine_table != NULL);
    ASSERT_TRUE(lut.cosine_table != NULL);

    TEST("LUT lookup");
    microstep_current_cmd_t cmd;
    ret = microstep_lut_lookup(&lut, 0, 1.0, &cmd);
    ASSERT_TRUE(ret == 0);
    ASSERT_NEAR(cmd.phase_a_current_a, 1.0, 0.001);
    ASSERT_NEAR(cmd.phase_b_current_a, 0.0, 0.001);

    microstep_lut_free(&lut);
    ASSERT_TRUE(lut.sine_table == NULL);
}

static void test_microstep_ctrl(void)
{
    TEST("microstep controller init");
    microstep_ctrl_t ctrl;
    int ret = microstep_ctrl_init(&ctrl, 8, 1.5);
    ASSERT_TRUE(ret == 0);
    ASSERT_NEAR(ctrl.peak_current_a, 1.5, TEST_EPSILON);

    TEST("microstep controller step forward");
    int32_t idx = microstep_ctrl_step(&ctrl, 1);
    ASSERT_EQ((int)idx, 1);
    ASSERT_NEAR(ctrl.current_a_target, cos(2.0*M_PI*1.0/32.0)*1.5, 0.01);

    TEST("microstep controller step back");
    idx = microstep_ctrl_step(&ctrl, -1);
    ASSERT_EQ((int)idx, 0);

    /* Cleanup */
    if (ctrl.lut) { microstep_lut_free(ctrl.lut); free(ctrl.lut); }
}

static void test_torque_ripple(void)
{
    TEST("torque ripple at 0 deg");
    double ripple = microstep_torque_ripple(0.0, 0.45, 0.022);
    ASSERT_NEAR(ripple, 0.0, 0.001);

    TEST("torque ripple at 22.5 deg elec");
    ripple = microstep_torque_ripple(M_PI/8.0, 0.45, 0.022);
    ASSERT_TRUE(ripple > 0.0);
}

static void test_svm(void)
{
    TEST("SVM normal operation");
    double duty_a, duty_b;
    int ret = microstep_svm_compute(12.0, 0.0, 24.0, &duty_a, &duty_b);
    ASSERT_TRUE(ret == 0);
    ASSERT_NEAR(duty_a, 0.75, TEST_EPSILON);
    ASSERT_NEAR(duty_b, 0.5, TEST_EPSILON);

    TEST("SVM overmodulation");
    ret = microstep_svm_compute(20.0, 20.0, 24.0, &duty_a, &duty_b);
    ASSERT_TRUE(ret == 1); /* Overmodulation */
}

static void test_mech_steps_conversion(void)
{
    TEST("mech angle to microsteps");
    int32_t steps = microstep_mech_angle_to_steps(M_PI, 200, 16);
    ASSERT_EQ((int)steps, (int)round(M_PI/(2.0*M_PI)*200*16));

    TEST("microsteps to mech angle");
    double angle = microstep_steps_to_mech_angle(1600, 200, 16);
    ASSERT_NEAR(angle, M_PI, 0.01);
}

/* ========================================================================
 * L3/L5: Current Chopper Tests
 * ======================================================================== */

static void test_chopper_init(void)
{
    TEST("chopper init");
    current_chopper_config_t config;
    memset(&config, 0, sizeof(config));
    config.mode = CHOPPER_MODE_HYSTERESIS;
    config.hysteresis_a = 0.025;
    config.supply_voltage_v = 24.0;
    config.pwm_frequency_hz = 20000.0;

    current_chopper_state_t state;
    int ret = current_chopper_init(&state, &config);
    ASSERT_TRUE(ret == 0);
    ASSERT_EQ((int)state.bridge_a_state, H_BRIDGE_STATE_COAST);
}

static void test_chopper_ripple(void)
{
    TEST("current ripple computation");
    double ripple = current_chopper_compute_ripple(24.0, 2.8e-3, 15.0, 1.0);
    /* di_dt = 24/0.0028 = 8571 A/s, ripple = 8571 * 15e-6 = 0.129 A */
    ASSERT_TRUE(ripple > 0.05 && ripple < 0.2);
}

static void test_chopper_hysteresis(void)
{
    TEST("hysteresis control");
    current_chopper_config_t config;
    memset(&config, 0, sizeof(config));
    config.hysteresis_a = 0.1;
    config.supply_voltage_v = 24.0;

    current_chopper_state_t state;
    current_chopper_init(&state, &config);

    /* Current below target-hysteresis: should drive forward */
    int ret = current_chopper_hysteresis_control(&state, 1.0, 0.5, 0);
    ASSERT_EQ(ret, H_BRIDGE_STATE_FORWARD);

    /* Current above target+hysteresis: should coast */
    ret = current_chopper_hysteresis_control(&state, 1.0, 1.2, 0);
    ASSERT_EQ(ret, H_BRIDGE_STATE_COAST);
}

static void test_chopper_pid(void)
{
    TEST("PID current regulation");
    double integral = 0.0;
    double prev_error = 0.0;
    double duty = current_chopper_pid_regulate(1.0, 0.5, 0.5, 0.1, 0.01, 0.001,
                                                &integral, &prev_error);
    ASSERT_TRUE(duty >= 0.0 && duty <= 1.0);

    /* After many calls with error=0.5, integral should accumulate and output converges */
    for (int i = 0; i < 50; i++) {
        duty = current_chopper_pid_regulate(1.0, 0.5, 0.5, 0.2, 0.0, 0.001,
                                             &integral, &prev_error);
    }
    ASSERT_TRUE(duty >= 0.0 && duty <= 1.0);

    /* Test reentrant: two independent phases */
    TEST("PID reentrant for dual-phase");
    double int_a = 0.0, prev_a = 0.0;
    double int_b = 0.0, prev_b = 0.0;

    double duty_a = current_chopper_pid_regulate(1.0, 0.5, 0.5, 0.1, 0.01, 0.001,
                                                  &int_a, &prev_a);
    double duty_b = current_chopper_pid_regulate(0.5, 0.3, 0.4, 0.15, 0.0, 0.001,
                                                  &int_b, &prev_b);
    /* Phase A/B integral states are independent — no cross-contamination */
    ASSERT_TRUE(int_a >= 0.0 && int_b >= 0.0);
    ASSERT_TRUE(prev_a != prev_b ||
                (prev_a == 0.0 && prev_b == 0.0));
    (void)duty_a; (void)duty_b;
}

static void test_mixed_decay(void)
{
    TEST("mixed decay timing");
    double fast_ns, slow_ns;
    int ret = current_chopper_mixed_decay_timing(0.2, 2.8e-3, 24.0, &fast_ns, &slow_ns);
    ASSERT_TRUE(ret == 0);
    ASSERT_TRUE(fast_ns > 0.0 && slow_ns > 0.0);
}

/* ========================================================================
 * L5/L6: Motion Profile Tests
 * ======================================================================== */

static void test_trapezoidal_profile(void)
{
    TEST("trapezoidal profile plan");
    motion_profile_state_t profile;
    motion_constraints_t constraints;
    constraints.max_velocity = 100.0;
    constraints.max_acceleration = 500.0;
    constraints.max_deceleration = 500.0;
    constraints.max_jerk = 0.0;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = 100.0;
    constraints.use_jerk_limit = 0;

    int ret = motion_profile_plan_trapezoidal(&profile, &constraints);
    ASSERT_TRUE(ret == 0);
    ASSERT_TRUE(profile.params.trap.total_time > 0.0);

    TEST("trapezoidal profile evaluate");
    double pos, vel, acc;
    ret = motion_profile_evaluate(&profile, 0.05, &pos, &vel, &acc);
    ASSERT_TRUE(ret == 0);
    ASSERT_TRUE(vel >= 0.0);
}

static void test_scurve_profile(void)
{
    TEST("S-curve profile plan");
    motion_profile_state_t profile;
    motion_constraints_t constraints;
    constraints.max_velocity = 100.0;
    constraints.max_acceleration = 500.0;
    constraints.max_deceleration = 500.0;
    constraints.max_jerk = 2000.0;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = 100.0;
    constraints.use_jerk_limit = 1;

    int ret = motion_profile_plan_scurve(&profile, &constraints);
    ASSERT_TRUE(ret == 0);
}

static void test_profile_queries(void)
{
    TEST("profile total time");
    motion_profile_state_t profile;
    motion_constraints_t constraints;
    constraints.max_velocity = 50.0;
    constraints.max_acceleration = 200.0;
    constraints.max_deceleration = 200.0;
    constraints.max_jerk = 0.0;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = 100.0;
    constraints.use_jerk_limit = 0;

    motion_profile_plan_trapezoidal(&profile, &constraints);
    double t_total = motion_profile_total_time(&profile);
    ASSERT_TRUE(t_total > 0.0);

    double remaining = motion_profile_remaining_distance(&profile);
    ASSERT_NEAR(remaining, 100.0, 0.01);

    int complete = motion_profile_is_complete(&profile);
    ASSERT_EQ(complete, 0);
}

static void test_min_time(void)
{
    TEST("compute minimum time");
    motion_constraints_t constraints;
    constraints.max_velocity = 100.0;
    constraints.max_acceleration = 500.0;
    constraints.max_deceleration = 500.0;

    double t_min = motion_profile_compute_min_time(100.0, &constraints);
    ASSERT_TRUE(t_min > 0.0);
}

static void test_scurve_interpolation(void)
{
    TEST("S-curve position interpolation at t=0");
    motion_profile_state_t profile;
    motion_constraints_t constraints;
    constraints.max_velocity = 100.0;
    constraints.max_acceleration = 500.0;
    constraints.max_deceleration = 500.0;
    constraints.max_jerk = 2000.0;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = 100.0;
    constraints.use_jerk_limit = 1;

    int ret = motion_profile_plan_scurve(&profile, &constraints);
    ASSERT_TRUE(ret == 0);

    scurve_params_t *s = &profile.params.scurve;

    /* Position at t=0 should be 0 */
    double pos0 = motion_profile_interpolate_scurve_position(0.0, s);
    ASSERT_NEAR(pos0, 0.0, TEST_EPSILON);

    /* Position at mid-time should be positive and less than total */
    double t_mid = s->total_time / 2.0;
    double pos_mid = motion_profile_interpolate_scurve_position(t_mid, s);
    ASSERT_TRUE(pos_mid > 0.0 && pos_mid < s->total_distance);

    /* Position at total_time should equal total_distance */
    double pos_end = motion_profile_interpolate_scurve_position(s->total_time, s);
    ASSERT_NEAR(pos_end, s->total_distance, 0.01);

    /* Position should be monotonically increasing */
    double pos_prev = 0.0;
    int monotonic = 1;
    int n_samples = 20;
    for (int i = 1; i <= n_samples; i++) {
        double t_i = s->total_time * (double)i / (double)n_samples;
        double pos_i = motion_profile_interpolate_scurve_position(t_i, s);
        if (pos_i < pos_prev - 0.001) { monotonic = 0; break; }
        pos_prev = pos_i;
    }
    ASSERT_TRUE(monotonic);
}

static void test_scurve_velocity_interpolation(void)
{
    TEST("S-curve velocity starts at 0");
    motion_profile_state_t profile;
    motion_constraints_t constraints;
    constraints.max_velocity = 100.0;
    constraints.max_acceleration = 500.0;
    constraints.max_deceleration = 500.0;
    constraints.max_jerk = 2000.0;
    constraints.start_velocity = 0.0;
    constraints.end_velocity = 0.0;
    constraints.target_position = 100.0;
    constraints.use_jerk_limit = 1;

    motion_profile_plan_scurve(&profile, &constraints);
    scurve_params_t *s = &profile.params.scurve;

    /* Velocity at t=0 should be 0 */
    double v0 = motion_profile_interpolate_scurve_velocity(0.0, s);
    ASSERT_NEAR(v0, 0.0, TEST_EPSILON);

    /* Velocity at end should be 0 (dwell) */
    double v_end = motion_profile_interpolate_scurve_velocity(s->total_time, s);
    ASSERT_NEAR(v_end, 0.0, 0.01);

    /* Velocity should be non-negative and bounded by v_peak */
    int valid_vel = 1;
    int n_samples = 20;
    for (int i = 0; i <= n_samples; i++) {
        double t_i = s->total_time * (double)i / (double)n_samples;
        double v_i = motion_profile_interpolate_scurve_velocity(t_i, s);
        if (v_i < -0.01 || v_i > s->peak_velocity + 1.0) {
            valid_vel = 0;
            break;
        }
    }
    ASSERT_TRUE(valid_vel);

    /* NULL guard */
    TEST("S-curve velocity NULL guard");
    double v_null = motion_profile_interpolate_scurve_velocity(0.5, NULL);
    ASSERT_NEAR(v_null, 0.0, TEST_EPSILON);
}

/* ========================================================================
 * L6/L8: Diagnostics Tests
 * ======================================================================== */

static void test_stallguard(void)
{
    TEST("StallGuard computation");
    stall_detection_state_t sg;
    memset(&sg, 0, sizeof(sg));
    int sg_val = stallguard_compute(1.0, 2.0, 10.0, &sg);
    ASSERT_TRUE(sg_val >= 0 && sg_val <= STALLGUARD_MAX_VALUE);
}

static void test_load_angle(void)
{
    TEST("load angle estimation");
    double angle = stallguard_load_angle_estimate(-2.0, 2.0, 1.0, 1.0, 0.045, 100.0);
    /* With bemf_a=-2, bemf_b=+2, i_a=1, i_b=1: load angle should be within [-90, 90] */
    ASSERT_TRUE(fabs(angle) <= 90.0);
}

static void test_step_loss(void)
{
    TEST("step loss detection");
    step_loss_detection_t sld;
    step_loss_init(&sld, 10.0);
    step_loss_update(&sld, 100, 0);
    ASSERT_EQ(sld.step_loss_detected, 1);
}

static void test_thermal_protection(void)
{
    TEST("thermal protection");
    thermal_protection_t thermal;
    thermal_protection_init(&thermal, 130.0, 25.0, 1.65);
    int ret = thermal_protection_update(&thermal, 2.0, 1.0, 120.0);
    ASSERT_TRUE(ret == 2); /* Warning */
    ASSERT_TRUE(thermal.current_reduction_factor < 1.0);
}

static void test_efficiency(void)
{
    TEST("efficiency computation");
    double eff = stepper_compute_efficiency(10.0, 20.0);
    ASSERT_NEAR(eff, 50.0, 0.01);
}

/* ========================================================================
 * L3/L7: Driver Tests
 * ======================================================================== */

static void test_driver_init(void)
{
    TEST("driver init TMC5160");
    stepper_driver_config_t config;
    memset(&config, 0, sizeof(config));
    config.ic_type = DRIVER_IC_TMC5160;
    config.iface = DRIVER_IFACE_SPI;
    config.supply_voltage_v = 24.0;
    config.sense_resistor_ohm = 0.1;

    stepper_driver_state_t state;
    int ret = stepper_driver_init(&state, &config);
    ASSERT_TRUE(ret == 0);
    ASSERT_EQ(state.initialized, 1);
}

static void test_driver_enable(void)
{
    TEST("driver enable/disable");
    stepper_driver_state_t state;
    stepper_driver_config_t config;
    memset(&config, 0, sizeof(config));
    config.ic_type = DRIVER_IC_A4988;
    stepper_driver_init(&state, &config);

    stepper_driver_enable(&state, DRIVER_ENABLE_MODE_NORMAL);
    ASSERT_EQ(state.config.enable_pin_state, 1);

    stepper_driver_disable(&state);
    ASSERT_EQ(state.config.enable_pin_state, 0);
}

static void test_driver_step(void)
{
    TEST("driver step pulse");
    stepper_driver_state_t state;
    stepper_driver_config_t config;
    memset(&config, 0, sizeof(config));
    config.ic_type = DRIVER_IC_A4988;
    config.enable_pin_state = 1;
    stepper_driver_init(&state, &config);

    stepper_driver_step_pulse(&state, 1);
    ASSERT_EQ((int)state.step_count, 1);
}

static void test_driver_emergency_stop(void)
{
    TEST("driver emergency stop");
    stepper_driver_state_t state;
    stepper_driver_config_t config;
    memset(&config, 0, sizeof(config));
    config.ic_type = DRIVER_IC_TMC5160;
    config.enable_pin_state = 1;
    stepper_driver_init(&state, &config);

    stepper_driver_emergency_stop(&state);
    ASSERT_EQ(state.config.enable_pin_state, 0);
}

static void test_driver_spi(void)
{
    TEST("SPI write/read");
    stepper_driver_state_t state;
    stepper_driver_config_t config;
    memset(&config, 0, sizeof(config));
    config.ic_type = DRIVER_IC_TMC5160;
    stepper_driver_init(&state, &config);

    stepper_driver_spi_write(&state, TMC_REG_IHOLD_IRUN, 0x12345678);
    uint32_t readback;
    stepper_driver_spi_read(&state, TMC_REG_IHOLD_IRUN, &readback);
    ASSERT_EQ((int)readback, 0x12345678);
}

/* ========================================================================
 * Main
 * ======================================================================== */

int main(void)
{
    printf("=== mini-stepper-motor-microstepping Test Suite ===\n\n");

    printf("[L1] Motor Model Tests:\n");
    test_steps_per_revolution();
    test_angle_conversion();
    test_back_emf();
    test_torque_computation();
    test_phase_voltage();
    test_thermal_estimation();
    test_max_speed();
    test_pullout_torque();
    test_microsteps_per_rev();
    test_param_init();
    test_state_init();

    printf("\n[L2/L5] Microstepping Tests:\n");
    test_microstep_currents();
    test_microstep_index();
    test_microstep_lut();
    test_microstep_ctrl();
    test_torque_ripple();
    test_svm();
    test_mech_steps_conversion();

    printf("\n[L3/L5] Current Chopper Tests:\n");
    test_chopper_init();
    test_chopper_ripple();
    test_chopper_hysteresis();
    test_chopper_pid();
    test_mixed_decay();

    printf("\n[L5/L6] Motion Profile Tests:\n");
    test_trapezoidal_profile();
    test_scurve_profile();
    test_profile_queries();
    test_min_time();
    test_scurve_interpolation();
    test_scurve_velocity_interpolation();

    printf("\n[L6/L8] Diagnostics Tests:\n");
    test_stallguard();
    test_load_angle();
    test_step_loss();
    test_thermal_protection();
    test_efficiency();

    printf("\n[L3/L7] Driver Tests:\n");
    test_driver_init();
    test_driver_enable();
    test_driver_step();
    test_driver_emergency_stop();
    test_driver_spi();

    printf("\n=== Results: %d passed, %d failed ===\n",
           tests_passed, tests_failed);

    return (tests_failed > 0) ? 1 : 0;
}