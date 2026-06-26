#include "motor_selection.h"
#include "motor_types.h"
#include "motor_sizing.h"
#include "motion_profile.h"
#include "thermal_model.h"
#include "motor_analysis.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <stdlib.h>
#include <string.h>

static int tests_ok = 0, tests_bad = 0;
#define T(n) printf("  TEST: %s ... ", n)
#define P() do{printf("PASS\n");tests_ok++;}while(0)
#define F(m) do{printf("FAIL: %s\n",m);tests_bad++;}while(0)
#define C(c,m) do{if(c)P();else F(m);}while(0)

static void test_motion(void)
{
    T("Trapezoidal profile");
    motion_profile_params_t p = {0};
    p.total_distance_mm = 100; p.vmax_mps = 1.0; p.amax_mps2 = 10.0;
    trapezoidal_profile_t prof;
    motion_profile_compute_trapezoidal(&p, &prof);
    C(!prof.is_triangular, "expected trapezoidal");

    T("Triangular profile");
    p.total_distance_mm = 5.0;
    motion_profile_compute_trapezoidal(&p, &prof);
    C(prof.is_triangular, "expected triangular");

    T("RMS velocity positive");
    C(prof.rms_velocity_mps > 0.0, "RMS velocity");

    T("Profile verification");
    p.total_distance_mm = 100.0;
    motion_profile_compute_trapezoidal(&p, &prof);
    C(motion_verify_profile(&prof, &p), "verify");

    T("Min distance for velocity");
    double d = motion_min_distance_for_velocity(1.0, 10.0);
    C(fabs(d - 50.0) < 1.0, "d_min");

    T("Cycle time from throughput");
    double ct = motion_cycle_time_from_throughput(30.0, 2);
    C(fabs(ct - 1.0) < 0.01, "1s per move");

    T("S-curve compute");
    motion_profile_params_t ps = {0};
    ps.type = PROFILE_TYPE_S_CURVE;
    ps.total_distance_mm = 100.0;
    ps.vmax_mps = 1.0;
    ps.amax_mps2 = 10.0;
    ps.jmax_mps3 = 100.0;
    scurve_profile_t sp;
    motion_profile_compute_scurve(&ps, &sp);
    C(sp.t_total_sec > 0.0, "S-curve valid");
}

static void test_inertia(void)
{
    T("Inertia reflection 5:1");
    double J = sizing_reflect_inertia(100.0, 5.0, 1.0);
    C(fabs(J - 5.0) < 0.1, "100/25+1=5");

    T("Inertia ratio pass");
    C(sizing_check_inertia_ratio(2.0, 1.0, 5.0), "2:1 ok");

    T("Inertia ratio fail");
    C(!sizing_check_inertia_ratio(10.0, 1.0, 5.0), "10:1 fail");

    T("Ballscrew inertia");
    double Jb = sizing_ballscrew_reflected_inertia(10.0, 10.0, 20.0, 500.0);
    C(Jb > 0.0, "positive");

    T("Belt drive inertia");
    double Jbe = sizing_belt_drive_reflected_inertia(5.0, 30.0, 0.5);
    C(Jbe > 0.0, "positive");

    T("Total system inertia");
    double Jt = sizing_total_system_inertia(1.0, 5.0, 0.5);
    C(fabs(Jt - 6.5) < 0.01, "1+5+0.5=6.5");
}

static void test_force_torque(void)
{
    T("Force horizontal accel");
    double F = sizing_force_required(10.0, 5.0, 0.1, 0.0, 0.0);
    C(F > 50.0, "F=ma+friction");

    T("Force vertical lift");
    double Fv = sizing_force_required(10.0, 0.0, 0.0, 90.0, 0.0);
    C(fabs(Fv - 98.0665) < 0.2, "F=mg");

    T("Force constant velocity");
    double Fc = sizing_force_constant_velocity(10.0, 0.1, 1.0, 2.0, 0.0, 0.0);
    C(Fc > 0.0, "positive");

    T("Torque required");
    double Tq = sizing_torque_required(100.0, 100.0, 0.1, 0.01, 1000.0, 0.0);
    C(Tq > 0.0, "positive");

    T("Torque to force");
    double Fconv = sizing_torque_to_force(1.0, 10.0, 0.9);
    C(Fconv > 0.0, "positive");

    T("Force to torque");
    double Tconv = sizing_force_to_torque(500.0, 10.0, 0.9);
    C(Tconv > 0.0, "positive");

    T("Linear velocity to RPM");
    double rpm = sizing_linear_velocity_to_rpm(1.0, 10.0, 1.0);
    C(fabs(rpm - 6000.0) < 10.0, "6000rpm");
}

static void test_thermal(void)
{
    T("Copper loss");
    double Pcu = thermal_copper_loss(5.0, 2.0);
    C(fabs(Pcu - 50.0) < 0.1, "5^2*2=50");

    T("Resistance at temperature");
    double Rh = thermal_resistance_at_temperature(2.0, 100.0);
    C(Rh > 2.0, "increases");

    T("Steady state rise");
    double dT = thermal_steady_state_rise(50.0, 1.2);
    C(fabs(dT - 60.0) < 0.1, "50*1.2=60K");

    T("Ambient derating");
    double Td = thermal_derate_for_ambient(10.0, 50.0, 155.0);
    C(Td < 10.0, "derated");

    T("Thermal transient");
    double Tt = thermal_transient_temp(1800.0, 25.0, 40.0, 60.0, 1800.0);
    C(Tt > 60.0, "63% rise");

    T("Utilization ratio");
    double u = thermal_utilization_ratio(50.0, 100.0);
    C(fabs(u - 0.5) < 0.01, "0.5");

    T("Life factor");
    double lf = thermal_life_factor(145.0, 155.0, INSULATION_CLASS_F);
    C(lf > 1.0, "above 1");

    T("2-node thermal step");
    thermal_2node_model_t m2;
    thermal_state_t s2;
    memset(&s2, 0, sizeof(s2));
    s2.winding_temp_c = 40.0;
    s2.housing_temp_c = 40.0;
    thermal_2node_init(&m2, 1.0, 2.0, 100.0, 500.0, 25.0);
    thermal_2node_step(&m2, &s2, 50.0, 1.0);
    C(s2.winding_temp_c > 40.0, "temp rises");
}

static void test_catalog(void)
{
    T("Init catalog");
    rotary_motor_catalog_t cat;
    motor_catalog_init_rotary(&cat, "Test");
    C(cat.count == 0, "empty");

    T("Populate defaults");
    motor_catalog_populate_default_rotary(&cat);
    C(cat.count >= 5, ">=5 motors");

    T("Search manufacturer");
    int idx[10];
    int n = motor_catalog_search_manufacturer(&cat, "Yaskawa", idx, 10);
    C(n >= 2, "Yaskawa found");

    T("Filter by type");
    n = motor_catalog_filter_by_type(&cat, ROTARY_MOTOR_PMSM, idx, 10);
    C(n > 0, "PMSM found");

    T("Filter by torque");
    n = motor_catalog_filter_by_torque(&cat, 0.5, 3.0, idx, 10);
    C(n > 0, "torque range");

    T("Get entry");
    const rotary_motor_catalog_entry_t *e = motor_catalog_get_rotary(&cat, 0);
    C(e != NULL, "valid entry");
}

static void test_speed_torque(void)
{
    T("Stall torque");
    double T0 = sizing_torque_available_at_speed(10.0, 3000, 6000, 0.0);
    C(fabs(T0 - 10.0) < 0.01, "full");

    T("Rated speed torque");
    double Tr = sizing_torque_available_at_speed(10.0, 3000, 6000, 3000);
    C(fabs(Tr - 10.0) < 0.01, "full");

    T("Field weakening");
    double Tfw = sizing_torque_available_at_speed(10.0, 3000, 6000, 6000);
    C(fabs(Tfw - 5.0) < 0.01, "half");

    T("Beyond max");
    double Tmax = sizing_torque_available_at_speed(10.0, 3000, 6000, 8000);
    C(fabs(Tmax) < 0.01, "zero");

    T("Speed-torque verify");
    C(sizing_verify_speed_torque(3000, 10.0, 6000, 2000, 8.0), "pass");
}

static void test_sizing(void)
{
    T("Default config");
    motor_selection_config_t cfg;
    sizing_config_init_default(&cfg);
    C(cfg.max_inertia_ratio > 0.0, "valid");

    T("Load defaults");
    load_parameters_t load;
    motor_selection_init_load_defaults(&load);
    C(load.move_distance_mm > 0.0, "valid");

    T("RMS torque");
    duty_cycle_profile_t duty;
    memset(&duty, 0, sizeof(duty));
    duty.num_segments = 2;
    duty.segment_time_sec[0] = 1.0;
    duty.segment_torque_Nm[0] = 3.0;
    duty.segment_time_sec[1] = 1.0;
    duty.segment_torque_Nm[1] = 1.0;
    duty.total_cycle_time_sec = 2.0;
    double Trms = sizing_rms_torque(&duty, 1.0);
    C(fabs(Trms * Trms - 5.0) < 0.1, "RMS formula");

    T("RMS force");
    duty.segment_force_N[0] = 3.0;
    duty.segment_force_N[1] = 1.0;
    double Frms = sizing_rms_force(&duty);
    C(fabs(Frms * Frms - 5.0) < 0.1, "RMS force");

    T("Peak verify");
    C(sizing_verify_peak_torque(10.0, 8.0, 1.0), "pass");
    C(!sizing_verify_peak_torque(10.0, 12.0, 1.0), "fail");

    T("RMS current");
    double Irms = sizing_rms_current_from_torque(5.0, 0.5);
    C(fabs(Irms - 10.0) < 0.01, "5/0.5=10");

    T("Safety factor");
    motor_sizing_result_t res;
    memset(&res, 0, sizeof(res));
    res.inertia_ratio = 2.0;
    res.inertia_match_ok = true;
    res.thermal_margin_pct = 30.0;
    res.speed_torque_margin_pct = 20.0;
    double sf = sizing_overall_safety_factor(&res);
    C(sf > 0.0, "computed");
}

static void test_analysis(void)
{
    T("Linear motor catalog");
    linear_motor_catalog_t lcat;
    motor_catalog_init_linear(&lcat, "TestLinear");
    motor_catalog_populate_default_linear(&lcat);
    C(lcat.count >= 4, ">=4 linear motors");

    T("Iron core vs ironless compare");
    const linear_motor_catalog_entry_t *ic = motor_catalog_get_linear(&lcat, 0);
    const linear_motor_catalog_entry_t *il = NULL;
    for (int i = 0; i < lcat.count; i++) {
        const linear_motor_catalog_entry_t *e = motor_catalog_get_linear(&lcat, i);
        if (e && e->motor_type == LINEAR_MOTOR_IRONLESS) { il = e; break; }
    }
    iron_core_vs_ironless_t comp;
    motor_compare_iron_core_vs_ironless(ic, il, &comp);
    C(comp.force_density_ratio > 0.0, "valid comparison");

    T("Cogging spectrum iron-core");
    cogging_spectrum_t cs;
    motor_compute_cogging_spectrum(ic, 12, &cs);
    C(cs.num_harmonics == 10, "10 harmonics");
    C(cs.total_cogging_N > 0.0, "has cogging");

    T("Cogging spectrum ironless");
    motor_compute_cogging_spectrum(il, 9, &cs);
    C(cs.total_cogging_N < 1e-6, "zero cogging");

    T("Cogging force estimate");
    double cog_est = motor_estimate_cogging_force(30.0, 200.0, 1.0, 6, 12, 100.0);
    C(cog_est > 0.0 && cog_est < 30.0, "reasonable");

    T("Rotary motor KPI");
    motor_kpi_t kpi;
    rotary_motor_catalog_t rcat;
    motor_catalog_init_rotary(&rcat, "KpiTest");
    motor_catalog_populate_default_rotary(&rcat);
    const rotary_motor_catalog_entry_t *rm = motor_catalog_get_rotary(&rcat, 0);
    motor_compute_kpi_rotary(rm, &kpi);
    C(kpi.power_density_W_per_kg > 0.0, "power density");
    C(kpi.torque_density_Nm_per_kg > 0.0, "torque density");

    T("Linear motor KPI");
    motor_compute_kpi_linear(ic, &kpi);
    C(kpi.force_density_N_per_kg > 0.0, "force density");

    T("Technology guide");
    motor_technology_guide_t guide;
    motor_generate_technology_guide(&guide);
    C(guide.num_profiles == 9, "9 types");

    T("Thermal time constant est");
    double tau = motor_estimate_thermal_time_constant(5.0, 80.0, 150.0);
    C(tau > 500.0 && tau < 10000.0, "reasonable tau");

    T("Thermal resistance est");
    double Rth = motor_estimate_thermal_resistance(80.0, 150.0, 1.0);
    C(Rth > 0.1 && Rth < 5.0, "reasonable Rth");

    T("Gearbox precision");
    gearbox_selection_t gs;
    motor_select_gearbox(3000.0, 300.0, 10.0, true, false, &gs);
    C(gs.selected_type == GEARBOX_HARMONIC, "harmonic for precision");

    T("Gearbox self-locking");
    motor_select_gearbox(1500.0, 30.0, 50.0, false, true, &gs);
    C(gs.selected_type == GEARBOX_WORM, "worm for self-locking");

    T("Gearbox default");
    motor_select_gearbox(3000.0, 600.0, 5.0, false, false, &gs);
    C(gs.selected_type == GEARBOX_PLANETARY, "planetary default");

    T("Pareto frontier");
    motor_sizing_result_t sres[4];
    memset(sres, 0, sizeof(sres));
    sres[0].motor_selection_pass = true;
    sres[0].thermal_margin_pct = 40.0;
    sres[0].inertia_ratio = 2.0;
    sres[1].motor_selection_pass = true;
    sres[1].thermal_margin_pct = 20.0;
    sres[1].inertia_ratio = 4.0;
    sres[2].motor_selection_pass = true;
    sres[2].thermal_margin_pct = 30.0;
    sres[2].inertia_ratio = 3.0;
    sres[3].motor_selection_pass = false;
    double costs[4] = {2.0, 1.0, 3.0, 5.0};
    pareto_analysis_t pa;
    motor_compute_pareto_frontier(sres, costs, 4, &rcat, &pa);
    C(pa.num_pareto_optimal >= 1, ">=1 Pareto optimal");

    T("Duty cycle thermal ripple");
    duty_cycle_profile_t dd;
    memset(&dd, 0, sizeof(dd));
    dd.num_segments = 2;
    dd.segment_time_sec[0] = 1.0;
    dd.segment_torque_Nm[0] = 5.0;
    dd.segment_time_sec[1] = 1.0;
    dd.segment_torque_Nm[1] = 1.0;
    dd.total_cycle_time_sec = 2.0;
    double Tr = thermal_temp_from_duty_cycle(&dd, 3.0, 1.5, 1.2, 1800.0, 40.0);
    C(Tr > 40.0, "temp above ambient");
}

int main(void)
{
    printf("Motor Selection Module Test Suite\n");
    printf("================================\n");
    test_motion();
    test_inertia();
    test_force_torque();
    test_thermal();
    test_catalog();
    test_speed_torque();
    test_sizing();
    test_analysis();
    printf("\n================================\n");
    printf("Results: %d passed, %d failed\n", tests_ok, tests_bad);
    return tests_bad > 0 ? 1 : 0;
}
