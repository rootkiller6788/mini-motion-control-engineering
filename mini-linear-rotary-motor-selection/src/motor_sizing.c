/**
 * @file    motor_sizing.c
 * @brief   Motor Sizing Algorithm Implementation -- L2/L5
 *
 * Implements RMS torque/force computation, inertia matching,
 * speed-torque curve evaluation, motor ranking with weighted scoring,
 * and safety factor computation for rotary and linear motors.
 *
 * Knowledge Points:
 *   1. Default sizing configuration initialization
 *   2. RMS torque from multi-segment duty cycle (IEC 60034-1)
 *   3. RMS force from multi-segment duty cycle (linear motors)
 *   4. RMS current from torque (I_rms = T_rms / Kt)
 *   5. RMS current from force (I_rms = F_rms / Kf)
 *   6. Peak torque verification with overload factor
 *   7. Speed-torque curve verification (constant torque + field weakening)
 *   8. Torque available at speed (constant power region model)
 *   9. Full rotary motor evaluation (inertia, torque, thermal, safety)
 *   10. Full linear motor evaluation
 *   11. Weighted-scoring motor ranking
 *   12. Overall safety factor computation
 *
 * References:
 *   "Electric Motors and Drives" -- Hughes & Drury (2013), Ch. 3 & 7
 *   IEC 60034-1: Rating and Performance
 *   Yaskawa Sigma-7 Sizing Guide
 */
#include "motor_sizing.h"
#include "thermal_model.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>


void sizing_config_init_default(motor_selection_config_t *config)
{
    assert(config != NULL);
    memset(config, 0, sizeof(*config));
    config->min_inertia_ratio = 0.0;
    config->max_inertia_ratio = INERTIA_RATIO_SERVO_STANDARD;
    config->min_thermal_margin_pct = 15.0;
    config->min_speed_torque_margin_pct = 10.0;
    config->derating_for_altitude = 1.0;
    config->derating_for_ambient_temp = 1.0;
    config->enforce_nema_mounting = false;
    config->prefer_low_cost = false;
    config->prefer_low_inertia = true;
    config->allow_overload = true;
    config->overload_factor = 1.15;
}

double sizing_rms_torque(const duty_cycle_profile_t *duty, double overload_factor)
{
    assert(duty != NULL);
    assert(overload_factor >= 1.0);
    double T_cycle = duty->total_cycle_time_sec;
    if (T_cycle <= 0.0) return 0.0;
    double sum_T2_dt = 0.0;
    for (uint8_t i = 0; i < duty->num_segments; i++) {
        double dt = duty->segment_time_sec[i];
        double T = duty->segment_torque_Nm[i];
        double T_effective = T;
        if (fabs(duty->segment_acceleration_mps2[i]) > 1e-6)
            T_effective *= overload_factor;
        sum_T2_dt += T_effective * T_effective * dt;
    }
    return sqrt(sum_T2_dt / T_cycle);
}

double sizing_rms_force(const duty_cycle_profile_t *duty)
{
    assert(duty != NULL);
    double T_cycle = duty->total_cycle_time_sec;
    if (T_cycle <= 0.0) return 0.0;
    double sum_F2_dt = 0.0;
    for (uint8_t i = 0; i < duty->num_segments; i++) {
        double dt = duty->segment_time_sec[i];
        double F = duty->segment_force_N[i];
        sum_F2_dt += F * F * dt;
    }
    return sqrt(sum_F2_dt / T_cycle);
}

double sizing_rms_current_from_torque(double rms_torque_Nm, double torque_constant)
{
    assert(torque_constant > 0.0);
    return rms_torque_Nm / torque_constant;
}

double sizing_rms_current_from_force(double rms_force_N, double force_constant)
{
    assert(force_constant > 0.0);
    return rms_force_N / force_constant;
}

bool sizing_verify_peak_torque(double motor_peak_torque_Nm,
                                double required_peak_torque_Nm,
                                double overload_factor)
{
    assert(motor_peak_torque_Nm >= 0.0);
    assert(overload_factor >= 1.0);
    double effective = required_peak_torque_Nm / overload_factor;
    return (motor_peak_torque_Nm >= effective);
}

bool sizing_verify_speed_torque(double motor_rated_speed_rpm,
                                 double motor_rated_torque_Nm,
                                 double motor_max_speed_rpm,
                                 double required_speed_rpm,
                                 double required_torque_at_speed)
{
    assert(motor_rated_speed_rpm > 0.0);
    assert(motor_rated_torque_Nm > 0.0);
    assert(motor_max_speed_rpm >= motor_rated_speed_rpm);
    if (required_speed_rpm > motor_max_speed_rpm) return false;
    double T_avail = sizing_torque_available_at_speed(
        motor_rated_torque_Nm, motor_rated_speed_rpm,
        motor_max_speed_rpm, required_speed_rpm);
    return (T_avail >= required_torque_at_speed);
}

double sizing_torque_available_at_speed(double rated_torque_Nm,
                                         double rated_speed_rpm,
                                         double max_speed_rpm,
                                         double operating_speed_rpm)
{
    assert(rated_speed_rpm > 0.0);
    assert(rated_torque_Nm >= 0.0);
    if (operating_speed_rpm <= 0.0) return rated_torque_Nm;
    if (operating_speed_rpm <= rated_speed_rpm) return rated_torque_Nm;
    if (operating_speed_rpm <= max_speed_rpm)
        return rated_torque_Nm * rated_speed_rpm / operating_speed_rpm;
    return 0.0;
}
void sizing_evaluate_rotary_motor(const rotary_motor_catalog_entry_t *motor,
                                   const load_parameters_t *load,
                                   duty_cycle_profile_t *duty,
                                   const motor_selection_config_t *config,
                                   motor_sizing_result_t *result)
{
    assert(motor != NULL); assert(load != NULL);
    assert(duty != NULL); assert(config != NULL); assert(result != NULL);
    memset(result, 0, sizeof(*result));
    result->motor_selection_pass = true;
    const rotary_mechanical_params_t *mech = &motor->mechanical;
    const motor_electrical_params_t *elec = &motor->electrical;
    double reflected_inertia = 0.0;
    double mech_lead = 0.0;

    if (load->is_rotary) {
        reflected_inertia = sizing_reflect_inertia(
            load->load_inertia_kgcm2, load->gearbox_ratio, load->gearbox_inertia_kgcm2);
        mech_lead = 360.0;
    } else {
        if (load->ballscrew_lead_mm > 0) {
            double total_mass = load->payload_mass_kg + load->mechanism_mass_kg;
            reflected_inertia = sizing_ballscrew_reflected_inertia(
                total_mass, load->ballscrew_lead_mm,
                load->ballscrew_diameter_mm, load->ballscrew_length_mm);
            mech_lead = load->ballscrew_lead_mm;
            if (load->gearbox_ratio > 1.0)
                reflected_inertia = sizing_reflect_inertia(
                    reflected_inertia, load->gearbox_ratio, load->gearbox_inertia_kgcm2);
        } else if (load->belt_pulley_radius_mm > 0) {
            double total_mass = load->payload_mass_kg + load->mechanism_mass_kg;
            reflected_inertia = sizing_belt_drive_reflected_inertia(
                total_mass, load->belt_pulley_radius_mm, 0.0);
            mech_lead = load->belt_pulley_radius_mm * 2.0 * M_PI;
        }
    }
    reflected_inertia += load->coupling_inertia_kgcm2;
    result->reflected_load_inertia_kgcm2 = reflected_inertia;
    result->total_system_inertia_kgcm2 = sizing_total_system_inertia(
        mech->rotor_inertia_kgcm2, reflected_inertia, load->coupling_inertia_kgcm2);
    result->inertia_ratio = reflected_inertia / mech->rotor_inertia_kgcm2;
    result->inertia_match_ok = sizing_check_inertia_ratio(
        reflected_inertia, mech->rotor_inertia_kgcm2, config->max_inertia_ratio);

    if (!result->inertia_match_ok) {
        result->motor_selection_pass = false;
        snprintf(result->failure_reason, sizeof(result->failure_reason),
                 "Inertia ratio %.1f:1 exceeds max %.1f:1",
                 result->inertia_ratio, config->max_inertia_ratio);
    }

    if (mech_lead <= 0) mech_lead = 360.0;
    double oper_speed_rpm = sizing_linear_velocity_to_rpm(
        load->max_velocity_mps, mech_lead, load->gearbox_ratio);
    result->operating_speed_rpm = oper_speed_rpm;

    double angular_accel = 0.0;
    if (load->is_rotary) {
        angular_accel = load->max_acceleration_mps2;
    } else {
        if (load->ballscrew_lead_mm > 0)
            angular_accel = load->max_acceleration_mps2 * 2.0 * M_PI
                            / (load->ballscrew_lead_mm / 1000.0);
        else if (load->belt_pulley_radius_mm > 0)
            angular_accel = load->max_acceleration_mps2
                            / (load->belt_pulley_radius_mm / 1000.0);
        else
            angular_accel = load->max_acceleration_mps2;
    }
    angular_accel *= load->gearbox_ratio;


    double external_torque = 0.0;
    if (load->external_force_N > 0 && mech_lead > 0) {
        double eff = load->ballscrew_efficiency > 0 ? load->ballscrew_efficiency : 1.0;
        external_torque = sizing_force_to_torque(load->external_force_N, mech_lead, eff);
    }
    double eff = load->ballscrew_efficiency > 0 ? load->ballscrew_efficiency : 1.0;
    double gear_eff = load->gearbox_efficiency > 0 ? load->gearbox_efficiency : 1.0;
    double max_torque_segment = 0.0;

    for (uint8_t i = 0; i < duty->num_segments; i++) {
        double a_linear = duty->segment_acceleration_mps2[i];
        double v_linear = duty->segment_velocity_mps[i];
        double a_angular = 0.0;
        if (load->ballscrew_lead_mm > 0)
            a_angular = a_linear * 2.0 * M_PI / (load->ballscrew_lead_mm / 1000.0)
                        * load->gearbox_ratio;
        else
            a_angular = a_linear * load->gearbox_ratio;
        double speed_rpm = 0.0;
        if (mech_lead > 0)
            speed_rpm = sizing_linear_velocity_to_rpm(v_linear, mech_lead, load->gearbox_ratio);
        double T_seg = sizing_torque_required(
            result->total_system_inertia_kgcm2, a_angular,
            mech->static_friction_torque_Nm, mech->viscous_damping_Nm_per_rpm,
            speed_rpm, external_torque);
        T_seg /= (eff * gear_eff);
        duty->segment_torque_Nm[i] = T_seg;
        if (T_seg > max_torque_segment) max_torque_segment = T_seg;
    }

    result->peak_torque_Nm = max_torque_segment;
    result->rms_torque_Nm = sizing_rms_torque(duty, config->overload_factor);
    result->rms_current_Arms = result->rms_torque_Nm / elec->torque_constant_Nm_per_A;
    result->peak_current_Arms = result->peak_torque_Nm / elec->torque_constant_Nm_per_A;

    if (!sizing_verify_peak_torque(mech->peak_torque_Nm, result->peak_torque_Nm,
                                    config->overload_factor)) {
        result->motor_selection_pass = false;
        if (result->failure_reason[0] == 0)
            snprintf(result->failure_reason, sizeof(result->failure_reason),
                     "Peak torque %.2f Nm exceeds motor peak %.2f Nm",
                     result->peak_torque_Nm, mech->peak_torque_Nm);
    }

    double T_at_speed = sizing_torque_available_at_speed(
        mech->rated_torque_Nm, mech->rated_speed_rpm, mech->max_speed_rpm, oper_speed_rpm);
    result->speed_torque_ok = (T_at_speed >= result->rms_torque_Nm);
    if (T_at_speed > 0)
        result->speed_torque_margin_pct = (T_at_speed - result->rms_torque_Nm)
                                          / T_at_speed * 100.0;
    if (!result->speed_torque_ok && result->motor_selection_pass) {
        result->motor_selection_pass = false;
        snprintf(result->failure_reason, sizeof(result->failure_reason),
                 "RMS torque %.2f Nm exceeds available %.2f Nm at %.0f rpm",
                 result->rms_torque_Nm, T_at_speed, oper_speed_rpm);
    }

    double copper_loss = thermal_copper_loss(result->rms_current_Arms,
                                              elec->winding_resistance_ohm);
    result->estimated_temp_rise_c = thermal_steady_state_rise(
        copper_loss, mech->thermal_resistance_Rth);
    double max_rise = mech->max_winding_temp_c - load->ambient_temp_c;
    if (max_rise > 0)
        result->thermal_margin_pct = (1.0 - result->estimated_temp_rise_c / max_rise) * 100.0;
    result->thermal_ok = (result->estimated_temp_rise_c <= max_rise);
    if (!result->thermal_ok && result->motor_selection_pass) {
        result->motor_selection_pass = false;
        snprintf(result->failure_reason, sizeof(result->failure_reason),
                 "Temp rise %.1f K exceeds max %.1f K", result->estimated_temp_rise_c, max_rise);
    }
    result->safety_factor = sizing_overall_safety_factor(result);
}

void sizing_evaluate_linear_motor(const linear_motor_catalog_entry_t *motor,
                                   const load_parameters_t *load,
                                   duty_cycle_profile_t *duty,
                                   const motor_selection_config_t *config,
                                   motor_sizing_result_t *result)
{
    assert(motor != NULL); assert(load != NULL);
    assert(duty != NULL); assert(config != NULL); assert(result != NULL);
    memset(result, 0, sizeof(*result));
    result->motor_selection_pass = true;
    const linear_mechanical_params_t *mech = &motor->mechanical;
    const motor_electrical_params_t *elec = &motor->electrical;
    double total_mass = load->payload_mass_kg + load->mechanism_mass_kg
                        + mech->forcer_mass_kg;
    double max_force_segment = 0.0;
    double sum_F2_dt = 0.0;
    for (uint8_t i = 0; i < duty->num_segments; i++) {
        double a = duty->segment_acceleration_mps2[i];
        double v = duty->segment_velocity_mps[i];
        double F_seg = sizing_force_required(
            total_mass, a, load->friction_coefficient,
            load->gravity_angle_deg, load->external_force_N);
        F_seg += load->viscous_friction_N_per_mps * v;
        F_seg += mech->cogging_force_N;
        duty->segment_force_N[i] = F_seg;
        double dt = duty->segment_time_sec[i];
        sum_F2_dt += F_seg * F_seg * dt;
        if (F_seg > max_force_segment) max_force_segment = F_seg;
    }
    result->peak_force_N = max_force_segment;
    if (duty->total_cycle_time_sec > 0)
        result->rms_force_N = sqrt(sum_F2_dt / duty->total_cycle_time_sec);
    result->rms_current_Arms = result->rms_force_N / mech->force_constant_N_per_Arms;
    result->peak_current_Arms = result->peak_force_N / mech->force_constant_N_per_Arms;
    result->inertia_ratio = total_mass / mech->forcer_mass_kg;
    if (!sizing_verify_peak_torque(mech->peak_force_N, result->peak_force_N,
                                    config->overload_factor)) {
        result->motor_selection_pass = false;
        snprintf(result->failure_reason, sizeof(result->failure_reason),
                 "Peak force %.1f N exceeds motor peak %.1f N",
                 result->peak_force_N, mech->peak_force_N);
    }
    double copper_loss = thermal_copper_loss(result->rms_current_Arms,
                                              elec->winding_resistance_ohm);
    result->estimated_temp_rise_c = thermal_steady_state_rise(
        copper_loss, mech->thermal_resistance_Rth);
    double max_rise = mech->max_winding_temp_c - load->ambient_temp_c;
    result->thermal_ok = (result->estimated_temp_rise_c <= max_rise);
    if (!result->thermal_ok && result->motor_selection_pass) {
        result->motor_selection_pass = false;
        snprintf(result->failure_reason, sizeof(result->failure_reason),
                 "Temp rise %.1f K exceeds max %.1f K",
                 result->estimated_temp_rise_c, max_rise);
    }
    if (max_rise > 0)
        result->thermal_margin_pct = (1.0 - result->estimated_temp_rise_c / max_rise) * 100.0;
    result->safety_factor = sizing_overall_safety_factor(result);
}

int sizing_rank_motors(const motor_sizing_result_t *results, int num_motors,
                        const motor_selection_config_t *config)
{
    assert(results != NULL);
    assert(num_motors > 0);
    int best_idx = -1;
    double best_score = -1e300;
    for (int i = 0; i < num_motors; i++) {
        if (!results[i].motor_selection_pass) continue;
        double score = 0.0;
        score += results[i].thermal_margin_pct * 0.4;
        score += results[i].speed_torque_margin_pct * 0.3;
        double inertia_inv = (results[i].inertia_ratio > 0)
                             ? (1.0 / results[i].inertia_ratio) : 1.0;
        score += inertia_inv * 10.0 * 0.2;
        if (config->prefer_low_inertia) score += inertia_inv * 5.0;
        if (score > best_score) { best_score = score; best_idx = i; }
    }
    return best_idx;
}

double sizing_overall_safety_factor(const motor_sizing_result_t *result)
{
    assert(result != NULL);
    double sf = 1e300;
    if (result->inertia_ratio > 0) {
        double inertia_sf = (result->inertia_match_ok) ? 1.0
                            : (0.5 / result->inertia_ratio * INERTIA_RATIO_SERVO_STANDARD);
        if (inertia_sf < sf) sf = inertia_sf;
    }
    double thermal_sf = (100.0 - result->thermal_margin_pct) > 0
                        ? 100.0 / (100.0 - result->thermal_margin_pct + 1e-9) : 100.0;
    if (thermal_sf < sf) sf = thermal_sf;
    double st_sf = (100.0 - result->speed_torque_margin_pct) > 0
                   ? 100.0 / (100.0 - result->speed_torque_margin_pct + 1e-9) : 100.0;
    if (st_sf < sf) sf = st_sf;
    return sf;
}

void sizing_print_report(const motor_sizing_result_t *result)
{
    assert(result != NULL);
    printf("=== Motor Sizing Report ===\\n");
    printf("Pass/Fail:         %s\\n", result->motor_selection_pass ? "PASS" : "FAIL");
    if (!result->motor_selection_pass)
        printf("Failure Reason:    %s\\n", result->failure_reason);
    printf("RMS Torque:        %.3f Nm\\n", result->rms_torque_Nm);
    printf("Peak Torque:       %.3f Nm\\n", result->peak_torque_Nm);
    printf("RMS Current:       %.2f Arms\\n", result->rms_current_Arms);
    printf("Peak Current:      %.2f Arms\\n", result->peak_current_Arms);
    printf("Inertia Ratio:     %.2f:1  %s\\n", result->inertia_ratio,
           result->inertia_match_ok ? "OK" : "FAIL");
    printf("Speed-Torque:      %s (margin %.1f%%)\\n",
           result->speed_torque_ok ? "OK" : "FAIL", result->speed_torque_margin_pct);
    printf("Temp Rise:         %.1f K\\n", result->estimated_temp_rise_c);
    printf("Thermal Margin:    %.1f%%  %s\\n", result->thermal_margin_pct,
           result->thermal_ok ? "OK" : "FAIL");
    printf("Safety Factor:     %.2f\\n", result->safety_factor);
    printf("=============================\\n");
}
