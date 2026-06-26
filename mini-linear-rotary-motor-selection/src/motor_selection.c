/**
 * @file    motor_selection.c
 * @brief   Motor Selection High-Level Workflow -- L2/L5/L6
 */
#include "motor_selection.h"
#include "motor_types.h"
#include "motor_sizing.h"
#include "motion_profile.h"
#include "thermal_model.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>

void motor_selection_init_load_defaults(load_parameters_t *load)
{
    assert(load != NULL);
    memset(load, 0, sizeof(*load));
    load->move_distance_mm = 100.0;
    load->max_velocity_mps = 0.5;
    load->max_acceleration_mps2 = 5.0;
    load->efficiency = 0.9;
    load->ballscrew_efficiency = 0.9;
    load->gearbox_ratio = 1.0;
    load->gearbox_efficiency = 0.95;
    load->ambient_temp_c = 40.0;
    load->altitude_m = 0.0;
}

void motor_selection_build_duty_cycle(const load_parameters_t *load,
                                       duty_cycle_profile_t *duty)
{
    assert(load != NULL); assert(duty != NULL);
    motion_profile_params_t params;
    memset(&params, 0, sizeof(params));
    params.type = PROFILE_TYPE_TRAPEZOIDAL;
    params.total_distance_mm = load->move_distance_mm;
    params.vmax_mps = load->max_velocity_mps;
    params.amax_mps2 = load->max_acceleration_mps2;
    trapezoidal_profile_t profile;
    motion_profile_compute_trapezoidal(&params, &profile);
    const trapezoidal_profile_t profiles[] = { profile };
    motion_build_duty_cycle(profiles, 1, load->dwell_time_sec, duty);
}

void motor_selection_run_rotary(const rotary_motor_catalog_t *catalog,
                                 const load_parameters_t *load,
                                 const motor_selection_config_t *config,
                                 motor_selection_recommendation_t *rec)
{
    assert(catalog != NULL); assert(load != NULL);
    assert(config != NULL); assert(rec != NULL);
    memset(rec, 0, sizeof(*rec));
    rec->recommended_index = -1;
    rec->is_valid = false;
    rec->num_tested_candidates = catalog->count;
    if (catalog->count <= 0) {
        snprintf(rec->recommendation_note, sizeof(rec->recommendation_note),
                 "No motors in catalog");
        return;
    }
    duty_cycle_profile_t duty;
    motor_selection_build_duty_cycle(load, &duty);
    motor_sizing_result_t *results = (motor_sizing_result_t*)
        calloc(catalog->count, sizeof(motor_sizing_result_t));
    if (!results) return;
    for (int i = 0; i < catalog->count; i++) {
        sizing_evaluate_rotary_motor(&catalog->entries[i], load, &duty, config, &results[i]);
        if (results[i].motor_selection_pass) rec->num_passing_candidates++;
    }
    int best = sizing_rank_motors(results, catalog->count, config);
    if (best >= 0) {
        rec->recommended_index = best;
        rec->is_valid = true;
        rec->sizing = results[best];
        rec->score = (double)best;
        strncpy(rec->manufacturer, catalog->entries[best].manufacturer,
                sizeof(rec->manufacturer)-1);
        strncpy(rec->model_number, catalog->entries[best].model_number,
                sizeof(rec->model_number)-1);
        rec->cost_normalized = catalog->entries[best].cost_factor;
        snprintf(rec->recommendation_note, sizeof(rec->recommendation_note),
                 "%d of %d motors passed all checks",
                 rec->num_passing_candidates, rec->num_tested_candidates);
    }
    free(results);
}

void motor_selection_run_linear(const linear_motor_catalog_t *catalog,
                                 const load_parameters_t *load,
                                 const motor_selection_config_t *config,
                                 motor_selection_recommendation_t *rec)
{
    assert(catalog != NULL); assert(load != NULL);
    assert(config != NULL); assert(rec != NULL);
    memset(rec, 0, sizeof(*rec));
    rec->recommended_index = -1;
    rec->is_valid = false;
    rec->num_tested_candidates = catalog->count;
    if (catalog->count <= 0) {
        snprintf(rec->recommendation_note, sizeof(rec->recommendation_note),
                 "No linear motors in catalog");
        return;
    }
    duty_cycle_profile_t duty;
    motor_selection_build_duty_cycle(load, &duty);
    motor_sizing_result_t *results = (motor_sizing_result_t*)
        calloc(catalog->count, sizeof(motor_sizing_result_t));
    if (!results) return;
    for (int i = 0; i < catalog->count; i++) {
        sizing_evaluate_linear_motor(&catalog->entries[i], load, &duty, config, &results[i]);
        if (results[i].motor_selection_pass) rec->num_passing_candidates++;
    }
    int best = sizing_rank_motors(results, catalog->count, config);
    if (best >= 0) {
        rec->recommended_index = best;
        rec->is_valid = true;
        rec->sizing = results[best];
        rec->score = (double)best;
        strncpy(rec->manufacturer, catalog->entries[best].manufacturer,
                sizeof(rec->manufacturer)-1);
        strncpy(rec->model_number, catalog->entries[best].model_number,
                sizeof(rec->model_number)-1);
        rec->cost_normalized = catalog->entries[best].cost_factor;
    }
    free(results);
}
void motor_selection_print_report(const motor_selection_recommendation_t *rec,
                                   const load_parameters_t *load)
{
    assert(rec != NULL); assert(load != NULL);
    printf("========================================\\n");
    printf("     MOTOR SELECTION REPORT\\n");
    printf("========================================\\n");
    printf("Application Requirements:\\n");
    printf("  Move Distance:     %.1f mm\\n", load->move_distance_mm);
    printf("  Max Velocity:      %.3f m/s\\n", load->max_velocity_mps);
    printf("  Max Acceleration:  %.2f m/s^2\\n", load->max_acceleration_mps2);
    printf("  Payload Mass:      %.2f kg\\n", load->payload_mass_kg);
    printf("  Mechanism:         %s\\n", load->is_rotary ? "Rotary" : "Linear");
    if (load->ballscrew_lead_mm > 0)
        printf("  Ballscrew Lead:    %.1f mm\\n", load->ballscrew_lead_mm);
    printf("  Ambient Temp:      %.1f C\\n", load->ambient_temp_c);
    printf("\\n");
    if (rec->is_valid) {
        printf("Recommended Motor: %s %s\\n", rec->manufacturer, rec->model_number);
        printf("  Cost Factor:      %.1f\\n", rec->cost_normalized);
        printf("  Passing:          %d / %d candidates\\n",
               rec->num_passing_candidates, rec->num_tested_candidates);
        sizing_print_report(&rec->sizing);
    } else {
        printf("NO SUITABLE MOTOR FOUND\\n");
        printf("%s\\n", rec->recommendation_note);
    }
    printf("========================================\\n");
}

double motor_selection_ballscrew_critical_speed(double screw_diameter_mm,
                                                  double screw_length_mm,
                                                  double end_fixity_factor)
{
    assert(screw_diameter_mm > 0.0);
    assert(screw_length_mm > 0.0);
    assert(end_fixity_factor > 0.0);
    double d_mm = screw_diameter_mm;
    double L_mm = screw_length_mm;
    return end_fixity_factor * d_mm * 1.0e7 / (L_mm * L_mm);
}

double motor_selection_ballscrew_buckling_load(double screw_diameter_mm,
                                                 double screw_length_mm,
                                                 double end_fixity_factor)
{
    assert(screw_diameter_mm > 0.0);
    assert(screw_length_mm > 0.0);
    double E = 207000.0;
    double I = M_PI * pow(screw_diameter_mm, 4.0) / 64.0;
    return end_fixity_factor * M_PI * M_PI * E * I / (screw_length_mm * screw_length_mm);
}

double motor_selection_gearbox_life(double rated_torque_Nm,
                                     double applied_torque_Nm,
                                     double rated_life_rev)
{
    assert(rated_torque_Nm > 0.0);
    assert(applied_torque_Nm > 0.0);
    double ratio = rated_torque_Nm / applied_torque_Nm;
    return rated_life_rev * pow(ratio, 10.0/3.0);
}
