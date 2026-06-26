#include "motor_selection.h"
#include <stdio.h>
int main(void) {
    printf("=== Ball Screw Linear Stage Motor Selection ===\\n");
    load_parameters_t load;
    motor_selection_init_load_defaults(&load);
    load.payload_mass_kg = 15.0;
    load.mechanism_mass_kg = 8.0;
    load.move_distance_mm = 300.0;
    load.max_velocity_mps = 0.8;
    load.max_acceleration_mps2 = 10.0;
    load.dwell_time_sec = 0.2;
    load.friction_coefficient = 0.05;
    load.ballscrew_lead_mm = 10.0;
    load.ballscrew_diameter_mm = 25.0;
    load.ballscrew_length_mm = 600.0;
    load.ballscrew_efficiency = 0.92;
    load.is_rotary = false;
    load.gearbox_ratio = 1.0;
    load.ambient_temp_c = 40.0;
    printf("App: %.0f kg, %.0f mm, lead %.0f mm\\n",
           load.payload_mass_kg, load.move_distance_mm, load.ballscrew_lead_mm);
    double cs = motor_selection_ballscrew_critical_speed(
        load.ballscrew_diameter_mm, load.ballscrew_length_mm, 2.7);
    printf("Ballscrew critical speed: %.0f rpm\\n", cs);
    double Fb = motor_selection_ballscrew_buckling_load(
        load.ballscrew_diameter_mm, load.ballscrew_length_mm, 2.0);
    printf("Buckling load limit: %.0f N\\n", Fb);
    duty_cycle_profile_t duty;
    motor_selection_build_duty_cycle(&load, &duty);
    rotary_motor_catalog_t catalog;
    motor_catalog_populate_default_rotary(&catalog);
    motor_selection_config_t config;
    sizing_config_init_default(&config);
    config.max_inertia_ratio = 5.0;
    motor_selection_recommendation_t rec;
    motor_selection_run_rotary(&catalog, &load, &config, &rec);
    motor_selection_print_report(&rec, &load);
    if (rec.is_valid)
        printf("\\nRecommended: %s %s\\n", rec.manufacturer, rec.model_number);
    else
        printf("\\nNo suitable motor found.\\n");
    return rec.is_valid ? 0 : 1;
}
