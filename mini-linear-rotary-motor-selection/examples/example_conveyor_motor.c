#include "motor_selection.h"
#include <stdio.h>
int main(void) {
    printf("=== Conveyor Belt Motor Selection ===\\n");
    load_parameters_t load;
    motor_selection_init_load_defaults(&load);
    load.payload_mass_kg = 20.0;
    load.mechanism_mass_kg = 5.0;
    load.move_distance_mm = 1000.0;
    load.max_velocity_mps = 0.5;
    load.max_acceleration_mps2 = 5.0;
    load.dwell_time_sec = 0.5;
    load.friction_coefficient = 0.15;
    load.belt_pulley_radius_mm = 40.0;
    load.is_rotary = true;
    load.gearbox_ratio = 5.0;
    load.gearbox_inertia_kgcm2 = 0.5;
    load.gearbox_efficiency = 0.92;
    load.ambient_temp_c = 35.0;
    printf("App: %.0f kg, %.0f mm, %.2f m/s\\n",
           load.payload_mass_kg, load.move_distance_mm, load.max_velocity_mps);
    duty_cycle_profile_t duty;
    motor_selection_build_duty_cycle(&load, &duty);
    printf("Duty cycle: %.2f s, %u segments\\n",
           duty.total_cycle_time_sec, duty.num_segments);
    rotary_motor_catalog_t catalog;
    motor_catalog_populate_default_rotary(&catalog);
    printf("Catalog: %d motors\\n", catalog.count);
    motor_selection_config_t config;
    sizing_config_init_default(&config);
    config.max_inertia_ratio = 10.0;
    motor_selection_recommendation_t rec;
    motor_selection_run_rotary(&catalog, &load, &config, &rec);
    motor_selection_print_report(&rec, &load);
    if (rec.is_valid)
        printf("\\nRecommended: %s %s\\n", rec.manufacturer, rec.model_number);
    else
        printf("\\nNo motor passed all checks.\\n");
    return rec.is_valid ? 0 : 1;
}
