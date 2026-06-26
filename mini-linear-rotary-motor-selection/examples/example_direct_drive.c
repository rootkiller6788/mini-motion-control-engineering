#include "motor_selection.h"
#include <stdio.h>
int main(void) {
    printf("=== Direct-Drive Rotary Table Motor Selection ===\\n");
    load_parameters_t load;
    motor_selection_init_load_defaults(&load);
    load.payload_mass_kg = 30.0;
    load.load_inertia_kgcm2 = 2500.0;
    load.move_distance_mm = 180.0;
    load.max_velocity_mps = 3.0;
    load.max_acceleration_mps2 = 15.0;
    load.dwell_time_sec = 1.0;
    load.is_rotary = true;
    load.gearbox_ratio = 1.0;
    load.ambient_temp_c = 30.0;
    printf("App: J=%.0f kg-cm^2, %.0f deg move\\n",
           load.load_inertia_kgcm2, load.move_distance_mm);
    duty_cycle_profile_t duty;
    motor_selection_build_duty_cycle(&load, &duty);
    printf("Duty cycle: %.3f s\\n", duty.total_cycle_time_sec);
    rotary_motor_catalog_t catalog;
    motor_catalog_populate_default_rotary(&catalog);
    motor_selection_config_t config;
    sizing_config_init_default(&config);
    config.max_inertia_ratio = INERTIA_RATIO_DIRECT_DRIVE;
    config.prefer_low_inertia = false;
    motor_selection_recommendation_t rec;
    motor_selection_run_rotary(&catalog, &load, &config, &rec);
    motor_selection_print_report(&rec, &load);
    if (rec.is_valid)
        printf("\\nRecommended: %s %s\\n", rec.manufacturer, rec.model_number);
    else
        printf("\\nNo motor found for direct-drive.\\n");
    return rec.is_valid ? 0 : 1;
}
