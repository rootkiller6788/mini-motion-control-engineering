/**
 * @file    motor_catalog.c
 * @brief   Motor Catalog Management and Reference Data -- L1/L2/L7
 */

#include "motor_selection.h"
#include "motor_types.h"
#include <string.h>
#include <stdio.h>
#include <assert.h>

void motor_catalog_init_rotary(rotary_motor_catalog_t *catalog, const char *name)
{
    assert(catalog != NULL);
    memset(catalog, 0, sizeof(*catalog));
    strncpy(catalog->catalog_name, name, sizeof(catalog->catalog_name) - 1);
    catalog->count = 0;
    catalog->catalog_year = 2024;
}

void motor_catalog_init_linear(linear_motor_catalog_t *catalog, const char *name)
{
    assert(catalog != NULL);
    memset(catalog, 0, sizeof(*catalog));
    strncpy(catalog->catalog_name, name, sizeof(catalog->catalog_name) - 1);
    catalog->count = 0;
    catalog->catalog_year = 2024;
}

int motor_catalog_add_rotary(rotary_motor_catalog_t *catalog,
                              const rotary_motor_catalog_entry_t *entry)
{
    assert(catalog != NULL); assert(entry != NULL);
    if (catalog->count >= MAX_CATALOG_ROTARY_MOTORS) return -1;
    catalog->entries[catalog->count] = *entry;
    return catalog->count++;
}

int motor_catalog_add_linear(linear_motor_catalog_t *catalog,
                              const linear_motor_catalog_entry_t *entry)
{
    assert(catalog != NULL); assert(entry != NULL);
    if (catalog->count >= MAX_CATALOG_LINEAR_MOTORS) return -1;
    catalog->entries[catalog->count] = *entry;
    return catalog->count++;
}

int motor_catalog_search_manufacturer(const rotary_motor_catalog_t *catalog,
                                       const char *manufacturer,
                                       int *indices, int max_results)
{
    assert(catalog != NULL); assert(manufacturer != NULL);
    int found = 0;
    for (int i = 0; i < catalog->count && found < max_results; i++) {
        if (strstr(catalog->entries[i].manufacturer, manufacturer))
            indices[found++] = i;
    }
    return found;
}

int motor_catalog_filter_by_type(const rotary_motor_catalog_t *catalog,
                                  rotary_motor_type_t type,
                                  int *indices, int max_results)
{
    assert(catalog != NULL);
    int found = 0;
    for (int i = 0; i < catalog->count && found < max_results; i++) {
        if (catalog->entries[i].motor_type == type) indices[found++] = i;
    }
    return found;
}

int motor_catalog_filter_by_torque(const rotary_motor_catalog_t *catalog,
                                    double min_torque, double max_torque,
                                    int *indices, int max_results)
{
    assert(catalog != NULL);
    int found = 0;
    for (int i = 0; i < catalog->count && found < max_results; i++) {
        double T = catalog->entries[i].mechanical.rated_torque_Nm;
        if (T >= min_torque && T <= max_torque) indices[found++] = i;
    }
    return found;
}

const rotary_motor_catalog_entry_t *motor_catalog_get_rotary(
    const rotary_motor_catalog_t *catalog, int index)
{
    assert(catalog != NULL);
    if (index < 0 || index >= catalog->count) return NULL;
    return &catalog->entries[index];
}

const linear_motor_catalog_entry_t *motor_catalog_get_linear(
    const linear_motor_catalog_t *catalog, int index)
{
    assert(catalog != NULL);
    if (index < 0 || index >= catalog->count) return NULL;
    return &catalog->entries[index];
}

void motor_catalog_print_summary(const rotary_motor_catalog_t *catalog)
{
    assert(catalog != NULL);
    printf("Catalog: %s, version %s, %d motors\\n",
           catalog->catalog_name, catalog->catalog_version, catalog->count);
    for (int i = 0; i < catalog->count; i++) {
        printf("  [%d] %s %s  Trated=%.2f Nm  Nrated=%.0f rpm\\n",
               i, catalog->entries[i].manufacturer, catalog->entries[i].model_number,
               catalog->entries[i].mechanical.rated_torque_Nm,
               catalog->entries[i].mechanical.rated_speed_rpm);
    }
}
void motor_catalog_populate_default_rotary(rotary_motor_catalog_t *catalog)
{
    assert(catalog != NULL);
    motor_catalog_init_rotary(catalog, "Standard Servo Motor Catalog");
    rotary_motor_catalog_entry_t m;
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Yaskawa", 31);
    strncpy(m.model_number, "SGM7J-01A", 31);
    strncpy(m.series, "Sigma-7", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 2.4;
    m.electrical.winding_inductance_mH = 5.8;
    m.electrical.torque_constant_Nm_per_A = 0.48;
    m.electrical.back_emf_constant_Vpk_per_krpm = 25.0;
    m.electrical.rated_current_Arms = 1.1;
    m.electrical.peak_current_Arms = 4.5;
    m.electrical.rated_voltage_Vrms = 200.0;
    m.electrical.max_bus_voltage_Vdc = 340.0;
    m.electrical.pole_pairs = 4;
    m.electrical.electrical_time_constant_ms = 2.4;
    m.mechanical.rotor_inertia_kgcm2 = 0.036;
    m.mechanical.max_speed_rpm = 6000;
    m.mechanical.rated_speed_rpm = 3000;
    m.mechanical.rated_torque_Nm = 0.318;
    m.mechanical.peak_torque_Nm = 1.11;
    m.mechanical.static_friction_torque_Nm = 0.005;
    m.mechanical.thermal_resistance_Rth = 1.5;
    m.mechanical.thermal_time_constant_sec = 1800;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 0.5;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 1.0;
    m.weight_kg = 0.5;
    m.year_introduced = 2018;
    motor_catalog_add_rotary(catalog, &m);
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Yaskawa", 31);
    strncpy(m.model_number, "SGM7J-04A", 31);
    strncpy(m.series, "Sigma-7", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 1.1;
    m.electrical.winding_inductance_mH = 4.2;
    m.electrical.torque_constant_Nm_per_A = 0.56;
    m.electrical.back_emf_constant_Vpk_per_krpm = 29.0;
    m.electrical.rated_current_Arms = 2.5;
    m.electrical.peak_current_Arms = 9.3;
    m.electrical.rated_voltage_Vrms = 200.0;
    m.electrical.max_bus_voltage_Vdc = 340.0;
    m.electrical.pole_pairs = 4;
    m.electrical.electrical_time_constant_ms = 3.8;
    m.mechanical.rotor_inertia_kgcm2 = 0.102;
    m.mechanical.max_speed_rpm = 6000;
    m.mechanical.rated_speed_rpm = 3000;
    m.mechanical.rated_torque_Nm = 1.27;
    m.mechanical.peak_torque_Nm = 4.46;
    m.mechanical.static_friction_torque_Nm = 0.01;
    m.mechanical.thermal_resistance_Rth = 1.2;
    m.mechanical.thermal_time_constant_sec = 2200;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 1.1;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 1.5;
    m.weight_kg = 1.1;
    m.year_introduced = 2018;
    motor_catalog_add_rotary(catalog, &m);
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Siemens", 31);
    strncpy(m.model_number, "1FK7022-5AK71", 31);
    strncpy(m.series, "SIMOTICS", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 0.76;
    m.electrical.winding_inductance_mH = 2.9;
    m.electrical.torque_constant_Nm_per_A = 0.65;
    m.electrical.back_emf_constant_Vpk_per_krpm = 34.0;
    m.electrical.rated_current_Arms = 4.2;
    m.electrical.peak_current_Arms = 16.0;
    m.electrical.rated_voltage_Vrms = 400.0;
    m.electrical.max_bus_voltage_Vdc = 600.0;
    m.electrical.pole_pairs = 3;
    m.electrical.electrical_time_constant_ms = 3.8;
    m.mechanical.rotor_inertia_kgcm2 = 0.33;
    m.mechanical.max_speed_rpm = 6000;
    m.mechanical.rated_speed_rpm = 3000;
    m.mechanical.rated_torque_Nm = 2.8;
    m.mechanical.peak_torque_Nm = 10.5;
    m.mechanical.static_friction_torque_Nm = 0.02;
    m.mechanical.thermal_resistance_Rth = 0.9;
    m.mechanical.thermal_time_constant_sec = 2500;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 2.5;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 2.2;
    m.weight_kg = 2.5;
    m.year_introduced = 2016;
    motor_catalog_add_rotary(catalog, &m);
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Kollmorgen", 31);
    strncpy(m.model_number, "AKM22C", 31);
    strncpy(m.series, "AKM", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 1.8;
    m.electrical.winding_inductance_mH = 5.2;
    m.electrical.torque_constant_Nm_per_A = 0.42;
    m.electrical.back_emf_constant_Vpk_per_krpm = 22.0;
    m.electrical.rated_current_Arms = 1.8;
    m.electrical.peak_current_Arms = 7.2;
    m.electrical.rated_voltage_Vrms = 230.0;
    m.electrical.max_bus_voltage_Vdc = 320.0;
    m.electrical.pole_pairs = 5;
    m.electrical.electrical_time_constant_ms = 2.9;
    m.mechanical.rotor_inertia_kgcm2 = 0.08;
    m.mechanical.max_speed_rpm = 8000;
    m.mechanical.rated_speed_rpm = 4500;
    m.mechanical.rated_torque_Nm = 0.74;
    m.mechanical.peak_torque_Nm = 2.95;
    m.mechanical.static_friction_torque_Nm = 0.008;
    m.mechanical.thermal_resistance_Rth = 1.4;
    m.mechanical.thermal_time_constant_sec = 2000;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 0.9;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 1.8;
    m.weight_kg = 0.9;
    m.year_introduced = 2015;
    motor_catalog_add_rotary(catalog, &m);
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Parker", 31);
    strncpy(m.model_number, "PM-FB20MBB", 31);
    strncpy(m.series, "PM", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 0.42;
    m.electrical.winding_inductance_mH = 1.8;
    m.electrical.torque_constant_Nm_per_A = 0.95;
    m.electrical.back_emf_constant_Vpk_per_krpm = 50.0;
    m.electrical.rated_current_Arms = 6.8;
    m.electrical.peak_current_Arms = 24.0;
    m.electrical.rated_voltage_Vrms = 400.0;
    m.electrical.max_bus_voltage_Vdc = 560.0;
    m.electrical.pole_pairs = 4;
    m.electrical.electrical_time_constant_ms = 4.3;
    m.mechanical.rotor_inertia_kgcm2 = 1.15;
    m.mechanical.max_speed_rpm = 5000;
    m.mechanical.rated_speed_rpm = 3000;
    m.mechanical.rated_torque_Nm = 6.5;
    m.mechanical.peak_torque_Nm = 23.0;
    m.mechanical.static_friction_torque_Nm = 0.05;
    m.mechanical.thermal_resistance_Rth = 0.65;
    m.mechanical.thermal_time_constant_sec = 3200;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 5.0;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 3.0;
    m.weight_kg = 5.0;
    m.year_introduced = 2019;
    motor_catalog_add_rotary(catalog, &m);
    /* High-inertia motor for conveyor apps */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Yaskawa", 31);
    strncpy(m.model_number, "SGM7G-20A", 31);
    strncpy(m.series, "Sigma-7 HiInertia", 31);
    m.motor_type = ROTARY_MOTOR_PMSM;
    m.electrical.winding_resistance_ohm = 0.15;
    m.electrical.winding_inductance_mH = 1.2;
    m.electrical.torque_constant_Nm_per_A = 1.25;
    m.electrical.back_emf_constant_Vpk_per_krpm = 65.0;
    m.electrical.rated_current_Arms = 10.5;
    m.electrical.peak_current_Arms = 35.0;
    m.electrical.rated_voltage_Vrms = 200.0;
    m.electrical.max_bus_voltage_Vdc = 340.0;
    m.electrical.pole_pairs = 5;
    m.electrical.electrical_time_constant_ms = 8.0;
    m.mechanical.rotor_inertia_kgcm2 = 5.5;
    m.mechanical.max_speed_rpm = 3000;
    m.mechanical.rated_speed_rpm = 1500;
    m.mechanical.rated_torque_Nm = 13.0;
    m.mechanical.peak_torque_Nm = 45.0;
    m.mechanical.static_friction_torque_Nm = 0.1;
    m.mechanical.thermal_resistance_Rth = 0.4;
    m.mechanical.thermal_time_constant_sec = 4500;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.motor_mass_kg = 12.0;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_counts_per_rev = 8388608;
    m.cost_factor = 4.5;
    m.weight_kg = 12.0;
    m.year_introduced = 2018;
    motor_catalog_add_rotary(catalog, &m);
}

void motor_catalog_populate_default_linear(linear_motor_catalog_t *catalog)
{
    assert(catalog != NULL);
    motor_catalog_init_linear(catalog, "Standard Linear Motor Catalog");
    linear_motor_catalog_entry_t m;

    /* Yaskawa SGLF2-30-090: Iron-core, compact, high force density */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Yaskawa", 31);
    strncpy(m.model_number, "SGLF2-30-090", 31);
    strncpy(m.series, "SGLF2", 31);
    m.motor_type = LINEAR_MOTOR_IRON_CORE;
    m.electrical.winding_resistance_ohm = 1.8;
    m.electrical.winding_inductance_mH = 3.5;
    m.electrical.torque_constant_Nm_per_A = 24.0;
    m.electrical.back_emf_constant_Vpk_per_krpm = 310.0;
    m.electrical.back_emf_constant_Vrms_per_rads = 17.7;
    m.electrical.motor_constant_Nm_per_sqrtW = 17.9;
    m.electrical.rated_current_Arms = 3.0;
    m.electrical.peak_current_Arms = 9.0;
    m.electrical.rated_voltage_Vrms = 200.0;
    m.electrical.max_bus_voltage_Vdc = 340.0;
    m.electrical.pole_pairs = 6;
    m.electrical.electrical_time_constant_ms = 1.9;
    m.mechanical.forcer_mass_kg = 0.9;
    m.mechanical.stator_mass_per_meter_kg = 4.5;
    m.mechanical.continuous_force_N = 72.0;
    m.mechanical.peak_force_N = 216.0;
    m.mechanical.force_constant_N_per_Arms = 24.0;
    m.mechanical.back_emf_constant_V_per_ms = 19.6;
    m.mechanical.max_speed_mps = 5.0;
    m.mechanical.max_acceleration_mps2 = 100.0;
    m.mechanical.cogging_force_N = 8.0;
    m.mechanical.magnetic_pitch_mm = 30.0;
    m.mechanical.attractive_force_N = 1800.0;
    m.mechanical.thermal_resistance_Rth = 0.8;
    m.mechanical.thermal_time_constant_sec = 1200.0;
    m.mechanical.max_winding_temp_c = 130.0;
    m.mechanical.insulation = INSULATION_CLASS_B;
    m.mechanical.ip_rating = IP_RATING_IP65;
    m.mechanical.feedback = FEEDBACK_INCREMENTAL_ENCODER;
    m.mechanical.encoder_resolution_um = 1.0;
    m.cost_factor = 2.5;
    m.total_forcer_mass_kg = 0.9;
    m.stator_segment_length_mm = 300.0;
    m.max_stator_length_mm = 1200.0;
    m.has_thermal_sensor = true;
    m.year_introduced = 2019;
    motor_catalog_add_linear(catalog, &m);

    /* Siemens 1FN3050-0WC00: Iron-core, high-force industrial linear motor */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Siemens", 31);
    strncpy(m.model_number, "1FN3050-0WC00", 31);
    strncpy(m.series, "1FN3", 31);
    m.motor_type = LINEAR_MOTOR_IRON_CORE;
    m.electrical.winding_resistance_ohm = 0.95;
    m.electrical.winding_inductance_mH = 4.2;
    m.electrical.torque_constant_Nm_per_A = 38.0;
    m.electrical.back_emf_constant_Vpk_per_krpm = 490.0;
    m.electrical.back_emf_constant_Vrms_per_rads = 28.1;
    m.electrical.motor_constant_Nm_per_sqrtW = 39.0;
    m.electrical.rated_current_Arms = 5.5;
    m.electrical.peak_current_Arms = 18.0;
    m.electrical.rated_voltage_Vrms = 400.0;
    m.electrical.max_bus_voltage_Vdc = 600.0;
    m.electrical.pole_pairs = 8;
    m.electrical.electrical_time_constant_ms = 4.4;
    m.mechanical.forcer_mass_kg = 2.2;
    m.mechanical.stator_mass_per_meter_kg = 7.0;
    m.mechanical.continuous_force_N = 209.0;
    m.mechanical.peak_force_N = 684.0;
    m.mechanical.force_constant_N_per_Arms = 38.0;
    m.mechanical.back_emf_constant_V_per_ms = 31.0;
    m.mechanical.max_speed_mps = 4.0;
    m.mechanical.max_acceleration_mps2 = 80.0;
    m.mechanical.cogging_force_N = 15.0;
    m.mechanical.magnetic_pitch_mm = 32.0;
    m.mechanical.attractive_force_N = 4200.0;
    m.mechanical.thermal_resistance_Rth = 0.45;
    m.mechanical.thermal_time_constant_sec = 1800.0;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.ip_rating = IP_RATING_IP65;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_resolution_um = 1.0;
    m.cost_factor = 4.0;
    m.total_forcer_mass_kg = 2.2;
    m.stator_segment_length_mm = 400.0;
    m.max_stator_length_mm = 1600.0;
    m.has_water_cooling = true;
    m.has_thermal_sensor = true;
    m.year_introduced = 2017;
    motor_catalog_add_linear(catalog, &m);

    /* Parker Trilogy T3D-075: Ironless U-channel, zero cogging, high precision */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Parker", 31);
    strncpy(m.model_number, "T3D-075", 31);
    strncpy(m.series, "Trilogy T3D", 31);
    m.motor_type = LINEAR_MOTOR_IRONLESS;
    m.electrical.winding_resistance_ohm = 3.2;
    m.electrical.winding_inductance_mH = 1.2;
    m.electrical.torque_constant_Nm_per_A = 16.0;
    m.electrical.back_emf_constant_Vpk_per_krpm = 210.0;
    m.electrical.back_emf_constant_Vrms_per_rads = 11.9;
    m.electrical.motor_constant_Nm_per_sqrtW = 8.9;
    m.electrical.rated_current_Arms = 2.1;
    m.electrical.peak_current_Arms = 7.5;
    m.electrical.rated_voltage_Vrms = 230.0;
    m.electrical.max_bus_voltage_Vdc = 320.0;
    m.electrical.pole_pairs = 4;
    m.electrical.electrical_time_constant_ms = 0.38;
    m.mechanical.forcer_mass_kg = 0.35;
    m.mechanical.stator_mass_per_meter_kg = 2.0;
    m.mechanical.continuous_force_N = 33.6;
    m.mechanical.peak_force_N = 120.0;
    m.mechanical.force_constant_N_per_Arms = 16.0;
    m.mechanical.back_emf_constant_V_per_ms = 13.1;
    m.mechanical.max_speed_mps = 8.0;
    m.mechanical.max_acceleration_mps2 = 200.0;
    m.mechanical.cogging_force_N = 0.0;
    m.mechanical.magnetic_pitch_mm = 60.96;
    m.mechanical.attractive_force_N = 0.0;
    m.mechanical.thermal_resistance_Rth = 1.8;
    m.mechanical.thermal_time_constant_sec = 600.0;
    m.mechanical.max_winding_temp_c = 130.0;
    m.mechanical.insulation = INSULATION_CLASS_B;
    m.mechanical.ip_rating = IP_RATING_IP40;
    m.mechanical.feedback = FEEDBACK_SIN_COS_ENCODER;
    m.mechanical.encoder_resolution_um = 0.5;
    m.cost_factor = 3.0;
    m.total_forcer_mass_kg = 0.35;
    m.stator_segment_length_mm = 150.0;
    m.max_stator_length_mm = 900.0;
    m.has_thermal_sensor = true;
    m.year_introduced = 2018;
    motor_catalog_add_linear(catalog, &m);

    /* Kollmorgen IC11-050: Iron-core, modular, medium force */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Kollmorgen", 31);
    strncpy(m.model_number, "IC11-050", 31);
    strncpy(m.series, "IC Series", 31);
    m.motor_type = LINEAR_MOTOR_IRON_CORE;
    m.electrical.winding_resistance_ohm = 1.5;
    m.electrical.winding_inductance_mH = 2.8;
    m.electrical.torque_constant_Nm_per_A = 28.0;
    m.electrical.back_emf_constant_Vpk_per_krpm = 370.0;
    m.electrical.back_emf_constant_Vrms_per_rads = 20.8;
    m.electrical.motor_constant_Nm_per_sqrtW = 22.9;
    m.electrical.rated_current_Arms = 3.8;
    m.electrical.peak_current_Arms = 12.0;
    m.electrical.rated_voltage_Vrms = 230.0;
    m.electrical.max_bus_voltage_Vdc = 320.0;
    m.electrical.pole_pairs = 5;
    m.electrical.electrical_time_constant_ms = 1.9;
    m.mechanical.forcer_mass_kg = 1.2;
    m.mechanical.stator_mass_per_meter_kg = 5.0;
    m.mechanical.continuous_force_N = 106.0;
    m.mechanical.peak_force_N = 336.0;
    m.mechanical.force_constant_N_per_Arms = 28.0;
    m.mechanical.back_emf_constant_V_per_ms = 22.9;
    m.mechanical.max_speed_mps = 6.0;
    m.mechanical.max_acceleration_mps2 = 120.0;
    m.mechanical.cogging_force_N = 6.0;
    m.mechanical.magnetic_pitch_mm = 25.0;
    m.mechanical.attractive_force_N = 2500.0;
    m.mechanical.thermal_resistance_Rth = 0.7;
    m.mechanical.thermal_time_constant_sec = 1500.0;
    m.mechanical.max_winding_temp_c = 155.0;
    m.mechanical.insulation = INSULATION_CLASS_F;
    m.mechanical.ip_rating = IP_RATING_IP54;
    m.mechanical.feedback = FEEDBACK_ABSOLUTE_ENCODER;
    m.mechanical.encoder_resolution_um = 1.0;
    m.cost_factor = 3.5;
    m.total_forcer_mass_kg = 1.2;
    m.stator_segment_length_mm = 250.0;
    m.max_stator_length_mm = 1000.0;
    m.has_thermal_sensor = true;
    m.year_introduced = 2020;
    motor_catalog_add_linear(catalog, &m);

    /* Hiwin LMC-EFE-30: Ironless, low-cost, general purpose */
    memset(&m, 0, sizeof(m));
    strncpy(m.manufacturer, "Hiwin", 31);
    strncpy(m.model_number, "LMC-EFE-30", 31);
    strncpy(m.series, "LMC-EFE", 31);
    m.motor_type = LINEAR_MOTOR_IRONLESS;
    m.electrical.winding_resistance_ohm = 4.5;
    m.electrical.winding_inductance_mH = 0.8;
    m.electrical.torque_constant_Nm_per_A = 10.0;
    m.electrical.back_emf_constant_Vpk_per_krpm = 130.0;
    m.electrical.back_emf_constant_Vrms_per_rads = 7.4;
    m.electrical.motor_constant_Nm_per_sqrtW = 4.7;
    m.electrical.rated_current_Arms = 1.5;
    m.electrical.peak_current_Arms = 5.0;
    m.electrical.rated_voltage_Vrms = 200.0;
    m.electrical.max_bus_voltage_Vdc = 300.0;
    m.electrical.pole_pairs = 3;
    m.electrical.electrical_time_constant_ms = 0.18;
    m.mechanical.forcer_mass_kg = 0.2;
    m.mechanical.stator_mass_per_meter_kg = 1.2;
    m.mechanical.continuous_force_N = 15.0;
    m.mechanical.peak_force_N = 50.0;
    m.mechanical.force_constant_N_per_Arms = 10.0;
    m.mechanical.back_emf_constant_V_per_ms = 8.2;
    m.mechanical.max_speed_mps = 5.0;
    m.mechanical.max_acceleration_mps2 = 150.0;
    m.mechanical.cogging_force_N = 0.0;
    m.mechanical.magnetic_pitch_mm = 30.0;
    m.mechanical.attractive_force_N = 0.0;
    m.mechanical.thermal_resistance_Rth = 2.5;
    m.mechanical.thermal_time_constant_sec = 400.0;
    m.mechanical.max_winding_temp_c = 130.0;
    m.mechanical.insulation = INSULATION_CLASS_B;
    m.mechanical.ip_rating = IP_RATING_IP40;
    m.mechanical.feedback = FEEDBACK_HALL_SENSORS;
    m.mechanical.encoder_resolution_um = 5.0;
    m.cost_factor = 1.2;
    m.total_forcer_mass_kg = 0.2;
    m.stator_segment_length_mm = 120.0;
    m.max_stator_length_mm = 720.0;
    m.has_thermal_sensor = false;
    m.year_introduced = 2021;
    motor_catalog_add_linear(catalog, &m);
}
