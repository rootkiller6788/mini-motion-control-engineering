/**
 * @file    motor_analysis.h
 * @brief   Advanced Motor Analysis -- L8/L9
 *
 * Comparative motor topology analysis, KPI computation, cogging spectrum,
 * and technology selection guidance.
 *
 * Knowledge Mapping:
 *   L8 (Advanced Topics):
 *     - Iron-core vs ironless quantitative comparison
 *     - Cogging force harmonic spectrum from pole/slot combination
 *     - Motor KPIs: power density, torque density, motor constant
 *     - Motor technology selection decision matrix
 *     - Cost-performance Pareto frontier analysis
 *     - Thermal time constant estimation from geometry
 *   L9 (Research Frontiers):
 *     - Technology readiness comparison
 *
 * References:
 *   "Electric Motors and Drives" -- Hughes & Drury (2013), Ch. 10
 *   "Design of Brushless Permanent-Magnet Motors" -- Hendershot & Miller (2010)
 *   "Linear Electric Machines, Drives, and MAGLEVs" -- Boldea (2013)
 */

#ifndef MOTOR_ANALYSIS_H
#define MOTOR_ANALYSIS_H

#include "motor_types.h"
#include "motor_sizing.h"
#include "motor_selection.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L8 -- Iron-Core vs Ironless Comparison
 * ========================================================================= */

typedef struct {
    double force_density_ratio;
    double cogging_force_ratio;
    double efficiency_at_rated;
    double thermal_resistance_ratio;
    double cost_per_newton_ratio;
    double attractive_force_ratio;
    double forcer_mass_ratio;
    double recommended_topology;
    char recommendation[256];
    char best_for_precision[64];
    char best_for_high_force[64];
    char best_for_cost[64];
} iron_core_vs_ironless_t;

/**
 * Compare iron-core and ironless linear motor topologies.
 */
void motor_compare_iron_core_vs_ironless(
    const linear_motor_catalog_entry_t *iron_core,
    const linear_motor_catalog_entry_t *ironless,
    iron_core_vs_ironless_t *result);

/* =========================================================================
 * L8 -- Cogging Force Harmonic Analysis
 * ========================================================================= */

typedef struct {
    uint8_t harmonic_order;
    double frequency_Hz;
    double amplitude_N;
    double relative_pct;
} cogging_harmonic_t;

typedef struct {
    uint8_t num_harmonics;
    cogging_harmonic_t harmonics[10];
    double total_cogging_N;
    double fundamental_freq_at_1ms_Hz;
    double cogging_to_continuous_pct;
    char severity[32];
    uint8_t poles;
    uint8_t slots;
} cogging_spectrum_t;

void motor_compute_cogging_spectrum(
    const linear_motor_catalog_entry_t *motor,
    uint8_t slots,
    cogging_spectrum_t *spectrum);

double motor_estimate_cogging_force(double magnetic_pitch_mm,
                                     double forcer_length_mm,
                                     double air_gap_mm,
                                     uint8_t poles,
                                     uint8_t slots,
                                     double continuous_force_N);

/* =========================================================================
 * L8 -- Motor KPIs
 * ========================================================================= */

typedef struct {
    double power_density_W_per_kg;
    double torque_density_Nm_per_kg;
    double force_density_N_per_kg;
    double motor_constant_Nm_per_sqrtW;
    double peak_efficiency_pct;
    double efficiency_at_rated_pct;
    double cost_per_watt;
    double cost_per_newton;
    double cost_per_Nm;
    double torque_to_inertia_ratio;
    double force_to_mass_ratio;
    double mechanical_bandwidth_Hz;
    double overall_quality_score;
} motor_kpi_t;

void motor_compute_kpi_rotary(const rotary_motor_catalog_entry_t *motor,
                               motor_kpi_t *kpi);

void motor_compute_kpi_linear(const linear_motor_catalog_entry_t *motor,
                               motor_kpi_t *kpi);

/* =========================================================================
 * L8 -- Motor Technology Comparison
 * ========================================================================= */

typedef struct {
    rotary_motor_type_t rtype;
    char technology_name[32];
    double torque_density_rating;
    double efficiency_rating;
    double cost_rating;
    double control_complexity;
    double speed_range_rating;
    double precision_rating;
    double reliability_rating;
    char best_application[64];
    char limitations[64];
} motor_technology_profile_t;

typedef struct {
    motor_technology_profile_t profiles[9];
    int num_profiles;
    rotary_motor_type_t recommended_for_high_dynamic;
    rotary_motor_type_t recommended_for_low_cost;
    rotary_motor_type_t recommended_for_high_precision;
    rotary_motor_type_t recommended_for_harsh_environment;
    char summary[512];
} motor_technology_guide_t;

void motor_generate_technology_guide(motor_technology_guide_t *guide);
void motor_print_technology_guide(const motor_technology_guide_t *guide);

/* =========================================================================
 * L8 -- Thermal Time Constant Estimation
 * ========================================================================= */

double motor_estimate_thermal_time_constant(double motor_mass_kg,
                                              double motor_diameter_mm,
                                              double motor_length_mm);

double motor_estimate_thermal_resistance(double motor_diameter_mm,
                                           double motor_length_mm,
                                           double cooling_factor);

/* =========================================================================
 * L8 -- Gearbox Selection
 * ========================================================================= */

typedef enum {
    GEARBOX_PLANETARY    = 0,
    GEARBOX_HARMONIC     = 1,
    GEARBOX_CYCLOIDAL    = 2,
    GEARBOX_WORM         = 3,
    GEARBOX_BEVEL        = 4,
    GEARBOX_BELT_PULLEY  = 5
} gearbox_type_t;

typedef struct {
    gearbox_type_t selected_type;
    double recommended_ratio;
    double estimated_life_hours;
    double efficiency;
    double backlash_arcmin;
    double cost_factor;
    char gearbox_name[64];
    bool is_suitable;
    char rationale[256];
} gearbox_selection_t;

void motor_select_gearbox(double motor_rated_speed_rpm,
                           double load_required_speed_rpm,
                           double load_torque_Nm,
                           bool precision_required,
                           bool self_locking_required,
                           gearbox_selection_t *result);

/* =========================================================================
 * L8 -- Cost-Performance Pareto Analysis
 * ========================================================================= */

typedef struct {
    int motor_index;
    double cost;
    double performance;
    bool is_pareto_optimal;
    char label[64];
} pareto_point_t;

typedef struct {
    pareto_point_t points[32];
    int num_points;
    int num_pareto_optimal;
    double best_cost_efficiency;
    char summary[256];
} pareto_analysis_t;

void motor_compute_pareto_frontier(const motor_sizing_result_t *results,
                                    const double *costs,
                                    int num_motors,
                                    const rotary_motor_catalog_t *catalog,
                                    pareto_analysis_t *analysis);

void motor_print_pareto_analysis(const pareto_analysis_t *analysis);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_ANALYSIS_H */
