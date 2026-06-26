/**
 * @file    motor_selection.h
 * @brief   Motor Selection High-Level API -- L2/L5/L6
 *
 * Top-level API for the complete motor selection workflow:
 *   1. Define application requirements (load parameters)
 *   2. Build motion profile from move specifications
 *   3. Search motor catalog for candidates
 *   4. Evaluate each candidate (sizing algorithm)
 *   5. Rank and recommend the optimal motor
 *   6. Generate selection report
 *
 * Knowledge Mapping:
 *   L2 (Core Concepts):
 *     - Motor sizing workflow
 *     - Selection criteria and constraints
 *     - Speed-torque matching
 *     - Inertia matching
 *     - Thermal verification
 *   L5 (Algorithms):
 *     - Multi-constraint optimization
 *     - Motor catalog search
 *     - Weighted scoring for recommendation
 *   L6 (Canonical Problems):
 *     - Conveyor motor selection
 *     - Ball screw linear stage
 *     - Direct-drive rotary table
 *     - Spindle motor sizing
 *
 * References:
 *   "Motor Sizing Made Easy" -- Parker Hannifin (2019)
 *   "How to Size a Motor" -- Yaskawa Application Note AN-MOT-001
 *   "Servo Motor Selection Guide" -- Mitsubishi Electric
 *   "Electric Motors and Drives" -- Hughes & Drury (2013), Ch. 7
 */

#ifndef MOTOR_SELECTION_H
#define MOTOR_SELECTION_H

#include "motor_types.h"
#include "motion_profile.h"
#include "motor_sizing.h"
#include "thermal_model.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L5 -- Motor Catalog Management
 * ========================================================================= */

/** Maximum catalog entries supported */
#define MAX_CATALOG_ROTARY_MOTORS  64
#define MAX_CATALOG_LINEAR_MOTORS  32

/**
 * @brief Rotary motor catalog (database of available motors).
 */
typedef struct {
    rotary_motor_catalog_entry_t entries[MAX_CATALOG_ROTARY_MOTORS];
    int count;
    char catalog_name[64];
    char catalog_version[16];
    uint16_t catalog_year;
} rotary_motor_catalog_t;

/**
 * @brief Linear motor catalog.
 */
typedef struct {
    linear_motor_catalog_entry_t entries[MAX_CATALOG_LINEAR_MOTORS];
    int count;
    char catalog_name[64];
    char catalog_version[16];
    uint16_t catalog_year;
} linear_motor_catalog_t;

/**
 * @brief Selection recommendation (output of the selection process).
 */
typedef struct {
    int recommended_index;              /** Index in catalog of best motor, -1 if none */
    char manufacturer[32];
    char model_number[32];
    motor_sizing_result_t sizing;       /** Detailed sizing result */
    double score;                        /** Composite score (higher = better) */
    double cost_normalized;              /** Cost factor of recommended motor */
    bool is_valid;                       /** Whether a valid motor was found */
    char recommendation_note[256];       /** Human-readable recommendation */
    int num_passing_candidates;          /** How many motors passed all checks */
    int num_tested_candidates;           /** Total candidates evaluated */
} motor_selection_recommendation_t;

/* =========================================================================
 * L2 -- Catalog API
 * ========================================================================= */

/**
 * Initialize an empty rotary motor catalog.
 *
 * @param catalog  Uninitialized catalog.
 * @param name     Catalog name (e.g., "Parker PM Servo Motors").
 */
void motor_catalog_init_rotary(rotary_motor_catalog_t *catalog, const char *name);

/**
 * Add a rotary motor entry to the catalog.
 *
 * @param catalog  Rotary motor catalog.
 * @param entry    Motor catalog entry (copied into catalog).
 * @return         Index of added motor, or -1 if catalog full.
 */
int motor_catalog_add_rotary(rotary_motor_catalog_t *catalog,
                              const rotary_motor_catalog_entry_t *entry);

/**
 * Initialize an empty linear motor catalog.
 *
 * @param catalog  Uninitialized catalog.
 * @param name     Catalog name.
 */
void motor_catalog_init_linear(linear_motor_catalog_t *catalog, const char *name);

/**
 * Add a linear motor entry to the catalog.
 *
 * @param catalog  Linear motor catalog.
 * @param entry    Motor catalog entry.
 * @return         Index of added motor, or -1 if catalog full.
 */
int motor_catalog_add_linear(linear_motor_catalog_t *catalog,
                              const linear_motor_catalog_entry_t *entry);

/**
 * Search catalog for motors by manufacturer.
 *
 * @param catalog       Rotary motor catalog.
 * @param manufacturer  Search string (partial match).
 * @param indices       Output: array of matching indices.
 * @param max_results   Max size of indices array.
 * @return              Number of matches found.
 */
int motor_catalog_search_manufacturer(const rotary_motor_catalog_t *catalog,
                                       const char *manufacturer,
                                       int *indices,
                                       int max_results);

/**
 * Filter catalog by motor type.
 *
 * @param catalog    Rotary motor catalog.
 * @param type       Motor type filter.
 * @param indices    Output: array of matching indices.
 * @param max_results Max results.
 * @return           Number of matches.
 */
int motor_catalog_filter_by_type(const rotary_motor_catalog_t *catalog,
                                  rotary_motor_type_t type,
                                  int *indices,
                                  int max_results);

/**
 * Filter by torque range (rated torque between min and max).
 *
 * @param catalog     Catalog.
 * @param min_torque  Minimum rated torque (Nm).
 * @param max_torque  Maximum rated torque (Nm).
 * @param indices     Output indices.
 * @param max_results Max results.
 * @return            Number of matches.
 */
int motor_catalog_filter_by_torque(const rotary_motor_catalog_t *catalog,
                                    double min_torque,
                                    double max_torque,
                                    int *indices,
                                    int max_results);

/**
 * Get a pointer to a catalog entry by index.
 *
 * @param catalog  Rotary motor catalog.
 * @param index    Index (0 to count-1).
 * @return         Pointer to entry, or NULL if invalid index.
 */
const rotary_motor_catalog_entry_t *motor_catalog_get_rotary(
    const rotary_motor_catalog_t *catalog, int index);

/**
 * Get a pointer to a linear motor catalog entry.
 *
 * @param catalog  Linear motor catalog.
 * @param index    Index.
 * @return         Pointer to entry, or NULL if invalid.
 */
const linear_motor_catalog_entry_t *motor_catalog_get_linear(
    const linear_motor_catalog_t *catalog, int index);

/**
 * Print a catalog summary (counts, types, torque ranges).
 *
 * @param catalog  Catalog to summarize.
 */
void motor_catalog_print_summary(const rotary_motor_catalog_t *catalog);

/**
 * Populate catalog with built-in reference motor database.
 * Adds representative industrial servo motors from Yaskawa,
 * Siemens, Kollmorgen, and Parker.
 *
 * @param catalog  Rotary motor catalog (initialized, will be populated).
 */
void motor_catalog_populate_default_rotary(rotary_motor_catalog_t *catalog);

/**
 * Populate linear motor catalog with built-in reference database.
 * Adds representative industrial linear servo motors from Yaskawa,
 * Siemens, Parker, Kollmorgen, and Hiwin.
 *
 * @param catalog  Linear motor catalog (initialized, will be populated).
 */
void motor_catalog_populate_default_linear(linear_motor_catalog_t *catalog);

/* =========================================================================
 * L6 -- Complete Motor Selection Workflow
 * ========================================================================= */

/**
 * Initialize application load parameters with sensible defaults.
 *
 * @param load  Uninitialized load parameters struct.
 */
void motor_selection_init_load_defaults(load_parameters_t *load);

/**
 * Compute a complete duty cycle profile from load parameters.
 * This is a convenience function that:
 *   1. Computes the trapezoidal motion profile
 *   2. Builds a single-move duty cycle with dwell
 *   3. Computes RMS velocity and acceleration
 *
 * @param load   Load parameters (move distance, vmax, amax, etc.).
 * @param duty   Output: complete duty cycle profile.
 *
 * Knowledge Point: End-to-end duty cycle generation from application specs.
 * The duty cycle is the input to all downstream sizing computations.
 */
void motor_selection_build_duty_cycle(const load_parameters_t *load,
                                       duty_cycle_profile_t *duty);

/**
 * Run the full motor selection process on a rotary motor catalog.
 *
 * @param catalog  Catalog of available rotary motors.
 * @param load     Application load requirements.
 * @param config   Selection criteria and preferences.
 * @param rec      Output: recommendation with scores and sizing.
 *
 * This is the primary entry point for rotary motor selection.
 * It evaluates all catalog entries against the load, ranks them,
 * and returns the best match with detailed sizing results.
 */
void motor_selection_run_rotary(const rotary_motor_catalog_t *catalog,
                                 const load_parameters_t *load,
                                 const motor_selection_config_t *config,
                                 motor_selection_recommendation_t *rec);

/**
 * Run the full motor selection process on a linear motor catalog.
 *
 * @param catalog  Catalog of available linear motors.
 * @param load     Application load requirements.
 * @param config   Selection criteria.
 * @param rec      Output: recommendation.
 */
void motor_selection_run_linear(const linear_motor_catalog_t *catalog,
                                 const load_parameters_t *load,
                                 const motor_selection_config_t *config,
                                 motor_selection_recommendation_t *rec);

/**
 * Generate a comprehensive motor selection report.
 *
 * @param rec   Recommendation from the selection process.
 * @param load  Application load parameters.
 *
 * Prints a formatted selection report including:
 *   - Application requirements summary
 *   - Motion profile details
 *   - Recommended motor specifications
 *   - Sizing results (torque, inertia, thermal margins)
 *   - Alternative candidates
 *   - Warnings and caveats
 */
void motor_selection_print_report(const motor_selection_recommendation_t *rec,
                                   const load_parameters_t *load);

/**
 * Compute the critical speed of a ball screw (whirling limit).
 *
 * @param screw_diameter_mm  Screw root diameter (mm).
 * @param screw_length_mm    Unsupported screw length (mm).
 * @param end_fixity_factor  Fixity: 1.0 (fixed-free), 2.2 (supported), 
 *                           2.7 (fixed-supported), 4.7 (fixed-fixed).
 * @return                   Critical speed (rpm).
 *
 * Knowledge Point: Ball screw critical speed (whirling).
 * At the critical speed, the screw resonates like a guitar string.
 *   N_crit = (end_fixity ? d ? 10^7) / L?  (empirical formula)
 * Motor max speed must stay below 80% of N_crit for safety margin.
 *
 * Reference: THK, NSK, Bosch Rexroth ball screw catalogs
 */
double motor_selection_ballscrew_critical_speed(double screw_diameter_mm,
                                                  double screw_length_mm,
                                                  double end_fixity_factor);

/**
 * Compute the buckling load limit of a ball screw.
 *
 * @param screw_diameter_mm  Screw root diameter (mm).
 * @param screw_length_mm    Bearing-to-bearing length (mm).
 * @param end_fixity_factor  Fixity factor for buckling.
 * @return                   Maximum compressive load before buckling (N).
 *
 * Knowledge Point: Ball screw buckling (Euler column).
 *   F_buckling = (end_fixity ? ?? ? E ? I) / L?
 * where I = ??d?/64, E ? 207 GPa for steel.
 * Compressive load during deceleration must be below this limit.
 */
double motor_selection_ballscrew_buckling_load(double screw_diameter_mm,
                                                 double screw_length_mm,
                                                 double end_fixity_factor);

/**
 * Compute gearbox lifetime in revolutions for a given output torque.
 *
 * @param rated_torque_Nm      Gearbox rated torque (Nm).
 * @param applied_torque_Nm    Actual output torque (Nm).
 * @param rated_life_rev       Rated life at rated torque (revolutions).
 * @return                     Expected life in revolutions.
 *
 * Knowledge Point: Gearbox life estimation.
 * Life ? (T_rated / T_applied)^(10/3) for roller bearings
 * This cubic-root relationship comes from bearing fatigue life (ISO 281).
 * Overloading a gearbox even slightly dramatically reduces life.
 *
 * Reference: ISO 281: Rolling Bearings -- Dynamic Load Ratings
 */
double motor_selection_gearbox_life(double rated_torque_Nm,
                                     double applied_torque_Nm,
                                     double rated_life_rev);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_SELECTION_H */
