/**
 * @file    motor_sizing.h
 * @brief   Motor Sizing Algorithm API -- L2/L5
 *
 * Core motor sizing algorithms: inertia matching, RMS torque/force
 * computation, speed-torque curve verification, and thermal derating.
 * Implements the motor selection methodology from Hughes & Drury and
 * standard industrial practice per IEC 60034.
 *
 * Knowledge Mapping:
 *   L2 (Core Concepts):
 *     - Inertia matching (J_load/J_motor)
 *     - RMS torque from duty cycle
 *     - Speed-torque curve evaluation
 *     - Peak vs continuous torque distinction
 *     - Thermal derating principles
 *   L4 (Engineering Laws):
 *     - Newton's Second Law: F = m?a (translational)
 *     - Euler's Second Law: T = J?? (rotational)
 *     - Lorentz force: F = Kf?I (linear motor)
 *     - Motor torque equation: T = Kt?I
 *     - Power law: P = T?? = F?v
 *     - Reflected inertia: J_ref = J_load / n?
 *     - RMS equivalence: T_rms? = (1/T)??T(t)?dt
 *   L5 (Algorithms):
 *     - Multi-segment duty cycle RMS computation
 *     - Gearbox inertia reflection
 *     - Motor parameter matching with multiple constraints
 *     - Scoring-based motor ranking
 *     - Safety factor computation
 *
 * References:
 *   "Electric Motors and Drives" -- Hughes & Drury (2013), Ch. 3 & 7
 *   "Selection of Electric Motors for Aerospace Applications" -- NASA
 *   IEC 60034-1: Rating and Performance
 */

#ifndef MOTOR_SIZING_H
#define MOTOR_SIZING_H

#include "motor_types.h"
#include "motion_profile.h"
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L2 -- Inertia & Load Mechanics API
 * ========================================================================= */

/**
 * Compute load inertia reflected to the motor shaft through a gearbox.
 *
 * @param load_inertia_kgcm2   Load inertia on output side (kg?cm?).
 * @param gear_ratio           Gear ratio (?1, i.e., speed reducer).
 * @param gearbox_inertia_kgcm2 Gearbox inertia on input side (kg?cm?).
 * @return                     Reflected inertia on motor shaft (kg?cm?).
 *
 * Knowledge Point: Inertia reflection through gear reduction.
 *   J_ref = (J_load / n?) + J_gearbox
 * Inertia is reflected by the SQUARE of the ratio.
 * A 10:1 reducer reduces load inertia by factor 100 at motor shaft.
 *
 * Reference: Hughes & Drury, ?3.4 "Reflected Inertia"
 */
double sizing_reflect_inertia(double load_inertia_kgcm2,
                               double gear_ratio,
                               double gearbox_inertia_kgcm2);

/**
 * Compute reflected inertia for a ball screw mechanism.
 *
 * @param payload_mass_kg  Total translating mass (kg).
 * @param screw_lead_mm    Lead of ball screw (mm/rev).
 * @param screw_diameter_mm Screw diameter (mm).
 * @param screw_length_mm  Screw length (mm).
 * @return                 Equivalent rotary inertia at screw (kg?cm?).
 *
 * Knowledge Point: Rotary-to-linear inertia conversion for ball screws.
 *   J_equivalent = m * (lead/(2?))? + J_screw
 * where J_screw ? (?/32)???L?d? (solid cylinder approximation).
 *
 * The factor (lead/(2?))? converts translational mass to rotary
 * inertia. This is the fundamental relationship for screw-driven stages.
 */
double sizing_ballscrew_reflected_inertia(double payload_mass_kg,
                                           double screw_lead_mm,
                                           double screw_diameter_mm,
                                           double screw_length_mm);

/**
 * Compute reflected inertia for a belt-pulley drive.
 *
 * @param payload_mass_kg    Translating mass (kg).
 * @param pulley_radius_mm   Effective pulley radius (mm).
 * @param pulley_inertia_kgcm2  Pulley inertia (kg?cm?).
 * @return                   Equivalent rotary inertia at pulley (kg?cm?).
 *
 * Knowledge Point: Belt drive inertia reflection.
 *   J_equivalent = m * r? + J_pulley
 * where r is in meters. The radius-squared conversion directly maps
 * translational mass to rotary inertia.
 */
double sizing_belt_drive_reflected_inertia(double payload_mass_kg,
                                            double pulley_radius_mm,
                                            double pulley_inertia_kgcm2);

/**
 * Compute total system inertia (motor rotor + reflected load + coupling).
 *
 * @param motor_inertia_kgcm2    Motor rotor inertia.
 * @param reflected_load_kgcm2   Load reflected to motor shaft.
 * @param coupling_inertia_kgcm2 Coupling inertia.
 * @return                       Total system inertia on motor shaft (kg?cm?).
 */
double sizing_total_system_inertia(double motor_inertia_kgcm2,
                                    double reflected_load_kgcm2,
                                    double coupling_inertia_kgcm2);

/**
 * Compute inertia ratio and check against limits.
 *
 * @param j_load_reflected_kgcm2  Load inertia reflected to motor.
 * @param j_motor_kgcm2           Motor rotor inertia.
 * @param max_ratio               Maximum allowable ratio.
 * @return                        true if ratio within limits.
 *
 * Knowledge Point: Inertia matching criterion.
 *   Ratio = J_load / J_motor
 * Rule-of-thumb limits:
 *   - High-performance servo: ?3:1
 *   - Standard servo: ?5:1
 *   - Stepper motor: ?1:1 (to avoid mid-band resonance)
 *   - Direct-drive torque motor: ?100:1
 *
 * Excessive ratio ? poor dynamic response, instability, overshoot.
 */
bool sizing_check_inertia_ratio(double j_load_reflected_kgcm2,
                                 double j_motor_kgcm2,
                                 double max_ratio);

/* =========================================================================
 * L5 -- Force and Torque Computation
 * ========================================================================= */

/**
 * Compute the total force required during acceleration.
 *
 * @param mass_kg           Total moving mass (kg).
 * @param acceleration_mps2 Acceleration (m/s?).
 * @param friction_coeff    Coulomb friction coefficient.
 * @param gravity_angle_deg Angle from horizontal (degrees, 0=horiz).
 * @param external_force_N  External process force (e.g., cutting).
 * @return                  Required force (N).
 *
 * Knowledge Point: Newton's Second Law for motor sizing.
 *   F_total = m?a + ??m?g?cos(?) + m?g?sin(?) + F_external
 * Components: inertial, Coulomb friction, gravity, process force.
 * This is the fundamental force balance equation for linear motion.
 */
double sizing_force_required(double mass_kg,
                              double acceleration_mps2,
                              double friction_coeff,
                              double gravity_angle_deg,
                              double external_force_N);

/**
 * Compute the total force during constant velocity (no inertial term).
 *
 * @param mass_kg           Total moving mass (kg).
 * @param friction_coeff    Coulomb friction coefficient.
 * @param viscous_friction  Viscous friction (N/m/s).
 * @param velocity_mps      Constant velocity (m/s).
 * @param gravity_angle_deg Angle from horizontal.
 * @param external_force_N  External process force.
 * @return                  Required force at constant velocity (N).
 */
double sizing_force_constant_velocity(double mass_kg,
                                       double friction_coeff,
                                       double viscous_friction,
                                       double velocity_mps,
                                       double gravity_angle_deg,
                                       double external_force_N);

/**
 * Compute torque required for rotary motion acceleration.
 *
 * @param inertia_kgcm2     Total system inertia (kg?cm?).
 * @param angular_accel_rad_per_s2 Angular acceleration (rad/s?).
 * @param friction_torque_Nm Static friction torque (Nm).
 * @param viscous_damping   Viscous damping (Nm/rpm).
 * @param speed_rpm         Speed (rpm).
 * @param external_torque_Nm External load torque (Nm).
 * @return                  Required torque (Nm).
 *
 * Knowledge Point: Euler's equation for rotational motion.
 *   T_total = J?? + T_friction + b?? + T_external
 * where J is in kg?m? (converted from kg?cm?), ? in rad/s?.
 */
double sizing_torque_required(double inertia_kgcm2,
                               double angular_accel_rad_per_s2,
                               double friction_torque_Nm,
                               double viscous_damping,
                               double speed_rpm,
                               double external_torque_Nm);

/**
 * Convert rotary torque to equivalent linear force through a mechanism.
 *
 * @param torque_Nm   Motor torque (Nm).
 * @param lead_mm     Ball screw lead (mm/rev), or use 2??r for belt.
 * @param efficiency  Mechanism efficiency (0-1).
 * @return            Equivalent linear force (N).
 *
 * Knowledge Point: Torque-to-force conversion.
 *   F = (2??T??) / lead
 * where lead is in meters. For belt drive, lead = 2??r (circumference).
 * Efficiency accounts for mechanical losses.
 *
 * Reference: "Precision Machine Design" -- Slocum (1992)
 */
double sizing_torque_to_force(double torque_Nm,
                               double lead_mm,
                               double efficiency);

/**
 * Convert linear force to equivalent rotary torque.
 *
 * @param force_N    Linear force (N).
 * @param lead_mm    Lead or circumference (mm).
 * @param efficiency Mechanism efficiency (0-1).
 * @return           Equivalent motor torque (Nm).
 */
double sizing_force_to_torque(double force_N,
                               double lead_mm,
                               double efficiency);

/**
 * Compute motor shaft speed from linear velocity.
 *
 * @param linear_velocity_mps  Linear velocity (m/s).
 * @param lead_mm              Mechanism lead (mm/rev).
 * @param gear_ratio           Gearbox ratio (?1).
 * @return                     Motor speed (rpm).
 *
 * Knowledge Point: Kinematic conversion ? linear velocity to RPM.
 *   ?_rpm = (v_linear * 60 * 1000) / (lead * gear_ratio)
 */
double sizing_linear_velocity_to_rpm(double linear_velocity_mps,
                                      double lead_mm,
                                      double gear_ratio);

/* =========================================================================
 * L5 -- RMS Torque/Force Computation (Duty Cycle Method) 
 * ========================================================================= */

/**
 * Compute RMS torque from a multi-segment duty cycle.
 *
 * @param duty          Complete duty cycle with segment torques and times.
 * @param overload_factor Apply overload factor to peak segments.
 * @return              RMS torque (Nm).
 *
 * Knowledge Point: RMS torque from duty cycle ? the fundamental motor
 * sizing equation per IEC 60034-1.
 *   T_rms = sqrt( (1/T_cycle) * sum(T_i? * t_i) )
 * The motor's continuous torque rating must be ? T_rms.
 *
 * This is THE most critical computation in motor selection.
 * If T_rms > T_rated_continuous, the motor will overheat.
 */
double sizing_rms_torque(const duty_cycle_profile_t *duty,
                          double overload_factor);

/**
 * Compute RMS force from a multi-segment duty cycle (linear motors).
 *
 * @param duty  Duty cycle with segment forces and times.
 * @return      RMS force (N).
 *
 * Knowledge Point: RMS force for linear motor sizing.
 *   F_rms = sqrt( (1/T_cycle) * sum(F_i? * t_i) )
 * Linear motor continuous force rating must be ? F_rms.
 */
double sizing_rms_force(const duty_cycle_profile_t *duty);

/**
 * Compute RMS current from RMS torque and motor constant.
 *
 * @param rms_torque_Nm     RMS torque required (Nm).
 * @param torque_constant   Kt (Nm/A_rms).
 * @return                  RMS current (A rms).
 *
 * Knowledge Point: Motor current from torque.
 *   I_rms = T_rms / Kt
 * The drive must supply at least I_rms continuously.
 */
double sizing_rms_current_from_torque(double rms_torque_Nm,
                                       double torque_constant);

/**
 * Compute RMS current for linear motor from RMS force.
 *
 * @param rms_force_N   RMS force (N).
 * @param force_constant Kf (N/A_rms).
 * @return              RMS current (A rms).
 */
double sizing_rms_current_from_force(double rms_force_N,
                                      double force_constant);

/* =========================================================================
 * L5 -- Motor Verification and Selection
 * ========================================================================= */

/**
 * Initialize motor selection configuration with sensible defaults.
 *
 * @param config  Uninitialized config struct.
 */
void sizing_config_init_default(motor_selection_config_t *config);

/**
 * Verify that a candidate motor meets the peak torque requirement.
 *
 * @param motor_peak_torque_Nm  Motor peak torque capability.
 * @param required_peak_torque_Nm Application peak torque.
 * @param overload_factor       Permissible overload (?1).
 * @return                      true if motor can deliver required peak.
 *
 * Knowledge Point: Peak torque verification.
 * Motor peak torque must exceed the worst-case instantaneous torque
 * demand (typically during acceleration at load). Overload factor
 * accounts for voltage sag and temperature effects.
 */
bool sizing_verify_peak_torque(double motor_peak_torque_Nm,
                                double required_peak_torque_Nm,
                                double overload_factor);

/**
 * Evaluate a motor against its speed-torque characteristic.
 *
 * @param motor_rated_speed_rpm    Motor rated speed.
 * @param motor_rated_torque_Nm    Motor rated (continuous) torque.
 * @param motor_max_speed_rpm      Motor max speed.
 * @param required_speed_rpm       Required operating speed.
 * @param required_torque_at_speed Required torque at that speed.
 * @return                         true if operating point is within envelope.
 *
 * Knowledge Point: Speed-torque curve verification.
 * The motor's continuous torque capability derates at higher speeds
 * (field weakening region). This function checks if the required
 * torque at the required speed falls within the safe operating area.
 *
 * For simple model: torque available at speed ? is
 *   T(?) = T_rated  for ? ? ?_rated (constant torque region)
 *   T(?) = T_rated * ?_rated/?  for ? > ?_rated (constant power region)
 */
bool sizing_verify_speed_torque(double motor_rated_speed_rpm,
                                 double motor_rated_torque_Nm,
                                 double motor_max_speed_rpm,
                                 double required_speed_rpm,
                                 double required_torque_at_speed);

/**
 * Compute motor torque available at a given speed considering
 * voltage limit (simplified model).
 *
 * @param rated_torque_Nm    Continuous stall torque.
 * @param rated_speed_rpm    Speed at which field weakening begins.
 * @param max_speed_rpm      Absolute max speed.
 * @param operating_speed_rpm Speed to evaluate.
 * @return                   Available continuous torque at speed (Nm).
 *
 * Knowledge Point: Torque-speed envelope computation.
 * Below base speed (?_rated): T_available = T_rated (constant torque)
 * Above base speed: T_available = T_rated * ?_rated / ? (constant power)
 * Above max speed: T_available = 0 (not reachable)
 */
double sizing_torque_available_at_speed(double rated_torque_Nm,
                                         double rated_speed_rpm,
                                         double max_speed_rpm,
                                         double operating_speed_rpm);

/**
 * Perform complete motor sizing for a single candidate motor.
 *
 * @param motor      Catalog motor data.
 * @param load       Application load parameters.
 * @param duty       Pre-computed duty cycle profile.
 * @param config     Selection criteria configuration.
 * @param result     Output: comprehensive sizing result.
 *
 * This is the master sizing function that performs:
 *   1. Inertia reflection through mechanism
 *   2. Inertia ratio check
 *   3. RMS torque computation from duty cycle
 *   4. Peak torque verification
 *   5. Speed-torque curve check
 *   6. Thermal analysis
 *   7. Overall pass/fail with failure reason
 */
void sizing_evaluate_rotary_motor(const rotary_motor_catalog_entry_t *motor,
                                   const load_parameters_t *load,
                                   duty_cycle_profile_t *duty,
                                   const motor_selection_config_t *config,
                                   motor_sizing_result_t *result);

/**
 * Perform sizing for a linear motor candidate.
 *
 * @param motor      Catalog linear motor data.
 * @param load       Application load parameters.
 * @param duty       Pre-computed duty cycle (modified with segment torques).
 * @param config     Selection criteria.
 * @param result     Output: sizing result.
 */
void sizing_evaluate_linear_motor(const linear_motor_catalog_entry_t *motor,
                                   const load_parameters_t *load,
                                   duty_cycle_profile_t *duty,
                                   const motor_selection_config_t *config,
                                   motor_sizing_result_t *result);

/**
 * Rank multiple motor candidates and return the index of the best match.
 *
 * @param results      Array of sizing results for each candidate.
 * @param num_motors   Number of candidates.
 * @param config       Selection config (cost/inertia preferences).
 * @return             Index of best motor, or -1 if none pass.
 *
 * Knowledge Point: Motor ranking/scoring.
 * Score = w1 * thermal_margin + w2 * inertia_margin - w3 * cost_factor
 * with weights adjusted by config preferences.
 * Only motors that pass ALL checks are eligible for ranking.
 */
int sizing_rank_motors(const motor_sizing_result_t *results,
                        int num_motors,
                        const motor_selection_config_t *config);

/**
 * Compute the overall safety factor for a sizing result.
 *
 * @param result  Sizing result.
 * @return        Minimum safety margin across all checks (ratio, >1 safe).
 *
 * Knowledge Point: Safety factor as envelope minimum.
 *   SF = min(margin_thermal, margin_inertia, margin_speed_torque)
 * A comprehensive safety factor below 1 indicates at least one
 * constraint violation. Above 1.5 is typically considered conservative.
 */
double sizing_overall_safety_factor(const motor_sizing_result_t *result);

/**
 * Print a human-readable sizing report.
 *
 * @param result  Completed sizing result.
 */
void sizing_print_report(const motor_sizing_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_SIZING_H */
