/**
 * @file    thermal_model.h
 * @brief   Motor Thermal Modeling -- L4/L5
 *
 * Thermal analysis for motor selection: equivalent circuit models,
 * temperature rise estimation, thermal time constant, derating for
 * environmental conditions, and RMS current-based heating validation.
 *
 * Knowledge Mapping:
 *   L4 (Engineering Laws):
 *     - Fourier heat conduction: Q = k?A??T/L
 *     - Newton's law of cooling: Q = h?A?(T_surface - T_ambient)
 *     - Thermal equivalent circuit: R_th = ?T/P_loss
 *     - First-order thermal dynamics: T(t) = T_amb + ?T_ss?(1-e^(-t/?))
 *     - Joule heating: P_loss = I??R
 *     - IEC 60034-1 thermal classes
 *   L5 (Algorithms):
 *     - Thermal resistance model: winding ? stator ? ambient
 *     - Steady-state temperature rise from losses
 *     - Transient temperature under intermittent load
 *     - Altitude derating (convection degradation)
 *     - Ambient temperature derating
 *
 * References:
 *   "Thermal Modelling of Electric Machines" -- Staton et al. (2005)
 *   "Lumped Parameter Thermal Model for Electrical Machines" -- Mellor et al. (1991)
 *   IEC 60034-1 ?8: Thermal Tests
 *   IEC 60034-6: Methods of Cooling (IC Code)
 */

#ifndef THERMAL_MODEL_H
#define THERMAL_MODEL_H

#include "motor_types.h"
#include "motion_profile.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L4 -- Thermal Equivalent Circuit Model
 * ========================================================================= */

/**
 * @brief Simple 2-node thermal equivalent circuit.
 *
 * Node 1: Winding (copper) ? hottest point
 * Node 2: Motor housing/surface
 * Ambient: T_ambient
 *
 *       P_loss
 *         ?
 *   [Tw] -- R_th_winding_housing --> [Th] -- R_th_housing_ambient --> [Ta]
 *         |                          |
 *        C_th_w                    C_th_h
 *         |                          |
 *        GND                       GND
 *
 * This is a lumped-parameter model per Mellor et al. (1991).
 */
typedef struct {
    double r_th_winding_to_housing;  /** Thermal resistance: winding ? housing (K/W) */
    double r_th_housing_to_ambient;  /** Thermal resistance: housing ? ambient (K/W) */
    double r_th_total;               /** Total: R_w-h + R_h-a (K/W) */
    double c_th_winding;             /** Winding thermal capacitance (J/K) */
    double c_th_housing;             /** Housing thermal capacitance (J/K) */
    double thermal_time_constant_sec; /** Dominant time constant ? = R_total * C_th */
    double ambient_temp_c;           /** Ambient temperature (?C) */
    double power_loss_W;             /** Current copper loss (I?R) */
} thermal_2node_model_t;

/**
 * @brief Temperature state of the thermal model.
 */
typedef struct {
    double winding_temp_c;           /** Winding (hot-spot) temperature (?C) */
    double housing_temp_c;           /** Housing surface temperature (?C) */
    double temp_rise_winding_K;      /** Temperature rise above ambient (K) */
    double temp_rise_housing_K;      /** Housing rise above ambient (K) */
    double time_sec;                 /** Current simulation time */
    bool is_steady_state;            /** True if temperature has stabilized */
} thermal_state_t;

/* =========================================================================
 * L4 -- Copper Loss and Heating
 * ========================================================================= */

/**
 * Compute copper loss (Joule heating) in the motor winding.
 *
 * @param rms_current_A  RMS phase current (A).
 * @param resistance_ohm Phase resistance at temperature (?).
 * @return               Copper loss (W).
 *
 * Knowledge Point: Joule heating law.
 *   P_copper = I??R (per phase)
 *   P_total = 3?I??R (3-phase motor)
 * For a 3-phase motor, current is per-phase RMS.
 *
 * Copper loss is the dominant heat source in most servo motors.
 */
double thermal_copper_loss(double rms_current_A, double resistance_ohm);

/**
 * Compute winding resistance at an elevated temperature.
 *
 * @param resistance_at_25c  Resistance at 25?C reference (?).
 * @param winding_temp_c     Current winding temperature (?C).
 * @return                   Resistance at temperature (?).
 *
 * Knowledge Point: Copper resistivity temperature dependence.
 *   R(T) = R_25 ? [1 + ?_cu ? (T - 25)]
 * where ?_cu = 0.00393 /?C for copper.
 * Resistance increases with temperature ? higher losses ? more heating
 * ? thermal runaway possible if not properly accounted.
 */
double thermal_resistance_at_temperature(double resistance_at_25c,
                                          double winding_temp_c);

/**
 * Compute iron loss (eddy current + hysteresis) from motor speed.
 *
 * @param speed_rpm          Operating speed (rpm).
 * @param iron_loss_at_rated Iron loss at rated speed (W, from datasheet).
 * @param rated_speed_rpm    Rated speed from datasheet (rpm).
 * @return                   Estimated iron loss (W).
 *
 * Knowledge Point: Iron loss estimation.
 *   P_iron ? f? (eddy current) + f (hysteresis)
 * Simplified as: P_iron ? P_iron_rated ? (?/?_rated)^1.6
 * Iron loss adds to total heat but is usually smaller than copper loss
 * in servo motors except at very high speeds.
 */
double thermal_iron_loss(double speed_rpm,
                          double iron_loss_at_rated,
                          double rated_speed_rpm);

/**
 * Compute total motor power loss.
 *
 * @param copper_loss_W  Copper/I?R losses (W).
 * @param iron_loss_W    Iron/core losses (W).
 * @param windage_loss_W Windage/friction losses (W, typically small).
 * @return               Total power dissipated as heat (W).
 */
double thermal_total_loss(double copper_loss_W,
                           double iron_loss_W,
                           double windage_loss_W);

/* =========================================================================
 * L5 -- Steady-State Thermal Analysis
 * ========================================================================= */

/**
 * Compute steady-state temperature rise using thermal resistance.
 *
 * @param total_loss_W     Total power loss (W).
 * @param r_th_total       Total thermal resistance winding-to-ambient (K/W).
 * @return                 Temperature rise above ambient (K).
 *
 * Knowledge Point: Steady-state thermal model (Ohm's law analog).
 *   ?T = P_loss ? R_th_total
 * This is the simplest and most widely used motor thermal sizing
 * check. The motor's R_th is usually provided in manufacturer data.
 */
double thermal_steady_state_rise(double total_loss_W, double r_th_total);

/**
 * Compute continuous torque capability after thermal de-rating
 * for ambient temperature above IEC standard 40?C.
 *
 * @param rated_torque_Nm   Torque at 40?C ambient (Nm).
 * @param ambient_temp_c    Actual ambient temperature (?C).
 * @param max_winding_temp_c Insulation class max temperature (?C).
 * @return                  De-rated continuous torque (Nm).
 *
 * Knowledge Point: Temperature derating per IEC 60034-1.
 * When ambient > 40?C, motor must be derated:
 *   T_derated = T_rated ? sqrt( (T_max - T_amb) / (T_max - 40) )
 * The sqrt reflects that torque ? current and heat ? I?.
 */
double thermal_derate_for_ambient(double rated_torque_Nm,
                                   double ambient_temp_c,
                                   double max_winding_temp_c);

/**
 * Compute torque derating for altitude (reduced convection cooling).
 *
 * @param rated_torque_Nm   Torque at sea level (Nm).
 * @param altitude_m        Installation altitude (m).
 * @return                  De-rated torque (Nm).
 *
 * Knowledge Point: Altitude derating.
 * Above 1000m, air density decreases ? convection cooling degrades.
 * Per IEC 60034-1: derate 1% per 100m above 1000m.
 *   T_derated = T_rated ? (1 - 0.01 ? max(0, (h - 1000)/100))
 */
double thermal_derate_for_altitude(double rated_torque_Nm,
                                    double altitude_m);

/**
 * Compute maximum allowable RMS current from insulation class.
 *
 * @param rated_current_Arms  Rated current at reference conditions (A).
 * @param ambient_temp_c      Actual ambient (?C).
 * @param insulation_class    Motor insulation class.
 * @return                    Maximum allowable RMS current (A).
 *
 * Knowledge Point: Current limit from thermal class.
 * The insulation class defines the maximum allowable winding temperature.
 * From this and the thermal resistance, the maximum continuous loss
 * and thus the maximum continuous current are determined:
 *   I_max = sqrt( (T_max - T_amb) / (R_th_total ? R_winding) )
 */
double thermal_max_continuous_current(double rated_current_Arms,
                                       double ambient_temp_c,
                                       insulation_class_t insulation_class);

/* =========================================================================
 * L5 -- Transient Thermal Analysis
 * ========================================================================= */

/**
 * Compute winding temperature after time t for a step power input
 * using the first-order thermal model.
 *
 * @param t_sec                   Time since power applied (s).
 * @param initial_temp_c          Initial winding temperature (?C).
 * @param ambient_temp_c          Ambient temperature (?C).
 * @param steady_state_rise_K     Steady-state temperature rise (K).
 * @param thermal_time_constant_s Thermal time constant (s).
 * @return                        Winding temperature at time t (?C).
 *
 * Knowledge Point: First-order thermal transient.
 *   T(t) = T_amb + ?T_ss ? (1 - exp(-t/?_th)) + (T_init - T_amb) ? exp(-t/?_th)
 *
 * ?_th is typically 10-60 minutes for servo motors. This function
 * models the warm-up curve and is essential for short-time/intermittent
 * duty cycle analysis (S2, S3 per IEC 60034-1).
 */
double thermal_transient_temp(double t_sec,
                               double initial_temp_c,
                               double ambient_temp_c,
                               double steady_state_rise_K,
                               double thermal_time_constant_s);

/**
 * Compute the time required to reach a target temperature.
 *
 * @param target_temp_c           Target winding temperature (?C).
 * @param initial_temp_c          Starting temperature (?C).
 * @param ambient_temp_c          Ambient (?C).
 * @param steady_state_rise_K     Final rise (K).
 * @param thermal_time_constant_s Time constant (s).
 * @return                        Time to reach target (s), or -1 if unreachable.
 *
 * Knowledge Point: Thermal time-to-temperature.
 * Inverting the exponential:
 *   t = -? ? ln(1 - (T_target - T_amb) / ?T_ss)
 * Useful for determining how long a motor can sustain an overload
 * before reaching insulation limit.
 */
double thermal_time_to_temperature(double target_temp_c,
                                    double initial_temp_c,
                                    double ambient_temp_c,
                                    double steady_state_rise_K,
                                    double thermal_time_constant_s);

/**
 * Compute temperature after a complete duty cycle using
 * the effective (RMS) loss method with thermal averaging.
 *
 * @param duty              Duty cycle profile with segment times.
 * @param rms_current_Arms  RMS current over cycle (A).
 * @param resistance_ohm    Winding resistance (?).
 * @param r_th_total        Total thermal resistance (K/W).
 * @param thermal_tau_sec   Thermal time constant (s).
 * @param ambient_temp_c    Ambient temperature (?C).
 * @return                  Predicted steady-state winding temperature (?C).
 *
 * Knowledge Point: RMS equivalent thermal loading.
 * Because the thermal time constant is typically >> cycle time,
 * the RMS loss (not peak loss) determines the steady-state temperature:
 *   T_ss = T_amb + I_rms? ? R ? R_th_total
 * This is why RMS torque is the fundamental sizing criterion.
 */
double thermal_temp_from_duty_cycle(const duty_cycle_profile_t *duty,
                                     double rms_current_Arms,
                                     double resistance_ohm,
                                     double r_th_total,
                                     double thermal_tau_sec,
                                     double ambient_temp_c);

/**
 * Initialize a thermal 2-node model from motor parameters.
 *
 * @param model                   Uninitialized model.
 * @param r_th_winding_housing    Winding-to-housing thermal resistance (K/W).
 * @param r_th_housing_ambient    Housing-to-ambient thermal resistance (K/W).
 * @param c_th_winding            Winding thermal capacitance (J/K).
 * @param c_th_housing            Housing thermal capacitance (J/K).
 * @param ambient_temp_c          Ambient temperature (?C).
 */
void thermal_2node_init(thermal_2node_model_t *model,
                         double r_th_winding_housing,
                         double r_th_housing_ambient,
                         double c_th_winding,
                         double c_th_housing,
                         double ambient_temp_c);

/**
 * Step the 2-node thermal model forward by one time step dt.
 *
 * @param model        Current thermal model (updated in place).
 * @param state        Temperature state (updated in place).
 * @param power_loss_W Current power dissipation (W).
 * @param dt_sec       Time step (s).
 *
 * Knowledge Point: Discrete-time thermal simulation using
 * forward Euler integration of the 2-node ODE:
 *   C_w ? dTw/dt = P_loss - (Tw - Th)/R_w-h
 *   C_h ? dTh/dt = (Tw - Th)/R_w-h - (Th - Ta)/R_h-a
 *
 * This provides more accurate transient response than the
 * 1st-order model when housing thermal mass is significant.
 */
void thermal_2node_step(thermal_2node_model_t *model,
                         thermal_state_t *state,
                         double power_loss_W,
                         double dt_sec);

/**
 * Compute the thermal utilization ratio: actual rise / allowable rise.
 *
 * @param actual_temp_rise_K    Computed temperature rise (K).
 * @param max_allowable_rise_K  Insulation limit minus ambient (K).
 * @return                      Utilization ratio (0-1 for safe operation).
 *
 * Knowledge Point: Thermal margin.
 *   utilization = ?T_actual / ?T_max_allowed
 * < 0.7: conservative, good margin
 * 0.7-0.9: acceptable, typical industrial design
 * 0.9-1.0: marginal, reduces motor life
 * > 1.0: over-temperature, motor failure risk
 */
double thermal_utilization_ratio(double actual_temp_rise_K,
                                  double max_allowable_rise_K);

/**
 * Compute the estimated motor life reduction due to temperature.
 * Based on the Arrhenius insulation aging model.
 *
 * @param actual_temp_c        Actual winding temperature (?C).
 * @param rated_temp_c         Rated/design temperature (?C).
 * @param insulation_class     Insulation class.
 * @return                     Life factor (1.0 = rated life, <1 = reduced).
 *
 * Knowledge Point: Insulation thermal aging (Arrhenius).
 * Each 10?C above rated halves insulation life (Montsinger's rule).
 *   life_factor = 2^((T_rated - T_actual) / 10)
 * This illustrates why thermal sizing is critical for reliability.
 *
 * Reference: IEEE Std 1-2000, IEC 60034-1 insulation aging
 */
double thermal_life_factor(double actual_temp_c,
                            double rated_temp_c,
                            insulation_class_t insulation_class);

#ifdef __cplusplus
}
#endif

#endif /* THERMAL_MODEL_H */
