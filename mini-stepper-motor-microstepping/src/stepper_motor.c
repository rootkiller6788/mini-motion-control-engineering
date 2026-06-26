/**
 * @file stepper_motor.c
 * @brief Stepper Motor Electromagnetic Model Implementation
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L1 Definitions, L2 Core Concepts, L4 Engineering Laws
 *
 * Implements the fundamental electromagnetic model of a 2-phase
 * hybrid stepper motor, including back-EMF computation, torque
 * generation, thermal estimation, and parameter validation.
 */

#include "stepper_motor.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Copper temperature coefficient of resistance [1/K] */
#define CU_TEMPCO                0.00393
/* Max physically plausible steps per revolution */
#define MAX_STEPS_PER_REV        4000
/* Minimum valid step angle */
#define MIN_STEP_ANGLE_DEG       0.001

/* ========================================================================
 * L1: Steps Per Revolution
 * ======================================================================== */

/**
 * stepper_steps_per_revolution: Compute full steps per revolution.
 *
 * Formula: N_steps = 360 / theta_step
 * e.g., for theta=1.8 deg: N = 360/1.8 = 200
 */
int stepper_steps_per_revolution(double step_angle_deg)
{
    if (step_angle_deg <= MIN_STEP_ANGLE_DEG || step_angle_deg > 360.0) {
        return -1;
    }
    double steps = 360.0 / step_angle_deg;
    if (steps < 1.0 || steps > MAX_STEPS_PER_REV) return -1;
    return (int)(steps + 0.5);
}

/* ========================================================================
 * L2: Mechanical-Electrical Angle Conversion
 * ======================================================================== */

/**
 * stepper_mech_to_elec_angle: Mechanical to electrical angle.
 *
 * For a 2-phase hybrid stepper with N_r rotor teeth, one mechanical
 * revolution contains N_r electrical cycles:
 *   theta_elec = N_r * theta_mech
 *
 * Typical 1.8 deg hybrid has 50 rotor teeth:
 *   1 mech rev = 50 elec cycles = 200 full steps (4 steps per elec cycle)
 */
double stepper_mech_to_elec_angle(double mech_angle_rad, uint8_t num_rotor_teeth)
{
    if (num_rotor_teeth == 0) return 0.0;
    /* Normalize mechanical angle to [0, 2*PI) */
    double norm_mech = fmod(mech_angle_rad, 2.0 * M_PI);
    if (norm_mech < 0.0) norm_mech += 2.0 * M_PI;
    double elec = norm_mech * num_rotor_teeth;
    return fmod(elec, 2.0 * M_PI);
}

double stepper_elec_to_mech_angle(double elec_angle_rad, uint8_t num_rotor_teeth)
{
    if (num_rotor_teeth == 0) return 0.0;
    return elec_angle_rad / num_rotor_teeth;
}

/* ========================================================================
 * L4: Back-EMF Computation
 * ======================================================================== */

/**
 * stepper_compute_back_emf: Compute phase back-EMF.
 *
 * For a sinusoidal back-EMF motor:
 *   BEMF_a = -K_e * omega_mech * sin(theta_elec)
 *   BEMF_b =  K_e * omega_mech * cos(theta_elec)
 *
 * Derivation: The flux linkage is lambda_a = -K_e * cos(theta_elec) / N_r.
 * Back-EMF is d(lambda)/dt = omega_elec * d(lambda)/d(theta_elec)
 *   = (N_r * omega_mech) * K_e/N_r * sin(theta_elec) = K_e * omega_mech * sin(theta_elec)
 * But by convention for 2-phase steppers, we use the above convention.
 *
 * Reference: Hughes & Drury, Section 10.4
 */
int stepper_compute_back_emf(double omega_mech, double theta_elec,
                              double ke_vs_rad, double *bemf_a, double *bemf_b)
{
    if (bemf_a == NULL || bemf_b == NULL) return -1;
    if (ke_vs_rad < 0.0) return -1;

    (void)omega_mech; /* used directly, K_e accounts for gearing */
    *bemf_a = -ke_vs_rad * omega_mech * sin(theta_elec);
    *bemf_b =  ke_vs_rad * omega_mech * cos(theta_elec);

    return 0;
}

/* ========================================================================
 * L4: Electromagnetic Torque
 * ======================================================================== */

/**
 * stepper_compute_torque: Compute instantaneous torque.
 *
 * For a 2-phase stepper, the electromagnetic torque is:
 *   T = K_t * (-i_a * sin(theta_elec) + i_b * cos(theta_elec))
 *
 * This is derived from the co-energy principle:
 *   T = d(W_co)/d(theta_mech) = i_a * d(lambda_a)/d(theta_mech) + i_b * d(lambda_b)/d(theta_mech)
 *
 * With flux linkage: lambda_a = K_e/N_r * cos(N_r * theta_mech)
 *                    lambda_b = K_e/N_r * sin(N_r * theta_mech)
 *
 * For a 2-phase motor, K_t = K_e (in SI units).
 *
 * Maximum torque occurs when the current vector leads the rotor
 * by 90 electrical degrees: T_max = K_t * I_peak.
 *
 * Reference: Athani (1997), Ch.4; Hughes & Drury (2013), Ch.10
 */
double stepper_compute_torque(double i_a, double i_b, double theta_elec,
                               double kt_nm_a)
{
    double sin_t = sin(theta_elec);
    double cos_t = cos(theta_elec);
    return kt_nm_a * (-i_a * sin_t + i_b * cos_t);
}

/* ========================================================================
 * L4: Phase Voltage Equation
 * ======================================================================== */

/**
 * stepper_phase_voltage: Compute terminal voltage.
 *
 * V_ph = R*i + L*di/dt + BEMF
 *
 * This is the fundamental voltage balance equation for each phase.
 * For PWM current control, this determines the required duty cycle.
 *
 * In microstepping, di/dt is the rate of change of the sinusoidal
 * current reference:
 *   di_a/dt = -I_peak * omega_elec * sin(theta_elec)
 *   di_b/dt =  I_peak * omega_elec * cos(theta_elec)
 */
double stepper_phase_voltage(double current_a, double current_derivative_as,
                              double resistance_ohm, double inductance_h,
                              double bemf_v)
{
    return resistance_ohm * current_a +
           inductance_h * current_derivative_as +
           bemf_v;
}

/* ========================================================================
 * L2: Holding Torque
 * ======================================================================== */

/**
 * stepper_holding_torque: Compute static holding torque.
 *
 * When both phases are energized at rated current with the rotor
 * at the detent position, the holding torque is approximately:
 *   T_hold = K_t * I_rated * sqrt(2)  (both phases at I_rated)
 *
 * More precisely, at the stable equilibrium, both phases contribute:
 *   T_hold = K_t * I_peak  (where I_peak = I_rated * sqrt(2) for RMS)
 *
 * So: T_hold = K_t * I_rated * sqrt(2)
 */
double stepper_holding_torque(double kt_nm_a, double rated_current_a)
{
    return kt_nm_a * rated_current_a * sqrt(2.0);
}

/* ========================================================================
 * L4: Thermal Estimation
 * ======================================================================== */

/**
 * stepper_estimate_winding_temp: Estimate temperature from resistance.
 *
 * Copper resistivity increases linearly with temperature:
 *   R(T) = R(T0) * (1 + alpha * (T - T0))
 *
 * Solving for T:
 *   T = T0 + (R(T) - R(T0)) / (alpha * R(T0))
 *
 * alpha_Cu = 0.00393 K^-1 (for pure copper at 20 deg C)
 *
 * This method is used for sensorless temperature monitoring
 * in stepper drivers that measure phase resistance.
 *
 * Reference: IEC 60034-1, NEMA MG 1-12.46
 */
double stepper_estimate_winding_temp(double resistance_at_temp,
                                      double resistance_at_t0,
                                      double t0_c)
{
    if (resistance_at_t0 <= 0.0) return -999.0;
    double delta_r = resistance_at_temp - resistance_at_t0;
    return t0_c + delta_r / (CU_TEMPCO * resistance_at_t0);
}

/* ========================================================================
 * L4: Speed Limits
 * ======================================================================== */

/**
 * stepper_max_speed_rads: Maximum no-load speed.
 *
 * At maximum speed, the back-EMF equals the available supply voltage
 * minus the resistive voltage drop at rated current:
 *   omega_max = (V_supply - I_rated * R) / K_e
 *
 * This is the theoretical no-load speed. In practice, torque
 * requirements and L/R time constants further limit speed.
 */
double stepper_max_speed_rads(double supply_voltage_v, double ke_vs_rad,
                               double phase_resistance, double rated_current_a)
{
    if (ke_vs_rad <= 0.0) return -1.0;
    double v_available = supply_voltage_v - rated_current_a * phase_resistance;
    if (v_available <= 0.0) return 0.0;
    return v_available / ke_vs_rad;
}

/* ========================================================================
 * L4: Pull-Out Torque Curve
 * ======================================================================== */

/**
 * stepper_pullout_torque: Pull-out torque at speed.
 *
 * Simplified model accounting for L/R time constant:
 *
 *   T_pullout(omega) = T_hold * ------------ 1 ------------
 *                              sqrt(1 + (omega * L / R)^2)
 *
 * This captures the first-order effect of phase inductance
 * limiting the rate of current change at higher speeds.
 *
 * At speed omega, the electrical time constant L/R reduces
 * the effective current magnitude by 1/sqrt(1 + (omega*L/R)^2).
 *
 * Reference: Athani (1997), Section 5.3 - Dynamic Torque Characteristics
 */
double stepper_pullout_torque(double omega_rads, double holding_torque_nm,
                               double max_speed_rads, double phase_inductance,
                               double phase_resistance)
{
    if (max_speed_rads <= 0.0) return holding_torque_nm;

    /* Speed ratio */
    double omega_ratio = fabs(omega_rads) / max_speed_rads;

    /* L/R time constant effect */
    double tau_elec = phase_resistance > 1e-9 ?
                      phase_inductance / phase_resistance : 0.0;
    double lr_factor = 1.0 / sqrt(1.0 + omega_rads * omega_rads * tau_elec * tau_elec);

    /* Combined reduction */
    double torque = holding_torque_nm * (1.0 - omega_ratio) * lr_factor;
    if (torque < 0.0) torque = 0.0;
    return torque;
}

/* ========================================================================
 * L3: Microsteps Per Revolution
 * ======================================================================== */

uint32_t stepper_microsteps_per_revolution(uint16_t full_steps_per_rev,
                                            uint16_t microstep_resolution)
{
    if (full_steps_per_rev == 0) return 0;
    if (microstep_resolution == 0) microstep_resolution = 1;
    return (uint32_t)full_steps_per_rev * microstep_resolution;
}

/* ========================================================================
 * L1: Parameter Initialization
 * ======================================================================== */

/**
 * stepper_motor_params_init_nema17: Default NEMA 17 hybrid stepper.
 *
 * Typical values for a common 1.8 deg NEMA 17 bipolar stepper
 * used in 3D printers, CNC routers, and small automation
 * (e.g., Prusa i3, Ender-3, Shapeoko).
 */
void stepper_motor_params_init_nema17(stepper_motor_params_t *params)
{
    if (params == NULL) return;
    memset(params, 0, sizeof(*params));

    params->motor_type = STEPPER_TYPE_HYBRID;
    params->winding = STEPPER_WINDING_BIPOLAR;
    params->nema_size = NEMA_17;
    strncpy(params->manufacturer, "Generic", sizeof(params->manufacturer) - 1);
    strncpy(params->model_number, "17HS4401", sizeof(params->model_number) - 1);

    params->step_angle_deg = 1.8;
    params->full_steps_per_rev = 200;
    params->num_rotor_teeth = 50;
    params->num_stator_poles = 8;

    params->phase_resistance_ohm = 1.65;
    params->phase_inductance_h = 2.8e-3;
    params->rated_current_a = 1.68;
    params->peak_current_a = 1.68 * sqrt(2.0);
    params->back_emf_const_vs_rad = 0.189;
    params->torque_constant_nm_a = 0.189;

    params->holding_torque_nm = 0.45;
    params->detent_torque_nm = 0.022;
    params->rotor_inertia_kgm2 = 5.4e-6;
    params->viscous_damping = 1e-6;

    params->insulation = INSULATION_CLASS_B;
    params->max_winding_temp_c = 130.0;
    params->thermal_resistance_cw = 5.5;
    params->thermal_time_constant_s = 600.0;

    params->max_speed_rpm = 3000;
    params->max_acceleration_radss = 5000.0;
    params->max_power_w = 30.0;
    params->rotor_position_min_rad = -1e6;
    params->rotor_position_max_rad = 1e6;
}

/**
 * stepper_motor_params_init_nema23: Default NEMA 23 hybrid stepper.
 *
 * NEMA 23 motors are widely used in CNC machines (Haas, Tormach),
 * pick-and-place machines, and larger 3D printers.
 */
void stepper_motor_params_init_nema23(stepper_motor_params_t *params)
{
    if (params == NULL) return;
    memset(params, 0, sizeof(*params));

    params->motor_type = STEPPER_TYPE_HYBRID;
    params->winding = STEPPER_WINDING_BIPOLAR;
    params->nema_size = NEMA_23;
    strncpy(params->manufacturer, "Generic", sizeof(params->manufacturer) - 1);
    strncpy(params->model_number, "23HS8430", sizeof(params->model_number) - 1);

    params->step_angle_deg = 1.8;
    params->full_steps_per_rev = 200;
    params->num_rotor_teeth = 50;
    params->num_stator_poles = 8;

    params->phase_resistance_ohm = 0.9;
    params->phase_inductance_h = 3.6e-3;
    params->rated_current_a = 2.8;
    params->peak_current_a = 2.8 * sqrt(2.0);
    params->back_emf_const_vs_rad = 0.318;
    params->torque_constant_nm_a = 0.318;

    params->holding_torque_nm = 1.26;
    params->detent_torque_nm = 0.04;
    params->rotor_inertia_kgm2 = 3.0e-5;
    params->viscous_damping = 2e-6;

    params->insulation = INSULATION_CLASS_F;
    params->max_winding_temp_c = 155.0;
    params->thermal_resistance_cw = 3.2;
    params->thermal_time_constant_s = 900.0;

    params->max_speed_rpm = 2000;
    params->max_acceleration_radss = 3000.0;
    params->max_power_w = 80.0;
    params->rotor_position_min_rad = -1e6;
    params->rotor_position_max_rad = 1e6;
}

/* ========================================================================
 * L4: Parameter Validation
 * ======================================================================== */

/**
 * stepper_validate_params: Check physical consistency.
 *
 * Validates:
 *   1. Step angle and rotor teeth consistency: steps_rev * step_angle == 360
 *   2. K_e ≈ K_t for SI units (within 20%)
 *   3. Holding torque ≈ K_t * I_rated * sqrt(2)
 *   4. Phase resistance and inductance are positive
 *   5. Temperature limits are physically plausible
 *
 * Returns: 0 = valid, -1 = invalid
 *          bit 0 = step angle mismatch
 *          bit 1 = K_e/K_t mismatch
 *          bit 2 = holding torque mismatch
 *          bit 3 = negative parameters
 *          bit 4 = temperature range invalid
 */
int stepper_validate_params(const stepper_motor_params_t *params)
{
    if (params == NULL) return -1;

    int warnings = 0;

    /* Check steps per revolution consistency */
    int computed_steps = stepper_steps_per_revolution(params->step_angle_deg);
    if (computed_steps > 0 && abs(computed_steps - (int)params->full_steps_per_rev) > 5) {
        warnings |= 1;
    }

    /* Check K_e ≈ K_t (equal in SI units for ideal motor) */
    if (params->torque_constant_nm_a > 0 && params->back_emf_const_vs_rad > 0) {
        double ratio = params->torque_constant_nm_a / params->back_emf_const_vs_rad;
        if (ratio < 0.8 || ratio > 1.2) {
            warnings |= 2;
        }
    }

    /* Check holding torque accuracy */
    double expected_th = stepper_holding_torque(params->torque_constant_nm_a,
                                                 params->rated_current_a);
    if (params->holding_torque_nm > 0) {
        double ratio_t = params->holding_torque_nm / expected_th;
        if (ratio_t < 0.5 || ratio_t > 2.0) {
            warnings |= 4;
        }
    }

    /* Negative values check */
    if (params->phase_resistance_ohm < 0 || params->phase_inductance_h < 0 ||
        params->rated_current_a < 0 || params->holding_torque_nm < 0) {
        warnings |= 8;
    }

    /* Temperature range */
    if (params->max_winding_temp_c < 50.0 || params->max_winding_temp_c > 250.0) {
        warnings |= 16;
    }

    return (warnings > 0) ? -(warnings) : 0;
}

/* ========================================================================
 * L2: State Initialization
 * ======================================================================== */

void stepper_motor_state_init(stepper_motor_state_t *state,
                               uint16_t microstep_res,
                               uint16_t full_steps_rev)
{
    if (state == NULL) return;
    memset(state, 0, sizeof(*state));
    state->microstep_resolution = (microstep_res > 0) ? microstep_res : 1;
    state->microsteps_per_rev = stepper_microsteps_per_revolution(
        full_steps_rev, state->microstep_resolution);
}