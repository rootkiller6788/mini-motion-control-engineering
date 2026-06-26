/**
 * @file stepper_motor.h
 * @brief Stepper Motor Core Definitions
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L1 Definitions, L2 Core Concepts, L4 Engineering Laws
 *
 * Core Equations:
 *   Phase voltage: V_ph = R*i + L*di/dt + K_e*omega*sin(theta_el)
 *   Torque: T = -K_t*(i_a*sin(theta_el) - i_b*cos(theta_el))
 *   Holding torque: T_h = K_t * I_rated * sqrt(2) for 2-phase
 *
 * Reference: Hughes & Drury, Electric Motors and Drives (2013)
 *            Athani, Stepper Motors (1997), NEMA MG 1-2016
 * Curriculum: MIT 2.171, Berkeley EE C128, Stanford ENGR205
 */

#ifndef STEPPER_MOTOR_H
#define STEPPER_MOTOR_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * L1: Stepper Motor Type Definitions
 * ======================================================================== */

/** Stepper motor construction types */
typedef enum {
    STEPPER_TYPE_PERMANENT_MAGNET = 0,
    STEPPER_TYPE_VARIABLE_RELUCTANCE = 1,
    STEPPER_TYPE_HYBRID = 2,
    STEPPER_TYPE_DISC_MAGNET = 3,
    STEPPER_TYPE_LINEAR = 4
} stepper_motor_type_t;

/** Winding configuration */
typedef enum {
    STEPPER_WINDING_BIPOLAR = 0,
    STEPPER_WINDING_UNIPOLAR_6WIRE = 1,
    STEPPER_WINDING_UNIPOLAR_8WIRE = 2
} stepper_winding_type_t;

/** NEMA standard frame sizes */
typedef enum {
    NEMA_08 = 8, NEMA_11 = 11, NEMA_14 = 14, NEMA_17 = 17,
    NEMA_23 = 23, NEMA_24 = 24, NEMA_34 = 34, NEMA_42 = 42
} nema_frame_size_t;

/** Insulation class per NEMA MG 1 / IEC 60085 */
typedef enum {
    INSULATION_CLASS_A = 0, INSULATION_CLASS_B = 1,
    INSULATION_CLASS_F = 2, INSULATION_CLASS_H = 3
} insulation_class_t;

/* L1: Physical Constants and Standard Parameters */

#define STEP_ANGLE_1_8_DEG    1.8
#define STEP_ANGLE_0_9_DEG    0.9
#define STEP_ANGLE_0_72_DEG   0.72
#define STEP_ANGLE_7_5_DEG    7.5
#define STEP_ANGLE_15_DEG     15.0

#define STEPS_PER_REV_1_8     200
#define STEPS_PER_REV_0_9     400
#define STEPS_PER_REV_0_72    500

#define MICROSTEP_FULL        1
#define MICROSTEP_HALF        2
#define MICROSTEP_QUARTER     4
#define MICROSTEP_8TH         8
#define MICROSTEP_16TH        16
#define MICROSTEP_32ND        32
#define MICROSTEP_64TH        64
#define MICROSTEP_128TH       128
#define MICROSTEP_256TH       256

#define MICROSTEP_MAX_RES     256
#define EL_DEG_PER_FULL_STEP  90.0

#define NEMA17_RATED_CURRENT_A   1.68
#define NEMA17_PHASE_RESISTANCE  1.65
#define NEMA17_PHASE_INDUCTANCE  2.8e-3
#define NEMA17_HOLDING_TORQUE    0.45
#define NEMA17_DETENT_TORQUE     0.022
#define NEMA17_ROTOR_INERTIA     5.4e-6
#define NEMA17_MAX_RPM           3000

#define NEMA23_RATED_CURRENT_A   2.8
#define NEMA23_PHASE_RESISTANCE  0.9
#define NEMA23_PHASE_INDUCTANCE  3.6e-3
#define NEMA23_HOLDING_TORQUE    1.26
#define NEMA23_ROTOR_INERTIA     3.0e-5

/* ========================================================================
 * L1: Stepper Motor Parameter Structure
 * ======================================================================== */

typedef struct {
    stepper_motor_type_t   motor_type;
    stepper_winding_type_t winding;
    nema_frame_size_t      nema_size;
    uint32_t               serial_number;
    char                   manufacturer[32];
    char                   model_number[32];

    double   step_angle_deg;
    uint16_t full_steps_per_rev;
    uint8_t  num_rotor_teeth;
    uint8_t  num_stator_poles;

    double phase_resistance_ohm;
    double phase_inductance_h;
    double rated_current_a;
    double peak_current_a;
    double back_emf_const_vs_rad;
    double torque_constant_nm_a;

    double holding_torque_nm;
    double detent_torque_nm;
    double rotor_inertia_kgm2;
    double viscous_damping;

    insulation_class_t insulation;
    double max_winding_temp_c;
    double thermal_resistance_cw;
    double thermal_time_constant_s;

    double max_speed_rpm;
    double max_acceleration_radss;
    double max_power_w;
    double rotor_position_min_rad;
    double rotor_position_max_rad;
} stepper_motor_params_t;

/* ========================================================================
 * L2: Motor State and Command Structures
 * ======================================================================== */

typedef struct {
    double rotor_angle_rad;
    double rotor_angle_elec_rad;
    double rotor_velocity_rads;
    double rotor_acceleration_radss;

    double phase_a_current_a;
    double phase_b_current_a;
    double phase_a_voltage_v;
    double phase_b_voltage_v;

    double torque_nm;
    double back_emf_a_v;
    double back_emf_b_v;
    double electrical_power_w;
    double mechanical_power_w;

    double winding_temperature_c;
    double ambient_temperature_c;

    int32_t  microstep_position;
    uint32_t microsteps_per_rev;
    uint16_t microstep_resolution;
} stepper_motor_state_t;

typedef struct {
    double phase_a_current_a;
    double phase_b_current_a;
    double electrical_angle_rad;
    double current_magnitude_a;
} microstep_current_cmd_t;

/* ========================================================================
 * L4: Core Motor Model API
 * ======================================================================== */

int stepper_steps_per_revolution(double step_angle_deg);

double stepper_mech_to_elec_angle(double mech_angle_rad, uint8_t num_rotor_teeth);

double stepper_elec_to_mech_angle(double elec_angle_rad, uint8_t num_rotor_teeth);

int stepper_compute_back_emf(double omega_mech, double theta_elec,
                              double ke_vs_rad, double *bemf_a, double *bemf_b);

double stepper_compute_torque(double i_a, double i_b, double theta_elec,
                               double kt_nm_a);

double stepper_phase_voltage(double current_a, double current_derivative_as,
                              double resistance_ohm, double inductance_h,
                              double bemf_v);

double stepper_holding_torque(double kt_nm_a, double rated_current_a);

double stepper_estimate_winding_temp(double resistance_at_temp,
                                      double resistance_at_t0, double t0_c);

double stepper_max_speed_rads(double supply_voltage_v, double ke_vs_rad,
                               double phase_resistance, double rated_current_a);

double stepper_pullout_torque(double omega_rads, double holding_torque_nm,
                               double max_speed_rads, double phase_inductance,
                               double phase_resistance);

uint32_t stepper_microsteps_per_revolution(uint16_t full_steps_per_rev,
                                            uint16_t microstep_resolution);

void stepper_motor_params_init_nema17(stepper_motor_params_t *params);

void stepper_motor_params_init_nema23(stepper_motor_params_t *params);

int stepper_validate_params(const stepper_motor_params_t *params);

void stepper_motor_state_init(stepper_motor_state_t *state,
                               uint16_t microstep_res,
                               uint16_t full_steps_rev);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_MOTOR_H */