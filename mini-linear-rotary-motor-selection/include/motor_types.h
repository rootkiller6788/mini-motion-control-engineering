/**
 * @file    motor_types.h
 * @brief   Linear and Rotary Motor Type Definitions -- L1/L2
 *
 * Comprehensive type system for motor selection in motion control
 * applications. Covers linear motors (iron-core, ironless, tubular),
 * rotary motors (PMSM, BLDC, induction, stepper, brushed DC), and
 * all fundamental motor parameters required for sizing and selection.
 *
 * Knowledge Mapping:
 *   L1 (Definitions):
 *     - Linear motor: iron-core, ironless (U-channel), tubular
 *     - Rotary motor: PMSM, BLDC, AC induction, stepper, brushed DC, torque motor
 *     - Motor constants: Kt (torque/force constant), Ke (back-EMF constant)
 *     - Winding parameters: R (resistance), L (inductance)
 *     - Mechanical parameters: rotor inertia, thermal resistance, mass
 *     - Encoder/resolver types for servo motors
 *     - Motor frame sizes: NEMA, IEC, metric flange
 *   L2 (Core Concepts):
 *     - Motor torque-speed curve
 *     - Continuous vs intermittent duty zones
 *     - Thermal limit and current derating
 *     - Winding insulation class (B, F, H)
 *     - IP protection ratings
 *     - Feedback resolution and velocity ripple
 *     - Direct drive vs geared configurations
 *
 * References:
 *   "Electric Motors and Drives" -- Hughes & Drury (2013)
 *   "Permanent Magnet Synchronous and Brushless DC Motor Drives" -- Krishnan (2010)
 *   "Linear Electric Machines, Drives, and MAGLEVs" -- Boldea (2013)
 *   IEC 60034-1: Rotating Electrical Machines -- Rating and Performance
 *   NEMA MG 1: Motors and Generators
 */

#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Motor Type Enumerations
 * ========================================================================= */

/** Linear motor topology classification */
typedef enum {
    LINEAR_MOTOR_IRON_CORE        = 0,
    LINEAR_MOTOR_IRONLESS         = 1,
    LINEAR_MOTOR_TUBULAR          = 2,
    LINEAR_MOTOR_VOICE_COIL       = 3,
    LINEAR_MOTOR_PIEZO            = 4,
    LINEAR_MOTOR_INDUCTION        = 5
} linear_motor_type_t;

/** Rotary motor technology classification */
typedef enum {
    ROTARY_MOTOR_PMSM             = 0,
    ROTARY_MOTOR_BLDC             = 1,
    ROTARY_MOTOR_DC_BRUSHED       = 2,
    ROTARY_MOTOR_AC_INDUCTION     = 3,
    ROTARY_MOTOR_STEPPER_PM       = 4,
    ROTARY_MOTOR_STEPPER_VR       = 5,
    ROTARY_MOTOR_STEPPER_HYBRID   = 6,
    ROTARY_MOTOR_TORQUE_DIRECT    = 7,
    ROTARY_MOTOR_SYNCH_RELUCTANCE = 8,
    ROTARY_MOTOR_CORE_BRUSHLESS   = 9
} rotary_motor_type_t;

/** Motor winding/insulation thermal class (IEC 60034-1 / NEMA MG 1) */
typedef enum {
    INSULATION_CLASS_A  = 0,
    INSULATION_CLASS_B  = 1,
    INSULATION_CLASS_F  = 2,
    INSULATION_CLASS_H  = 3,
    INSULATION_CLASS_C  = 4
} insulation_class_t;

/** Motor feedback device type */
typedef enum {
    FEEDBACK_NONE               = 0,
    FEEDBACK_INCREMENTAL_ENCODER = 1,
    FEEDBACK_ABSOLUTE_ENCODER   = 2,
    FEEDBACK_RESOLVER           = 3,
    FEEDBACK_HALL_SENSORS       = 4,
    FEEDBACK_TAMAGAWA_ABS       = 5,
    FEEDBACK_SIN_COS_ENCODER    = 6,
    FEEDBACK_MAGNETIC_ENCODER   = 7
} feedback_device_t;

/** IP (Ingress Protection) rating category (IEC 60529) */
typedef enum {
    IP_RATING_NONE        = 0,
    IP_RATING_IP40        = 1,
    IP_RATING_IP54        = 2,
    IP_RATING_IP65        = 3,
    IP_RATING_IP67        = 4,
    IP_RATING_IP69K       = 5
} ip_rating_t;

/** Motor duty cycle type (IEC 60034-1) */
typedef enum {
    DUTY_S1_CONTINUOUS       = 0,
    DUTY_S2_SHORT_TIME       = 1,
    DUTY_S3_INTERMITTENT     = 2,
    DUTY_S4_INTERMITTENT_START = 3,
    DUTY_S5_INTERMITTENT_BRAKE = 4,
    DUTY_S6_CONTINUOUS_PERIODIC = 5,
    DUTY_S7_CONTINUOUS_START_BRAKE = 6,
    DUTY_S8_CONTINUOUS_SPEED_CHANGE = 7,
    DUTY_S9_NONPERIODIC       = 8
} duty_cycle_type_t;

/** Motor mounting configuration (IEC 60034-7) */
typedef enum {
    MOUNTING_IM_B3_FOOT       = 0,
    MOUNTING_IM_B5_FLANGE     = 1,
    MOUNTING_IM_B14_FACE      = 2,
    MOUNTING_IM_V1_VERTICAL   = 3,
    MOUNTING_IM_V3_VERTICAL   = 4,
    MOUNTING_IM_B35_FOOT_FLANGE = 5
} motor_mounting_t;

/** Cooling method (IC code per IEC 60034-6) */
typedef enum {
    COOLING_IC00_NONE         = 0,
    COOLING_IC01_SELF_VENT    = 1,
    COOLING_IC06_FORCED_AIR   = 2,
    COOLING_IC71_WATER_JACKET = 3,
    COOLING_IC416_TE_FORCED   = 4,
    COOLING_IC410_TENV        = 5
} motor_cooling_t;

/* =========================================================================
 * L1 -- Motor Parameter Structures
 * ========================================================================= */

/**
 * @brief Electrical parameters common to all motor types.
 */
typedef struct {
    double winding_resistance_ohm;
    double winding_inductance_mH;
    double torque_constant_Nm_per_A;
    double back_emf_constant_Vpk_per_krpm;
    double back_emf_constant_Vrms_per_rads;
    double motor_constant_Nm_per_sqrtW;
    double rated_current_Arms;
    double peak_current_Arms;
    double rated_voltage_Vrms;
    double max_bus_voltage_Vdc;
    double pole_pairs;
    double electrical_time_constant_ms;
} motor_electrical_params_t;

/**
 * @brief Mechanical parameters for rotary motors.
 */
typedef struct {
    double rotor_inertia_kgcm2;
    double rotor_inertia_kgm2;
    double max_speed_rpm;
    double rated_speed_rpm;
    double rated_torque_Nm;
    double peak_torque_Nm;
    double static_friction_torque_Nm;
    double viscous_damping_Nm_per_rpm;
    double thermal_resistance_Rth;
    double thermal_time_constant_sec;
    double max_winding_temp_c;
    double motor_mass_kg;
    double shaft_diameter_mm;
    double nema_frame_size;
    insulation_class_t insulation;
    motor_mounting_t mounting;
    motor_cooling_t cooling;
    ip_rating_t ip_rating;
    feedback_device_t feedback;
    uint32_t encoder_counts_per_rev;
} rotary_mechanical_params_t;

/**
 * @brief Mechanical parameters for linear motors.
 */
typedef struct {
    double forcer_mass_kg;
    double stator_mass_per_meter_kg;
    double continuous_force_N;
    double peak_force_N;
    double force_constant_N_per_Arms;
    double back_emf_constant_V_per_ms;
    double max_speed_mps;
    double max_acceleration_mps2;
    double cogging_force_N;
    double magnetic_pitch_mm;
    double attractive_force_N;
    double thermal_resistance_Rth;
    double thermal_time_constant_sec;
    double max_winding_temp_c;
    double forcer_width_mm;
    double forcer_length_mm;
    double air_gap_mm;
    linear_motor_type_t motor_type;
    insulation_class_t insulation;
    ip_rating_t ip_rating;
    feedback_device_t feedback;
    double encoder_resolution_um;
} linear_mechanical_params_t;

/**
 * @brief Catalog entry for a specific rotary motor model.
 */
typedef struct {
    char manufacturer[32];
    char model_number[32];
    char series[32];
    rotary_motor_type_t motor_type;
    motor_electrical_params_t electrical;
    rotary_mechanical_params_t mechanical;
    double cost_factor;
    double weight_kg;
    double length_mm;
    double diameter_mm;
    bool has_holding_brake;
    bool has_thermal_sensor;
    uint16_t year_introduced;
} rotary_motor_catalog_entry_t;

/**
 * @brief Catalog entry for a specific linear motor model.
 */
typedef struct {
    char manufacturer[32];
    char model_number[32];
    char series[32];
    linear_motor_type_t motor_type;
    motor_electrical_params_t electrical;
    linear_mechanical_params_t mechanical;
    double cost_factor;
    double total_forcer_mass_kg;
    double stator_segment_length_mm;
    double max_stator_length_mm;
    bool has_water_cooling;
    bool has_thermal_sensor;
    uint16_t year_introduced;
} linear_motor_catalog_entry_t;

/**
 * @brief Application-specific load parameters.
 */
typedef struct {
    double move_distance_mm;
    double max_velocity_mps;
    double max_acceleration_mps2;
    double acceleration_time_sec;
    double constant_velocity_time_sec;
    double deceleration_time_sec;
    double dwell_time_sec;
    double cycle_time_sec;
    double payload_mass_kg;
    double mechanism_mass_kg;
    double load_inertia_kgcm2;
    double external_force_N;
    double friction_coefficient;
    double viscous_friction_N_per_mps;
    double gravity_angle_deg;
    double efficiency;
    bool is_rotary;
    double ballscrew_lead_mm;
    double ballscrew_diameter_mm;
    double ballscrew_length_mm;
    double ballscrew_efficiency;
    double gearbox_ratio;
    double gearbox_inertia_kgcm2;
    double gearbox_efficiency;
    double coupling_inertia_kgcm2;
    double belt_pulley_radius_mm;
    double ambient_temp_c;
    double altitude_m;
    bool vacuum_environment;
    bool cleanroom_environment;
} load_parameters_t;

/**
 * @brief Result of motor sizing computation.
 */
typedef struct {
    double rms_torque_Nm;
    double peak_torque_Nm;
    double continuous_torque_at_speed_Nm;
    double rms_force_N;
    double peak_force_N;
    double rms_current_Arms;
    double peak_current_Arms;
    double reflected_load_inertia_kgcm2;
    double total_system_inertia_kgcm2;
    double inertia_ratio;
    bool inertia_match_ok;
    double operating_speed_rpm;
    double speed_torque_margin_pct;
    bool speed_torque_ok;
    double estimated_temp_rise_c;
    double thermal_margin_pct;
    bool thermal_ok;
    double safety_factor;
    bool motor_selection_pass;
    char failure_reason[128];
} motor_sizing_result_t;

/**
 * @brief Motor selection algorithm configuration.
 */
typedef struct {
    double min_inertia_ratio;
    double max_inertia_ratio;
    double min_thermal_margin_pct;
    double min_speed_torque_margin_pct;
    double derating_for_altitude;
    double derating_for_ambient_temp;
    bool enforce_nema_mounting;
    bool prefer_low_cost;
    bool prefer_low_inertia;
    bool allow_overload;
    double overload_factor;
} motor_selection_config_t;

/* =========================================================================
 * L1 -- Convenience Constants (IEC 60034 / Motor Engineering)
 * ========================================================================= */

#define INSULATION_MAX_TEMP_CLASS_A    105.0
#define INSULATION_MAX_TEMP_CLASS_B    130.0
#define INSULATION_MAX_TEMP_CLASS_F    155.0
#define INSULATION_MAX_TEMP_CLASS_H    180.0
#define AMBIENT_REFERENCE_TEMP          40.0

#define ALTITUDE_DERATE_PER_100M        0.01
#define TEMP_DERATE_PER_DEGREE_ABOVE_40 0.02

#define INERTIA_RATIO_SERVO_HIGH_DYN    3.0
#define INERTIA_RATIO_SERVO_STANDARD    5.0
#define INERTIA_RATIO_SERVO_RELAXED     10.0
#define INERTIA_RATIO_STEPPER           1.0
#define INERTIA_RATIO_DIRECT_DRIVE      100.0

#define GRAVITY_ACCEL_MPSS              9.80665
#define STEEL_DENSITY_KG_PER_M3         7850.0
#define ALUMINUM_DENSITY_KG_PER_M3      2700.0
#define COPPER_RESISTIVITY_TEMPCO       0.00393

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TYPES_H */
