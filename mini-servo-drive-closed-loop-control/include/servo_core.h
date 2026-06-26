/**
 * @file servo_core.h
 * @brief Core servo drive closed-loop control definitions and structures
 *
 * Knowledge Coverage:
 *   L1 (Definitions): Servo motor types, operating modes (CiA 402),
 *       encoder types, servo drive state machine, motion profiles
 *   L2 (Core Concepts): Cascaded loop architecture, feedback resolution,
 *       bandwidth hierarchy (current > velocity > position), FOC principle
 *   L4 (Standards): IEC 61800-7-2 CiA 402 drive profile, IEC 61800-5-2
 *
 * Reference Curriculum:
 *   MIT 2.171 Digital Control - servo loop discretization
 *   Berkeley ME233 Advanced Control - cascaded control architecture
 *   Hughes & Drury, Electric Motors and Drives (2013)
 *
 * Servo Drive Architecture:
 *   Position Loop (outer, 50-200 Hz)
 *     -> Velocity Loop (middle, 200-800 Hz)
 *       -> Current Loop (inner, 1-5 kHz)
 *         -> PWM Inverter -> Motor
 *   Bandwidth rule: outer_BW <= inner_BW / 5
 */

#ifndef SERVO_CORE_H
#define SERVO_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L1: Servo Motor Type Definitions
 *============================================================================*/

typedef enum {
    SERVO_MOTOR_PMSM_SPM        = 0,
    SERVO_MOTOR_PMSM_IPM        = 1,
    SERVO_MOTOR_BLDC            = 2,
    SERVO_MOTOR_DC_BRUSHED      = 3,
    SERVO_MOTOR_AC_INDUCTION    = 4,
    SERVO_MOTOR_LINEAR          = 5,
    SERVO_MOTOR_LINEAR_IRONLESS = 6,
    SERVO_MOTOR_VOICE_COIL      = 7,
    SERVO_MOTOR_DD_TORQUE       = 8
} servo_motor_type_t;

typedef enum {
    SERVO_FB_NONE          = 0,
    SERVO_FB_INCREMENTAL   = 1,
    SERVO_FB_ABSOLUTE      = 2,
    SERVO_FB_RESOLVER      = 3,
    SERVO_FB_HALL          = 4,
    SERVO_FB_SINCOS        = 5
} servo_feedback_type_t;

typedef enum {
    SERVO_MODE_NO_MODE          = 0,
    SERVO_MODE_PROFILE_POS      = 1,
    SERVO_MODE_PROFILE_VEL      = 2,
    SERVO_MODE_PROFILE_TORQUE   = 3,
    SERVO_MODE_CSP              = 4,
    SERVO_MODE_CSV              = 5,
    SERVO_MODE_CST              = 6,
    SERVO_MODE_HOMING           = 7,
    SERVO_MODE_INTERPOLATED     = 8,
    SERVO_MODE_JOG              = 9,
    SERVO_MODE_TOUCH_PROBE      = 10
} servo_operating_mode_t;

typedef enum {
    SERVO_STATE_NOT_READY          = 0,
    SERVO_STATE_SWITCH_ON_DISABLED = 1,
    SERVO_STATE_READY_TO_SWITCH_ON = 2,
    SERVO_STATE_SWITCHED_ON        = 3,
    SERVO_STATE_OPERATION_ENABLED  = 4,
    SERVO_STATE_QUICK_STOP_ACTIVE  = 5,
    SERVO_STATE_FAULT_REACTION     = 6,
    SERVO_STATE_FAULT              = 7
} servo_state_t;

#define SERVO_CW_SWITCH_ON          (1U << 0)
#define SERVO_CW_ENABLE_VOLTAGE     (1U << 1)
#define SERVO_CW_QUICK_STOP         (1U << 2)
#define SERVO_CW_ENABLE_OPERATION   (1U << 3)
#define SERVO_CW_FAULT_RESET        (1U << 7)
#define SERVO_CW_HALT               (1U << 8)

#define SERVO_SW_READY_TO_SW_ON   (1U << 0)
#define SERVO_SW_SWITCHED_ON      (1U << 1)
#define SERVO_SW_OP_ENABLED       (1U << 2)
#define SERVO_SW_FAULT            (1U << 3)
#define SERVO_SW_VOLTAGE_ENABLED  (1U << 4)
#define SERVO_SW_QUICK_STOP       (1U << 5)
#define SERVO_SW_SW_ON_DISABLED   (1U << 6)
#define SERVO_SW_WARNING          (1U << 7)
#define SERVO_SW_TARGET_REACHED   (1U << 10)
#define SERVO_SW_INTERNAL_LIMIT   (1U << 11)

/*============================================================================
 * L1: Feedback Device Structures
 *
 * Position feedback is the foundation of closed-loop servo control.
 * Encoder resolution determines positioning accuracy floor and minimum
 * measurable velocity.
 *
 * Velocity estimation from position samples (Ts = sample period):
 *   Simple diff:  v[k] = (p[k] - p[k-1]) / Ts
 *     Resolution floor: sigma_v >= delta_p / (sqrt(12) * Ts)
 *   Windowed:  v[k] = (p[k] - p[k-N]) / (N*Ts)
 *     Lower noise but N*Ts more delay
 *   Observer-based: Luenberger observer gives filtered velocity
 *     without lag, using position + torque model.
 *============================================================================*/

typedef struct {
    uint32_t counts_per_rev;       /* Encoder resolution [counts/rev] */
    double   pitch_um;             /* Linear encoder pitch [um], 0=rotary */
    int32_t  raw_position;         /* Raw quadrature counter value */
    int32_t  last_raw_position;    /* Previous sample */
    int32_t  turns;                /* Multi-turn count */
    int64_t  absolute_position;    /* Absolute position = turns*ppr + raw */
    int32_t  index_offset;         /* Z-pulse offset correction */
    bool     index_found;          /* Z-pulse detected flag */
    bool     quadrature_valid;     /* A/B signal validity */
    uint32_t quadrature_errors;    /* Illegal transition count */
    double   velocity_rpm;         /* Estimated velocity */
    double   velocity_filtered_rpm;/* Filtered velocity */
    double   position_rad;         /* Mechanical position [rad] */
} incremental_encoder_t;

typedef struct {
    uint32_t single_turn_bits;     /* e.g., 17-bit = 131,072 counts */
    uint32_t multi_turn_bits;      /* e.g., 12-bit = 4,096 turns */
    uint64_t raw_position;         /* Raw serial data */
    double   scale_factor;         /* Scaling to mechanical units */
    double   offset;               /* Zero offset */
    bool     protocol_valid;       /* CRC check passed */
    uint32_t protocol_errors;      /* Communication error count */
    double   update_rate_hz;       /* Update rate */
} absolute_encoder_t;

typedef struct {
    uint32_t pole_pairs;           /* Resolver pole pairs */
    double   excitation_freq_hz;   /* Excitation frequency [Hz] */
    double   sin_gain, cos_gain;   /* Channel gain calibrations */
    double   sin_offset, cos_offset;/* Channel DC offsets */
    double   electrical_angle_rad; /* Resolved electrical angle */
    double   mechanical_angle_rad; /* Resolved mechanical angle */
    double   angle_error_rad;      /* Tracking error of RDC */
    double   rdc_bandwidth_hz;     /* RDC bandwidth [Hz] */
} resolver_t;

typedef struct {
    uint8_t  hall_state;           /* Current Hall pattern (0-7) */
    uint8_t  last_hall_state;      /* Previous Hall pattern */
    double   electrical_angle_rad; /* Estimated electrical angle */
    double   hall_offset_rad;      /* Offset correction */
    uint32_t transition_count;     /* Total Hall edge transitions */
    double   edge_timing_us[6];    /* Last 6 edge timings */
    uint8_t  edge_index;           /* Circular buffer index */
} hall_sensor_t;
/*============================================================================
 * L1: Servo Motor Parameters
 *
 * PMSM torque equation (dq frame):
 *   Te = (3/2) * Pp * [flux_pm * iq + (Ld - Lq) * id * iq]
 *
 * SPMSM (Ld ~= Lq):
 *   Te = (3/2) * Pp * flux_pm * iq = Kt * iq
 *
 * Voltage equations (dq frame steady-state):
 *   vd = Rs * id - we * Lq * iq
 *   vq = Rs * iq + we * (Ld * id + flux_pm)
 *
 * Kt [Nm/A] = (3/2) * Pp * flux_pm
 * Ke [V/(rad/s)] = Pp * flux_pm
 * Relationship: Kt = (3/2) * Ke
 *
 * Ref: Krause et al., Analysis of Electric Machinery, IEEE Press
 *      Leonhard, Control of Electrical Drives, 3rd Ed., Springer
 *============================================================================*/

typedef struct {
    /* Ratings */
    double rated_torque_nm;          /* Continuous rated torque [Nm] */
    double peak_torque_nm;           /* Peak torque (3s overload) [Nm] */
    double rated_speed_rpm;          /* Rated speed [RPM] */
    double max_speed_rpm;            /* Maximum speed [RPM] */
    double rated_current_a;          /* Rated continuous current [A RMS] */
    double peak_current_a;           /* Peak current [A RMS] */
    double rated_power_kw;           /* Rated power [kW] */

    /* Electrical */
    double torque_constant_kt_nm_a;  /* Kt [Nm/A] */
    double back_emf_ke_vpk_per_krpm; /* Ke [Vpeak/kRPM] */
    double phase_resistance_ohm;     /* Rs phase-to-phase [Ohm] */
    double phase_inductance_mh;      /* Lph [mH] */
    uint8_t pole_pairs;              /* Number of pole pairs Pp */

    /* Mechanical */
    double rotor_inertia_kgcm2;      /* Jr [kg*cm^2] */
    double thermal_resistance_cw;    /* Rth [degC/W] */
    double thermal_time_constant_s;  /* tau_th [s] */
    double max_winding_temp_c;       /* Max winding temp [degC] */
    double cogging_torque_nm;        /* Cogging torque amplitude */
    double friction_torque_nm;       /* Static friction */
    double viscous_damping_nm_per_krpm;/* Viscous damping */

    /* IPMSM-specific */
    double ld_mh;                    /* d-axis inductance [mH] */
    double lq_mh;                    /* q-axis inductance [mH] */
    double flux_linkage_wb;          /* PM flux linkage [Wb] */
} servo_motor_params_t;

/*============================================================================
 * L6: Mechanical Load Model
 *
 * Reflected inertia: J_total = J_motor + J_load / N^2  (N = gear ratio)
 *
 * Inertia ratio guidelines:
 *   J_load/J_motor < 3:1  -> Standard PI tuning sufficient
 *   3:1 to 10:1            -> Careful tuning, may need notch filter
 *   > 10:1                 -> Advanced control required
 *
 * Two-mass resonance from compliant coupling (K = stiffness):
 *   f_res  = (1/(2*pi)) * sqrt(K * (Jm+Jl) / (Jm * Jl))
 *   f_anti = (1/(2*pi)) * sqrt(K / Jl)
 *============================================================================*/

typedef struct {
    double load_inertia_kgcm2;       /* Reflected load inertia */
    double inertia_ratio;            /* J_load / J_motor */
    double torque_constant_nm;       /* Constant load torque (gravity) */
    double torque_viscous_nm_per_krpm;/* Viscous load torque coeff */
    double torque_coulomb_nm;        /* Coulomb friction torque */
    double stiffness_nm_per_rad;     /* Torsional stiffness [Nm/rad] */
    double backlash_rad;             /* Gear backlash [rad] */
    double lead_screw_pitch_mm;      /* Lead screw pitch (linear) [mm/rev] */
    double gear_ratio;               /* Gear ratio (>1 = reduction) */
    double efficiency;               /* Transmission efficiency [0-1] */
} mechanical_load_t;

/*============================================================================
 * L1: Complete Servo Drive Configuration
 *============================================================================*/

typedef struct {
    uint32_t               drive_id;
    char                   drive_name[32];
    char                   firmware_version[16];
    servo_motor_type_t     motor_type;
    servo_feedback_type_t  feedback_type;
    servo_operating_mode_t operating_mode;
    servo_state_t          state;

    /* Positioning */
    double                 pos_to_user_ratio;
    double                 vel_to_user_ratio;
    int32_t                sw_limit_pos, sw_limit_neg;

    /* CiA 402 interface */
    uint16_t               control_word;
    uint16_t               status_word;

    /* Stop config */
    double                 quick_stop_decel;
    double                 emergency_stop_decel;
    bool                   enable;
    bool                   fault_reset;
    bool                   quick_stop_active;

    /* Faults */
    uint32_t               active_fault_code;
    uint32_t               fault_history[16];
    uint8_t                fault_history_idx;
    uint32_t               warning_code;

    /* DC bus / power stage */
    double                 dc_bus_voltage_v;
    double                 dc_bus_under_v, dc_bus_over_v;
    double                 regen_resistor_ohm, regen_resistor_power_w;
    double                 pwm_freq_hz;
    double                 dead_time_ns;

    /* Current sensing */
    double                 current_sense_gain;
    double                 current_sense_offset;

    /* Telemetry */
    double                 pos_actual_user;
    double                 vel_actual_rpm, vel_actual_user;
    double                 torque_actual_nm;
    double                 current_actual_a;
    double                 iq_actual_a, id_actual_a;
    double                 elec_angle_rad;
    double                 motor_temp_c, drive_temp_c;
    double                 dc_bus_power_w, mech_power_w;
    uint32_t               run_time_s;

    /* Sub-components */
    servo_motor_params_t   motor;
    mechanical_load_t      load;
    incremental_encoder_t  inc_encoder;
    absolute_encoder_t     abs_encoder;
    resolver_t             resolver;
    hall_sensor_t          hall;
} servo_drive_config_t;
/*============================================================================
 * L2: Motion Profile Generator
 *
 * Trapezoidal position profile:
 *   Phase 1 (accel):  p(t) = p0 + 0.5*a*t^2,   v(t) = a*t
 *   Phase 2 (const):  p(t) = p1 + vmax*(t-t1),  v(t) = vmax
 *   Phase 3 (decel):  p(t) = p2 + vmax*(t-t2) - 0.5*d*(t-t2)^2
 *
 * S-curve adds jerk limiting for smoother motion.
 * Cycloidal gives sinusoidal acceleration for zero jerk at start/end.
 *============================================================================*/

typedef enum {
    PROFILE_TRAPEZOIDAL = 0,
    PROFILE_S_CURVE     = 1,
    PROFILE_CYCLOIDAL   = 2
} profile_type_t;

typedef struct {
    profile_type_t type;
    double target_position;         /* Target [user units] */
    double max_velocity;            /* Max velocity [user units/s] */
    double acceleration;            /* Accel [user units/s^2] */
    double deceleration;            /* Decel [user units/s^2] */
    double jerk;                    /* Jerk [user units/s^3] (S-curve) */
    double current_position;        /* Profile output: position */
    double current_velocity;        /* Profile output: velocity */
    double current_accel;           /* Profile output: acceleration */
    double start_position;          /* Position at profile start */
    bool   profile_active;          /* Profile is running */
    bool   target_reached;          /* Target reached */
    /* Internal state */
    double elapsed;                 /* Elapsed time [s] */
    double t_accel, t_flat, t_decel; /* Phase durations */
} profile_generator_t;

/*============================================================================
 * L6: Motion Task Specification
 *============================================================================*/

typedef struct {
    servo_operating_mode_t mode;
    double target_position;
    double target_velocity;
    double target_torque;
    double velocity_limit;
    double acceleration;
    double deceleration;
    double jerk;
    bool   absolute;
    bool   blending_enabled;
    double blend_distance;
} motion_task_t;

/*============================================================================
 * API Declarations
 *============================================================================*/

/* Drive initialization */
void servo_drive_init(servo_drive_config_t *drive, servo_motor_type_t type,
                      servo_feedback_type_t fb);
void servo_motor_params_default(servo_motor_params_t *m, servo_motor_type_t type);
void mechanical_load_init(mechanical_load_t *load);

/* CiA 402 state machine */
bool servo_state_transition(servo_drive_config_t *d, uint16_t cw);
uint16_t servo_status_word(const servo_drive_config_t *d);
const char* servo_state_name(servo_state_t s);

/* Encoder/feedback */
void incremental_encoder_init(incremental_encoder_t *enc, uint32_t ppr);
void incremental_encoder_update(incremental_encoder_t *enc, int32_t new_pos, double dt_s);
double encoder_position_rad(const incremental_encoder_t *enc);
double encoder_velocity_rpm(incremental_encoder_t *enc, double dt_s);
void resolver_init(resolver_t *res, uint32_t pole_pairs);
void resolver_update(resolver_t *res, double sin_adc, double cos_adc, double dt_s);
double resolver_mechanical_angle_rad(const resolver_t *res);
uint8_t hall_decode(uint8_t ha, uint8_t hb, uint8_t hc);
double hall_electrical_angle(uint8_t state, double offset_rad);

/* Profile generator */
void profile_init(profile_generator_t *pg);
void profile_start_pos(profile_generator_t *pg, double start, double target,
                       double vmax, double a, double d, double j);
void profile_start_vel(profile_generator_t *pg, double tv, double a, double j);
double profile_step(profile_generator_t *pg, double dt_s);

/* Motor calculations */
double motor_sync_speed_rpm(double freq_hz, uint8_t pp);
double motor_electrical_freq_hz(double speed_rpm, uint8_t pp);
double motor_mech_to_elec_angle(double mech_rad, uint8_t pp);
double servo_kt_from_ke(double ke_vpk_per_krpm);

/* Safety functions (IEC 61800-5-2) */
bool servo_sto_active(const servo_drive_config_t *d);
void servo_safe_torque_off(servo_drive_config_t *d);
void servo_ss1(servo_drive_config_t *d, double decel);
void servo_ss2(servo_drive_config_t *d);
void servo_sos(servo_drive_config_t *d);

#endif /* SERVO_CORE_H */
