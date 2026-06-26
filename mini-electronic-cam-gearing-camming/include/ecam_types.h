/**
 * @file ecam_types.h
 * @brief Core data type definitions for Electronic Cam, Gearing, and Camming
 *
 * Knowledge Level: L1 �� Definitions
 *
 * Implements fundamental data types for electronic motion control:
 * cam profiles replacing mechanical cams, electronic gearing replacing
 * gearboxes, and camming tables for manufacturing automation.
 *
 * Key Definitions:
 *   Electronic Cam: slave = f(master), programmed functional relationship
 *   Electronic Gearing: slave = ratio * master + offset, configurable ratios
 *   Camming Table: discretized (master, slave) point pairs with interpolation
 *
 * @see VDI 2143 Motion rules for cam mechanisms
 * @see PLCOpen Motion Control Specification Part 1
 * @see Hughes & Drury Electric Motors and Drives (2013) Chapter 8
 */

#ifndef ECAM_TYPES_H
#define ECAM_TYPES_H

#include <stdint.h>
#include <stddef.h>
#define _USE_MATH_DEFINES
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ECAM_PI M_PI

#define ECAM_MAX_TABLE_POINTS     1024
#define ECAM_MAX_SEGMENTS         32
#define ECAM_MAX_ACTIVE_CAMS      8
#define ECAM_EPSILON              1e-9
#define ECAM_DEFAULT_UPDATE_US    1000
#define ECAM_MAX_GEAR_RATIO       1000.0
#define ECAM_NUM_HARMONICS        64

typedef enum {
    ECAM_CURVE_LINEAR              = 0,
    ECAM_CURVE_POLY345             = 1,
    ECAM_CURVE_POLY4567            = 2,
    ECAM_CURVE_MODIFIED_SINE       = 3,
    ECAM_CURVE_MODIFIED_TRAPEZOID  = 4,
    ECAM_CURVE_CYCLOIDAL           = 5,
    ECAM_CURVE_HARMONIC            = 6,
    ECAM_CURVE_DOUBLE_HARMONIC     = 7,
    ECAM_CURVE_SPLINE_CUBIC        = 8,
    ECAM_CURVE_CUSTOM_TABLE        = 9,
    ECAM_CURVE_COUNT               = 10
} ecam_curve_type_t;

extern const char* ecam_curve_type_names[ECAM_CURVE_COUNT];

typedef struct {
    double m_start, m_end;
    double s_start, s_end;
    double v_start, v_end;
    double a_start, a_end;
    double j_start, j_end;
} ecam_boundary_t;

typedef struct {
    double master_pos;
    double slave_pos;
    double slave_vel;
    double slave_acc;
} ecam_point_t;

typedef struct {
    ecam_point_t points[ECAM_MAX_TABLE_POINTS];
    uint32_t     num_points;
    double       master_cycle;
    uint8_t      is_periodic;
    uint8_t      interpolation;
} ecam_table_t;

typedef struct {
    int32_t  numerator;
    int32_t  denominator;
} ecam_gear_ratio_t;

typedef struct {
    ecam_gear_ratio_t ratio;
    double   ratio_change_rate;
    double   max_acc, max_dec, max_jerk;
    double   master_offset, slave_offset;
} ecam_gear_config_t;

typedef struct {
    ecam_curve_type_t  curve_type;
    double             master_len;
    double             slave_rise;
    double             v_max, a_max, j_max;
    ecam_boundary_t    boundary;
} ecam_profile_params_t;

typedef struct {
    ecam_profile_params_t segments[ECAM_MAX_SEGMENTS];
    uint32_t              num_segments;
    double                total_master_len;
    double                total_slave_rise;
} ecam_profile_t;

typedef enum {
    ECAM_PLCOPEN_DISABLED        = 0,
    ECAM_PLCOPEN_STANDSTILL      = 1,
    ECAM_PLCOPEN_HOMING          = 2,
    ECAM_PLCOPEN_DISCRETE_MOTION = 3,
    ECAM_PLCOPEN_CONTINUOUS      = 4,
    ECAM_PLCOPEN_SYNCHRONIZED    = 5,
    ECAM_PLCOPEN_STOPPING        = 6,
    ECAM_PLCOPEN_ERROR_STOP      = 7,
    ECAM_PLCOPEN_COUNT           = 8
} ecam_plcopen_state_t;

extern const char* ecam_plcopen_state_names[ECAM_PLCOPEN_COUNT];

typedef enum {
    ECAM_MASTER_ACTUAL   = 0,
    ECAM_MASTER_COMMAND  = 1,
    ECAM_MASTER_VIRTUAL  = 2,
    ECAM_MASTER_EXTERNAL = 3
} ecam_master_source_t;

typedef enum {
    ECAM_DIR_POSITIVE = 0,
    ECAM_DIR_NEGATIVE = 1,
    ECAM_DIR_BOTH     = 2,
    ECAM_DIR_CURRENT  = 3
} ecam_direction_t;

typedef enum {
    ECAM_MODE_ABSOLUTE = 0,
    ECAM_MODE_RELATIVE = 1,
    ECAM_MODE_RAMP_IN  = 2
} ecam_mode_t;

typedef struct {
    ecam_curve_type_t    curve_type;
    ecam_master_source_t master_source;
    ecam_direction_t     direction;
    ecam_mode_t          mode;
    double               master_start;
    double               master_scaling;
    double               slave_scaling;
    double               phase_offset;
    double               ramp_in_distance;
    uint8_t              immediate;
} ecam_cam_in_config_t;

typedef struct {
    double master_pos, slave_x, slave_y, slave_z;
} ecam_point3d_t;

typedef struct {
    ecam_point3d_t points[ECAM_MAX_TABLE_POINTS];
    uint32_t       num_points;
    double         master_cycle;
    uint8_t        is_periodic;
} ecam_table3d_t;

typedef struct {
    double   m_start, m_end;
    double   s_start, s_end;
    double   coeff[8];
    uint32_t order;
    double   v_max_seg, a_max_seg, j_max_seg;
} ecam_segment_t;

typedef struct {
    ecam_plcopen_state_t state;
    int32_t  id;
    uint8_t  active;
    double master_pos, slave_pos, slave_actual;
    double slave_vel, slave_acc;
    ecam_gear_ratio_t  gear_ratio;
    double             gear_ratio_target;
    ecam_table_t      *cam_table;
    ecam_segment_t    *active_segment;
    double phase_shift, slave_offset;
    double following_error;
    uint64_t cycle_count;
    uint32_t update_us;
    double peak_vel, peak_acc, peak_jerk, peak_error;
} ecam_runtime_t;

typedef struct {
    double  *m_pos, *s_pos;
    double  *a, *b, *c, *d;
    uint32_t num_knots;
    uint8_t  clamped;
} ecam_spline_t;

typedef struct {
    double j_max, a_max, v_max;
    double v_start, v_end, displacement;
    double t_j1, t_a, t_j2, t_v, t_j3, t_d, t_j4;
    double t[8];
    double total_time;
} ecam_jerk_profile_t;

typedef struct {
    double  a[ECAM_NUM_HARMONICS];
    double  b[ECAM_NUM_HARMONICS];
    double  a0;
    uint32_t N;
    double  period;
} ecam_fourier_t;

typedef struct {
    double   max_vel, max_acc, max_jerk;
    double   rms_following_error, max_following_error;
    double   cycle_time_us;
    uint64_t overtravel_events, error_limit_hits;
    double   torque_estimate, power_estimate;
} ecam_diagnostics_t;

#endif /* ECAM_TYPES_H */
