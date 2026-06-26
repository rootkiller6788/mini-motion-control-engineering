/**
 * @file maxis_coord.h
 * @brief Coordinated Multi-Axis Motion Control -- Core Definitions and Structures
 *
 * Reference:
 *   PLCopen Motion Control Part 4 -- Coordinated Motion (2011)
 *   IEC 61131-3: Programming Industrial Automation Systems
 *   Tsao & Tomizuka (1988). "Adaptive and Repetitive Digital Control
 *     Algorithms for Noncircular Machining."
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: axis groups, coordinate frames, motion commands, buffer modes
 *   L2 -- Core Concepts: coordinated vs independent motion, contouring, blending
 *   L3 -- Engineering Structures: PLCopen FB structure, axis group state machine
 *   L4 -- Engineering Laws: IEC 61131-3, PLCopen Part 4, ISO 6983 (G-code)
 *
 * Course Alignment:
 *   Berkeley ME233: Advanced Control Systems -- Multi-axis coordination
 *   CMU 24-677: Advanced Mechatronics -- Motion control architectures
 *   RWTH Aachen: Industrial Control Systems -- PLCopen motion control
 *   Tsinghua: Motion Control -- Multi-axis synchronization
 */

#ifndef MAXIS_COORD_H
#define MAXIS_COORD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Coordinate System and Frame Definitions
 * ========================================================================= */

typedef enum {
    MAXIS_CS_CARTESIAN    = 0,
    MAXIS_CS_CYLINDRICAL  = 1,
    MAXIS_CS_SPHERICAL    = 2,
    MAXIS_CS_ARTICULATED  = 3,
    MAXIS_CS_SCARA        = 4,
    MAXIS_CS_DELTA        = 5,
    MAXIS_CS_GANTRY       = 6,
    MAXIS_CS_COUNT        = 7
} maxis_coord_system_t;

typedef enum {
    MAXIS_FRAME_JOINT       = 0,
    MAXIS_FRAME_WORLD       = 1,
    MAXIS_FRAME_BASE        = 2,
    MAXIS_FRAME_TOOL        = 3,
    MAXIS_FRAME_WORKPIECE   = 4,
    MAXIS_FRAME_USER        = 5,
    MAXIS_FRAME_COUNT       = 6
} maxis_frame_t;

typedef enum {
    MAXIS_AXIS_LINEAR      = 0,
    MAXIS_AXIS_ROTARY      = 1,
    MAXIS_AXIS_SPINDLE     = 2,
    MAXIS_AXIS_VIRTUAL     = 3,
    MAXIS_AXIS_COUNT       = 4
} maxis_axis_type_t;

typedef enum {
    MAXIS_UNIT_MM          = 0,
    MAXIS_UNIT_DEG         = 1,
    MAXIS_UNIT_RAD         = 2,
    MAXIS_UNIT_INCH        = 3,
    MAXIS_UNIT_REV         = 4,
    MAXIS_UNIT_COUNT       = 5
} maxis_unit_t;

typedef struct {
    uint32_t         axis_id;
    maxis_axis_type_t type;
    maxis_unit_t      unit;
    double            position_min;
    double            position_max;
    double            velocity_max;
    double            acceleration_max;
    double            deceleration_max;
    double            jerk_max;
    double            encoder_resolution;
    double            gear_ratio;
    double            lead_screw_pitch;
    double            inertia;
    double            damping;
    double            coulomb_friction;
    int               invert_direction;
} maxis_axis_config_t;

typedef struct {
    double   position_actual;
    double   velocity_actual;
    double   torque_actual;
    double   position_command;
    double   velocity_command;
    double   position_error;
    uint32_t status_word;
    uint32_t error_code;
    int      enabled;
    int      homed;
    int      in_position;
    double   following_error_max;
} maxis_axis_state_t;

typedef enum {
    MAXIS_GROUP_IDLE         = 0,
    MAXIS_GROUP_MOVING       = 1,
    MAXIS_GROUP_STOPPING     = 2,
    MAXIS_GROUP_ERROR_STOP   = 3,
    MAXIS_GROUP_STANDSTILL   = 4,
    MAXIS_GROUP_HOMING       = 5,
    MAXIS_GROUP_DISABLED     = 6,
    MAXIS_GROUP_COUNT        = 7
} maxis_group_state_t;

typedef enum {
    MAXIS_BUF_ABORTING       = 0,
    MAXIS_BUF_BUFFERED       = 1,
    MAXIS_BUF_BLENDING_PREV  = 2,
    MAXIS_BUF_BLENDING_NEXT  = 3,
    MAXIS_BUF_BLENDING_HIGH  = 4,
    MAXIS_BUF_COUNT          = 5
} maxis_buffer_mode_t;

typedef enum {
    MAXIS_TRANS_NONE       = 0,
    MAXIS_TRANS_START      = 1,
    MAXIS_TRANS_ACTIVE     = 2,
    MAXIS_TRANS_END        = 3,
    MAXIS_TRANS_COUNT      = 4
} maxis_transition_t;

typedef struct {
    uint32_t            group_id;
    uint32_t            axis_ids[32];
    uint32_t            num_axes;
    maxis_coord_system_t coord_system;
    maxis_group_state_t  state;
    maxis_buffer_mode_t  buffer_mode;
    maxis_transition_t   transition;
    double               override_velocity;
    double               override_accel;
    double               path_velocity;
    double               path_position;
    int                  moving;
    int                  error;
    uint32_t             error_id;
} maxis_axis_group_t;

typedef struct {
    double *position;
    double *velocity;
    double *acceleration;
    uint32_t dimension;
} maxis_point_t;

typedef struct {
    maxis_point_t        target;
    double               path_velocity;
    double               path_accel;
    double               path_decel;
    double               path_jerk;
    double               blend_distance;
    maxis_buffer_mode_t   buffer_mode;
    maxis_coord_system_t  coord_system;
    maxis_frame_t         frame;
    int                   relative;
} maxis_motion_cmd_t;

typedef struct {
    int      done;
    int      busy;
    int      active;
    int      command_aborted;
    int      error;
    uint32_t error_id;
    double   distance_remaining;
} maxis_cmd_status_t;

typedef struct {
    double m[16];
} maxis_ht_matrix_t;

#define MAXIS_CMD_QUEUE_SIZE    64
#define MAXIS_AXES_MAX          32
#define MAXIS_GROUP_NAME_LEN    32

typedef struct {
    maxis_motion_cmd_t  cmd;
    uint32_t            sequence_id;
    int                 valid;
} maxis_cmd_queue_entry_t;

typedef struct {
    maxis_point_t *points;
    uint32_t       num_points;
    uint32_t       capacity;
    uint32_t       read_index;
    uint32_t       write_index;
} maxis_traj_buffer_t;

const char* maxis_coord_system_name(maxis_coord_system_t cs);
const char* maxis_frame_name(maxis_frame_t f);
const char* maxis_axis_type_name(maxis_axis_type_t t);
const char* maxis_unit_name(maxis_unit_t u);
const char* maxis_group_state_name(maxis_group_state_t s);
const char* maxis_buffer_mode_name(maxis_buffer_mode_t m);
const char* maxis_transition_name(maxis_transition_t t);

int maxis_group_init(maxis_axis_group_t *group,
                     uint32_t group_id,
                     const uint32_t *axis_ids,
                     uint32_t num_axes,
                     maxis_coord_system_t cs);

int maxis_group_enable(maxis_axis_group_t *group);
int maxis_group_disable(maxis_axis_group_t *group);
int maxis_group_stop(maxis_axis_group_t *group, double deceleration);
int maxis_group_emergency_stop(maxis_axis_group_t *group);
int maxis_group_reset(maxis_axis_group_t *group);

int maxis_group_set_override(maxis_axis_group_t *group,
                              double velocity_override,
                              double accel_override);

maxis_group_state_t maxis_group_get_state(const maxis_axis_group_t *group);

int maxis_group_at_standstill(const maxis_axis_group_t *group,
                               const double *actual_positions,
                               double tolerance);

void maxis_ht_identity(maxis_ht_matrix_t *T);
void maxis_ht_translate(maxis_ht_matrix_t *T, double dx, double dy, double dz);
void maxis_ht_rotate_x(maxis_ht_matrix_t *T, double angle_rad);
void maxis_ht_rotate_y(maxis_ht_matrix_t *T, double angle_rad);
void maxis_ht_rotate_z(maxis_ht_matrix_t *T, double angle_rad);
void maxis_ht_multiply(const maxis_ht_matrix_t *A,
                        const maxis_ht_matrix_t *B,
                        maxis_ht_matrix_t *C);
int maxis_ht_invert(const maxis_ht_matrix_t *T, maxis_ht_matrix_t *T_inv);
void maxis_ht_transform_point(const maxis_ht_matrix_t *T,
                               double px, double py, double pz,
                               double *px_out, double *py_out, double *pz_out);

int maxis_dc_compute_offset(uint64_t t1, uint64_t t2,
                             uint64_t t3, uint64_t t4,
                             int64_t *offset_ns,
                             uint64_t *delay_ns);

uint64_t maxis_dc_compensate_time(uint64_t local_time, int64_t offset_ns);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_COORD_H */