#ifndef SERVO_DRIVE_H
#define SERVO_DRIVE_H
#include "servo_core.h"
#include "servo_control.h"
#include "servo_foc.h"
#include "servo_filter.h"

typedef enum {
    HOME_METHOD_NEG_SWITCH_INDEX=1, HOME_METHOD_POS_SWITCH_INDEX=2,
    HOME_METHOD_NEG_HARDSTOP=17, HOME_METHOD_POS_HARDSTOP=18,
    HOME_METHOD_INDEX_ONLY=33, HOME_METHOD_CURRENT_POS=35
} homing_method_t;

typedef enum {
    HOME_STATE_IDLE=0, HOME_STATE_SEEK_SWITCH=1,
    HOME_STATE_SEEK_INDEX=2, HOME_STATE_COMPLETE=3, HOME_STATE_ERROR=4
} homing_state_t;

typedef struct {
    homing_method_t method;
    homing_state_t state;
    double seek_velocity_rpm, creep_velocity_rpm, acceleration;
    double home_offset_user, torque_limit_nm;
    bool home_switch_active, positive_limit_active, negative_limit_active;
    double home_position_user;
} homing_config_t;

typedef struct {
    motion_task_t task;
    profile_generator_t profile;
    bool task_active, task_done;
} motion_executor_t;

typedef struct {
    servo_drive_config_t config;
    cascaded_control_t control;
    motion_executor_t motion;
    homing_config_t homing;
    velocity_observer_t vel_obs;
    velocity_estimator_t vel_est;
    disturbance_observer_t dob;
    notch_filter_t notch[3];
    lowpass_1st_t lpf_cur, lpf_vel;
} servo_axis_t;
void servo_axis_init(servo_axis_t *axis, servo_motor_type_t motor_type,
                     servo_feedback_type_t fb_type,
                     double dt_cur, double dt_vel, double dt_pos);
bool servo_axis_power_on(servo_axis_t *axis);
bool servo_axis_enable(servo_axis_t *axis);
bool servo_axis_disable(servo_axis_t *axis);
bool servo_axis_fault_reset(servo_axis_t *axis);
bool servo_axis_quick_stop(servo_axis_t *axis);

bool servo_axis_move_absolute(servo_axis_t *axis, double position,
                              double velocity, double accel, double decel, double jerk);
bool servo_axis_move_relative(servo_axis_t *axis, double distance,
                              double velocity, double accel, double decel, double jerk);
bool servo_axis_move_velocity(servo_axis_t *axis, double velocity,
                              double accel, double jerk);
bool servo_axis_move_torque(servo_axis_t *axis, double torque_nm,
                            double velocity_limit_rpm);
bool servo_axis_halt(servo_axis_t *axis);
bool servo_axis_jog(servo_axis_t *axis, bool positive, double velocity);

void servo_axis_homing_config(servo_axis_t *axis, homing_method_t method,
                              double seek_vel, double creep_vel, double accel);
bool servo_axis_homing_start(servo_axis_t *axis);
bool servo_axis_homing_complete(const servo_axis_t *axis);
void servo_axis_set_home_position(servo_axis_t *axis, double position);

bool servo_axis_is_enabled(const servo_axis_t *axis);
bool servo_axis_target_reached(const servo_axis_t *axis);
double servo_axis_following_error(const servo_axis_t *axis);
bool servo_axis_has_fault(const servo_axis_t *axis);
uint32_t servo_axis_fault_code(const servo_axis_t *axis);

void servo_axis_control_cycle(servo_axis_t *axis, double dt_s,
                              int32_t encoder_position,
                              double ia, double ib, double ic);

void servo_axis_enable_notch(servo_axis_t *axis, uint8_t index,
                             double freq_hz, double q);
void servo_axis_disable_notch(servo_axis_t *axis, uint8_t index);

void servo_axis_dob_enable(servo_axis_t *axis, double tau_q_s);
void servo_axis_dob_disable(servo_axis_t *axis);

#endif
