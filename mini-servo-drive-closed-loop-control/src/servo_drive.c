#include "servo_drive.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

void servo_axis_init(servo_axis_t *axis, servo_motor_type_t motor_type,
                     servo_feedback_type_t fb_type,
                     double dt_cur, double dt_vel, double dt_pos)
{
    if (axis == NULL) return;
    memset(axis, 0, sizeof(servo_axis_t));
    servo_drive_init(&axis->config, motor_type, fb_type);
    cascaded_control_init(&axis->control, &axis->config.motor,
                          axis->config.motor.rotor_inertia_kgcm2,
                          dt_cur, dt_vel, dt_pos);
    profile_init(&axis->motion.profile);
    velocity_observer_init(&axis->vel_obs,
                           axis->config.motor.rotor_inertia_kgcm2 * 1e-4,
                           axis->config.motor.torque_constant_kt_nm_a,
                           200.0, dt_vel);
    velocity_estimator_init(&axis->vel_est, VEL_EST_M_METHOD, 131072, dt_vel, 1e6);
    dob_init(&axis->dob, axis->config.motor.rotor_inertia_kgcm2 * 1e-4,
             axis->config.motor.torque_constant_kt_nm_a, 0.01, dt_vel);
    lpf1_init(&axis->lpf_cur, 500.0, dt_cur);
    lpf1_init(&axis->lpf_vel, 200.0, dt_vel);
}

bool servo_axis_power_on(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    uint16_t cw = SERVO_CW_SWITCH_ON;
    return servo_state_transition(&axis->config, cw);
}

bool servo_axis_enable(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    uint16_t cw = SERVO_CW_SWITCH_ON | SERVO_CW_ENABLE_VOLTAGE |
                  SERVO_CW_QUICK_STOP | SERVO_CW_ENABLE_OPERATION;
    return servo_state_transition(&axis->config, cw);
}

bool servo_axis_disable(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    uint16_t cw = 0;
    return servo_state_transition(&axis->config, cw);
}

bool servo_axis_fault_reset(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    axis->config.active_fault_code = 0;
    uint16_t cw = SERVO_CW_FAULT_RESET;
    return servo_state_transition(&axis->config, cw);
}

bool servo_axis_quick_stop(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    axis->config.quick_stop_active = true;
    return true;
}

bool servo_axis_move_absolute(servo_axis_t *axis, double position,
                              double velocity, double accel, double decel, double jerk)
{
    if (axis == NULL) return false;
    if (axis->config.state != SERVO_STATE_OPERATION_ENABLED) return false;
    profile_start_pos(&axis->motion.profile, axis->config.pos_actual_user,
                      position, velocity, accel, decel, jerk);
    axis->motion.task_active = true;
    axis->motion.task_done = false;
    return true;
}

bool servo_axis_move_relative(servo_axis_t *axis, double distance,
                              double velocity, double accel, double decel, double jerk)
{
    if (axis == NULL) return false;
    double target = axis->config.pos_actual_user + distance;
    return servo_axis_move_absolute(axis, target, velocity, accel, decel, jerk);
}

bool servo_axis_move_velocity(servo_axis_t *axis, double velocity,
                              double accel, double jerk)
{
    if (axis == NULL) return false;
    if (axis->config.state != SERVO_STATE_OPERATION_ENABLED) return false;
    profile_start_vel(&axis->motion.profile, velocity, accel, jerk);
    axis->motion.task_active = true;
    return true;
}

bool servo_axis_move_torque(servo_axis_t *axis, double torque_nm, double vel_limit)
{
    if (axis == NULL) return false;
    if (axis->config.state != SERVO_STATE_OPERATION_ENABLED) return false;
    axis->config.operating_mode = SERVO_MODE_PROFILE_TORQUE;
    axis->control.vel.output_max_nm = vel_limit;
    axis->control.vel.output_min_nm = -vel_limit;
    axis->control.torque_command_nm = torque_nm;
    return true;
}

bool servo_axis_halt(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    profile_start_vel(&axis->motion.profile, 0.0,
                      axis->config.quick_stop_decel, 0.0);
    return true;
}

bool servo_axis_jog(servo_axis_t *axis, bool positive, double velocity)
{
    if (axis == NULL) return false;
    double v = positive ? fabs(velocity) : -fabs(velocity);
    return servo_axis_move_velocity(axis, v, 1000.0, 0.0);
}

void servo_axis_homing_config(servo_axis_t *axis, homing_method_t method,
                              double seek_vel, double creep_vel, double accel)
{
    if (axis == NULL) return;
    axis->homing.method = method;
    axis->homing.seek_velocity_rpm = seek_vel;
    axis->homing.creep_velocity_rpm = creep_vel;
    axis->homing.acceleration = accel;
}

bool servo_axis_homing_start(servo_axis_t *axis)
{
    if (axis == NULL) return false;
    if (axis->config.state != SERVO_STATE_OPERATION_ENABLED) return false;
    axis->config.operating_mode = SERVO_MODE_HOMING;
    axis->homing.state = HOME_STATE_SEEK_SWITCH;
    return true;
}

bool servo_axis_homing_complete(const servo_axis_t *axis)
{
    if (axis == NULL) return false;
    return axis->homing.state == HOME_STATE_COMPLETE;
}

void servo_axis_set_home_position(servo_axis_t *axis, double position)
{
    if (axis == NULL) return;
    axis->homing.home_position_user = position;
    axis->config.pos_actual_user = position;
    axis->homing.state = HOME_STATE_COMPLETE;
}

bool servo_axis_is_enabled(const servo_axis_t *axis)
{
    if (axis == NULL) return false;
    return axis->config.state == SERVO_STATE_OPERATION_ENABLED;
}

bool servo_axis_target_reached(const servo_axis_t *axis)
{
    if (axis == NULL) return false;
    return axis->motion.profile.target_reached;
}

double servo_axis_following_error(const servo_axis_t *axis)
{
    if (axis == NULL) return 0.0;
    return axis->control.pos.pos_error_user;
}

bool servo_axis_has_fault(const servo_axis_t *axis)
{
    if (axis == NULL) return true;
    return axis->config.active_fault_code != 0;
}

uint32_t servo_axis_fault_code(const servo_axis_t *axis)
{
    if (axis == NULL) return 0xFFFFFFFF;
    return axis->config.active_fault_code;
}
void servo_axis_control_cycle(servo_axis_t *axis, double dt_s,
                              int32_t encoder_position,
                              double ia, double ib, double ic)
{
    if (axis == NULL) return;

    /* Update encoder/position feedback */
    incremental_encoder_update(&axis->config.inc_encoder, encoder_position, dt_s);
    axis->config.pos_actual_user = axis->config.inc_encoder.raw_position
                                 * axis->config.pos_to_user_ratio;

    /* Velocity estimation */
    double vel_rpm = velocity_estimator_step(&axis->vel_est, encoder_position);
    axis->config.vel_actual_rpm = vel_rpm;

    /* Current feedback - Clarke transform */
    phase_abc_t iabc = {ia, ib, ic};
    alpha_beta_t iab = clarke_transform(&iabc);

    /* Compute electrical angle from encoder */
    double mech_angle = axis->config.inc_encoder.position_rad;
    double elec_angle = motor_mech_to_elec_angle(mech_angle,
                          axis->config.motor.pole_pairs);
    axis->config.elec_angle_rad = elec_angle;

    /* Park transform to dq currents */
    dq_t idq = park_transform(&iab, elec_angle);
    axis->config.id_actual_a = idq.d;
    axis->config.iq_actual_a = idq.q;

    /* Generate position/velocity references from profile */
    double pos_ref = profile_step(&axis->motion.profile, dt_s);
    double vel_ref = axis->motion.profile.current_velocity;

    /* Execute cascaded control */
    double we = motor_electrical_freq_hz(vel_rpm, axis->config.motor.pole_pairs)
                * 2.0 * M_PI;
    cascaded_control_execute(&axis->control, pos_ref, vel_ref,
                             axis->config.pos_actual_user, vel_rpm,
                             we, idq.d, idq.q,
                             axis->config.dc_bus_voltage_v);

    /* Update telemetry */
    axis->config.torque_actual_nm = axis->control.torque_command_nm;
    axis->config.vel_actual_user = vel_rpm * axis->config.vel_to_user_ratio;
    axis->config.current_actual_a = sqrt(idq.d * idq.d + idq.q * idq.q);

    /* Check target reached */
    if (axis->motion.profile.target_reached) {
        axis->motion.task_done = true;
        axis->motion.task_active = false;
    }
}

void servo_axis_enable_notch(servo_axis_t *axis, uint8_t index,
                             double freq_hz, double q)
{
    if (axis == NULL || index >= 3) return;
    notch_init(&axis->notch[index], freq_hz, q, axis->config.pwm_freq_hz);
}

void servo_axis_disable_notch(servo_axis_t *axis, uint8_t index)
{
    if (axis == NULL || index >= 3) return;
    notch_reset(&axis->notch[index]);
}

void servo_axis_dob_enable(servo_axis_t *axis, double tau_q_s)
{
    if (axis == NULL) return;
    dob_init(&axis->dob, axis->config.motor.rotor_inertia_kgcm2 * 1e-4,
             axis->config.motor.torque_constant_kt_nm_a, tau_q_s,
             axis->vel_obs.ts);
}

void servo_axis_dob_disable(servo_axis_t *axis)
{
    if (axis == NULL) return;
    memset(&axis->dob, 0, sizeof(axis->dob));
}
