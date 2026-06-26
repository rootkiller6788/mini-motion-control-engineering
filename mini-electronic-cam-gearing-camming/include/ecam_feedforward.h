#ifndef ECAM_FEEDFORWARD_H
#define ECAM_FEEDFORWARD_H
#include "ecam_types.h"

/** @file ecam_feedforward.h
 *  @brief Feedforward, PID compensation, and velocity observer for cam/gear
 *
 *  Knowledge Level: L5 — Algorithms (feedforward, following-error PID)
 *  Knowledge Level: L8 — Advanced (velocity observer, decoupling)
 *
 *  In high-performance motion control, pure open-loop cam following
 *  accumulates error from inertia, friction, and load torque.
 *  Feedforward pre-computes required motor torque from cam kinematics;
 *  PID compensation corrects residual following error.
 */

/** PID controller — parallel (non-interacting) form.
 *  u(t) = Kp*e(t) + Ki*∫e(t)dt + Kd*de(t)/dt
 *  Anti-windup via conditional integration (clamping). */
typedef struct {
    double Kp, Ki, Kd;
    double integral;
    double prev_error;
    double integral_limit;
    uint8_t anti_windup;
} ecam_pid_t;

/** Feedforward configuration.
 *  T_ff = J*a_ref + B*v_ref + Tc*sign(v_ref) + T_load */
typedef struct {
    double inertia_ff;       /* J_total [kg*m^2] */
    double viscous_ff;       /* B [Nm/(rad/s)] */
    double coulomb_ff;       /* Tc [Nm] */
    double load_torque;      /* External load torque */
    uint8_t enable_acc_ff;
    uint8_t enable_vel_ff;
    uint8_t enable_coulomb;
} ecam_feedforward_cfg_t;

/** Luenberger velocity observer.
 *  Estimates true velocity from position measurements,
 *  filtering encoder quantization noise without lag.
 *  State: x=[pos_hat, vel_hat]^T,  A=[1 dt; 0 1], C=[1 0]. */
typedef struct {
    double pos_hat, vel_hat;
    double l1, l2;           /* Observer gains */
    double dt;
} ecam_velocity_observer_t;

/** Decoupling compensation for multi-axis systems.
 *  When slave axes share a master, cross-coupling forces
 *  from one axis disturb another. Decoupling pre-computes
 *  compensating torque terms.
 *
 *  For inertia-coupled 2-axis: [J11 J12; J21 J22]*[a1 a2]^T = [T1 T2]^T
 *  Decoupled: T1' = T1 + (J12/J22)*T2_fb */
typedef struct {
    double J11, J12, J21, J22;
    double coupling_factor;
} ecam_decoupling_t;

/* API declarations */
void ecam_pid_init(ecam_pid_t *pid, double Kp, double Ki, double Kd, double ilim);
double ecam_pid_update(ecam_pid_t *pid, double error, double dt);
void ecam_pid_reset(ecam_pid_t *pid);

void ecam_feedforward_init(ecam_feedforward_cfg_t *ff, double J, double B, double Tc);
double ecam_feedforward_torque(const ecam_feedforward_cfg_t *ff,
                               double vel_ref, double acc_ref);

void ecam_velocity_observer_init(ecam_velocity_observer_t *obs,
                                  double dt, double bandwidth_hz);
double ecam_velocity_observer_update(ecam_velocity_observer_t *obs,
                                      double pos_meas, double torque_cmd);

double ecam_decoupling_compensate(const ecam_decoupling_t *dec,
                                   double torque_other_axis);

int ecam_cam_following_compensate(ecam_runtime_t *rt,
                                   const ecam_feedforward_cfg_t *ff,
                                   ecam_pid_t *pid, double dt);

#endif
