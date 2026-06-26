/**
 * @file ecam_feedforward.c
 * @brief Feedforward, PID, Observer, Decoupling for Cam/Gear
 */

#include "ecam_types.h"
#include "ecam_feedforward.h"
#include <string.h>
#include <stdlib.h>

void ecam_pid_init(ecam_pid_t *pid, double Kp, double Ki, double Kd, double ilim)
{
    if (!pid) return;
    memset(pid, 0, sizeof(*pid));
    pid->Kp = Kp; pid->Ki = Ki; pid->Kd = Kd;
    pid->integral_limit = ilim > 0 ? ilim : 1e6;
    pid->anti_windup = 1;
}

double ecam_pid_update(ecam_pid_t *pid, double error, double dt)
{
    if (!pid || dt < ECAM_EPSILON) return 0.0;
    double P = pid->Kp * error;
    pid->integral += error * dt;
    if (pid->anti_windup) {
        if (pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
        if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    }
    double I = pid->Ki * pid->integral;
    double D = 0.0;
    if (pid->Kd > ECAM_EPSILON) {
        double de = (error - pid->prev_error) / dt;
        D = pid->Kd * de;
    }
    pid->prev_error = error;
    return P + I + D;
}

void ecam_pid_reset(ecam_pid_t *pid)
{
    if (!pid) return;
    pid->integral = 0.0;
    pid->prev_error = 0.0;
}

/* Feedforward torque computation:
 * T_ff = J * alpha_ref + B * omega_ref + Tc * sign(omega) + T_load
 * Based on rigid-body Newton-Euler dynamics.
 * Reduces following error by 80-95% with accurate model.
 * Reference: Ellis Control System Design Guide Ch.7 (2012) */

void ecam_feedforward_init(ecam_feedforward_cfg_t *ff, double J, double B, double Tc)
{
    if (!ff) return;
    memset(ff, 0, sizeof(*ff));
    ff->inertia_ff = J; ff->viscous_ff = B; ff->coulomb_ff = Tc;
    ff->load_torque = 0.0;
    ff->enable_acc_ff  = (J > ECAM_EPSILON) ? 1 : 0;
    ff->enable_vel_ff  = (B > ECAM_EPSILON) ? 1 : 0;
    ff->enable_coulomb = (Tc > ECAM_EPSILON) ? 1 : 0;
}

double ecam_feedforward_torque(const ecam_feedforward_cfg_t *ff, double vel_ref, double acc_ref)
{
    if (!ff) return 0.0;
    double torque = 0.0;
    if (ff->enable_acc_ff)  torque += ff->inertia_ff * acc_ref;
    if (ff->enable_vel_ff)  torque += ff->viscous_ff * vel_ref;
    if (ff->enable_coulomb && fabs(vel_ref) > ECAM_EPSILON)
        torque += ff->coulomb_ff * ((vel_ref > 0) ? 1.0 : -1.0);
    torque += ff->load_torque;
    return torque;
}

/* Luenberger velocity observer.
 * Estimates true velocity from quantized position measurements.
 * Discrete double-integrator with pole placement:
 *   x_hat_{k+1} = A_d*x_hat_k + L*(y_k - C*x_hat_k)
 * A_d=[1 dt;0 1], C=[1 0], L=[l1 l2]^T
 * Critically damped bandwidth f_bw [Hz]:
 *   omega_n=2*pi*f_bw, p=exp(-omega_n*dt)
 *   l1=1-p^2, l2=(1-p)^2/dt
 * Ref: Lorenz & Van Patten, IEEE Trans. IA 27(6), 1991 */

void ecam_velocity_observer_init(ecam_velocity_observer_t *obs, double dt, double bandwidth_hz)
{
    if (!obs || dt < ECAM_EPSILON) return;
    memset(obs, 0, sizeof(*obs));
    obs->dt = dt;
    double omega_n = 2.0 * M_PI * bandwidth_hz;
    double p = exp(-omega_n * dt);
    obs->l1 = 1.0 - p * p;
    obs->l2 = (1.0 - p) * (1.0 - p) / dt;
}

double ecam_velocity_observer_update(ecam_velocity_observer_t *obs, double pos_meas, double torque_cmd)
{
    if (!obs) return 0.0;
    double pos_pred = obs->pos_hat + obs->vel_hat * obs->dt;
    double vel_pred = obs->vel_hat;
    (void)torque_cmd;
    double pos_err = pos_meas - pos_pred;
    obs->pos_hat = pos_pred + obs->l1 * pos_err;
    obs->vel_hat = vel_pred + obs->l2 * pos_err;
    return obs->vel_hat;
}

/* Cross-axis decoupling compensation for multi-axis cam systems.
 * For 2-axis inertia-coupled: T1_cmd = T1_ref + (J12/J11)*T2_actual
 * Cancels reaction torques between mechanically coupled axes.
 * Used in dual-motor gantries and multi-axis flying shears. */

double ecam_decoupling_compensate(const ecam_decoupling_t *dec, double torque_other_axis)
{
    if (!dec || fabs(dec->J11) < ECAM_EPSILON) return 0.0;
    double coupling = dec->J12 / dec->J11;
    return coupling * dec->coupling_factor * torque_other_axis;
}

/* Integrated cam following-error compensation.
 * Per servo cycle: e = pos_cmd - pos_actual
 * PID correction u_pid = PID(e, dt)
 * Apply velocity trim: slave_actual += u_pid * dt
 * Standard cascaded P-V-T structure in Siemens SINAMICS,
 * Rockwell Kinetix, Bosch Rexroth IndraDrive, Yaskawa Sigma. */

int ecam_cam_following_compensate(ecam_runtime_t *rt, const ecam_feedforward_cfg_t *ff, ecam_pid_t *pid, double dt)
{
    if (!rt || !ff || !pid || dt < ECAM_EPSILON) return -1;
    if (!rt->active) return -1;
    double error = rt->slave_pos - rt->slave_actual;
    rt->following_error = error;
    double pid_output = ecam_pid_update(pid, error, dt);
    double ff_torque = ecam_feedforward_torque(ff, rt->slave_vel, rt->slave_acc);
    rt->slave_actual += pid_output * dt;
    double pos_err = rt->slave_pos - rt->slave_actual;
    if (fabs(pos_err) > rt->peak_error) rt->peak_error = fabs(pos_err);
    (void)ff_torque;
    return 0;
}
