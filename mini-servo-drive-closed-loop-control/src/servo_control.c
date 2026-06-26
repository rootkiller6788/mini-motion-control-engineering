#include "servo_control.h"
#include "servo_core.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/*============================================================================
 * L3: PI Controller Implementation
 *
 * Supports three discrete forms:
 *   1. Positional (absolute) with backward Euler integration
 *   2. Incremental (velocity) form
 *   3. Trapezoidal (Tustin) integration
 *
 * Four anti-windup strategies:
 *   1. None - no protection
 *   2. Clamping - freeze integrator when saturated
 *   3. Back-calculation - correct integrator proportional to excess
 *   4. Conditional integration - integrate only when output within limits
 *
 * Bumpless transfer via tracking mode:
 *   When tracking_active is set, the output follows tracking_ref
 *   instead of the PI calculation. The integrator is pre-loaded to
 *   ensure smooth transition when tracking ends.
 *
 * Reference:
 *   Astrom & Hagglund, PID Controllers: Theory, Design, Tuning (1995)
 *   Peng, Vrancic, Hanus - "Anti-windup, bumpless, and conditioned
 *     transfer techniques for PID controllers"
 *     IEEE Control Systems Magazine, Vol.16, No.4, 1996
 *============================================================================*/

void pi_init(pi_controller_t *pi, double kp, double ki, double kd,
             double out_min, double out_max, double dt, pi_form_t form)
{
    if (pi == NULL) return;
    memset(pi, 0, sizeof(pi_controller_t));
    pi->kp = kp;
    pi->ki = ki;
    pi->kd = kd;
    pi->output_min = out_min;
    pi->output_max = out_max;
    pi->dt = dt;
    pi->form = form;
    pi->aw_mode = AW_CLAMPING;
    pi->kaw = 1.0;
    pi->filter_coeff = 0.0;
    pi->tracking_active = false;
    pi->saturated = false;
}

void pi_set_anti_windup(pi_controller_t *pi, anti_windup_t mode, double kaw)
{
    if (pi == NULL) return;
    pi->aw_mode = mode;
    pi->kaw = kaw;
}

void pi_reset(pi_controller_t *pi)
{
    if (pi == NULL) return;
    pi->integral = 0.0;
    pi->derivative = 0.0;
    pi->error = 0.0;
    pi->prev_error = 0.0;
    pi->output = 0.0;
    pi->saturated = false;
}

void pi_set_tracking(pi_controller_t *pi, double tracking_ref)
{
    if (pi == NULL) return;
    pi->tracking_active = true;
    pi->tracking_ref = tracking_ref;
    /* Pre-load integrator for bumpless transfer */
    pi->integral = tracking_ref - pi->kp * pi->error;
    if (pi->integral > pi->output_max) pi->integral = pi->output_max;
    if (pi->integral < pi->output_min) pi->integral = pi->output_min;
    pi->output = tracking_ref;
}

void pi_set_gains(pi_controller_t *pi, double kp, double ki, double kd)
{
    if (pi == NULL) return;
    pi->kp = kp;
    pi->ki = ki;
    pi->kd = kd;
}
double pi_step(pi_controller_t *pi, double setpoint, double feedback)
{
    if (pi == NULL) return 0.0;

    pi->setpoint = setpoint;
    pi->feedback = feedback;
    pi->prev_error = pi->error;
    pi->error = setpoint - feedback;

    /* Tracking mode: output follows external reference */
    if (pi->tracking_active) {
        pi->output = pi->tracking_ref;
        return pi->output;
    }

    double p_term = pi->kp * pi->error;
    double i_term = 0.0;
    double d_term = 0.0;

    /* Integral term */
    switch (pi->form) {
    case PI_FORM_POSITIONAL:
        /* Backward Euler: integral += Ki * Ts * e[k] */
        if (pi->ki != 0.0 && pi->dt > 0.0) {
            pi->integral += pi->ki * pi->dt * pi->error;
        }
        i_term = pi->integral;
        break;

    case PI_FORM_INCREMENTAL:
        /* Incremental form handled separately below */
        i_term = 0.0;
        break;

    case PI_FORM_TRAPEZOIDAL:
        /* Tustin: integral += Ki * Ts * (e[k] + e[k-1]) / 2 */
        if (pi->ki != 0.0 && pi->dt > 0.0) {
            pi->integral += pi->ki * pi->dt
                          * (pi->error + pi->prev_error) / 2.0;
        }
        i_term = pi->integral;
        break;
    }

    /* Derivative term (filtered derivative on error) */
    if (pi->kd != 0.0 && pi->dt > 0.0) {
        double deriv_raw = pi->kd * (pi->error - pi->prev_error) / pi->dt;
        /* First-order filter on derivative */
        double alpha = pi->dt / (pi->dt + pi->filter_coeff);
        if (alpha > 1.0) alpha = 1.0;
        pi->derivative = alpha * deriv_raw + (1.0 - alpha) * pi->derivative;
        d_term = pi->derivative;
    }

    double output_raw;

    if (pi->form == PI_FORM_INCREMENTAL) {
        /* Incremental PI:
         *   du = Kp*(e[k]-e[k-1]) + Ki*Ts*e[k] + Kd/Ts*(e[k]-2e[k-1]+e[k-2])
         *   u[k] = u[k-1] + du
         */
        double du = pi->kp * (pi->error - pi->prev_error);
        if (pi->ki != 0.0 && pi->dt > 0.0) {
            du += pi->ki * pi->dt * pi->error;
        }
        if (pi->kd != 0.0 && pi->dt > 0.0) {
            /* Store second previous error for incremental derivative */
            static double e_prev2 = 0.0;
            du += pi->kd / pi->dt * (pi->error - 2.0 * pi->prev_error + e_prev2);
            e_prev2 = pi->prev_error;
        }
        output_raw = pi->output + du;
    } else {
        output_raw = p_term + i_term + d_term;
    }

    /* Output saturation and anti-windup */
    double output_sat = output_raw;
    bool was_saturated = false;

    if (output_raw > pi->output_max) {
        output_sat = pi->output_max;
        was_saturated = true;
    } else if (output_raw < pi->output_min) {
        output_sat = pi->output_min;
        was_saturated = true;
    }

    pi->saturated = was_saturated;

    switch (pi->aw_mode) {
    case AW_CLAMPING:
        if (was_saturated) {
            /* Freeze integrator (undo the last integral update) */
            if (pi->form == PI_FORM_POSITIONAL || pi->form == PI_FORM_TRAPEZOIDAL) {
                if (pi->ki != 0.0 && pi->dt > 0.0) {
                    pi->integral -= pi->ki * pi->dt * pi->error;
                }
            }
        }
        break;

    case AW_BACK_CALC:
        if (was_saturated) {
            /* Correct integrator: integral += Kaw * (u_sat - u_unlim) * dt */
            if (pi->kaw > 0.0 && pi->dt > 0.0) {
                pi->integral += pi->kaw * (output_sat - output_raw) * pi->dt;
            }
        }
        break;

    case AW_CONDITIONAL:
        /* Only integrate when output is within limits */
        if (was_saturated && pi->error * output_raw > 0.0) {
            /* Error driving output further into saturation, stop integrating */
            if (pi->form == PI_FORM_POSITIONAL || pi->form == PI_FORM_TRAPEZOIDAL) {
                if (pi->ki != 0.0 && pi->dt > 0.0) {
                    pi->integral -= pi->ki * pi->dt * pi->error;
                }
            }
        }
        break;

    default:
        break;
    }

    pi->output = output_sat;
    return pi->output;
}
/*============================================================================
 * L2: Current Loop Initialization and Execution
 *
 * dq current PI controller design by pole placement:
 *   Plant (SPMSM, d-axis decoupled): G_plant(s) = 1/(Ls*s + Rs)
 *   PI controller: G_pi(s) = Kp + Ki/s = Kp*(s + Ki/Kp)/s
 *
 *   Choose bandwidth w_bw [rad/s] = 2*pi*f_bw:
 *     Kp = Ls * w_bw
 *     Ki = Rs * w_bw
 *
 *   This cancels the pole at -Rs/Ls with the PI zero, resulting in
 *   a first-order closed-loop response with time constant 1/w_bw.
 *
 * For IPMSM (Ld != Lq), separate gains for d and q axes:
 *   Kp_d = Ld * w_bw,   Ki_d = Rs * w_bw
 *   Kp_q = Lq * w_bw,   Ki_q = Rs * w_bw
 *
 * Current loop update rate is typically the PWM frequency (8-16 kHz).
 *
 * Reference:
 *   Harnefors & Nee, IEEE Trans. IA, Vol.34, No.1, 1998
 *   Rowan & Kerkman, IEEE Trans. IA, Vol.22, No.4, 1986
 *============================================================================*/

void current_loop_init(current_loop_t *cl, double rs, double ld, double lq,
                       double flux_pm, double vdc, double dt)
{
    if (cl == NULL) return;
    memset(cl, 0, sizeof(current_loop_t));

    cl->rs_ohm = rs;
    cl->ld_h = ld;
    cl->lq_h = lq;
    cl->flux_pm_wb = flux_pm;
    cl->vdc_bus = vdc;
    cl->decoupling_enabled = true;

    /* Default current loop bandwidth: 1000 Hz */
    double bw_default = 1000.0;

    /* d-axis PI */
    pi_init(&cl->pi_d, ld * 2.0 * M_PI * bw_default,
            rs * 2.0 * M_PI * bw_default, 0.0,
            -vdc * 1.1, vdc * 1.1, dt, PI_FORM_POSITIONAL);
    pi_set_anti_windup(&cl->pi_d, AW_BACK_CALC, 0.5);

    /* q-axis PI */
    pi_init(&cl->pi_q, lq * 2.0 * M_PI * bw_default,
            rs * 2.0 * M_PI * bw_default, 0.0,
            -vdc * 1.1, vdc * 1.1, dt, PI_FORM_POSITIONAL);
    pi_set_anti_windup(&cl->pi_q, AW_BACK_CALC, 0.5);
}

void current_loop_set_bandwidth(current_loop_t *cl, double bw_hz)
{
    if (cl == NULL || bw_hz <= 0.0) return;
    double w_bw = 2.0 * M_PI * bw_hz;

    pi_set_gains(&cl->pi_d, cl->ld_h * w_bw, cl->rs_ohm * w_bw, 0.0);
    pi_set_gains(&cl->pi_q, cl->lq_h * w_bw, cl->rs_ohm * w_bw, 0.0);
}

double current_loop_step(current_loop_t *cl, double id_ref, double iq_ref,
                         double id_fb, double iq_fb, double we, double vdc)
{
    if (cl == NULL) return 0.0;

    cl->id_ref = id_ref;
    cl->iq_ref = iq_ref;
    cl->id_fb = id_fb;
    cl->iq_fb = iq_fb;
    cl->we_rad_per_s = we;
    cl->vdc_bus = vdc;

    /* Run PI controllers */
    double vd_pi = pi_step(&cl->pi_d, id_ref, id_fb);
    double vq_pi = pi_step(&cl->pi_q, iq_ref, iq_fb);

    /* Cross-coupling decoupling feedforward */
    cl->vd_ff = 0.0;
    cl->vq_ff = 0.0;
    if (cl->decoupling_enabled) {
        /*
         * Decoupling terms:
         *   vd_ff = -we * Lq * iq      (cancels q-axis coupling into d-axis)
         *   vq_ff = +we * (Ld * id + flux_pm)  (cancels d-axis and PM flux coupling)
         */
        cl->vd_ff = -we * cl->lq_h * iq_fb;
        cl->vq_ff =  we * (cl->ld_h * id_fb + cl->flux_pm_wb);
    }

    cl->vd_ref = vd_pi + cl->vd_ff;
    cl->vq_ref = vq_pi + cl->vq_ff;

    /* Clamp voltage commands to DC bus limit */
    double v_max = vdc / sqrt(3.0);
    if (cl->vd_ref >  v_max) cl->vd_ref =  v_max;
    if (cl->vd_ref < -v_max) cl->vd_ref = -v_max;
    if (cl->vq_ref >  v_max) cl->vq_ref =  v_max;
    if (cl->vq_ref < -v_max) cl->vq_ref = -v_max;

    return cl->vq_ref; /* Return q-axis voltage (torque-producing) */
}
/*============================================================================
 * L2: Velocity Loop Initialization and Execution
 *
 * Pole placement design:
 *   PI: C(s) = Kp_v + Ki_v/s = Kp_v * (s + Ki_v/Kp_v) / s
 *   Plant (rigid body, neglecting B): P(s) = Kt / (J * s)
 *   Open-loop: L(s) = Kt * (Kp_v*s + Ki_v) / (J * s^2)
 *   Closed-loop: G_cl(s) = (Kt/J)*(Kp_v*s + Ki_v) / (s^2 + (Kt*Kp_v/J)*s + Kt*Ki_v/J)
 *
 * Compare with standard 2nd order: s^2 + 2*zeta*w_n*s + w_n^2
 *   => Kp_v = 2 * zeta * w_n * J / Kt
 *   => Ki_v = w_n^2 * J / Kt
 *
 * Symmetric Optimum (for systems with small parasitic delays):
 *   Kp_v = J / (a * T_sum * Kt)
 *   Ki_v = Kp_v / (a^2 * T_sum)
 *   where T_sum = 2*T_current + T_velocity
 *         a = 2..4 (symmetry factor, typically 2)
 *
 * Reference:
 *   Harnefors, Saarakkala, Hinkkanen - IEEE Trans. IE, Vol.60, No.5, 2013
 *   Kessler - "Das symmetrische Optimum", Regelungstechnik, 1958
 *============================================================================*/

void velocity_loop_init(velocity_loop_t *vl, double inertia, double kt, double dt)
{
    if (vl == NULL) return;
    memset(vl, 0, sizeof(velocity_loop_t));

    vl->inertia_kgm2 = inertia;
    vl->kt_nm_per_a = kt;
    vl->feedforward_enabled = false;
    vl->friction_comp_enabled = false;
    vl->vel_filter_fc_hz = 500.0;

    /* Default velocity loop bandwidth: 200 Hz, damping 1.0 */
    double w_n = 2.0 * M_PI * 200.0;
    double zeta = 1.0;
    double kp_v = 2.0 * zeta * w_n * inertia / kt;
    double ki_v = w_n * w_n * inertia / kt;

    /* Torque limits from typical motor data */
    pi_init(&vl->pi, kp_v, ki_v, 0.0, -10.0, 10.0, dt, PI_FORM_POSITIONAL);
    pi_set_anti_windup(&vl->pi, AW_BACK_CALC, 0.3);
    vl->output_max_nm = 10.0;
    vl->output_min_nm = -10.0;
}

void velocity_loop_set_bandwidth(velocity_loop_t *vl, double bw_hz, double damping)
{
    if (vl == NULL || bw_hz <= 0.0) return;
    double w_n = 2.0 * M_PI * bw_hz;
    if (damping <= 0.0) damping = 1.0;

    double kp_v = 2.0 * damping * w_n * vl->inertia_kgm2 / vl->kt_nm_per_a;
    double ki_v = w_n * w_n * vl->inertia_kgm2 / vl->kt_nm_per_a;
    pi_set_gains(&vl->pi, kp_v, ki_v, 0.0);

    /* Update saturation limits */
    vl->pi.output_max = vl->output_max_nm;
    vl->pi.output_min = vl->output_min_nm;
}

double velocity_loop_step(velocity_loop_t *vl, double vel_ref, double vel_fb,
                          double accel_ref)
{
    if (vl == NULL) return 0.0;

    vl->velocity_ref_rpm = vel_ref;
    vl->velocity_fb_rpm = vel_fb;
    vl->accel_ref = accel_ref;

    /* Torque feedforward */
    vl->torque_ff_nm = 0.0;
    if (vl->feedforward_enabled) {
        /* Inertia compensation: T = J * alpha */
        double alpha_rad_per_s2 = accel_ref * (2.0 * M_PI) / 60.0; /* RPM/s -> rad/s^2 */
        vl->torque_ff_nm = vl->inertia_kgm2 * alpha_rad_per_s2;
    }

    /* Friction compensation */
    if (vl->friction_comp_enabled) {
        /* Coulomb friction: constant opposing torque */
        if (vel_fb > 0.0) {
            vl->torque_ff_nm += vl->coulomb_friction;
        } else if (vel_fb < 0.0) {
            vl->torque_ff_nm -= vl->coulomb_friction;
        }
        /* Viscous friction: proportional to velocity */
        double vel_rad_per_s = vel_fb * (2.0 * M_PI) / 60.0;
        vl->torque_ff_nm += vl->viscous_coeff * vel_rad_per_s;
    }

    /* Run PI controller */
    vl->torque_ref_nm = pi_step(&vl->pi, vel_ref, vel_fb);

    /* Add feedforward */
    vl->torque_ref_nm += vl->torque_ff_nm;

    /* Clamp total torque command */
    if (vl->torque_ref_nm > vl->output_max_nm)  vl->torque_ref_nm = vl->output_max_nm;
    if (vl->torque_ref_nm < vl->output_min_nm)  vl->torque_ref_nm = vl->output_min_nm;

    return vl->torque_ref_nm;
}
/*============================================================================
 * L2: Position Loop Implementation
 *
 * P-only position controller:
 *   w_ref = Kv * (pos_ref - pos_fb)
 *   where Kv [1/s] is the position loop proportional gain.
 *
 * With velocity feedforward:
 *   w_ref = Kv * e_pos + Kv_ff * v_profile
 *
 * Steady-state following error for constant velocity v:
 *   e_ss = v / Kv
 *   For example: v=1000 RPM, Kv=20 1/s => e_ss = 50 RPM equivalent error
 *
 * Bandwidth: w_n_pos ≈ Kv (for P-only control)
 *   Kv typically 10-100 [1/s] for machine tools
 *
 * PID position controller:
 *   w_ref = Kp*e + Ki*integral(e) + Kd*de/dt
 *   Integral term eliminates steady-state error (useful for holding).
 *   Derivative term adds damping.
 *
 * Reference:
 *   Ellis, Control System Design Guide, 4th Ed., Elsevier (2012), Ch.8
 *   Altintas, Manufacturing Automation, 2nd Ed., Cambridge (2012), Ch.6
 *============================================================================*/

void position_loop_init(position_loop_t *pl, double kv, double dt)
{
    (void)dt; /* Reserved for future PID/rate limiting */
    if (pl == NULL) return;
    memset(pl, 0, sizeof(position_loop_t));
    pl->kp = kv;
    pl->ki = 0.0;
    pl->kd = 0.0;
    pl->kv_ff = 1.0;
    pl->output_max = 6000.0;
    pl->following_error_limit = 10000.0;
    pl->integral_enabled = false;
    pl->feedforward_enabled = false;
    pl->pos_integral = 0.0;
    pl->prev_pos_error = 0.0;
}

void position_loop_set_kv(position_loop_t *pl, double kv)
{
    if (pl == NULL) return;
    pl->kp = kv;
}

double position_loop_step(position_loop_t *pl, double pos_ref, double pos_fb,
                          double vel_ff)
{
    if (pl == NULL) return 0.0;

    pl->pos_ref_user = pos_ref;
    pl->pos_fb_user = pos_fb;
    pl->vel_ff_user = vel_ff;
    pl->prev_pos_error = pl->pos_error_user;
    pl->pos_error_user = pos_ref - pos_fb;

    /* Check following error limit */
    if (fabs(pl->pos_error_user) > pl->following_error_limit) {
        /* Following error exceeded - would trigger fault in real drive */
    }

    /* Proportional term */
    double vel_cmd = pl->kp * pl->pos_error_user;

    /* Integral term */
    if (pl->integral_enabled && pl->ki != 0.0) {
        /* Using dt from position loop (assumed stored elsewhere) */
        pl->pos_integral += pl->ki * pl->pos_error_user;
        vel_cmd += pl->pos_integral;
        /* Anti-windup: clamp integrator */
        if (vel_cmd > pl->output_max) {
            pl->pos_integral -= pl->ki * pl->pos_error_user;
        } else if (vel_cmd < -pl->output_max) {
            pl->pos_integral -= pl->ki * pl->pos_error_user;
        }
    }

    /* Derivative term */
    if (pl->kd != 0.0) {
        double delta_error = pl->pos_error_user - pl->prev_pos_error;
        vel_cmd += pl->kd * delta_error;
    }

    /* Velocity feedforward */
    if (pl->feedforward_enabled) {
        vel_cmd += pl->kv_ff * vel_ff;
    }

    /* Clamp velocity command */
    if (vel_cmd > pl->output_max)  vel_cmd = pl->output_max;
    if (vel_cmd < -pl->output_max) vel_cmd = -pl->output_max;

    pl->vel_ref_user = vel_cmd;
    return vel_cmd;
}
/*============================================================================
 * L2: Cascaded Control Initialization and Execution
 *
 * The cascaded control structure orchestrates all three loops.
 * Execution order: position -> velocity -> current (outer to inner).
 *
 * Multi-rate control:
 *   - Current loop: runs at PWM frequency (16 kHz typical)
 *   - Velocity loop: runs at 1/2 to 1/4 of current rate (4 kHz)
 *   - Position loop: runs at 1/2 to 1/10 of velocity rate (500 Hz)
 *
 * Each loop computes its output and passes it as the reference to
 * the next inner loop:
 *   position_loop -> vel_ref -> velocity_loop -> torque_ref -> current_loop -> v_out
 *
 * The bandwidth separation rule (factor of 5-10 between loops) ensures
 * that each loop's dynamics are fast enough relative to the outer loop,
 * preventing interaction and ensuring stability.
 *============================================================================*/

void cascaded_control_init(cascaded_control_t *cc, const servo_motor_params_t *motor,
                           double inertia, double dt_cur, double dt_vel, double dt_pos)
{
    if (cc == NULL || motor == NULL) return;
    memset(cc, 0, sizeof(cascaded_control_t));

    /* Initialize current loop */
    current_loop_init(&cc->cur, motor->phase_resistance_ohm,
                      motor->ld_mh * 1e-3, motor->lq_mh * 1e-3,
                      motor->flux_linkage_wb, 325.0, dt_cur);

    /* Initialize velocity loop */
    double inertia_kgm2 = inertia * 1e-4; /* Convert kg*cm^2 to kg*m^2 */
    velocity_loop_init(&cc->vel, inertia_kgm2, motor->torque_constant_kt_nm_a, dt_vel);

    /* Set torque limits from motor parameters */
    cc->vel.output_max_nm = motor->peak_torque_nm;
    cc->vel.output_min_nm = -motor->peak_torque_nm;
    cc->vel.pi.output_max = motor->peak_torque_nm;
    cc->vel.pi.output_min = -motor->peak_torque_nm;

    /* Initialize position loop */
    position_loop_init(&cc->pos, 50.0, dt_pos);

    /* Initialize profile generator */
    profile_init(&cc->profile);

    /* Default: all loops active */
    cc->pos_loop_active = true;
    cc->vel_loop_active = true;
    cc->cur_loop_active = true;
}

void cascaded_control_set_bandwidths(cascaded_control_t *cc, double bw_cur_hz,
                                     double bw_vel_hz, double bw_pos_hz)
{
    if (cc == NULL) return;
    if (bw_cur_hz > 0.0) current_loop_set_bandwidth(&cc->cur, bw_cur_hz);
    if (bw_vel_hz > 0.0) velocity_loop_set_bandwidth(&cc->vel, bw_vel_hz, 1.0);
    if (bw_pos_hz > 0.0) position_loop_set_kv(&cc->pos, bw_pos_hz);
}

void cascaded_control_execute(cascaded_control_t *cc, double pos_ref, double vel_ref,
                              double pos_fb, double vel_fb, double we,
                              double id_fb, double iq_fb, double vdc)
{
    if (cc == NULL) return;

    double vel_cmd = vel_ref;
    double torque_cmd = 0.0;

    /* Position loop (outermost) */
    if (cc->pos_loop_active) {
        vel_cmd = position_loop_step(&cc->pos, pos_ref, pos_fb, vel_ref);
    }

    /* Velocity loop (middle) */
    if (cc->vel_loop_active) {
        torque_cmd = velocity_loop_step(&cc->vel, vel_cmd, vel_fb, 0.0);
    }

    cc->torque_command_nm = torque_cmd;

    /* Convert torque to iq reference using Kt */
    double iq_ref = 0.0;
    double id_ref = 0.0;
    if (cc->cur.ld_h > 0.0 && cc->cur.lq_h > 0.0 && cc->vel.kt_nm_per_a > 0.0) {
        iq_ref = torque_cmd / cc->vel.kt_nm_per_a;
        /* For IPMSM, compute optimal id for MTPA:
         *   id_mtpa = (flux_pm/(2*(Lq-Ld))) - sqrt(flux_pm^2/(4*(Lq-Ld)^2) + iq^2)
         * For SPMSM (Ld=Lq), id_ref = 0 (maximum torque per ampere)
         */
        id_ref = 0.0; /* SPMSM default */
    }

    cc->current_command_a = iq_ref;

    /* Current loop (innermost) */
    if (cc->cur_loop_active) {
        current_loop_step(&cc->cur, id_ref, iq_ref, id_fb, iq_fb, we, vdc);
        cc->vd_output_v = cc->cur.vd_ref;
        cc->vq_output_v = cc->cur.vq_ref;
    }
}
/*============================================================================
 * L5: Feedforward Functions
 *
 * Acceleration feedforward compensates for inertia:
 *   T_ff = J_total * alpha
 *   where alpha = dw/dt [rad/s^2]
 *
 * Friction feedforward compensates for:
 *   - Coulomb friction: Tc * sign(w)  (constant, opposes motion)
 *   - Viscous friction: B * w         (proportional to speed)
 *
 * Gravity feedforward compensates for gravitational load:
 *   T_ff = m * g * r / N  (for rotary motor with linear load)
 *   where: m = mass [kg], g = 9.81 [m/s^2], r = radius [m], N = gear ratio
 *
 * Reference:
 *   Ellis, Control System Design Guide, 4th Ed., Elsevier (2012), Ch.9
 *============================================================================*/

double servo_accel_feedforward(double inertia_kgm2, double accel_rad_per_s2,
                               double kt_nm_per_a)
{
    if (kt_nm_per_a <= 0.0) return 0.0;
    double torque_nm = inertia_kgm2 * accel_rad_per_s2;
    return torque_nm / kt_nm_per_a; /* Return current equivalent [A] */
}

double servo_friction_feedforward(double vel_rpm, double coulomb_nm,
                                  double viscous_per_krpm)
{
    double torque_nm = 0.0;
    /* Coulomb friction */
    if (vel_rpm > 0.01) {
        torque_nm += coulomb_nm;
    } else if (vel_rpm < -0.01) {
        torque_nm -= coulomb_nm;
    }
    /* Viscous friction */
    torque_nm += viscous_per_krpm * (vel_rpm / 1000.0);
    return torque_nm;
}

double servo_gravity_feedforward(double mass_kg, double g, double radius_m,
                                 double gear_ratio)
{
    if (gear_ratio <= 0.0) return 0.0;
    double linear_force = mass_kg * g;
    double torque_nm = linear_force * radius_m / gear_ratio;
    return torque_nm;
}

/*============================================================================
 * L5: Tuning Formula Functions
 *
 * Current PI tuning (pole placement):
 *   Kp = L * 2*pi*f_bw
 *   Ki = R * 2*pi*f_bw
 *
 * Velocity PI tuning (pole placement):
 *   Kp = 2*zeta*wn * J / Kt
 *   Ki = wn^2 * J / Kt
 *
 * Position P tuning:
 *   Kv = w_n_vel [rad/s] / 5  (factor of 5 bandwidth separation)
 *
 * Reference:
 *   Astrom & Hagglund, Advanced PID Control, ISA (2006)
 *============================================================================*/

void servo_tune_current_pi(double rs, double l_h, double bw_hz,
                           double *kp, double *ki)
{
    if (kp == NULL || ki == NULL) return;
    double w_bw = 2.0 * M_PI * bw_hz;
    *kp = l_h * w_bw;
    *ki = rs * w_bw;
}

void servo_tune_velocity_pi(double inertia_kgm2, double kt, double bw_hz,
                            double damping, double *kp, double *ki)
{
    if (kp == NULL || ki == NULL || kt <= 0.0) return;
    double w_n = 2.0 * M_PI * bw_hz;
    *kp = 2.0 * damping * w_n * inertia_kgm2 / kt;
    *ki = w_n * w_n * inertia_kgm2 / kt;
}

void servo_tune_position_p(double vel_bw_hz, double *kv)
{
    if (kv == NULL) return;
    double w_n_vel = 2.0 * M_PI * vel_bw_hz;
    *kv = w_n_vel / 5.0; /* Factor of 5 below velocity bandwidth */
    if (*kv < 1.0) *kv = 1.0;
}

/*============================================================================
 * L5/L8: MTPA (Maximum Torque Per Ampere) for IPMSM
 *
 * IPMSM torque equation includes reluctance torque from saliency:
 *   Te = (3/2)*Pp * [flux_pm*iq + (Ld - Lq)*id*iq]
 *
 * MTPA d-axis current formula (minimizing |I| for given iq):
 *   d(Te)/d(id) = 0,  d(Te)/d(iq) subject to Te = const
 *   => id = flux_pm/(2*(Lq-Ld)) - sqrt(flux_pm^2/(4*(Lq-Ld)^2) + iq^2)
 *
 * For SPMSM (Ld == Lq): id = 0 is optimal (no reluctance torque).
 *
 * The MTPA trajectory in the id-iq plane is a hyperbola that approaches
 * id = -flux_pm/(Lq-Ld) at infinite iq (the characteristic current).
 *
 * Reference:
 *   Morimoto, Sanada, Takeda - "Wide-speed operation of interior permanent
 *     magnet synchronous motors with high-performance current regulator"
 *     IEEE Trans. Industry Applications, Vol.30, No.4, 1994
 *   Jahns, Kliman, Neumann - "Interior PM synchronous motors for adjustable
 *     speed drives", IEEE Trans. IA, Vol.22, No.4, 1986
 *============================================================================*/

double servo_mtpa_id_ref(double flux_pm, double ld_mh, double lq_mh,
                         double iq_ref)
{
    double Ld = ld_mh * 1e-3; /* mH -> H */
    double Lq = lq_mh * 1e-3;
    double delta_L = Lq - Ld;

    /* SPMSM: no saliency, id=0 is optimal */
    if (fabs(delta_L) < 1e-6) {
        return 0.0;
    }

    /* IPMSM: MTPA id calculation */
    /* Formula: id = flux_pm/(2*(Lq-Ld)) - sqrt((flux_pm/(2*(Lq-Ld)))^2 + iq^2) */
    double a = flux_pm / (2.0 * delta_L);
    double iq_sq = iq_ref * iq_ref;
    double radical = a * a + iq_sq;
    if (radical < 0.0) radical = 0.0;

    double id_mtpa = a - sqrt(radical);
    /* MTPA id should be <= 0 (flux-weakening direction) for typical IPMSM */
    return id_mtpa;
}

/*============================================================================
 * L8: Field Weakening Control
 *
 * Principle: When back-EMF exceeds available DC bus voltage, the current
 * regulator saturates. Field weakening reduces the effective flux linkage
 * by injecting negative d-axis current, lowering the back-EMF.
 *
 * Voltage limit from DC bus (linear SVPWM):
 *   Vmax = Vdc / sqrt(3)
 *
 * Steady-state voltage equations (neglecting resistance at high speed):
 *   vd = -we * Lq * iq
 *   vq = we * (Ld * id + flux_pm)
 *
 * Voltage limit circle: vd^2 + vq^2 <= Vmax^2
 * => (we*Lq*iq)^2 + (we*(Ld*id+flux_pm))^2 <= Vmax^2
 *
 * Field-weakening id solution:
 *   id_fw = (1/Ld) * (flux_pm - sqrt((Vmax/we)^2 - (Lq*iq)^2))
 *
 * The characteristic speed (base speed) is:
 *   we_base = Vmax / flux_pm
 *
 * For operation above we_base, id is set more negative.
 *
 * Implementation divides the id_ref:
 *   1. Compute MTPA id (normal operation below base speed)
 *   2. Compute FW id (if voltage limit is approached)
 *   3. Take the smaller (more negative) of the two -- the voltage limit
 *      is the binding constraint
 *
 * Reference:
 *   Kim & Sul - "Speed control of interior permanent magnet synchronous
 *     motor drive for the flux weakening operation"
 *     IEEE Trans. Industry Applications, Vol.33, No.1, 1997
 *   Morimoto, Takeda, Hirasa, Taniguchi - "Expansion of operating limits
 *     for PM motor by current vector control considering inverter capacity"
 *     IEEE Trans. IA, Vol.26, No.5, 1990
 *============================================================================*/

int servo_field_weakening_id(double flux_pm, double ld_mh, double lq_mh,
                             double vdc, double we_elec, double iq_ref,
                             double *vd_lim, double *vq_lim)
{
    double Lq = lq_mh * 1e-3;
    (void)ld_mh; /* d-axis inductance reserved for full FW id calculation */
    (void)flux_pm; /* flux reserved for vq back-EMF estimation */
    double Vmax = vdc / sqrt(3.0);

    /* Default voltage limits */
    if (vd_lim) *vd_lim = Vmax;
    if (vq_lim) *vq_lim = Vmax;

    /* Below base speed: MTPA id already covers, no FW needed */
    double we_abs = fabs(we_elec);
    if (we_abs < 1e-3) return 0;

    /* Compute voltage from back-EMF and cross-coupling terms */
    double vd_req = -we_elec * Lq * iq_ref;       /* Cross-coupling in d-axis */
    double vq_req = we_elec * flux_pm;             /* Back-EMF (dominant) */
    /* Full voltage including id term: vq = we*(Ld*id + flux_pm) */
    /* At id=0: vq_peak = we * flux_pm */
    double v_mag = sqrt(vd_req * vd_req + vq_req * vq_req);

    /* Check if we're approaching voltage limit */
    double voltage_margin = Vmax * 0.95; /* 5% margin for current regulation */
    if (v_mag <= voltage_margin) {
        return 0; /* Normal operation, no field weakening needed */
    }

    /* Field weakening active: compute reduced voltage limits */
    /* The q-axis voltage is allocated the remaining headroom after d-axis */
    /* vq_max = sqrt(Vmax^2 - vd^2) */
    double vd_sq = vd_req * vd_req;
    double vq_max_sq = Vmax * Vmax - vd_sq;
    if (vq_max_sq < 0.0) vq_max_sq = 0.0;
    double vq_max = sqrt(vq_max_sq);

    if (vd_lim) *vd_lim = Vmax;
    if (vq_lim) *vq_lim = vq_max;

    return 1; /* Field weakening active */
}

/*============================================================================
 * L8: Online Inertia Estimation via Recursive Least Squares (RLS)
 *
 * Problem: The load inertia may change during operation (e.g., robot
 * arm with varying payload). Knowing the inertia enables adaptive gain
 * scheduling and accurate feedforward.
 *
 * Mechanical model (discrete):
 *   J * (w[k] - w[k-1]) / Ts = Kt * iq[k-1]
 *
 * RLS formulation (scalar, 1-parameter):
 *   Parameter: theta = 1/J
 *   Output: y[k] = alpha[k] = (w[k] - w[k-1]) / Ts
 *   Regressor: phi[k] = Kt * iq[k-1]
 *
 * RLS update:
 *   e[k] = y[k] - phi[k] * theta_hat[k-1]
 *   K[k] = P[k-1] * phi[k] / (lambda + phi[k]^2 * P[k-1])
 *   theta_hat[k] = theta_hat[k-1] + K[k] * e[k]
 *   P[k] = (1/lambda) * (1 - K[k] * phi[k]) * P[k-1]
 *
 * Forgetting factor lambda (0.9-0.999):
 *   - Closer to 1: slower adaptation, lower noise sensitivity
 *   - Closer to 0: faster adaptation, more noise-sensitive
 *
 * To avoid estimation during low excitation (constant speed):
 *   Only update when |alpha| > threshold (sufficient acceleration).
 *
 * Reference:
 *   Awaya, Kato, Miyake, Ito - "New motion control with inertia
 *     identification function using disturbance observer"
 *     IEEE Trans. Industrial Electronics, Vol.39, No.6, 1992
 *   Ljung - System Identification: Theory for the User, 2nd Ed. (1999)
 *============================================================================*/

void inertia_estimator_init(inertia_estimator_t *ie, double kt,
                            double inertia0, double lambda, double ts)
{
    if (ie == NULL) return;
    memset(ie, 0, sizeof(inertia_estimator_t));
    ie->kt = kt;
    ie->lambda = lambda;
    if (ie->lambda < 0.8) ie->lambda = 0.8;
    if (ie->lambda > 1.0) ie->lambda = 0.999;
    ie->ts = ts;
    if (inertia0 <= 0.0) inertia0 = 1e-4;
    ie->inertia_est_kgm2 = inertia0;
    ie->theta_hat = 1.0 / inertia0;
    ie->P = 100.0; /* Large initial covariance: uncertain, fast learning */
    ie->converged = false;
    ie->sample_count = 0;
}

double inertia_estimator_step(inertia_estimator_t *ie, double velocity_rpm,
                              double iq_a)
{
    if (ie == NULL || ie->kt <= 0.0 || ie->ts <= 0.0) {
        return (ie) ? ie->inertia_est_kgm2 : 0.0;
    }

    double w_rad_per_s = velocity_rpm * (2.0 * M_PI) / 60.0;

    /* Compute acceleration from consecutive velocity measurements */
    double alpha = 0.0;
    if (ie->sample_count > 0 && ie->ts > 0.0) {
        alpha = (w_rad_per_s - ie->vel_prev) / ie->ts;
    }

    /* Only update when there is sufficient excitation */
    double alpha_threshold = 1.0; /* rad/s^2 */
    if (fabs(alpha) > alpha_threshold && ie->sample_count > 0) {
        double y = alpha;                         /* Output: acceleration */
        double phi = ie->kt * ie->iq_prev;        /* Regressor: Kt * iq */

        if (fabs(phi) > 1e-6) {
            /* RLS update */
            double lambda = ie->lambda;
            double P_phi = ie->P * phi;
            double denom = lambda + phi * P_phi;
            if (denom < 1e-12) denom = 1e-12;

            double K = P_phi / denom;
            double e = y - phi * ie->theta_hat;

            ie->theta_hat += K * e;
            ie->P = (1.0 / lambda) * (1.0 - K * phi) * ie->P;

            /* Update inertia estimate: J = 1/theta_hat */
            if (fabs(ie->theta_hat) > 1e-10) {
                ie->inertia_est_kgm2 = 1.0 / ie->theta_hat;
            }

            /* Clamp to plausible range */
            if (ie->inertia_est_kgm2 > 1.0) ie->inertia_est_kgm2 = 1.0;
            if (ie->inertia_est_kgm2 < 1e-6) ie->inertia_est_kgm2 = 1e-6;
        }

        /* Convergence check: P small => parameter converged */
        if (ie->P < 1.0) {
            ie->converged = true;
        }
    }

    ie->vel_prev = w_rad_per_s;
    ie->iq_prev = iq_a;
    ie->sample_count++;

    return ie->inertia_est_kgm2;
}

/*============================================================================
 * L8: Adaptive Gain Scheduling
 *
 * When load inertia changes (e.g., robot picks up a part), the velocity
 * loop PI gains must be adjusted to maintain target bandwidth and damping.
 *
 * Velocity loop pole placement with varying inertia:
 *   Kp_v(J_total) = 2 * zeta * w_n * J_total / Kt
 *   Ki_v(J_total) = w_n^2 * J_total / Kt
 *
 * Position loop gain scaling with inertia:
 *   Kv(J_total) = w_n_pos / sqrt(1 + J_load/J_motor)^0.2
 *   Roughly: reduce position gain as inertia increases to maintain stability.
 *
 * Implementation: Update PI gains only when inertia change exceeds a
 * deadband (e.g., 10%) to avoid excessive re-tuning.
 *
 * Reference:
 *   Ellis, G. - Observers in Control Systems, Academic Press (2002), Ch.7
 *   Fujita & Sawaki - "Auto-tuning method for servo system using on-line
 *     inertia estimation", IEEE ISIE 2008
 *============================================================================*/

void servo_adaptive_velocity_gains(velocity_loop_t *vl, double inertia_est,
                                   double bw_hz, double damping)
{
    if (vl == NULL || inertia_est <= 0.0 || bw_hz <= 0.0 ||
        vl->kt_nm_per_a <= 0.0) return;

    double w_n = 2.0 * M_PI * bw_hz;
    if (damping <= 0.0) damping = 1.0;

    double kp_new = 2.0 * damping * w_n * inertia_est / vl->kt_nm_per_a;
    double ki_new = w_n * w_n * inertia_est / vl->kt_nm_per_a;

    /* Deadband: only update if gains change by more than 10% */
    double kp_old = vl->pi.kp;
    double ki_old = vl->pi.ki;
    double kp_ratio = (kp_old > 1e-6) ? fabs(kp_new / kp_old - 1.0) : 1.0;
    double ki_ratio = (ki_old > 1e-6) ? fabs(ki_new / ki_old - 1.0) : 1.0;

    if (kp_ratio > 0.10 || ki_ratio > 0.10) {
        /* Update gains — need to apply bumpless transfer */
        double current_output = vl->pi.output;
        pi_set_gains(&vl->pi, kp_new, ki_new, vl->pi.kd);
        /* Re-scale integrator for new gains to avoid transient */
        vl->pi.integral = current_output - kp_new * vl->pi.error;
        /* Clamp integrator */
        if (vl->pi.integral > vl->pi.output_max) vl->pi.integral = vl->pi.output_max;
        if (vl->pi.integral < vl->pi.output_min) vl->pi.integral = vl->pi.output_min;
    }

    /* Update stored inertia */
    vl->inertia_kgm2 = inertia_est;
}

/*============================================================================
 * L8: Iterative Learning Control (ILC) for Repetitive Motion
 *
 * Problem: In many manufacturing tasks (pick-and-place, dispensing,
 * laser cutting), the motion trajectory repeats identically. Standard
 * feedback control produces the same tracking error each cycle. ILC
 * learns from past errors to improve tracking iteratively.
 *
 * Principle (PD-type ILC):
 *   u_{j+1}(k) = Q * [u_j(k) + gamma * e_j(k) + gamma_d * (e_j(k+1)-e_j(k))/Ts]
 *
 *   where:
 *     u_j(k) = feedforward signal at sample k, cycle j
 *     e_j(k) = tracking error (ref - actual) at sample k, cycle j
 *     gamma   = learning gain (0 < gamma < 1)
 *     Q       = robustness filter (lowpass for high-freq attenuation)
 *
 * Convergence condition (frequency domain):
 *   |Q(z) * (1 - gamma * P(z) * C(z) / (1 + P(z)*C(z)))| < 1  for all z
 *
 *   For a well-tuned feedback system (|S(z)| < 1 at all frequencies):
 *     |Q(z) * (1 - gamma)| < 1  =>  gamma < 2  (with Q=1)
 *   In practice: gamma = 0.1 to 0.5, Q cuts off above a few Hz.
 *
 * The Q-filter prevents amplification of non-repetitive disturbances
 * and high-frequency noise. A simple first-order lowpass:
 *   u_filtered = alpha * u_new + (1-alpha) * u_previous
 *   where alpha = Ts / (Ts + tau_q)
 *
 * Implementation stores the feedforward and error arrays from the
 * previous cycle. At each sample in the current cycle:
 *   1. Read previous-cycle feedforward: ff_prev = u_{j-1}(k)
 *   2. Read previous-cycle error:      e_prev  = e_{j-1}(k)
 *   3. Compute learning update:        u_new   = ff_prev + gamma * e_prev
 *   4. Apply Q-filter:                 u_filt  = alpha*u_new + (1-alpha)*ff_prev
 *   5. Store current error for next cycle learning
 *   6. Return u_filt as feedforward to inject
 *
 * Between cycles, ilc_cycle_complete() copies this cycle's errors into
 * the error buffer for the next cycle's learning update.
 *
 * Reference:
 *   Bristow, Tharayil, Alleyne - "A survey of iterative learning control"
 *     IEEE Control Systems Magazine, Vol.26, No.3, pp.96-114, 2006
 *   Norrlof & Gunnarsson - "Time and frequency domain convergence
 *     properties in iterative learning control"
 *     Int. Journal of Control, Vol.75, No.14, 2002
 *   Longman, R.W. - "Iterative learning control and repetitive control
 *     for engineering practice" Int. J. Control, Vol.73, No.10, 2000
 *============================================================================*/

void ilc_init(ilc_controller_t *ilc, uint32_t n_samples, double gain,
              double q_alpha, double dt)
{
    if (ilc == NULL || n_samples == 0) return;
    memset(ilc, 0, sizeof(ilc_controller_t));
    ilc->length = n_samples;
    ilc->index = 0;
    ilc->learning_gain = gain;
    if (ilc->learning_gain > 1.0) ilc->learning_gain = 1.0;
    if (ilc->learning_gain < 0.01) ilc->learning_gain = 0.1;
    ilc->q_filter_alpha = q_alpha;
    if (ilc->q_filter_alpha > 1.0) ilc->q_filter_alpha = 1.0;
    if (ilc->q_filter_alpha < 0.0) ilc->q_filter_alpha = 0.0;
    ilc->dt = dt;
    ilc->cycle_count = 0;
    ilc->initial_cycle = true;
    ilc->error_buffer = (double *)calloc(n_samples, sizeof(double));
    ilc->feedforward_buffer = (double *)calloc(n_samples, sizeof(double));
}

double ilc_update(ilc_controller_t *ilc, double error, double ff_prev)
{
    if (ilc == NULL || ilc->error_buffer == NULL || ilc->feedforward_buffer == NULL) {
        return ff_prev;
    }

    uint32_t k = ilc->index;
    if (k >= ilc->length) k = ilc->length - 1;

    double ff_out = ff_prev;

    if (!ilc->initial_cycle) {
        /* Learning from previous cycle */
        double e_prev = ilc->error_buffer[k];
        double ff_learned = ff_prev + ilc->learning_gain * e_prev;

        /* Q-filter (robustness lowpass) */
        if (ilc->q_filter_alpha > 0.0) {
            ff_out = ilc->q_filter_alpha * ff_learned
                   + (1.0 - ilc->q_filter_alpha) * ff_prev;
        } else {
            ff_out = ff_learned;
        }
    }

    /* Store this cycle's error for next cycle's learning */
    ilc->error_buffer[k] = error;

    ilc->index++;
    if (ilc->index >= ilc->length) {
        ilc->index = 0;
    }

    return ff_out;
}

void ilc_cycle_complete(ilc_controller_t *ilc)
{
    if (ilc == NULL) return;
    ilc->initial_cycle = false;
    ilc->cycle_count++;
    ilc->index = 0;
    /* Copy current error buffer -> feedforward buffer for next cycle */
    if (ilc->error_buffer && ilc->feedforward_buffer) {
        memcpy(ilc->feedforward_buffer, ilc->error_buffer,
               ilc->length * sizeof(double));
    }
}

void ilc_free(ilc_controller_t *ilc)
{
    if (ilc == NULL) return;
    if (ilc->error_buffer) { free(ilc->error_buffer); ilc->error_buffer = NULL; }
    if (ilc->feedforward_buffer) { free(ilc->feedforward_buffer); ilc->feedforward_buffer = NULL; }
}
