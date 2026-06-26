/**
 * @file servo_control.h
 * @brief Cascaded servo control loops: current, velocity, position
 *
 * Knowledge Coverage:
 *   L2 (Core Concepts): PI current control with dq decoupling,
 *       PI/PID velocity control with feedforward,
 *       P/PID position control, cascaded loop architecture,
 *       anti-windup strategies (back-calculation, clamping, tracking)
 *   L3 (Engineering Structures): Discrete PI implementation forms,
 *       velocity estimator, torque feedforward
 *   L5 (Algorithms): Pole placement tuning, bandwidth-based tuning,
 *       symmetric optimum method
 *
 * Architecture:
 *   Position cmd -> [P pos] -> Vel cmd -> [PI vel] -> Torque cmd -> [PI cur] -> Vout
 *                   |                      |                        |
 *                Encoder ----pos----------|----vel_est-------------|
 *                                       Current sensors -----------|
 *
 * Loop bandwidth hierarchy (typical):
 *   Current loop: 1-5 kHz (inner/fastest)
 *   Velocity loop: 100-500 Hz (middle), BW_vel <= BW_cur / 5
 *   Position loop: 10-100 Hz (outer/slowest), BW_pos <= BW_vel / 5
 *
 * Reference:
 *   Astrom & Hagglund, PID Controllers: Theory, Design, and Tuning (1995)
 *   Leonhard, Control of Electrical Drives, 3rd Ed. (2001)
 *   Ellis, Control System Design Guide, 4th Ed., Elsevier (2012)
 */

#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdbool.h>
#include "servo_core.h"

/*============================================================================
 * L2: PI Controller (Multiple Discrete Forms)
 *
 * Continuous PI:
 *   u(t) = Kp * e(t) + Ki * integral(0..t) e(tau) dtau
 *
 * Discrete forms:
 *
 *   Positional (absolute) form with backward Euler:
 *     integral[k] = integral[k-1] + Ki * Ts * e[k]
 *     u[k] = Kp * e[k] + integral[k]
 *
 *   Incremental (velocity) form:
 *     du[k] = Kp * (e[k] - e[k-1]) + Ki * Ts * e[k]
 *     u[k] = u[k-1] + du[k]
 *     Advantage: inherent anti-windup, bumpless parameter change
 *
 *   Trapezoidal (Tustin/bilinear):
 *     integral[k] = integral[k-1] + Ki * Ts * (e[k] + e[k-1])/2
 *     Better frequency response matching to continuous domain
 *
 * Anti-windup strategies:
 *   a) Clamping: freeze integrator when output saturated
 *   b) Back-calculation: integral -= Ts * Kaw * (u_sat - u_unlim)
 *   c) Conditional integration: integrate only when not saturated
 *   d) Tracking mode: follow external signal when loop not selected
 *============================================================================*/

typedef enum {
    PI_FORM_POSITIONAL  = 0,
    PI_FORM_INCREMENTAL = 1,
    PI_FORM_TRAPEZOIDAL = 2
} pi_form_t;

typedef enum {
    AW_NONE         = 0,
    AW_CLAMPING     = 1,
    AW_BACK_CALC    = 2,
    AW_CONDITIONAL  = 3
} anti_windup_t;

typedef struct {
    double   kp;                 /* Proportional gain */
    double   ki;                 /* Integral gain [1/s] */
    double   kd;                 /* Derivative gain [s] (for PID) */
    double   kaw;                /* Anti-windup gain (back-calculation) */
    double   setpoint;           /* Reference */
    double   feedback;           /* Measured value */
    double   error;              /* e[k] = SP - PV */
    double   prev_error;         /* e[k-1] */
    double   integral;           /* Integral accumulator */
    double   derivative;         /* Derivative term */
    double   output;             /* Controller output */
    double   output_min;         /* Lower limit */
    double   output_max;         /* Upper limit */
    double   dt;                 /* Sample time [s] */
    double   tracking_ref;       /* Tracking reference (bumpless transfer) */
    double   filter_coeff;       /* Derivative low-pass coefficient */
    pi_form_t    form;           /* Discrete implementation form */
    anti_windup_t aw_mode;       /* Anti-windup strategy */
    bool     tracking_active;    /* Tracking mode active */
    bool     saturated;          /* Output saturated flag */
} pi_controller_t;

/*============================================================================
 * L2: Current Control Loop (FOC Inner Loop)
 *
 * dq-frame PI current controllers with cross-coupling decoupling.
 *
 * FOC voltage equations with decoupling feedforward:
 *   Vd_ref = PI_d(id_ref - id) - we * Lq * iq
 *   Vq_ref = PI_q(iq_ref - iq) + we * (Ld * id + flux_pm)
 *
 * Pole placement tuning for SPMSM (Ld = Lq = Ls):
 *   Choose bandwidth w_bw [rad/s]:
 *     Kp = Ls * w_bw
 *     Ki = Rs * w_bw
 *   w_bw typically 2000-15000 rad/s (300-2500 Hz) for servo drives
 *
 * Cross-coupling decoupling network (CCDN):
 *   The terms -we*Lq*iq and +we*(Ld*id+flux_pm) cancel the induced
 *   voltages due to rotation, providing independent d and q control.
 *
 * Reference: Harnefors & Nee, "Model-based current control of AC machines",
 *   IEEE Trans. Industry Applications, Vol.34, No.1, 1998
 *============================================================================*/

typedef struct {
    pi_controller_t    pi_d;      /* d-axis PI */
    pi_controller_t    pi_q;      /* q-axis PI */
    double   id_ref, iq_ref;      /* d,q current references [A] */
    double   id_fb, iq_fb;        /* d,q current feedback [A] */
    double   vd_ref, vq_ref;      /* d,q voltage commands [V] */
    double   vdc_bus;             /* DC bus voltage [V] */
    double   we_rad_per_s;        /* Electrical frequency [rad/s] */
    double   ld_h, lq_h;          /* d,q inductances [H] */
    double   flux_pm_wb;          /* PM flux linkage [Wb] */
    double   rs_ohm;              /* Stator resistance [Ohm] */
    bool     decoupling_enabled;  /* Enable cross-coupling decoupling */
    double   vd_ff, vq_ff;        /* Feedforward voltage terms */
} current_loop_t;
/*============================================================================
 * L2: Velocity Control Loop (FOC Middle Loop)
 *
 * The velocity loop controls motor speed. It receives speed reference
 * and outputs torque (iq) reference to the current loop.
 *
 * Mechanical dynamics (rigid body):
 *   J * dw/dt = Te - Tl - B*w
 *   w(s) / Te(s) = 1 / (J*s + B)
 *
 * PI controller: C(s) = Kp_v + Ki_v/s
 * Plant: P(s) = 1 / (J*s)
 * Closed-loop TF: G_cl(s) = (Kp*s + Ki) / (J*s^2 + Kp*s + Ki)
 *
 * Pole placement design:
 *   s^2 + (Kp/J)*s + Ki/J = s^2 + 2*zeta*w_n*s + w_n^2
 *   => Kp_v = 2 * zeta * w_n * J
 *   => Ki_v = w_n^2 * J
 *
 * Bandwidth rule: w_n_vel <= w_bw_cur / 5
 *
 * Torque feedforward:
 *   T_ff = J * alpha_ref                 (acceleration FF)
 *   T_ff += Tc * sign(w)                 (Coulomb friction FF)
 *   T_ff += B * w                         (viscous friction FF)
 *============================================================================*/

typedef struct {
    pi_controller_t    pi;
    double   velocity_ref_rpm;
    double   velocity_fb_rpm;
    double   torque_ref_nm;
    double   torque_ff_nm;
    double   accel_ref;
    double   inertia_kgm2;
    double   viscous_coeff;
    double   coulomb_friction;
    double   kt_nm_per_a;
    double   output_max_nm;
    double   output_min_nm;
    bool     feedforward_enabled;
    bool     friction_comp_enabled;
    double   vel_filter_fc_hz;
} velocity_loop_t;
/*============================================================================
 * L2: Position Control Loop (FOC Outer Loop)
 *
 * The position loop is the outermost loop, commanding velocity references
 * to the velocity loop.
 *
 * P-only position controller (most common in servo drives):
 *   w_ref = Kv * (pos_ref - pos_fb)      [Kv in 1/s]
 *   Following error at constant velocity v:
 *     e_ss = v / Kv
 *
 * PID position controller:
 *   w_ref = Kp * e_pos + Ki * integral(e_pos) + Kd * d(e_pos)/dt
 *
 * Velocity feedforward:
 *   w_ff = v_profile
 *   Reduces following error during constant-speed segments.
 *
 * Acceleration feedforward (through velocity loop):
 *   T_ff = J * a_profile
 *
 * Bandwidth rule: w_n_pos <= w_n_vel / 5
 *
 * Reference:
 *   Ellis, Control System Design Guide, 4th Ed., Elsevier (2012), Ch.8
 *   Altintas, Manufacturing Automation, 2nd Ed., Cambridge (2012), Ch.6
 *============================================================================*/

typedef struct {
    double   kp;
    double   ki;
    double   kd;
    double   kv_ff;
    double   pos_ref_user;
    double   pos_fb_user;
    double   pos_error_user;
    double   vel_ref_user;
    double   vel_ff_user;
    double   output_max;
    double   pos_integral;
    double   prev_pos_error;
    double   following_error_limit;
    bool     integral_enabled;
    bool     feedforward_enabled;
} position_loop_t;

/*============================================================================
 * L2: Cascaded Control Structure
 *
 * Encapsulates all three control loops for a complete servo axis.
 * The cascaded architecture is the industry standard for servo drives:
 *   Position Loop -> Velocity Loop -> Current Loop -> PWM -> Motor
 *============================================================================*/

typedef struct {
    position_loop_t     pos;
    velocity_loop_t     vel;
    current_loop_t      cur;
    profile_generator_t profile;
    double   torque_command_nm;
    double   current_command_a;
    double   vd_output_v;
    double   vq_output_v;
    bool     pos_loop_active;
    bool     vel_loop_active;
    bool     cur_loop_active;
} cascaded_control_t;

/*============================================================================
 * API Declarations
 *============================================================================*/

void pi_init(pi_controller_t *pi, double kp, double ki, double kd,
             double out_min, double out_max, double dt, pi_form_t form);
void pi_set_anti_windup(pi_controller_t *pi, anti_windup_t mode, double kaw);
double pi_step(pi_controller_t *pi, double setpoint, double feedback);
void pi_reset(pi_controller_t *pi);
void pi_set_tracking(pi_controller_t *pi, double tracking_ref);
void pi_set_gains(pi_controller_t *pi, double kp, double ki, double kd);

void current_loop_init(current_loop_t *cl, double rs, double ld, double lq,
                       double flux_pm, double vdc, double dt);
void current_loop_set_bandwidth(current_loop_t *cl, double bw_hz);
double current_loop_step(current_loop_t *cl, double id_ref, double iq_ref,
                         double id_fb, double iq_fb, double we, double vdc);

void velocity_loop_init(velocity_loop_t *vl, double inertia, double kt, double dt);
void velocity_loop_set_bandwidth(velocity_loop_t *vl, double bw_hz, double damping);
double velocity_loop_step(velocity_loop_t *vl, double vel_ref, double vel_fb,
                          double accel_ref);

void position_loop_init(position_loop_t *pl, double kv, double dt);
void position_loop_set_kv(position_loop_t *pl, double kv);
double position_loop_step(position_loop_t *pl, double pos_ref, double pos_fb,
                          double vel_ff);

void cascaded_control_init(cascaded_control_t *cc, const servo_motor_params_t *motor,
                           double inertia, double dt_cur, double dt_vel, double dt_pos);
void cascaded_control_execute(cascaded_control_t *cc, double pos_ref, double vel_ref,
                              double pos_fb, double vel_fb, double we,
                              double id_fb, double iq_fb, double vdc);
void cascaded_control_set_bandwidths(cascaded_control_t *cc, double bw_cur_hz,
                                     double bw_vel_hz, double bw_pos_hz);

double servo_accel_feedforward(double inertia_kgm2, double accel_rad_per_s2,
                               double kt_nm_per_a);
double servo_friction_feedforward(double vel_rpm, double coulomb_nm,
                                  double viscous_per_krpm);
double servo_gravity_feedforward(double mass_kg, double g, double radius_m,
                                 double gear_ratio);

void servo_tune_current_pi(double rs, double l_h, double bw_hz, double *kp, double *ki);
void servo_tune_velocity_pi(double inertia_kgm2, double kt, double bw_hz,
                            double damping, double *kp, double *ki);
void servo_tune_position_p(double vel_bw_hz, double *kv);

/*============================================================================
 * L5/L8: MTPA (Maximum Torque Per Ampere) for IPMSM
 *
 * IPMSM torque: Te = (3/2)*Pp*[flux_pm*iq + (Ld-Lq)*id*iq]
 * MTPA id for given iq:
 *   id_mtpa = flux_pm/(2*(Lq-Ld)) - sqrt(flux_pm^2/(4*(Lq-Ld)^2) + iq^2)
 * This minimizes stator current magnitude for a given torque.
 *
 * Reference: Morimoto, Sanada, Takeda, IEEE Trans. IA, Vol.30, 1994
 *============================================================================*/

/**
 * @brief Compute optimal d-axis current reference for MTPA operation of IPMSM.
 *
 * For SPMSM (Ld == Lq): returns 0.0 (id=0 control is already optimal).
 * For IPMSM (Lq > Ld): returns negative id to utilize reluctance torque.
 *
 * @param flux_pm   PM flux linkage [Wb]
 * @param ld_mh     d-axis inductance [mH]
 * @param lq_mh     q-axis inductance [mH]
 * @param iq_ref    q-axis current reference [A]
 * @return Optimal id reference [A] for MTPA
 *
 * Theorem: For given iq, the id that minimizes |I| = sqrt(id^2+iq^2) subject
 *   to Te = constant is the MTPA solution. MTPA trajectory in the id-iq plane
 *   is a hyperbola for IPMSM.
 */
double servo_mtpa_id_ref(double flux_pm, double ld_mh, double lq_mh,
                         double iq_ref);

/*============================================================================
 * L8: Field Weakening Control
 *
 * Voltage constraint: vd^2 + vq^2 <= (Vdc/sqrt(3))^2
 * Above base speed, reduce id (more negative) to reduce back-EMF:
 *   vq_limit = sqrt((Vdc/sqrt(3))^2 - vd_inner^2)
 * Flux-weakening id: id_fw = (1/Ld) * (flux_pm - sqrt((Vmax/we)^2 - (Lq*iq)^2))
 *
 * Reference: Kim & Sul, IEEE Trans. IA, Vol.33, No.1, 1997
 *============================================================================*/

/**
 * @brief Compute field-weakening d-axis current for high-speed operation.
 *
 * When the back-EMF approaches the DC bus voltage limit, the d-axis current
 * must be driven more negative to reduce the effective flux linkage, allowing
 * operation above base speed.
 *
 * @param flux_pm     PM flux linkage [Wb]
 * @param ld_mh       d-axis inductance [mH]
 * @param lq_mh       q-axis inductance [mH]
 * @param vdc         DC bus voltage [V]
 * @param we_elec     Electrical angular speed [rad/s]
 * @param iq_ref      q-axis current reference [A]
 * @param[out] vd_lim  Maximum d-axis voltage [V] after field weakening
 * @param[out] vq_lim  Maximum q-axis voltage [V] after field weakening
 * @return Low = 1 (field weakening active) or 0 (normal)
 *
 * Voltage hexagon limit: Vmax = Vdc / sqrt(3) for linear SVPWM.
 * Overmodulation extends this to 2*Vdc/(pi*sqrt(3)) in six-step.
 */
int servo_field_weakening_id(double flux_pm, double ld_mh, double lq_mh,
                             double vdc, double we_elec, double iq_ref,
                             double *vd_lim, double *vq_lim);

/*============================================================================
 * L8: Online Inertia Estimation (Recursive Least Squares)
 *
 * Motor mechanical dynamics: J * dw/dt = Kt*iq - Tl
 * For constant-speed segments: d(accel)/d(iq) = Kt/J => J = Kt * diq / dalpha
 * RLS formulation:  y[k] = phi[k] * theta
 *   y[k] = alpha[k] (acceleration), phi[k] = Kt*iq[k], theta = 1/J
 *
 * Reference: Awaya, Kato, Miyake, Ito, IEEE Trans. IE, Vol.39, No.6, 1992
 *============================================================================*/

typedef struct {
    double inertia_est_kgm2;     /* Estimated inertia */
    double kt;                   /* Torque constant [Nm/A] */
    double lambda;               /* Forgetting factor (0.9-0.999) */
    double P;                    /* Covariance (scalar for 1-param RLS) */
    double theta_hat;            /* Parameter estimate (1/J) */
    double vel_prev;             /* Previous velocity [rad/s] */
    double iq_prev;              /* Previous iq [A] */
    double ts;                   /* Sample time [s] */
    uint32_t sample_count;
    bool    converged;
} inertia_estimator_t;

/**
 * @brief Initialize the RLS-based inertia estimator.
 *
 * @param ie          Estimator state
 * @param kt          Motor torque constant [Nm/A]
 * @param inertia0    Initial inertia guess [kg*m^2]
 * @param lambda      Forgetting factor (0.95 recommended)
 * @param ts          Sample time [s]
 */
void inertia_estimator_init(inertia_estimator_t *ie, double kt,
                            double inertia0, double lambda, double ts);

/**
 * @brief Update inertia estimate from velocity and current measurements.
 *
 * @return Current inertia estimate [kg*m^2]
 */
double inertia_estimator_step(inertia_estimator_t *ie, double velocity_rpm,
                              double iq_a);

/*============================================================================
 * L8: Adaptive Gain Scheduling Based on Inertia
 *
 * Automatically adjusts velocity and position loop gains when the load
 * inertia changes during operation. Uses the estimated inertia to
 * recalculate PI gains while maintaining the target bandwidth.
 *
 * Pole placement with variable inertia:
 *   Kp_v(J) = 2*zeta*wn*J/Kt,  Ki_v(J) = wn^2*J/Kt
 *   Kv(J) = w_pos / (1 + J_load/J_motor)^0.5  (position gain scaling)
 *
 * Reference: Ellis, Observers in Control Systems, Ch.7, 2002
 *============================================================================*/

/**
 * @brief Apply adaptive gain scheduling based on estimated inertia.
 *
 * @param vl           Velocity loop to update
 * @param inertia_est  Current estimated total inertia [kg*m^2]
 * @param bw_hz        Target velocity bandwidth [Hz]
 * @param damping      Target damping ratio
 */
void servo_adaptive_velocity_gains(velocity_loop_t *vl, double inertia_est,
                                   double bw_hz, double damping);

/*============================================================================
 * L8: Iterative Learning Control (ILC)
 *
 * For repetitive motion tasks, ILC learns from previous cycle errors
 * to improve tracking performance iteratively.
 *
 * PD-type ILC update law:
 *   u_{j+1}(k) = Q(z) * [u_j(k) + L(z) * e_j(k)]
 * where:
 *   u_j is the feedforward signal in cycle j
 *   e_j is the tracking error in cycle j
 *   Q(z) is a robustness filter (lowpass)
 *   L(z) is the learning gain (P-type: gamma * e(k), D-type: gamma * de/dt)
 *
 * Reference:
 *   Bristow, Tharayil, Alleyne - "A survey of iterative learning control"
 *     IEEE Control Systems Magazine, Vol.26, No.3, 2006
 *   Norrlof & Gunnarsson, IEEE Trans. CST, Vol.10, No.4, 2002
 *============================================================================*/

typedef struct {
    double *error_buffer;        /* Error history from previous cycle */
    double *feedforward_buffer;  /* Learned feedforward signal */
    uint32_t length;             /* Buffer length (cycle samples) */
    uint32_t index;              /* Current position in cycle */
    double learning_gain;        /* L-type learning gain gamma */
    double q_filter_alpha;       /* Q-filter smoothing coefficient [0,1] */
    double dt;                   /* Sample time [s] */
    uint32_t cycle_count;        /* Number of completed learning cycles */
    bool    initial_cycle;       /* First cycle (no prior data) */
} ilc_controller_t;

/**
 * @brief Initialize ILC controller for repetitive trajectory.
 *
 * @param ilc       ILC state
 * @param n_samples Number of samples per cycle
 * @param gain      Learning gain (0 < gamma < 1, typical 0.1-0.5)
 * @param q_alpha   Q-filter coefficient (0=no filter, >0=more robust)
 * @param dt        Sample time [s]
 *
 * Complexity: O(n_samples) memory allocation for error + FF buffers.
 */
void ilc_init(ilc_controller_t *ilc, uint32_t n_samples, double gain,
              double q_alpha, double dt);

/**
 * @brief Compute ILC feedforward signal for current sample.
 *
 * @param ilc      ILC state
 * @param error    Current tracking error (from previous cycle at same index)
 * @param ff_prev  Previous cycle feedforward at this index
 * @return Feedforward signal to inject
 */
double ilc_update(ilc_controller_t *ilc, double error, double ff_prev);

/**
 * @brief Advance to next cycle, storing errors for learning.
 * Must be called at the end of each complete cycle.
 */
void ilc_cycle_complete(ilc_controller_t *ilc);

/**
 * @brief Free ILC buffer memory.
 */
void ilc_free(ilc_controller_t *ilc);

#endif /* SERVO_CONTROL_H */
