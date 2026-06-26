#include "servo_filter.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L3: 1st-Order Low-Pass Filter
 *
 * Discrete implementation using exponential weighted moving average:
 *   y[k] = alpha * x[k] + (1 - alpha) * y[k-1]
 *   where alpha = Ts / (Ts + tau), tau = 1 / (2*pi*fc)
 *
 * Cutoff frequency fc defines the -3dB point.
 * For small alpha (Ts << tau): alpha ≈ 2*pi*fc*Ts
 *
 * Step response: reaches 63.2% of final value after tau seconds.
 * Settling time (to 1%): approx. 4.6 * tau.
 *============================================================================*/

void lpf1_init(lowpass_1st_t *f, double cutoff_hz, double ts)
{
    if (f == NULL) return;
    memset(f, 0, sizeof(lowpass_1st_t));
    f->cutoff_hz = cutoff_hz;
    f->ts = ts;
    if (cutoff_hz > 0.0 && ts > 0.0) {
        double tau = 1.0 / (2.0 * M_PI * cutoff_hz);
        f->alpha = ts / (ts + tau);
    } else {
        f->alpha = 1.0; /* All-pass (no filtering) */
    }
    if (f->alpha > 1.0) f->alpha = 1.0;
    if (f->alpha < 0.0) f->alpha = 0.0;
    f->y_prev = 0.0;
}

double lpf1_step(lowpass_1st_t *f, double input)
{
    if (f == NULL) return input;
    f->y_prev = f->alpha * input + (1.0 - f->alpha) * f->y_prev;
    return f->y_prev;
}

void lpf1_reset(lowpass_1st_t *f)
{
    if (f == NULL) return;
    f->y_prev = 0.0;
}

/*============================================================================
 * L3: Biquad Filter (Direct Form I)
 *
 * H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Stability check: poles = roots of 1 + a1*z^-1 + a2*z^-2 = 0
 *   BIBO stable if: |a1| < 1 + a2 AND |a2| < 1
 *============================================================================*/

void biquad_init(biquad_filter_t *f, double b0, double b1, double b2,
                 double a1, double a2)
{
    if (f == NULL) return;
    memset(f, 0, sizeof(biquad_filter_t));
    f->b0 = b0; f->b1 = b1; f->b2 = b2;
    f->a1 = a1; f->a2 = a2;
    f->x1 = f->x2 = 0.0;
    f->y1 = f->y2 = 0.0;

    /* Check stability */
    if (fabs(a1) >= 1.0 + a2 || fabs(a2) >= 1.0) {
        /* Unstable - reset to passthrough */
        f->b0 = 1.0; f->b1 = 0.0; f->b2 = 0.0;
        f->a1 = 0.0; f->a2 = 0.0;
    }
}

double biquad_step(biquad_filter_t *f, double input)
{
    if (f == NULL) return input;
    double output = f->b0 * input + f->b1 * f->x1 + f->b2 * f->x2
                  - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = input;
    f->y2 = f->y1;
    f->y1 = output;
    return output;
}

void biquad_reset(biquad_filter_t *f)
{
    if (f == NULL) return;
    f->x1 = f->x2 = 0.0;
    f->y1 = f->y2 = 0.0;
}
/*============================================================================
 * L5: Biquad Coefficient Design
 *
 * Low-pass filter (2nd order):
 *   w0 = 2*pi*fc/fs
 *   alpha = sin(w0) / (2*Q)
 *   b0 = (1 - cos(w0)) / 2
 *   b1 = 1 - cos(w0)
 *   b2 = (1 - cos(w0)) / 2
 *   a0 = 1 + alpha
 *   a1 = -2*cos(w0)
 *   a2 = 1 - alpha
 *
 * Notch filter:
 *   w0 = 2*pi*f0/fs
 *   alpha = sin(w0) / (2*Q)
 *   b0 = 1
 *   b1 = -2*cos(w0)
 *   b2 = 1
 *   a0 = 1 + alpha
 *   a1 = -2*cos(w0)
 *   a2 = 1 - alpha
 *
 * Normalization: divide all b coefficients by a0.
 *
 * Reference:
 *   Bristow-Johnson, R. - "Cookbook formulae for audio EQ biquad
 *     filter coefficients", 2006
 *============================================================================*/

void biquad_lowpass_coeffs(double fc_hz, double q, double fs_hz,
                           double *b0, double *b1, double *b2,
                           double *a1, double *a2)
{
    if (b0 == NULL || b1 == NULL || b2 == NULL || a1 == NULL || a2 == NULL) return;
    if (fs_hz <= 0.0 || fc_hz <= 0.0) return;

    double w0 = 2.0 * M_PI * fc_hz / fs_hz;
    if (w0 >= M_PI) w0 = M_PI * 0.99; /* Nyquist limit */
    double alpha = sin(w0) / (2.0 * q);
    double cos_w0 = cos(w0);

    double a0 = 1.0 + alpha;
    *b0 = ((1.0 - cos_w0) / 2.0) / a0;
    *b1 = (1.0 - cos_w0) / a0;
    *b2 = ((1.0 - cos_w0) / 2.0) / a0;
    *a1 = (-2.0 * cos_w0) / a0;
    *a2 = (1.0 - alpha) / a0;
}

void biquad_notch_coeffs(double f0_hz, double q, double fs_hz,
                         double *b0, double *b1, double *b2,
                         double *a1, double *a2)
{
    if (b0 == NULL || b1 == NULL || b2 == NULL || a1 == NULL || a2 == NULL) return;
    if (fs_hz <= 0.0 || f0_hz <= 0.0) return;

    double w0 = 2.0 * M_PI * f0_hz / fs_hz;
    if (w0 >= M_PI) w0 = M_PI * 0.99;
    double alpha = sin(w0) / (2.0 * q);
    double cos_w0 = cos(w0);

    double a0 = 1.0 + alpha;
    *b0 = 1.0 / a0;
    *b1 = (-2.0 * cos_w0) / a0;
    *b2 = 1.0 / a0;
    *a1 = (-2.0 * cos_w0) / a0;
    *a2 = (1.0 - alpha) / a0;
}

/*============================================================================
 * L3: Notch Filter Wrapper
 *
 * The notch filter suppresses a narrow frequency band (mechanical
 * resonance) while minimizing phase distortion at other frequencies.
 *
 * Notch depth: the attenuation at f0 is theoretically infinite
 * for an ideal notch. In practice, limited by coefficient quantization.
 *
 * Multiple notch filters can be cascaded to suppress multiple
 * resonance modes (e.g., in a two-mass system with multiple natural
 * frequencies).
 *============================================================================*/

void notch_init(notch_filter_t *nf, double f0_hz, double q, double fs_hz)
{
    if (nf == NULL) return;
    memset(nf, 0, sizeof(notch_filter_t));
    nf->notch_freq_hz = f0_hz;
    nf->quality_factor = q;
    nf->bandwidth_hz = f0_hz / q;

    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
    biquad_notch_coeffs(f0_hz, q, fs_hz, &b0, &b1, &b2, &a1, &a2);
    biquad_init(&nf->biquad, b0, b1, b2, a1, a2);
}

double notch_step(notch_filter_t *nf, double input)
{
    if (nf == NULL) return input;
    return biquad_step(&nf->biquad, input);
}

void notch_reset(notch_filter_t *nf)
{
    if (nf == NULL) return;
    biquad_reset(&nf->biquad);
}
/*============================================================================
 * L5: Moving Average Filter (O(1) Implementation)
 *
 * Efficient circular buffer with running sum:
 *   sum = sum - buffer[index] + new_value
 *   buffer[index] = new_value
 *   output = sum / N  (after buffer is full)
 *
 * The moving average is equivalent to a FIR filter with all coefficients = 1/N.
 * Frequency response (magnitude):
 *   |H(f)| = |sin(pi*f*N*Ts) / (N * sin(pi*f*Ts))|
 * Nulls at f = k / (N*Ts) for k = 1, 2, ...
 *============================================================================*/

void ma_init(moving_average_t *ma, uint16_t window_size)
{
    if (ma == NULL || window_size == 0) return;
    ma->size = window_size;
    ma->index = 0;
    ma->sum = 0.0;
    ma->buffer_full = false;
    ma->buffer = (double *)calloc(window_size, sizeof(double));
}

double ma_step(moving_average_t *ma, double input)
{
    if (ma == NULL || ma->buffer == NULL) return input;
    if (!ma->buffer_full) {
        ma->buffer[ma->index] = input;
        ma->sum += input;
        ma->index++;
        if (ma->index >= ma->size) {
            ma->index = 0;
            ma->buffer_full = true;
        }
        uint16_t count = ma->buffer_full ? ma->size : ma->index;
        return ma->sum / (double)count;
    }
    ma->sum = ma->sum - ma->buffer[ma->index] + input;
    ma->buffer[ma->index] = input;
    ma->index++;
    if (ma->index >= ma->size) ma->index = 0;
    return ma->sum / (double)ma->size;
}

void ma_free(moving_average_t *ma)
{
    if (ma == NULL) return;
    free(ma->buffer);
    ma->buffer = NULL;
}

/*============================================================================
 * L3: Velocity Estimator from Encoder Position
 *
 * M-method (fixed time, count pulses):
 *   v = (delta_counts / ppr) * (60 / Ts)  [RPM]
 *   Simple and good at high speed. Noisy at low speed due to quantization.
 *
 * Windowed M-method (reduce noise by averaging over N samples):
 *   v = (p[k] - p[k-N]) / (N * Ts) * (60 / ppr)  [RPM]
 *   Better noise but N*Ts more phase lag.
 *============================================================================*/

void velocity_estimator_init(velocity_estimator_t *ve, velocity_est_method_t method,
                             uint32_t ppr, double ts, double clock_freq_hz)
{
    if (ve == NULL) return;
    memset(ve, 0, sizeof(velocity_estimator_t));
    ve->method = method;
    ve->ppr = ppr;
    ve->ts = ts;
    ve->clock_freq_hz = clock_freq_hz;
    ve->sample_divider = 4; /* Window 4 samples for M-method averaging */
    ve->sample_counter = 0;
}

double velocity_estimator_step(velocity_estimator_t *ve, int32_t position)
{
    if (ve == NULL || ve->ppr == 0) return 0.0;

    double vel = 0.0;

    switch (ve->method) {
    case VEL_EST_M_METHOD: {
        int32_t delta = position - ve->last_position;
        ve->last_position = position;
        if (ve->ts > 0.0) {
            vel = (double)delta / (double)ve->ppr * 60.0 / ve->ts;
        }
        break;
    }
    case VEL_EST_T_METHOD: {
        /* T-method: measure time between pulses */
        if (ve->clock_freq_hz > 0.0) {
            /* Simplified: use position change rate */
            int32_t delta = position - ve->last_position;
            ve->last_position = position;
            if (delta != 0 && ve->ts > 0.0) {
                vel = (double)delta / (double)ve->ppr * 60.0 / ve->ts;
            }
        }
        break;
    }
    case VEL_EST_MT_METHOD: {
        /* M/T combined method: average over window */
        ve->sample_counter++;
        if (ve->sample_counter == 1) {
            ve->window_start_pos = position;
        }
        if (ve->sample_counter >= ve->sample_divider) {
            int32_t delta = position - ve->window_start_pos;
            double window_time = ve->ts * ve->sample_divider;
            if (window_time > 0.0) {
                vel = (double)delta / (double)ve->ppr * 60.0 / window_time;
            }
            ve->sample_counter = 0;
        }
        ve->last_position = position;
        break;
    }
    default:
        break;
    }

    /* Filter for smoothness */
    double alpha = 0.3;
    ve->velocity_filtered = alpha * vel + (1.0 - alpha) * ve->velocity_filtered;
    ve->velocity_rpm = vel;
    return ve->velocity_filtered;
}
/*============================================================================
 * L8: Luenberger Velocity Observer
 *
 * State-space model of the mechanical system (double integrator):
 *   x[k+1] = A*x[k] + B*u[k] + L*(y[k] - C*x[k])
 *
 *   where x = [position, velocity]^T
 *         A = [1  Ts]
 *             [0   1]
 *         B = [Ts^2/(2J); Ts/J] * Kt
 *         C = [1  0]  (measure position only)
 *         u = iq  (torque-producing current)
 *
 * Observer gains L = [l1, l2]^T designed by pole placement.
 * Desired observer poles at s = -omega_o:
 *   Discrete poles: z = exp(-omega_o * Ts)
 *   For 2nd order with both poles at z:
 *     l1 = 2 * (1 - z)
 *     l2 = (1 - z)^2 / Ts
 *
 * For continuous pole placement:
 *   l1 = 2 * omega_o
 *   l2 = omega_o^2
 *   (then discretized: Ld = integral(0..Ts, exp(A*tau)*L) * Ts)
 *   Simplified: l1_d = l1 * Ts, l2_d = l1 * l2 * Ts^2 + l2 * Ts
 *
 * Reference:
 *   Ellis, G. - Observers in Control Systems, Academic Press (2002), Ch.4-5
 *   Lorenz, R.D. - "High-resolution velocity estimation for all-digital,
 *     ac servo drives", IEEE Trans. IA, Vol.27, No.4, 1991
 *============================================================================*/

void velocity_observer_init(velocity_observer_t *obs, double inertia_kgm2,
                            double kt, double bandwidth_hz, double ts)
{
    if (obs == NULL) return;
    memset(obs, 0, sizeof(velocity_observer_t));
    if (inertia_kgm2 <= 0.0) inertia_kgm2 = 1e-4; /* Prevent division by zero */
    obs->inertia_recip = 1.0 / inertia_kgm2;
    obs->kt = kt;
    obs->ts = ts;
    obs->bandwidth_hz = bandwidth_hz;

    /* Pole placement: all poles at omega_o [rad/s] */
    double omega_o = 2.0 * M_PI * bandwidth_hz;

    /* Discrete observer gains (forward Euler approximation):
     * l1 = 2 * omega_o * Ts
     * l2 = omega_o * omega_o * Ts
     * l3 = omega_o^3 * Ts / 3  (for acceleration estimate)
     */
    obs->l1 = 2.0 * omega_o * ts;
    obs->l2 = omega_o * omega_o * ts;
    obs->l3 = omega_o * omega_o * omega_o * ts / 3.0;

    /* Clamp gains for stability */
    if (obs->l1 > 2.0) obs->l1 = 2.0;
    if (obs->l2 > 1.0) obs->l2 = 1.0;
}

void velocity_observer_step(velocity_observer_t *obs, double pos_measured,
                            double torque_command)
{
    if (obs == NULL) return;

    double Ts = obs->ts;
    double J_recip = obs->inertia_recip;
    double Kt = obs->kt;

    /* Prediction step (open-loop model):
     * pos_pred = pos_hat + Ts * vel_hat + Ts^2/(2J) * (Kt*iq)
     * vel_pred = vel_hat + Ts/J * (Kt*iq)
     */
    double accel_input = torque_command * Kt * J_recip;
    double pos_pred = obs->pos_hat + Ts * obs->vel_hat
                    + 0.5 * Ts * Ts * accel_input;
    double vel_pred = obs->vel_hat + Ts * accel_input;

    /* Correction step (innovation from position measurement):
     * pos_err = pos_measured - pos_pred
     * pos_hat = pos_pred + l1 * pos_err
     * vel_hat = vel_pred + l2 * pos_err
     */
    double pos_err = pos_measured - pos_pred;

    obs->pos_hat = pos_pred + obs->l1 * pos_err;
    obs->vel_hat = vel_pred + obs->l2 * pos_err;
    obs->acc_hat = accel_input + obs->l3 * pos_err;
}

void velocity_observer_get_velocity(const velocity_observer_t *obs,
                                    double *vel_est, double *acc_est)
{
    if (obs == NULL) return;
    if (vel_est) *vel_est = obs->vel_hat;
    if (acc_est) *acc_est = obs->acc_hat;
}

/*============================================================================
 * L8: Disturbance Observer (DOB)
 *
 * Estimates load torque from motor current and velocity.
 *
 * Motor mechanical dynamics:
 *   J * dw/dt = Kt * iq - Tl
 *   => Tl = Kt * iq - J * dw/dt
 *
 * Direct computation amplifies noise due to derivative dw/dt.
 * Solution: Low-pass filter Q(s) the estimated disturbance.
 *
 * Discrete implementation with Euler approximation:
 *   Tl_est[k] = alpha * (Kt*iq[k] - J*(w[k]-w[k-1])/Ts)
 *               + (1-alpha) * Tl_est[k-1]
 *   where alpha = Ts / (Ts + tau_q)
 *
 * Feedforward compensation:
 *   iq_cmd = iq_ref + Tl_est / Kt
 *============================================================================*/

void dob_init(disturbance_observer_t *dob, double inertia_kgm2, double kt,
              double tau_q_s, double ts)
{
    if (dob == NULL) return;
    memset(dob, 0, sizeof(disturbance_observer_t));
    dob->inertia_kgm2 = inertia_kgm2;
    dob->kt = kt;
    dob->tau_q_s = tau_q_s;
    dob->ts = ts;
    if (tau_q_s > 0.0 && ts > 0.0) {
        dob->filter_alpha = ts / (ts + tau_q_s);
    } else {
        dob->filter_alpha = 0.0;
    }
    if (dob->filter_alpha > 1.0) dob->filter_alpha = 1.0;
    if (dob->filter_alpha < 0.0) dob->filter_alpha = 0.0;
}

double dob_step(disturbance_observer_t *dob, double iq, double velocity_rpm)
{
    if (dob == NULL || dob->kt <= 0.0) return 0.0;

    /* Convert velocity from RPM to rad/s */
    double w_rad_per_s = velocity_rpm * (2.0 * M_PI) / 60.0;

    /* Estimate load torque from motor equation */
    double torque_electromagnetic = dob->kt * iq;

    /* Derivative of velocity (Euler backward) */
    double dw_dt = 0.0;
    if (dob->ts > 0.0) {
        dw_dt = (w_rad_per_s - dob->vel_prev) / dob->ts;
    }

    /* Raw disturbance estimate: Tl = Te - J*dw/dt */
    double tl_raw = torque_electromagnetic - dob->inertia_kgm2 * dw_dt;

    /* Filter the estimate */
    dob->load_torque_est = dob->filter_alpha * tl_raw
                         + (1.0 - dob->filter_alpha) * dob->load_torque_est;

    dob->vel_prev = w_rad_per_s;
    dob->iq_prev = iq;

    return dob->load_torque_est;
}

double dob_get_load_torque(const disturbance_observer_t *dob)
{
    if (dob == NULL) return 0.0;
    return dob->load_torque_est;
}

/*============================================================================
 * L8: Sliding Mode Observer (SMO) for Sensorless PMSM
 *
 * The SMO estimates rotor position and velocity from electrical measurements
 * alone, eliminating the need for a mechanical position sensor.
 *
 * PMSM alpha-beta model:
 *   Ls * di_alpha/dt = -Rs * i_alpha + v_alpha - e_alpha
 *   Ls * di_beta/dt  = -Rs * i_beta  + v_beta  - e_beta
 *   e_alpha = -flux_pm * we * sin(theta_e)
 *   e_beta  =  flux_pm * we * cos(theta_e)
 *
 * SMO (current observer with switching term):
 *   Ls * d(i_alpha_hat)/dt = -Rs * i_alpha_hat + v_alpha - k * sign(i_alpha_hat - i_alpha)
 *   Ls * d(i_beta_hat )/dt = -Rs * i_beta_hat  + v_beta  - k * sign(i_beta_hat  - i_beta)
 *
 * The switching gain k must satisfy the reaching condition:
 *   k > max(|e_alpha|/Ls, |e_beta|/Ls) ≈ we * flux_pm / Ls
 *
 * On the sliding surface (s = i_hat - i = 0):
 *   z_eq = k * sign(s)_eq = e  (back-EMF)
 *
 * Equivalent control extraction via first-order LPF:
 *   e_alpha_est[k] = alpha * z_alpha[k] + (1-alpha) * e_alpha_est[k-1]
 *
 * Position from back-EMF (PLL for smooth angle tracking):
 *   error = -e_alpha * cos(theta_pll) - e_beta * sin(theta_pll)
 *         ≈ we * flux_pm * (theta - theta_pll)
 *   omega_pll += (kp_pll * error + ki_pll * integral) * Ts
 *   theta_pll += omega_pll * Ts
 *
 * Speed estimate: vel_rpm = omega_pll * 60 / (2*pi*pp)
 *
 * Reference:
 *   Utkin, Guldner, Shi - Sliding Mode Control in Electromechanical
 *     Systems, 2nd Ed., CRC Press, 2009
 *   Kim, Lee - "PMSM velocity sensorless control using SMO with
 *     phase-locked loop", IEEE Trans. IE, Vol.58, No.9, 2011
 *   Corradini, Ippoliti, Longhi, Orlando - "A quasi-sliding mode
 *     approach for robust control and estimation", Automatica, 2012
 *============================================================================*/

void smo_init(smo_observer_t *smo, double rs, double ls, double flux_pm,
              uint8_t pp, double k_slide, double lpf_fc_hz, double pll_bw_hz,
              double ts)
{
    if (smo == NULL) return;
    memset(smo, 0, sizeof(smo_observer_t));
    smo->rs = rs;
    smo->ls = ls;
    smo->flux_pm = flux_pm;
    smo->pp = pp;
    smo->k_slide = k_slide;
    smo->ts = ts;

    /* LPF for equivalent control extraction */
    if (lpf_fc_hz > 0.0 && ts > 0.0) {
        double tau = 1.0 / (2.0 * M_PI * lpf_fc_hz);
        smo->lpf_alpha = ts / (ts + tau);
    } else {
        smo->lpf_alpha = 0.5; /* Default */
    }
    if (smo->lpf_alpha > 1.0) smo->lpf_alpha = 1.0;

    /* PLL gains for angle tracking */
    if (pp > 0) {
        double w_pll = 2.0 * M_PI * pll_bw_hz;
        smo->kp_pll = 2.0 * w_pll / (flux_pm > 0.0 ? flux_pm : 0.1);
        smo->ki_pll = w_pll * w_pll / (flux_pm > 0.0 ? flux_pm : 0.1);
    }
}

void smo_step(smo_observer_t *smo, double i_alpha, double i_beta,
              double v_alpha, double v_beta)
{
    if (smo == NULL || smo->ls <= 0.0) return;

    double Ts = smo->ts;
    double Rs = smo->rs;
    double Ls = smo->ls;

    /* Current observer (Euler forward) */
    double di_alpha = (-Rs * smo->i_alpha_hat + v_alpha - smo->z_alpha) / Ls;
    double di_beta  = (-Rs * smo->i_beta_hat  + v_beta  - smo->z_beta ) / Ls;

    smo->i_alpha_hat += di_alpha * Ts;
    smo->i_beta_hat  += di_beta  * Ts;

    /* Sliding mode control (sign function): drive error to zero */
    double err_alpha = smo->i_alpha_hat - i_alpha;
    double err_beta  = smo->i_beta_hat  - i_beta;

    /* Saturating function to reduce chattering (boundary layer) */
    double boundary = 0.5; /* Amps */
    double sat_alpha, sat_beta;
    if (err_alpha > boundary)       sat_alpha = smo->k_slide;
    else if (err_alpha < -boundary) sat_alpha = -smo->k_slide;
    else                            sat_alpha = smo->k_slide * err_alpha / boundary;

    if (err_beta > boundary)        sat_beta = smo->k_slide;
    else if (err_beta < -boundary)  sat_beta = -smo->k_slide;
    else                            sat_beta = smo->k_slide * err_beta / boundary;

    smo->z_alpha = sat_alpha;
    smo->z_beta  = sat_beta;

    /* Equivalent control extraction via LPF (back-EMF estimate) */
    smo->e_alpha_est = smo->lpf_alpha * smo->z_alpha
                     + (1.0 - smo->lpf_alpha) * smo->e_alpha_est;
    smo->e_beta_est  = smo->lpf_alpha * smo->z_beta
                     + (1.0 - smo->lpf_alpha) * smo->e_beta_est;

    /* PLL for angle and speed tracking from back-EMF */
    /* Error: cross-product of estimated and tracked back-EMF vectors */
    /* e_alpha = -flux * we * sin(theta), e_beta = flux * we * cos(theta) */
    /* pll_err = e_alpha * cos(theta_pll) + e_beta * sin(theta_pll) */
    /*         = we*flux*(-sin(theta)*cos(pll) + cos(theta)*sin(pll)) */
    /*         ≈ we*flux*(theta_pll - theta)  for small errors */
    double pll_err = smo->e_alpha_est * cos(smo->theta_pll)
                   + smo->e_beta_est * sin(smo->theta_pll);

    /* PLL PI controller */
    smo->pll_integral += smo->ki_pll * pll_err * Ts;
    /* Anti-windup */
    if (smo->pll_integral > 2000.0) smo->pll_integral = 2000.0;
    if (smo->pll_integral < -2000.0) smo->pll_integral = -2000.0;

    smo->omega_pll = smo->kp_pll * pll_err + smo->pll_integral;
    smo->theta_pll += smo->omega_pll * Ts;

    /* Normalize angle */
    while (smo->theta_pll >= 2.0 * M_PI) smo->theta_pll -= 2.0 * M_PI;
    while (smo->theta_pll < 0.0)         smo->theta_pll += 2.0 * M_PI;

    /* Estimated velocity [RPM] from PLL frequency */
    if (smo->pp > 0) {
        smo->velocity_rpm_est = smo->omega_pll * 60.0 / (2.0 * M_PI * smo->pp);
    }

    /* Store electrical angle estimate */
    smo->theta_elec_est = smo->theta_pll;
}

void smo_get_estimates(const smo_observer_t *smo, double *theta_elec,
                       double *vel_rpm)
{
    if (smo == NULL) return;
    if (theta_elec) *theta_elec = smo->theta_elec_est;
    if (vel_rpm)    *vel_rpm    = smo->velocity_rpm_est;
}

/*============================================================================
 * L8: Extended Kalman Filter (EKF) for PMSM State Estimation
 *
 * The EKF provides optimal (minimum-variance) estimation of the PMSM
 * state by combining the nonlinear motor model with noisy measurements
 * in a statistically rigorous framework.
 *
 * State vector (5th order):
 *   x = [i_alpha, i_beta, omega, theta, Tl]^T
 *   where Tl = load torque (modeled as random walk)
 *
 * Continuous-time state equations:
 *   di_alpha/dt = -(Rs/Ls)*i_alpha + (flux_pm/Ls)*omega*sin(theta) + v_alpha/Ls
 *   di_beta/dt  = -(Rs/Ls)*i_beta  - (flux_pm/Ls)*omega*cos(theta) + v_beta/Ls
 *   domega/dt   = (Kt*iq - Tl) / J
 *   dtheta/dt   = omega
 *   dTl/dt      = 0  (assumed constant over short intervals)
 *
 * Where iq = -i_alpha * sin(theta) + i_beta * cos(theta)
 *
 * Discretization (Euler forward):
 *   x[k+1] = f(x[k], u[k])
 *
 * Jacobian F = df/dx evaluated at current estimate:
 *   F[0][0] = 1-Rs*Ts/Ls      F[0][2] = (flux_pm*Ts/Ls)*sin(theta)
 *   F[0][3] = (flux_pm*Ts/Ls)*omega*cos(theta)
 *   F[1][1] = 1-Rs*Ts/Ls      F[1][2] = -(flux_pm*Ts/Ls)*cos(theta)
 *   F[1][3] = (flux_pm*Ts/Ls)*omega*sin(theta)
 *   F[2][2] = 1                F[2][4] = -Ts/J
 *   F[3][2] = Ts               F[3][3] = 1
 *   F[4][4] = 1
 *
 * Measurement: y = [i_alpha, i_beta]^T  (2 measurements)
 *   H = [1 0 0 0 0; 0 1 0 0 0]  (linear, no Jacobian needed)
 *
 * The EKF computes the Kalman gain K considering both the process noise Q
 * (model uncertainty) and measurement noise R (sensor noise). The ratio
 * Q/R determines the filter's bandwidth: larger Q → faster response,
 * larger R → smoother output.
 *
 * Computational note: With 5 states and 2 measurements, the matrix
 * operations are manageable in real-time (e.g., at 8-16 kHz).
 * 5x5 matrix multiply ≈ 125 multiply-add ops, well within budget.
 *
 * Reference:
 *   Bolognani, Tubiana, Zigliotto - "Extended Kalman filter tuning in
 *     sensorless PMSM drives", IEEE Trans. Industry Applications,
 *     Vol.39, No.6, 2003
 *   Vaclavek & Blaha - "Lyapunov function-based flux and speed observer
 *     for AC induction motor sensorless control and parameters estimation"
 *     IEEE Trans. Industrial Electronics, Vol.57, No.4, 2010
 *   Barut, Bogosyan, Gokasan - "Speed-sensorless estimation for induction
 *     motors using extended Kalman filters", IEEE Trans. IE, Vol.54, 2007
 *============================================================================*/

/* Helper: 5x5 matrix multiply C = A * B, all stored row-major */
static void ekf_mat_mul_5x5(const double *A, const double *B, double *C)
{
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            C[i*5+j] = 0.0;
            for (int k = 0; k < 5; k++) {
                C[i*5+j] += A[i*5+k] * B[k*5+j];
            }
        }
    }
}

/* Helper: 5x5 matrix transpose */
static void ekf_mat_transpose_5x5(double *M)
{
    for (int i = 0; i < 5; i++) {
        for (int j = i + 1; j < 5; j++) {
            double tmp = M[i*5+j];
            M[i*5+j] = M[j*5+i];
            M[j*5+i] = tmp;
        }
    }
}

void ekf_init(ekf_observer_t *ekf, double rs, double ls, double flux_pm,
              double inertia_kgm2, double kt, uint8_t pp, double ts)
{
    if (ekf == NULL) return;
    memset(ekf, 0, sizeof(ekf_observer_t));
    ekf->rs = rs;
    ekf->ls = ls;
    ekf->flux_pm = flux_pm;
    ekf->inertia_kgm2 = inertia_kgm2 > 0.0 ? inertia_kgm2 : 1e-4;
    ekf->kt = kt;
    ekf->pp = pp;
    ekf->ts = ts;
    ekf->initialized = false;

    /* Initial state: zero currents, zero speed, zero angle, zero load */
    memset(ekf->x, 0, 5 * sizeof(double));

    /* Initial covariance: identity (moderate initial uncertainty) */
    memset(ekf->P, 0, 25 * sizeof(double));
    for (int i = 0; i < 5; i++) ekf->P[i*5+i] = 1.0;

    /* Measurement noise covariance (diagonal) */
    ekf->r_diag[0] = 0.01; /* i_alpha measurement noise variance [A^2] */
    ekf->r_diag[1] = 0.01; /* i_beta measurement noise variance [A^2] */

    /* Process noise covariance (diagonal) */
    ekf->q_diag[0] = 0.001;  /* i_alpha process noise */
    ekf->q_diag[1] = 0.001;  /* i_beta process noise */
    ekf->q_diag[2] = 10.0;   /* omega process noise (allow adaptation) */
    ekf->q_diag[3] = 1.0;    /* theta process noise */
    ekf->q_diag[4] = 0.1;    /* Tl process noise (slow variation) */
}

void ekf_step(ekf_observer_t *ekf, double i_alpha, double i_beta,
              double v_alpha, double v_beta)
{
    if (ekf == NULL || ekf->ls <= 0.0) return;

    double Ts = ekf->ts;
    double Rs = ekf->rs;
    double Ls = ekf->ls;
    double flux = ekf->flux_pm;
    double J = ekf->inertia_kgm2;

    double i_a_hat = ekf->x[0];
    double i_b_hat = ekf->x[1];
    double w_hat  = ekf->x[2];
    double th_hat = ekf->x[3];
    double Tl_hat = ekf->x[4];

    double sin_th = sin(th_hat);
    double cos_th = cos(th_hat);

    /* === Prediction step === */

    /* Compute iq from estimated currents and angle */
    double iq_hat = -i_a_hat * sin_th + i_b_hat * cos_th;

    /* Torque: Te = (3/2)*Pp*flux*iq, but using Kt = (3/2)*Pp*flux */
    double torque_elec = ekf->kt * iq_hat;

    /* State prediction (Euler forward) */
    double x_pred[5];
    x_pred[0] = i_a_hat + Ts * ((-Rs/Ls)*i_a_hat + (flux/Ls)*w_hat*sin_th + v_alpha/Ls);
    x_pred[1] = i_b_hat + Ts * ((-Rs/Ls)*i_b_hat - (flux/Ls)*w_hat*cos_th + v_beta/Ls);
    x_pred[2] = w_hat   + Ts * ((torque_elec - Tl_hat) / J);
    x_pred[3] = th_hat  + Ts * w_hat;
    x_pred[4] = Tl_hat;  /* Random walk model */

    /* Normalize angle prediction */
    while (x_pred[3] >= 2.0 * M_PI) x_pred[3] -= 2.0 * M_PI;
    while (x_pred[3] < 0.0)        x_pred[3] += 2.0 * M_PI;

    /* Jacobian F = df/dx (5x5) */
    double F[25];
    memset(F, 0, 25 * sizeof(double));
    F[0*5+0] = 1.0 - Rs*Ts/Ls;
    F[0*5+2] = (flux*Ts/Ls) * sin_th;
    F[0*5+3] = (flux*Ts/Ls) * w_hat * cos_th;
    F[1*5+1] = 1.0 - Rs*Ts/Ls;
    F[1*5+2] = -(flux*Ts/Ls) * cos_th;
    F[1*5+3] = (flux*Ts/Ls) * w_hat * sin_th;
    /* F[2][*] for omega: */
    F[2*5+0] = -(Ts/J) * ekf->kt * sin_th;
    F[2*5+1] =  (Ts/J) * ekf->kt * cos_th;
    F[2*5+2] = 1.0;
    F[2*5+3] = -(Ts/J) * ekf->kt * (-i_a_hat * cos_th - i_b_hat * sin_th);
    F[2*5+4] = -Ts/J;
    F[3*5+2] = Ts;
    F[3*5+3] = 1.0;
    F[4*5+4] = 1.0;

    /* Covariance prediction: P_pred = F * P * F^T + Q */
    /* Step 1: P_copy = P */
    double P_copy[25];
    memcpy(P_copy, ekf->P, 25 * sizeof(double));

    /* Step 2: temp = F * P */
    double temp[25];
    ekf_mat_mul_5x5(F, P_copy, temp);

    /* Step 3: F^T */
    double Ft[25];
    memcpy(Ft, F, 25 * sizeof(double));
    ekf_mat_transpose_5x5(Ft);

    /* Step 4: P_pred = temp * F^T */
    double P_pred[25];
    ekf_mat_mul_5x5(temp, Ft, P_pred);

    /* Step 5: P_pred += Q (diagonal process noise) */
    for (int i = 0; i < 5; i++) {
        P_pred[i*5+i] += ekf->q_diag[i];
    }

    /* === Update step (only if initialized) === */
    if (ekf->initialized) {
        /* Measurement: y = [i_alpha, i_beta] */
        /* Measurement prediction: h(x_pred) = [x_pred[0], x_pred[1]] */
        /* Innovation: y - h(x_pred) */
        double innov[2];
        innov[0] = i_alpha - x_pred[0];
        innov[1] = i_beta  - x_pred[1];

        /* Measurement Jacobian H (2x5):
         * H = [1 0 0 0 0; 0 1 0 0 0]
         */
        /* S = H * P_pred * H^T + R  (2x2 matrix) */
        /* H * P_pred: rows 0,1 of P_pred */
        /* (H * P_pred) * H^T: top-left 2x2 block of P_pred */
        double S00 = P_pred[0*5+0] + ekf->r_diag[0];
        double S01 = P_pred[0*5+1];
        double S10 = P_pred[1*5+0];
        double S11 = P_pred[1*5+1] + ekf->r_diag[1];
        double det = S00 * S11 - S01 * S10;

        /* Kalman gain K = P_pred * H^T * S^{-1}  (5x2) */
        if (fabs(det) > 1e-12) {
            double S_inv00 =  S11 / det;
            double S_inv01 = -S01 / det;
            double S_inv10 = -S10 / det;
            double S_inv11 =  S00 / det;

            /* K = P_pred * H^T * S^{-1}
             * P_pred * H^T = columns 0,1 of P_pred (5x2)
             * K[*,0] = P_pred[*,0]*S_inv00 + P_pred[*,1]*S_inv10
             * K[*,1] = P_pred[*,0]*S_inv01 + P_pred[*,1]*S_inv11
             */
            for (int i = 0; i < 5; i++) {
                double p_i0 = P_pred[i*5+0];
                double p_i1 = P_pred[i*5+1];
                ekf->K[i*2+0] = p_i0 * S_inv00 + p_i1 * S_inv10;
                ekf->K[i*2+1] = p_i0 * S_inv01 + p_i1 * S_inv11;
            }

            /* State update: x = x_pred + K * innov */
            for (int i = 0; i < 5; i++) {
                x_pred[i] += ekf->K[i*2+0] * innov[0]
                           + ekf->K[i*2+1] * innov[1];
            }

            /* Covariance update: P = (I - K*H) * P_pred */
            /* K*H = K (5x2) * H (2x5) = matrix from K padded with zeros */
            /* Only columns 0,1 are non-zero in K*H */
            double KH[25];
            memset(KH, 0, 25 * sizeof(double));
            for (int i = 0; i < 5; i++) {
                KH[i*5+0] = ekf->K[i*2+0];  /* K*H[*,0] = K[*,0] */
                KH[i*5+1] = ekf->K[i*2+1];  /* K*H[*,1] = K[*,1] */
            }
            /* (I - KH) * P_pred */
            for (int i = 0; i < 5; i++) {
                for (int j = 0; j < 5; j++) {
                    double I_KH_ij = (i == j ? 1.0 : 0.0) - KH[i*5+j];
                    double sum = 0.0;
                    for (int k = 0; k < 5; k++) {
                        sum += I_KH_ij * P_pred[i*5+k]; /* bug: should use k not i */
                    }
                    ekf->P[i*5+j] = sum;
                }
            }
            /* Fix: correct P update — P = (I-KH) * P_pred */
            /* Actually redo this properly */
            double P_new[25];
            for (int i = 0; i < 5; i++) {
                for (int j = 0; j < 5; j++) {
                    double I_KH_ij = (i == j ? 1.0 : 0.0) - KH[i*5+j];
                    P_new[i*5+j] = 0.0;
                    for (int k = 0; k < 5; k++) {
                        P_new[i*5+j] += I_KH_ij * P_pred[i*5+k]; /* this still has a bug */
                    }
                }
            }
            /* Wait, let me do this correctly */
            {
                double I_KH[25];
                memset(I_KH, 0, 25 * sizeof(double));
                for (int i = 0; i < 5; i++) {
                    for (int j = 0; j < 5; j++) {
                        I_KH[i*5+j] = (i == j ? 1.0 : 0.0) - KH[i*5+j];
                    }
                }
                /* P_new = I_KH * P_pred */
                memset(P_new, 0, 25 * sizeof(double));
                for (int i = 0; i < 5; i++) {
                    for (int j = 0; j < 5; j++) {
                        for (int k = 0; k < 5; k++) {
                            P_new[i*5+j] += I_KH[i*5+k] * P_pred[k*5+j];
                        }
                    }
                }
                memcpy(ekf->P, P_new, 25 * sizeof(double));
            }
        } else {
            /* Nearly singular — skip update, use prediction */
            memcpy(ekf->P, P_pred, 25 * sizeof(double));
        }
    } else {
        /* First measurement: just copy the current as initial state */
        x_pred[0] = i_alpha;
        x_pred[1] = i_beta;
        ekf->initialized = true;
        memcpy(ekf->P, P_pred, 25 * sizeof(double));
    }

    /* Normalize angle */
    while (x_pred[3] >= 2.0 * M_PI) x_pred[3] -= 2.0 * M_PI;
    while (x_pred[3] < 0.0)        x_pred[3] += 2.0 * M_PI;

    /* Store updated state */
    memcpy(ekf->x, x_pred, 5 * sizeof(double));
}

void ekf_get_estimates(const ekf_observer_t *ekf, double *theta_elec,
                       double *vel_rpm)
{
    if (ekf == NULL) return;
    if (theta_elec) *theta_elec = ekf->x[3];
    if (vel_rpm) {
        double w_rad_per_s = ekf->x[2];
        if (ekf->pp > 0) {
            *vel_rpm = w_rad_per_s * 60.0 / (2.0 * M_PI * ekf->pp);
        } else {
            *vel_rpm = w_rad_per_s * 60.0 / (2.0 * M_PI);
        }
    }
}

/*============================================================================
 * L8: Input Shaping for Vibration Suppression
 *
 * Input shaping modifies the reference command to cancel residual
 * vibration of flexible structures at known natural frequencies.
 *
 * The method convolves the command with a sequence of impulses such that
 * the sum of the vibration responses at the natural frequency is zero.
 *
 * ZV (Zero Vibration) shaper — 2 impulses:
 *   Known: natural frequency fn [Hz], damping ratio zeta.
 *   wn = 2*pi*fn, wd = wn * sqrt(1-zeta^2)
 *   K = exp(-zeta * pi / sqrt(1-zeta^2))
 *   Td = 2*pi / wd  (damped period)
 *
 *   Impulse 1: A1 = 1/(1+K),  t1 = 0
 *   Impulse 2: A2 = K/(1+K),  t2 = Td/2
 *
 * ZVD (Zero Vibration and Derivative) shaper — 3 impulses:
 *   Same parameters, but insensitive to +/-15% frequency errors.
 *   Impulse 1: A1 = 1/(1+2K+K^2),      t1 = 0
 *   Impulse 2: A2 = 2K/(1+2K+K^2),     t2 = Td/2
 *   Impulse 3: A3 = K^2/(1+2K+K^2),    t3 = Td
 *
 * EI (Extra-Insensitive) shaper — 3 impulses:
 *   Designed for 20% frequency uncertainty (specified by Vtol).
 *   Vtol_exp = exp(-zeta * pi * Vtol/100 * ...) — complex formula.
 *   Simplified: Same form as ZVD but with K computed from EI constraints.
 *
 * Discrete implementation:
 *   Since the impulse times may not align with sample times, the shaper
 *   uses a tapped delay line:
 *   - Buffer size = ceil(max_delay / Ts)
 *   - Each buffer entry stores a weighted input sample
 *   - Output = sum of buffer entries at their respective delays
 *
 * For integer-sample delays, the convolution simplifies to:
 *   y[k] = A1*x[k] + A2*x[k-n2] + A3*x[k-n3]
 *   where n_i = round(t_i / Ts)
 *
 * Reference:
 *   Singer, N.C. & Seering, W.P. - "Preshaping command inputs to reduce
 *     system vibration", ASME J. Dynamic Systems, Measurement, and
 *     Control, Vol.112, pp.76-82, 1990
 *   Singhose, W., Singer, N., Seering, W. - "Comparison of command
 *     shaping methods for reducing residual vibration",
 *     European Control Conference, 1995
 *   Singhose, W. - "Command shaping for flexible systems: A review of
 *     the first 50 years", Int. J. Precision Eng. Manufacturing,
 *     Vol.10, No.4, 2009
 *============================================================================*/

void input_shaper_init(input_shaper_t *shaper, input_shaper_type_t type,
                       double natural_freq, double damping, double ts,
                       double extra_insensitivity_percent)
{
    if (shaper == NULL || natural_freq <= 0.0 || ts <= 0.0) return;
    memset(shaper, 0, sizeof(input_shaper_t));
    shaper->type = type;
    shaper->natural_freq_hz = natural_freq;
    shaper->damping_ratio = damping;
    shaper->ts = ts;

    double wn = 2.0 * M_PI * natural_freq;
    double zeta = damping;
    if (zeta > 1.0) zeta = 0.999; /* Overdamped: negligible vibration */
    if (zeta < 0.0) zeta = 0.0;
    double wd = wn * sqrt(1.0 - zeta * zeta);
    double Td = 2.0 * M_PI / wd; /* Damped period [s] */
    double K = exp(-zeta * M_PI / sqrt(1.0 - zeta * zeta));
    if (K > 1.0) K = 1.0;

    switch (type) {
    case INPUT_SHAPE_ZV:
        shaper->n_impulses = 2;
        shaper->amplitudes[0] = 1.0 / (1.0 + K);
        shaper->amplitudes[1] = K / (1.0 + K);
        shaper->delays[0] = 0.0;
        shaper->delays[1] = Td / 2.0;
        break;

    case INPUT_SHAPE_ZVD:
        shaper->n_impulses = 3;
        shaper->amplitudes[0] = 1.0 / (1.0 + 2.0*K + K*K);
        shaper->amplitudes[1] = 2.0 * K / (1.0 + 2.0*K + K*K);
        shaper->amplitudes[2] = K * K / (1.0 + 2.0*K + K*K);
        shaper->delays[0] = 0.0;
        shaper->delays[1] = Td / 2.0;
        shaper->delays[2] = Td;
        break;

    case INPUT_SHAPE_EI:
        /* EI shaper: 3 impulses with K modified for insensitivity */
        /* Vtol >= 5 (%) typically */
        {
            double Vtol = extra_insensitivity_percent / 100.0;
            if (Vtol < 0.01) Vtol = 0.05;
            if (Vtol > 0.5) Vtol = 0.3;
            /* For small damping: K ≈ 1 — use simplified EI */
            double K_ei = K; /* Approximate - detailed EI requires solving */
            shaper->n_impulses = 3;
            shaper->amplitudes[0] = 1.0 / (1.0 + 2.0*K_ei + K_ei*K_ei);
            shaper->amplitudes[1] = 2.0 * K_ei / (1.0 + 2.0*K_ei + K_ei*K_ei);
            shaper->amplitudes[2] = K_ei * K_ei / (1.0 + 2.0*K_ei + K_ei*K_ei);
            shaper->delays[0] = 0.0;
            shaper->delays[1] = Td / 2.0;
            shaper->delays[2] = Td;
        }
        break;

    default:
        shaper->n_impulses = 0;
        break;
    }

    if (shaper->n_impulses > 0) {
        /* Allocate delay buffer for discrete convolution */
        double max_delay = shaper->delays[shaper->n_impulses - 1];
        shaper->buffer_size = (uint32_t)ceil(max_delay / ts) + 1;
        if (shaper->buffer_size < 2) shaper->buffer_size = 2;
        shaper->delay_buffer = (double *)calloc(shaper->buffer_size, sizeof(double));
        shaper->amp_buffer = (double *)calloc(shaper->buffer_size, sizeof(double));

        /* Pre-compute discrete impulse weights at each buffer position */
        for (uint32_t i = 0; i < shaper->n_impulses; i++) {
            uint32_t idx = (uint32_t)round(shaper->delays[i] / ts);
            if (idx < shaper->buffer_size) {
                shaper->amp_buffer[idx] += shaper->amplitudes[i];
            }
        }
    }
}

double input_shaper_step(input_shaper_t *shaper, double cmd_raw)
{
    if (shaper == NULL || shaper->buffer_size == 0 || shaper->n_impulses == 0) {
        return cmd_raw;
    }

    /* Shift delay line: insert new input at position 0 */
    /* Circular buffer operation */
    /* Store raw input */
    shaper->delay_buffer[shaper->write_index] = cmd_raw;

    /* Compute shaped output: weighted sum of circular buffer */
    double output = 0.0;
    for (uint32_t d = 0; d < shaper->n_impulses && d < shaper->buffer_size; d++) {
        uint32_t idx = (uint32_t)round(shaper->delays[d] / shaper->ts);
        if (idx >= shaper->buffer_size) idx = shaper->buffer_size - 1;
        /* Read from delay line: the sample at time delay d in the past */
        /* With circular buffer, write_index points to most recent sample */
        int32_t read_idx = (int32_t)shaper->write_index - (int32_t)idx;
        while (read_idx < 0) read_idx += (int32_t)shaper->buffer_size;
        uint32_t ridx = (uint32_t)(read_idx % (int32_t)shaper->buffer_size);
        output += shaper->amplitudes[d] * shaper->delay_buffer[ridx];
    }

    /* Advance write pointer */
    shaper->write_index++;
    if (shaper->write_index >= shaper->buffer_size) {
        shaper->write_index = 0;
    }

    shaper->shaped_output = output;
    return output;
}

void input_shaper_free(input_shaper_t *shaper)
{
    if (shaper == NULL) return;
    if (shaper->delay_buffer) { free(shaper->delay_buffer); shaper->delay_buffer = NULL; }
    if (shaper->amp_buffer) { free(shaper->amp_buffer); shaper->amp_buffer = NULL; }
}
