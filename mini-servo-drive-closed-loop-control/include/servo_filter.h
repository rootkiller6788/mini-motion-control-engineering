#ifndef SERVO_FILTER_H
#define SERVO_FILTER_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

typedef struct {
    double alpha, y_prev, cutoff_hz, ts;
} lowpass_1st_t;

typedef struct {
    double b0, b1, b2, a1, a2, x1, x2, y1, y2;
} biquad_filter_t;

typedef struct {
    biquad_filter_t biquad;
    double notch_freq_hz, bandwidth_hz, quality_factor;
} notch_filter_t;

typedef struct {
    double *buffer;
    uint16_t size, index;
    double sum;
    bool buffer_full;
} moving_average_t;

typedef struct {
    double pos_hat, vel_hat, acc_hat;
    double inertia_recip, kt, l1, l2, l3, ts, bandwidth_hz;
} velocity_observer_t;

typedef struct {
    double load_torque_est, inertia_kgm2, kt;
    double filter_alpha, vel_prev, iq_prev, tau_q_s, ts;
} disturbance_observer_t;

typedef enum {
    VEL_EST_M_METHOD=0, VEL_EST_T_METHOD=1, VEL_EST_MT_METHOD=2, VEL_EST_OBSERVER=3
} velocity_est_method_t;

typedef struct {
    velocity_est_method_t method;
    double velocity_rpm, velocity_filtered;
    int32_t last_position;
    uint32_t ppr;
    double ts;
    uint16_t sample_divider, sample_counter;
    int32_t window_start_pos;
    double last_pulse_time_s;
    uint32_t clock_ticks;
    double clock_freq_hz;
} velocity_estimator_t;
void lpf1_init(lowpass_1st_t *f, double cutoff_hz, double ts);
double lpf1_step(lowpass_1st_t *f, double input);
void lpf1_reset(lowpass_1st_t *f);

void biquad_init(biquad_filter_t *f, double b0, double b1, double b2,
                 double a1, double a2);
double biquad_step(biquad_filter_t *f, double input);
void biquad_reset(biquad_filter_t *f);

void biquad_lowpass_coeffs(double fc_hz, double q, double fs_hz,
                           double *b0, double *b1, double *b2,
                           double *a1, double *a2);
void biquad_notch_coeffs(double f0_hz, double q, double fs_hz,
                         double *b0, double *b1, double *b2,
                         double *a1, double *a2);

void notch_init(notch_filter_t *nf, double f0_hz, double q, double fs_hz);
double notch_step(notch_filter_t *nf, double input);
void notch_reset(notch_filter_t *nf);

void ma_init(moving_average_t *ma, uint16_t window_size);
double ma_step(moving_average_t *ma, double input);
void ma_free(moving_average_t *ma);

void velocity_estimator_init(velocity_estimator_t *ve, velocity_est_method_t method,
                             uint32_t ppr, double ts, double clock_freq_hz);
double velocity_estimator_step(velocity_estimator_t *ve, int32_t position);

void velocity_observer_init(velocity_observer_t *obs, double inertia_kgm2,
                            double kt, double bandwidth_hz, double ts);
void velocity_observer_step(velocity_observer_t *obs, double pos_measured,
                            double torque_command);
void velocity_observer_get_velocity(const velocity_observer_t *obs,
                                    double *vel_est, double *acc_est);

void dob_init(disturbance_observer_t *dob, double inertia_kgm2, double kt,
              double tau_q_s, double ts);
double dob_step(disturbance_observer_t *dob, double iq, double velocity_rpm);
double dob_get_load_torque(const disturbance_observer_t *dob);

/*============================================================================
 * L8: Sliding Mode Observer (SMO) for Sensorless PMSM Control
 *
 * Estimates rotor position and velocity from stator currents and voltages
 * without a mechanical sensor. The SMO uses a switching function to drive
 * the current estimation error to zero on a sliding surface.
 *
 * PMSM alpha-beta model (stationary frame):
 *   di_alpha/dt = -(Rs/Ls)*i_alpha + (1/Ls)*(v_alpha - e_alpha)
 *   di_beta/dt  = -(Rs/Ls)*i_beta  + (1/Ls)*(v_beta  - e_beta)
 *   where e_alpha = -flux_pm * we * sin(theta), e_beta = flux_pm * we * cos(theta)
 *
 * SMO structure:
 *   d(i_hat)/dt = -(Rs/Ls)*i_hat + (1/Ls)*(v - z)
 *   z = k_smo * sign(i_hat - i)       [sliding mode control term]
 *
 * Equivalent control extraction via LPF: z_eq = LPF(z)
 * Position from back-EMF: theta_est = atan2(-e_alpha, e_beta)
 *
 * Reference:
 *   Utkin, Guldner, Shi - Sliding Mode Control in Electromechanical
 *     Systems, 2nd Ed., CRC Press (2009)
 *   Kim, Lee, IEEE Trans. IE, Vol.58, No.9, 2011
 *============================================================================*/

typedef struct {
    /* Current estimates in alpha-beta */
    double i_alpha_hat, i_beta_hat;
    /* Sliding mode gains (alpha, beta) */
    double z_alpha, z_beta;
    /* Back-EMF estimates (filtered sliding mode signals) */
    double e_alpha_est, e_beta_est;
    /* Rotor position and velocity estimates */
    double theta_elec_est;
    double velocity_rpm_est;
    /* Parameters */
    double rs, ls;             /* Motor resistance [Ohm], inductance [H] */
    double flux_pm;            /* PM flux linkage [Wb] */
    uint8_t pp;                /* Pole pairs */
    double k_slide;            /* Sliding mode gain ( > max(|e|/Ls) ) */
    double lpf_alpha;          /* LPF coefficient for equivalent control */
    double ts;                 /* Sample time [s] */
    /* PLL for angle/speed tracking */
    double theta_pll;          /* PLL angle estimate */
    double omega_pll;          /* PLL frequency [rad/s] */
    double kp_pll, ki_pll;     /* PLL PI gains */
    double pll_integral;
} smo_observer_t;

/**
 * @brief Initialize the Sliding Mode Observer for sensorless FOC.
 *
 * @param smo       Observer state
 * @param rs        Stator resistance [Ohm]
 * @param ls        Stator inductance [H]
 * @param flux_pm   PM flux linkage [Wb]
 * @param pp        Pole pairs
 * @param k_slide   Sliding mode gain (typically 2-5x back-EMF amplitude)
 * @param lpf_fc_hz Equivalent control LPF cutoff [Hz]
 * @param pll_bw_hz PLL bandwidth [Hz]
 * @param ts        Sample time [s]
 */
void smo_init(smo_observer_t *smo, double rs, double ls, double flux_pm,
              uint8_t pp, double k_slide, double lpf_fc_hz, double pll_bw_hz,
              double ts);

/**
 * @brief Update SMO with new current and voltage measurements.
 *
 * @param smo       Observer state
 * @param i_alpha   Measured alpha current [A]
 * @param i_beta    Measured beta current [A]
 * @param v_alpha   Applied alpha voltage [V]
 * @param v_beta    Applied beta voltage [V]
 */
void smo_step(smo_observer_t *smo, double i_alpha, double i_beta,
              double v_alpha, double v_beta);

/**
 * @brief Get estimated position and velocity from SMO.
 *
 * @param smo       Observer state
 * @param[out] theta_elec  Electrical angle [rad]
 * @param[out] vel_rpm     Estimated velocity [RPM]
 */
void smo_get_estimates(const smo_observer_t *smo, double *theta_elec,
                       double *vel_rpm);

/*============================================================================
 * L8: Extended Kalman Filter (EKF) for PMSM State Estimation
 *
 * Jointly estimates rotor position, velocity, and flux linkage from
 * measured stator currents. The EKF handles the nonlinear motor model
 * by linearizing at each time step.
 *
 * State vector: x = [i_alpha, i_beta, omega, theta, Tl]^T  (5th order)
 * Measurement vector: y = [i_alpha, i_beta]^T
 *
 * Prediction:  x_prior = f(x, u)
 * Covariance: P_prior = F * P * F^T + Q
 * Kalman gain: K = P_prior * H^T * (H * P_prior * H^T + R)^-1
 * Update:      x = x_prior + K * (y - h(x_prior))
 *              P = (I - K*H) * P_prior
 *
 * The EKF requires computing the Jacobian matrix F = df/dx at the
 * current state estimate, which involves the trigonometric coupling
 * of flux and angle.
 *
 * Reference:
 *   Bolognani, Tubiana, Zigliotto - "Extended Kalman filter tuning in
 *     sensorless PMSM drives", IEEE Trans. IA, Vol.39, No.6, 2003
 *   Vaclavek & Blaha, IEEE Trans. IE, Vol.57, No.4, 2010
 *============================================================================*/

typedef struct {
    /* State estimate: [i_alpha, i_beta, omega, theta, Tl] */
    double x[5];
    /* Error covariance matrix: 5x5 */
    double P[25];
    /* Plant Jacobian: 5x5 */
    double F[25];
    /* Measurement Jacobian: 2x5 */
    double H[10];
    /* Kalman gain: 5x2 */
    double K[10];
    /* Motor parameters */
    double rs, ls, flux_pm;
    double inertia_kgm2, kt;
    uint8_t pp;
    double ts;
    /* Tuning parameters */
    double q_diag[5];          /* Process noise diagonal */
    double r_diag[2];          /* Measurement noise diagonal */
    bool initialized;
} ekf_observer_t;

/**
 * @brief Initialize Extended Kalman Filter for sensorless PMSM.
 *
 * @param ekf          EKF state
 * @param rs           Stator resistance [Ohm]
 * @param ls           Stator inductance [H]
 * @param flux_pm      PM flux linkage [Wb]
 * @param inertia_kgm2 Total inertia [kg*m^2]
 * @param kt           Torque constant [Nm/A]
 * @param pp           Pole pairs
 * @param ts           Sample time [s]
 */
void ekf_init(ekf_observer_t *ekf, double rs, double ls, double flux_pm,
              double inertia_kgm2, double kt, uint8_t pp, double ts);

/**
 * @brief Execute EKF prediction-correction cycle.
 *
 * @param ekf       EKF state
 * @param i_alpha   Measured alpha current [A]
 * @param i_beta    Measured beta current [A]
 * @param v_alpha   Applied alpha voltage [V]
 * @param v_beta    Applied beta voltage [V]
 *
 * Complexity: O(n^3) per step (5x5 matrix inversion with 2x2 measurement).
 * With n=5 and m=2, the EKF is feasible at typical servo update rates.
 */
void ekf_step(ekf_observer_t *ekf, double i_alpha, double i_beta,
              double v_alpha, double v_beta);

/**
 * @brief Get position and velocity from EKF state estimate.
 */
void ekf_get_estimates(const ekf_observer_t *ekf, double *theta_elec,
                       double *vel_rpm);

/*============================================================================
 * L8: Input Shaping for Vibration Suppression
 *
 * Input shaping convolves a command signal with a sequence of impulses
 * to cancel residual vibration from structural modes.
 *
 * Zero Vibration (ZV) shaper (2 impulses):
 *   A1 = 1/(1+K),  t1 = 0
 *   A2 = K/(1+K),  t2 = pi / (wn * sqrt(1-zeta^2))
 *   where K = exp(-zeta*pi / sqrt(1-zeta^2))
 *
 * Zero Vibration Derivative (ZVD) shaper (3 impulses):
 *   Adds an additional constraint to be robust to frequency errors.
 *   A1 = 1/(1+2K+K^2),  t1 = 0
 *   A2 = 2K/(1+2K+K^2),  t2 = T_d/2
 *   A3 = K^2/(1+2K+K^2),  t3 = T_d
 *   where T_d = 2*pi / (wn * sqrt(1-zeta^2))
 *
 * EI (Extra-Insensitive) shaper:
 *   Designed to handle 20-30% frequency uncertainty.
 *
 * The convolution is computed on-the-fly using a tapped delay line
 * with the impulse amplitudes and times.
 *
 * Reference:
 *   Smith, O.J.M. - "Feedback Control Systems", McGraw-Hill (1958)
 *   Singer & Seering - "Preshaping command inputs to reduce system
 *     vibration", ASME J. Dyn. Sys. Meas. Control, Vol.112, 1990
 *   Singhose, Singer, Seering - "Comparison of command shaping methods
 *     for reducing residual vibration", ECC 1995
 *============================================================================*/

typedef enum {
    INPUT_SHAPE_OFF  = 0,
    INPUT_SHAPE_ZV   = 1,
    INPUT_SHAPE_ZVD  = 2,
    INPUT_SHAPE_EI   = 3
} input_shaper_type_t;

typedef struct {
    input_shaper_type_t type;
    double natural_freq_hz;      /* Vibration mode frequency [Hz] */
    double damping_ratio;        /* Damping ratio zeta */
    uint8_t  n_impulses;         /* Number of impulses (2, 3, or 4) */
    double   amplitudes[4];      /* Impulse amplitudes (sum = 1.0) */
    double   delays[4];          /* Impulse delays [s] */
    double   *delay_buffer;      /* Circular buffer for delayed inputs */
    double   *amp_buffer;        /* Buffer matching amplitudes to samples */
    uint32_t buffer_size;        /* Total samples covered by shaper */
    uint32_t write_index;
    double   ts;                 /* Sample time [s] */
    double   shaped_output;      /* Current shaped output */
} input_shaper_t;

/**
 * @brief Initialize input shaper for a known vibration mode.
 *
 * Designs the impulse sequence based on the natural frequency and
 * damping ratio of the structural mode to be suppressed.
 *
 * @param shaper        Shaper state
 * @param type          ZV, ZVD, or EI
 * @param natural_freq  Vibration mode frequency [Hz]
 * @param damping       Damping ratio (0.0 to 0.2 typical for machines)
 * @param ts            Sample time [s]
 * @param extra_insensitivity_percent  Frequency tolerance for EI (e.g., 20.0)
 */
void input_shaper_init(input_shaper_t *shaper, input_shaper_type_t type,
                       double natural_freq, double damping, double ts,
                       double extra_insensitivity_percent);

/**
 * @brief Shape a command sample through the impulse convolution.
 *
 * @param shaper   Shaper state
 * @param cmd_raw  Unshaped command input
 * @return Shaped (vibration-suppressed) command output
 */
double input_shaper_step(input_shaper_t *shaper, double cmd_raw);

/**
 * @brief Free dynamically allocated shaper buffers.
 */
void input_shaper_free(input_shaper_t *shaper);

#endif
