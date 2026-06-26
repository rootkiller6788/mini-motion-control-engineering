/**
 * @file ecam_analysis.c
 * @brief Cam Profile Analysis: Fourier, Kinematics, and Optimization
 *
 * Knowledge Level: L3 - Engineering Structures (Fourier analysis)
 * Knowledge Level: L5 - Algorithms (DFT, kinematic envelope)
 * Knowledge Level: L8 - Advanced Topics (residual vibration prediction)
 *
 * Analysis tools for electronic cam profiles:
 *   1. Fourier decomposition for harmonic analysis
 *   2. Kinematic envelope computation (v/a/j limits)
 *   3. Residual vibration prediction from harmonic content
 *   4. Cam profile comparison metrics
 *   5. Cross-cam profile optimization
 *
 * @see VDI 2143 Section 5.4 (Fourier analysis for cams)
 * @see Rothbart "Cam Design Handbook" Ch.8 (Vibration analysis)
 */

#include "ecam_types.h"
#include "ecam_profile.h"
#include "ecam_camming.h"
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * L3: Discrete Fourier Transform for Cam Analysis
 *
 * Computes the Fourier coefficients of a periodic cam profile s(m)
 * sampled at N equidistant points over one master cycle.
 *
 * s(m) = a0/2 + SUM_{k=1}^{N/2} [a_k * cos(2*pi*k*m/P) + b_k * sin(2*pi*k*m/P)]
 *
 * where P is the master cycle period.
 *
 * Uses direct DFT (not FFT) for simplicity and to support arbitrary N.
 * O(N^2) time — acceptable for N up to a few thousand.
 *
 * Harmonic analysis reveals:
 *   - Dominant vibration frequencies (resonance risk at a_k or b_k peaks)
 *   - Cam smoothness: faster decay of |a_k| + |b_k| = smoother cam
 *   - Residual vibration amplitude proportional to harmonic amplitudes
 * ========================================================================== */

/**
 * @brief Compute Fourier coefficients of a cam table.
 *
 * @param table Cam table (should be periodic)
 * @param N Number of harmonics to compute (<= ECAM_NUM_HARMONICS)
 * @param fourier [out] Fourier coefficients
 * @return 0 on success, -1 on error.
 */
int ecam_fourier_analyze(const ecam_table_t *table, uint32_t N,
                          ecam_fourier_t *fourier)
{
    if (!table || !fourier || N < 1 || N > ECAM_NUM_HARMONICS) return -1;
    if (table->num_points < 2) return -1;

    uint32_t n_samples = table->num_points;
    double a0_sum = 0.0;

    /* Initialize coefficients to zero */
    fourier->a0 = 0.0;
    fourier->N = N;
    fourier->period = table->master_cycle > 0 ? table->master_cycle : 1.0;
    memset(fourier->a, 0, N * sizeof(double));
    memset(fourier->b, 0, N * sizeof(double));

    /* Compute a0 (DC component) */
    for (uint32_t i = 0; i < n_samples; i++) {
        a0_sum += table->points[i].slave_pos;
    }
    fourier->a0 = a0_sum / (double)n_samples;

    /* Compute a_k and b_k for each harmonic */
    double P = fourier->period;
    double omega0 = 2.0 * M_PI / P;

    for (uint32_t k = 1; k <= N; k++) {
        double a_k = 0.0, b_k = 0.0;
        double k_omega = (double)k * omega0;

        for (uint32_t i = 0; i < n_samples; i++) {
            double m = table->points[i].master_pos;
            double s = table->points[i].slave_pos;

            /* Use the midpoint rule for numerical integration.
             * Weight = 1/n_samples for uniform sampling. */
            a_k += s * cos(k_omega * m);
            b_k += s * sin(k_omega * m);
        }

        fourier->a[k-1] = 2.0 * a_k / (double)n_samples;
        fourier->b[k-1] = 2.0 * b_k / (double)n_samples;
    }

    return 0;
}

/**
 * @brief Reconstruct cam profile from Fourier coefficients.
 *
 * s(m) = a0/2 + SUM [a_k*cos(k*omega0*m) + b_k*sin(k*omega0*m)]
 *
 * @param fourier Fourier coefficients
 * @param m Master position
 * @return Reconstructed slave position.
 */
double ecam_fourier_reconstruct(const ecam_fourier_t *fourier, double m)
{
    if (!fourier) return 0.0;

    double omega0 = 2.0 * M_PI / fourier->period;
    double s = fourier->a0 / 2.0;

    for (uint32_t k = 0; k < fourier->N; k++) {
        double k_omega = (double)(k + 1) * omega0;
        s += fourier->a[k] * cos(k_omega * m) +
             fourier->b[k] * sin(k_omega * m);
    }

    return s;
}

/**
 * @brief Compute harmonic magnitude spectrum.
 *
 * mag_k = sqrt(a_k^2 + b_k^2)
 *
 * Fills the provided array 'magnitudes' of length N.
 */
void ecam_fourier_magnitudes(const ecam_fourier_t *fourier, double *magnitudes)
{
    if (!fourier || !magnitudes) return;

    for (uint32_t k = 0; k < fourier->N; k++) {
        magnitudes[k] = sqrt(fourier->a[k] * fourier->a[k] +
                             fourier->b[k] * fourier->b[k]);
    }
}

/**
 * @brief Find the dominant harmonic (largest magnitude).
 *
 * @return Harmonic number k (1-indexed) with largest magnitude.
 */
uint32_t ecam_fourier_dominant_harmonic(const ecam_fourier_t *fourier)
{
    if (!fourier || fourier->N == 0) return 0;

    uint32_t k_max = 1;
    double mag_max = 0.0;

    for (uint32_t k = 0; k < fourier->N; k++) {
        double mag = sqrt(fourier->a[k] * fourier->a[k] +
                          fourier->b[k] * fourier->b[k]);
        if (mag > mag_max) {
            mag_max = mag;
            k_max = k + 1;
        }
    }

    return k_max;
}

/**
 * @brief Compute total harmonic distortion (THD) of cam profile.
 *
 * THD = sqrt(SUM_{k=2}^{N} mag_k^2) / mag_1
 *
 * Lower THD = closer to pure sinusoidal motion = smoother cam.
 * Used for comparing cam curve quality.
 */
double ecam_fourier_thd(const ecam_fourier_t *fourier)
{
    if (!fourier || fourier->N < 2) return 0.0;

    double mag1 = sqrt(fourier->a[0] * fourier->a[0] +
                       fourier->b[0] * fourier->b[0]);
    if (mag1 < ECAM_EPSILON) return INFINITY;

    double sum_sq = 0.0;
    for (uint32_t k = 1; k < fourier->N; k++) {
        sum_sq += fourier->a[k] * fourier->a[k] +
                  fourier->b[k] * fourier->b[k];
    }

    return sqrt(sum_sq) / mag1;
}

/* ============================================================================
 * L8: Residual Vibration Prediction
 *
 * The residual vibration amplitude after a dwell-rise-dwell cam motion
 * can be estimated from the 3rd and higher derivatives of the cam
 * profile, using the concept of "jerk energy":
 *
 *   J_energy = integral of (jerk^2) dt over the motion
 *
 * For a linear single-DOF vibratory system with natural frequency f_n
 * and damping ratio zeta, the residual vibration amplitude V_r is
 * approximately:
 *
 *   V_r ~ |H(f_n)| * sqrt(J_energy)
 *
 * where H(f_n) is the mechanical frequency response at f_n.
 *
 * This function estimates the relative vibration amplitude by computing
 * the RMS of the cam's 3rd derivative (jerk), which correlates strongly
 * with residual vibration for typical industrial mechanisms.
 *
 * @see Rothbart "Cam Design Handbook" Ch.8
 * @see Neklutin "Vibration Analysis of Cam Mechanisms" (1969)
 * ========================================================================== */

/**
 * @brief Compute jerk RMS for a cam profile sampled at N points.
 *
 * @param segments Array of cam segments
 * @param num_segments Number of segments
 * @param N_samples Number of evaluation samples
 * @return RMS jerk value.
 */
double ecam_jerk_rms(const ecam_segment_t *segments, uint32_t num_segments,
                      uint32_t N_samples)
{
    if (!segments || num_segments == 0 || N_samples < 2) return 0.0;

    double sum_j2 = 0.0;
    uint32_t count = 0;

    for (uint32_t seg = 0; seg < num_segments; seg++) {
        if (segments[seg].order < 3) continue;  /* No jerk info */

        double L = segments[seg].m_end - segments[seg].m_start;
        if (L < ECAM_EPSILON) continue;

        uint32_t n_local = N_samples / num_segments;
        if (n_local < 2) n_local = 2;

        for (uint32_t i = 0; i < n_local; i++) {
            double x = (double)i / (double)(n_local - 1);
            double s, j;
            if (ecam_eval_segment(&segments[seg], x, &s, NULL, NULL, &j) == 0) {
                sum_j2 += j * j;
                count++;
            }
        }
    }

    return (count > 0) ? sqrt(sum_j2 / (double)count) : 0.0;
}

/**
 * @brief Predict relative residual vibration amplitude.
 *
 * Uses a simplified model:
 *   V_res ~ jerk_RMS * |G(f_n, zeta)|
 *
 * where G is the mechanical transfer function of a 1-DOF system.
 *
 * @param jerk_rms RMS jerk of the cam profile
 * @param f_n Natural frequency of the mechanical system [Hz]
 * @param zeta Damping ratio [0,1]
 * @return Relative vibration amplitude.
 */
double ecam_predict_residual_vibration(double jerk_rms,
                                        double f_n, double zeta)
{
    if (f_n < ECAM_EPSILON) return 0.0;

    /* Transfer function magnitude at natural frequency:
     * |G(f_n)| = 1 / (2 * zeta * sqrt(1 - zeta^2)) for zeta < 1
     * For zeta >= 1 (critically/over damped): |G| = 1/(2*zeta) */
    double G_mag;
    if (zeta < 1.0 && zeta > ECAM_EPSILON) {
        G_mag = 1.0 / (2.0 * zeta * sqrt(1.0 - zeta * zeta));
    } else if (zeta >= 1.0) {
        G_mag = 1.0 / (2.0 * zeta);
    } else {
        G_mag = INFINITY;  /* Undamped — resonance */
    }

    /* V_res ~ jerk_RMS * |G| / omega_n */
    double omega_n = 2.0 * M_PI * f_n;
    return jerk_rms * G_mag / omega_n;
}

/* ============================================================================
 * L5: Kinematic Envelope
 *
 * Computes the worst-case velocity, acceleration, and jerk for a
 * cam profile given the master speed.
 *
 * v_max = max|ds/dm| * omega
 * a_max = max|d2s/dm2| * omega^2 + max|ds/dm| * alpha
 * j_max = max|d3s/dm3| * omega^3 + 3*max|d2s/dm2|*omega*alpha + max|ds/dm|*psi
 *
 * where omega = master angular velocity,
 *       alpha = master angular acceleration,
 *       psi   = master angular jerk.
 * ========================================================================== */

/**
 * @brief Compute kinematic envelope of a cam profile.
 *
 * @param segments Array of segments
 * @param num_segments Number of segments
 * @param omega Master angular velocity [rad/s]
 * @param alpha Master angular acceleration [rad/s^2]
 * @param N_eval Number of evaluation points per segment
 * @param v_max [out] Peak slave velocity
 * @param a_max [out] Peak slave acceleration
 * @param j_max [out] Peak slave jerk
 * @return 0 on success.
 */
int ecam_kinematic_envelope(const ecam_segment_t *segments,
                             uint32_t num_segments,
                             double omega, double alpha,
                             uint32_t N_eval,
                             double *v_max, double *a_max, double *j_max)
{
    if (!segments || num_segments == 0) return -1;

    double max_v = 0.0, max_a = 0.0, max_j = 0.0;
    uint32_t n_per = N_eval > 0 ? N_eval : 100;

    for (uint32_t seg = 0; seg < num_segments; seg++) {
        double L = segments[seg].m_end - segments[seg].m_start;
        if (L < ECAM_EPSILON) continue;

        for (uint32_t i = 0; i <= n_per; i++) {
            double x = (double)i / (double)n_per;
            double s, ds, d2s, d3s;
            if (ecam_eval_segment(&segments[seg], x,
                                  &s, &ds, &d2s, &d3s) != 0) continue;

            double v = fabs(ds) * omega;
            double a = fabs(d2s) * omega * omega + fabs(ds) * fabs(alpha);
            double j_mag = fabs(d3s) * omega * omega * omega +
                           3.0 * fabs(d2s) * omega * fabs(alpha);

            if (v > max_v) max_v = v;
            if (a > max_a) max_a = a;
            if (j_mag > max_j) max_j = j_mag;
        }
    }

    if (v_max) *v_max = max_v;
    if (a_max) *a_max = max_a;
    if (j_max) *j_max = max_j;
    return 0;
}

/* ============================================================================
 * L5: Cam Profile Comparison Metrics
 *
 * Quantitative comparison of cam curves for selection.
 * Lower scores are generally better for a given application.
 * ========================================================================== */

/**
 * @brief Compute a composite quality score for a cam profile.
 *
 * Score = w_v*Cv + w_a*Ca + w_j*Cj + w_thd*THD
 *
 * Lower score = better profile for the given weighting.
 *
 * @param type Cam curve type
 * @param w_v Weight for velocity penalty
 * @param w_a Weight for acceleration penalty
 * @param w_j Weight for jerk penalty
 * @return Quality score.
 */
double ecam_quality_score(ecam_curve_type_t type,
                           double w_v, double w_a, double w_j)
{
    double Cv, Ca, Cj;
    if (ecam_vdi_coefficients(type, &Cv, &Ca, &Cj) != 0) return INFINITY;

    double score = 0.0;
    if (isfinite(Cv)) score += w_v * Cv;
    if (isfinite(Ca)) score += w_a * Ca;
    if (isfinite(Cj)) score += w_j * Cj;
    return score;
}

/**
 * @brief Rank all available cam curve types by quality score.
 *
 * Fills the provided arrays with curve types sorted by ascending score.
 *
 * @param w_v, w_a, w_j Weights for v/a/j
 * @param ranked_types [out] Array of ECAM_CURVE_COUNT types, sorted
 * @param scores [out] Corresponding scores (can be NULL)
 */
void ecam_rank_curves(double w_v, double w_a, double w_j,
                       ecam_curve_type_t *ranked_types, double *scores)
{
    if (!ranked_types) return;

    /* Initialize with all curve types and their scores */
    typedef struct { ecam_curve_type_t type; double score; } ranked_t;
    ranked_t list[ECAM_CURVE_COUNT];
    int count = 0;

    for (int i = 0; i < ECAM_CURVE_COUNT; i++) {
        ecam_curve_type_t t = (ecam_curve_type_t)i;
        if (t == ECAM_CURVE_SPLINE_CUBIC || t == ECAM_CURVE_CUSTOM_TABLE)
            continue;  /* Skip non-standard types */
        double s = ecam_quality_score(t, w_v, w_a, w_j);
        list[count].type = t;
        list[count].score = s;
        count++;
    }

    /* Bubble sort (simplicity over performance for N <= 8) */
    for (int i = 0; i < count - 1; i++) {
        for (int j = 0; j < count - i - 1; j++) {
            if (list[j].score > list[j+1].score) {
                ranked_t tmp = list[j];
                list[j] = list[j+1];
                list[j+1] = tmp;
            }
        }
    }

    for (int i = 0; i < count; i++) {
        ranked_types[i] = list[i].type;
        if (scores) scores[i] = list[i].score;
    }
    for (int i = count; i < ECAM_CURVE_COUNT; i++) {
        ranked_types[i] = ECAM_CURVE_LINEAR;
        if (scores) scores[i] = INFINITY;
    }
}

/* ============================================================================
 * L8: Jerk-limited Profile Generation
 *
 * Generates a 7-phase jerk-limited S-curve motion profile.
 * This is the foundation for smooth, vibration-minimizing cam design.
 *
 * The 7 phases:
 *   1. +j_max  (jerk up to a_max)
 *   2. 0       (constant a_max)
 *   3. -j_max  (jerk down to 0)
 *   4. 0       (constant v_max)
 *   5. -j_max  (jerk down to -a_max)
 *   6. 0       (constant -a_max)
 *   7. +j_max  (jerk up to 0)
 * ========================================================================== */

int ecam_jerk_profile_compute(ecam_jerk_profile_t *jp)
{
    if (!jp) return -1;
    if (jp->j_max < ECAM_EPSILON) return -1;

    memset(jp->t, 0, sizeof(jp->t));

    double dv = jp->v_end - jp->v_start;
    double j = jp->j_max;
    double a = jp->a_max;
    double v = jp->v_max;
    double dx = jp->displacement;

    /* Phase 1: time to reach a_max from zero accel */
    double t_j = a / j;

    /* Check if we can reach a_max */
    double dv_min_for_a_max = a * a / j;  /* Velocity change needed to reach a_max */

    if (fabs(dv) < dv_min_for_a_max && fabs(dx) < 2.0 * a * a * a / (j * j)) {
        /* Triangular acceleration profile — never reaches a_max */
        double t_peak = sqrt(fabs(dx) / (2.0 * j));
        if (dx < 0) t_peak = -t_peak;
        t_j = fabs(t_peak);
        jp->t_j1 = t_j;
        jp->t_a  = 0.0;
        jp->t_j2 = t_j;
        jp->t_v  = 0.0;
        jp->t_j3 = t_j;
        jp->t_d  = 0.0;
        jp->t_j4 = t_j;
    } else {
        /* Trapezoidal acceleration profile */
        jp->t_j1 = t_j;
        jp->t_a  = (fabs(dv) - a * a / j) / a;
        if (jp->t_a < 0) jp->t_a = 0;
        jp->t_j2 = t_j;
        jp->t_v  = (fabs(dx) - 2.0 * a * t_j * t_j - 2.0 * a * t_j * jp->t_a) / v;
        if (jp->t_v < 0) jp->t_v = 0;
        jp->t_j3 = t_j;
        jp->t_d  = jp->t_a;
        jp->t_j4 = t_j;
    }

    /* Compute cumulative times */
    jp->t[0] = 0.0;
    jp->t[1] = jp->t[0] + jp->t_j1;
    jp->t[2] = jp->t[1] + jp->t_a;
    jp->t[3] = jp->t[2] + jp->t_j2;
    jp->t[4] = jp->t[3] + jp->t_v;
    jp->t[5] = jp->t[4] + jp->t_j3;
    jp->t[6] = jp->t[5] + jp->t_d;
    jp->t[7] = jp->t[6] + jp->t_j4;
    jp->total_time = jp->t[7];

    return 0;
}

/**
 * @brief Evaluate jerk-limited profile at time t.
 *
 * @param jp Jerk profile
 * @param t Current time [0, total_time]
 * @param p [out] Position (can be NULL)
 * @param v [out] Velocity (can be NULL)
 * @param a [out] Acceleration (can be NULL)
 * @param j [out] Jerk (can be NULL)
 * @return 0 on success, -1 if t out of range.
 */
int ecam_jerk_profile_eval(const ecam_jerk_profile_t *jp, double t,
                            double *p, double *v, double *a, double *j_out)
{
    if (!jp) return -1;
    if (t < -ECAM_EPSILON || t > jp->total_time + ECAM_EPSILON) return -1;
    if (t < 0.0) t = 0.0;
    if (t > jp->total_time) t = jp->total_time;

    /* Determine phase by scanning phase transition times t[0..7] */
    int phase = 0;
    for (int i = 7; i >= 0; i--) {
        if (t >= jp->t[i] - ECAM_EPSILON) {
            phase = i;
            break;
        }
    }

    double dt = t - jp->t[phase];
    double j_val = 0.0, a_val = 0.0, v_val = 0.0, p_val = 0.0;
    double J = jp->j_max;
    double Am = jp->a_max;

    /* State variables at phase boundaries, computed analytically.
     * Phase 0 (idle):         j=0,  a=0,  v=v_start, p=0
     * Phase 1 (+jerk):        j=+J, a=+J*t, v=v_start + J*t^2/2
     * Phase 2 (const accel):  j=0,  a=Am, v=v1 + Am*t
     * Phase 3 (-jerk):        j=-J, a=Am-J*t, v=v2 + Am*t - J*t^2/2
     * Phase 4 (const vel):    j=0,  a=0,  v=v_max, p=p3 + v_max*t
     * Phase 5 (-jerk):        j=-J, a=-J*t, v=v_max - J*t^2/2
     * Phase 6 (const decel):  j=0,  a=-Am, v=v5 - Am*t
     * Phase 7 (+jerk):        j=+J, a=-Am+J*t, v=v6 - Am*t + J*t^2/2
     */
    double t1 = jp->t_j1, t2 = jp->t_a, t3 = jp->t_j2;
    double t4 = jp->t_v,  t5 = jp->t_j3, t6 = jp->t_d;

    /* Velocities and positions at phase boundaries */
    double v1 = jp->v_start + 0.5 * J * t1 * t1;
    double p1 = jp->v_start * t1 + J * t1 * t1 * t1 / 6.0;

    double v2 = v1 + Am * t2;
    double p2 = p1 + v1 * t2 + 0.5 * Am * t2 * t2;

    double v3 = v2 + Am * t3 - 0.5 * J * t3 * t3;
    double p3 = p2 + v2 * t3 + 0.5 * Am * t3 * t3 - J * t3 * t3 * t3 / 6.0;

    double v4 = v3;
    double p4 = p3 + v3 * t4;

    double v5 = v4 - 0.5 * J * t5 * t5;
    double p5 = p4 + v4 * t5 - J * t5 * t5 * t5 / 6.0;

    double v6 = v5 - Am * t6;
    double p6 = p5 + v5 * t6 - 0.5 * Am * t6 * t6;

    switch (phase) {
    case 0: /* Idle before motion */
        j_val = 0.0; a_val = 0.0; v_val = jp->v_start; p_val = 0.0;
        break;
    case 1: /* +Jerk */
        j_val = J;
        a_val = J * dt;
        v_val = jp->v_start + 0.5 * J * dt * dt;
        p_val = jp->v_start * dt + J * dt * dt * dt / 6.0;
        break;
    case 2: /* Constant acceleration */
        j_val = 0.0;
        a_val = Am;
        v_val = v1 + Am * dt;
        p_val = p1 + v1 * dt + 0.5 * Am * dt * dt;
        break;
    case 3: /* -Jerk */
        j_val = -J;
        a_val = Am - J * dt;
        v_val = v2 + Am * dt - 0.5 * J * dt * dt;
        p_val = p2 + v2 * dt + 0.5 * Am * dt * dt - J * dt * dt * dt / 6.0;
        break;
    case 4: /* Constant velocity (cruise) */
        j_val = 0.0;
        a_val = 0.0;
        v_val = v3;
        p_val = p3 + v3 * dt;
        break;
    case 5: /* -Jerk (deceleration build-up) */
        j_val = -J;
        a_val = -J * dt;
        v_val = v4 - 0.5 * J * dt * dt;
        p_val = p4 + v4 * dt - J * dt * dt * dt / 6.0;
        break;
    case 6: /* Constant deceleration */
        j_val = 0.0;
        a_val = -Am;
        v_val = v5 - Am * dt;
        p_val = p5 + v5 * dt - 0.5 * Am * dt * dt;
        break;
    case 7: /* +Jerk (deceleration ramp-down to zero) */
        j_val = J;
        a_val = -Am + J * dt;
        v_val = v6 - Am * dt + 0.5 * J * dt * dt;
        p_val = p6 + v6 * dt - 0.5 * Am * dt * dt + J * dt * dt * dt / 6.0;
        break;
    default:
        p_val = jp->displacement; v_val = 0.0; a_val = 0.0; j_val = 0.0;
        break;
    }

    if (p) *p = p_val;
    if (v) *v = v_val;
    if (a) *a = a_val;
    if (j_out) *j_out = j_val;
    return 0;
}
