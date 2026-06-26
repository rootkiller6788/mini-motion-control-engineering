#include "servo_foc.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L3: Clarke Transform (abc -> alpha-beta)
 *
 * Amplitude-invariant form (motor industry standard):
 *   i_alpha = i_a
 *   i_beta  = (i_a + 2*i_b) / sqrt(3)
 *            = (i_b - i_c) / sqrt(3)    [when i_a+i_b+i_c=0]
 *   i_zero  = (i_a + i_b + i_c) / 3
 *
 * Power-invariant form (multiply alpha/beta by sqrt(2/3)):
 *   i_alpha = sqrt(2/3) * (i_a - i_b/2 - i_c/2)
 *   i_beta  = sqrt(2/3) * (sqrt(3)/2 * i_b - sqrt(3)/2 * i_c)
 *
 * Amplitude-invariant preserves the amplitude of sinusoidal quantities
 * (e.g., |V_alpha_beta| = |V_abc_peak|).
 * Power-invariant preserves power: P = v_a*i_a+v_b*i_b+v_c*i_c = v_alpha*i_alpha+v_beta*i_beta.
 *
 * We use amplitude-invariant (dominant in motor drive industry).
 *
 * Reference: Krause et al., Analysis of Electric Machinery, Ch.4
 *            Vas, Sensorless Vector and Direct Torque Control, Oxford (1998)
 *============================================================================*/

alpha_beta_t clarke_transform(const phase_abc_t *abc)
{
    alpha_beta_t result = {0.0, 0.0, 0.0};
    if (abc == NULL) return result;

    result.alpha = abc->a;
    result.beta  = (abc->a + 2.0 * abc->b) / sqrt(3.0);
    result.zero  = (abc->a + abc->b + abc->c) / 3.0;

    return result;
}

phase_abc_t inverse_clarke_transform(const alpha_beta_t *ab)
{
    phase_abc_t result = {0.0, 0.0, 0.0};
    if (ab == NULL) return result;

    result.a = ab->alpha;
    result.b = -0.5 * ab->alpha + (sqrt(3.0) / 2.0) * ab->beta;
    result.c = -0.5 * ab->alpha - (sqrt(3.0) / 2.0) * ab->beta;

    return result;
}

/*============================================================================
 * L3: Park Transform (alpha-beta -> dq rotating frame)
 *
 * The Park transform rotates the stationary alpha-beta frame to the
 * rotor-flux-oriented dq frame:
 *
 *   [id]   [ cos(theta_e)  sin(theta_e)] [i_alpha]
 *   [iq] = [-sin(theta_e)  cos(theta_e)] [i_beta ]
 *
 * Inverse Park:
 *   [v_alpha]   [cos(theta_e) -sin(theta_e)] [vd]
 *   [v_beta ] = [sin(theta_e)  cos(theta_e)] [vq]
 *
 * In steady state (constant speed, constant torque):
 *   - id and iq are DC quantities (simplifies control design!)
 *   - id controls flux, iq controls torque
 *
 * Reference: Park, R.H. - "Two-reaction theory of synchronous machines"
 *   AIEE Trans., Vol.48, 1929
 *   Leonhard, Control of Electrical Drives, 3rd Ed., Springer (2001)
 *============================================================================*/

dq_t park_transform(const alpha_beta_t *ab, double theta_elec_rad)
{
    dq_t result = {0.0, 0.0};
    if (ab == NULL) return result;

    double cos_t = cos(theta_elec_rad);
    double sin_t = sin(theta_elec_rad);

    result.d =  cos_t * ab->alpha + sin_t * ab->beta;
    result.q = -sin_t * ab->alpha + cos_t * ab->beta;

    return result;
}

alpha_beta_t inverse_park_transform(const dq_t *dq, double theta_elec_rad)
{
    alpha_beta_t result = {0.0, 0.0, 0.0};
    if (dq == NULL) return result;

    double cos_t = cos(theta_elec_rad);
    double sin_t = sin(theta_elec_rad);

    result.alpha = cos_t * dq->d - sin_t * dq->q;
    result.beta  = sin_t * dq->d + cos_t * dq->q;
    result.zero  = 0.0;

    return result;
}

/*============================================================================
 * L3: Combined Transforms (abc <-> dq)
 *============================================================================*/

dq_t abc_to_dq(const phase_abc_t *abc, double theta_elec_rad)
{
    alpha_beta_t ab = clarke_transform(abc);
    return park_transform(&ab, theta_elec_rad);
}

phase_abc_t dq_to_abc(const dq_t *dq, double theta_elec_rad)
{
    alpha_beta_t ab = inverse_park_transform(dq, theta_elec_rad);
    return inverse_clarke_transform(&ab);
}

/*============================================================================
 * L1: Electrical Angle Utilities
 *============================================================================*/

double elec_angle_normalize(double theta_rad)
{
    theta_rad = fmod(theta_rad, 2.0 * M_PI);
    if (theta_rad < 0.0) theta_rad += 2.0 * M_PI;
    return theta_rad;
}

double elec_angle_from_encoder(int32_t enc_counts, uint32_t ppr, uint8_t pole_pairs)
{
    if (ppr == 0 || pole_pairs == 0) return 0.0;
    double mech_angle = 2.0 * M_PI * (double)(enc_counts % (int32_t)ppr) / (double)ppr;
    return elec_angle_normalize(mech_angle * (double)pole_pairs);
}
/*============================================================================
 * L3/L5: Space Vector PWM (SVPWM)
 *
 * SVPWM synthesizes a rotating voltage vector V_ref by time-averaging
 * two adjacent active vectors and zero vectors.
 *
 * The alpha-beta plane is divided into 6 sectors of 60 degrees each.
 * Sector determination uses line tests on three reference voltages.
 *
 * Switching time calculation (for sector N):
 *   T1 = sqrt(3) * |V_ref| * sin(pi/3 - theta_rel) * Ts / Vdc
 *   T2 = sqrt(3) * |V_ref| * sin(theta_rel) * Ts / Vdc
 *   T0 = Ts - T1 - T2
 *
 * where theta_rel = angle within current sector
 *
 * 7-segment symmetric switching pattern:
 *   V0(T0/4) -> Vk(T1/2) -> Vk+1(T2/2) -> V7(T0/2)
 *     -> Vk+1(T2/2) -> Vk(T1/2) -> V0(T0/4)
 *
 * Reference:
 *   van der Broeck, Skudelny, Stanke - "Analysis and realization of a
 *     pulsewidth modulator based on voltage space vectors"
 *     IEEE Trans. Industry Applications, Vol.24, No.1, Jan/Feb 1988
 *============================================================================*/

uint8_t svpwm_sector(double alpha, double beta)
{
    double v1 = beta;
    double v2 = 0.8660254037844386 * alpha - 0.5 * beta;
    double v3 = -0.8660254037844386 * alpha - 0.5 * beta;
    uint8_t s = 0;
    if (v1 > 0.0) s |= 1;
    if (v2 > 0.0) s |= 2;
    if (v3 > 0.0) s |= 4;
    static const uint8_t sector_map[8] = {0, 2, 6, 1, 4, 3, 5, 0};
    return sector_map[s];
}

void svpwm_compute(double valpha, double vbeta, double vdc, double ts,
                   uint8_t *sector, double *t1, double *t2, double *t0)
{
    if (sector == NULL || t1 == NULL || t2 == NULL || t0 == NULL) return;
    if (vdc <= 0.0 || ts <= 0.0) {
        *sector = 0; *t1 = 0.0; *t2 = 0.0; *t0 = ts;
        return;
    }
    uint8_t sec = svpwm_sector(valpha, vbeta);
    *sector = sec;
    double vmag = sqrt(valpha * valpha + vbeta * vbeta);
    double theta = atan2(vbeta, valpha);
    if (theta < 0.0) theta += 2.0 * M_PI;
    double theta_rel = fmod(theta, M_PI / 3.0);
    double m = sqrt(3.0) * vmag / vdc;
    if (m > 1.15) m = 1.15;
    double t1_raw = m * ts * sin(M_PI / 3.0 - theta_rel);
    double t2_raw = m * ts * sin(theta_rel);
    if (t1_raw + t2_raw > ts) {
        double scale = ts / (t1_raw + t2_raw);
        t1_raw *= scale;
        t2_raw *= scale;
    }
    *t1 = t1_raw;
    *t2 = t2_raw;
    *t0 = ts - t1_raw - t2_raw;
    if (*t0 < 0.0) *t0 = 0.0;
}
void svpwm_duty_cycles(uint8_t sector, double t1, double t2, double t0,
                       double ts, double *da, double *db, double *dc)
{
    if (da == NULL || db == NULL || dc == NULL) return;
    double t0_half = t0 / 2.0;
    double ta, tb, tc;
    switch (sector) {
    case 1: ta = t1 + t2 + t0_half; tb = t2 + t0_half; tc = t0_half; break;
    case 2: ta = t1 + t0_half; tb = t1 + t2 + t0_half; tc = t0_half; break;
    case 3: ta = t0_half; tb = t1 + t2 + t0_half; tc = t2 + t0_half; break;
    case 4: ta = t0_half; tb = t1 + t0_half; tc = t1 + t2 + t0_half; break;
    case 5: ta = t2 + t0_half; tb = t0_half; tc = t1 + t2 + t0_half; break;
    case 6: ta = t1 + t2 + t0_half; tb = t0_half; tc = t1 + t0_half; break;
    default: ta = t0_half; tb = t0_half; tc = t0_half; break;
    }
    if (ts > 0.0) { *da = ta / ts; *db = tb / ts; *dc = tc / ts; }
    else { *da = *db = *dc = 0.5; }
    { if (*da > 1.0) *da = 1.0; } { if (*da < 0.0) *da = 0.0; }
    { if (*db > 1.0) *db = 1.0; } { if (*db < 0.0) *db = 0.0; }
    { if (*dc > 1.0) *dc = 1.0; } { if (*dc < 0.0) *dc = 0.0; }
}

void svpwm_full(double valpha, double vbeta, double vdc, double ts,
                svpwm_state_t *state)
{
    if (state == NULL) return;
    state->vdc = vdc; state->ts = ts;
    uint8_t s; double t1, t2, t0;
    svpwm_compute(valpha, vbeta, vdc, ts, &s, &t1, &t2, &t0);
    state->sector = s; state->t1 = t1; state->t2 = t2; state->t0 = t0;
    svpwm_duty_cycles(s, t1, t2, t0, ts,
                      &state->duty_a, &state->duty_b, &state->duty_c);
}

bool svpwm_overmodulation(svpwm_state_t *state)
{
    if (state == NULL || state->ts <= 0.0) return false;
    return (state->t1 + state->t2) > state->ts * 0.999;
}

void svpwm_overmodulation_clamp(svpwm_state_t *state)
{
    if (state == NULL || state->ts <= 0.0) return;
    if (state->t1 + state->t2 > state->ts) {
        double scale = state->ts / (state->t1 + state->t2);
        state->t1 *= scale; state->t2 *= scale; state->t0 = 0.0;
        svpwm_duty_cycles(state->sector, state->t1, state->t2, state->t0,
                          state->ts,
                          &state->duty_a, &state->duty_b, &state->duty_c);
    }
}

void blcd_commutation_init(blcd_control_t *bldc)
{
    if (bldc == NULL) return;
    memset(bldc, 0, sizeof(blcd_control_t));
    blcd_commutation_table_build(bldc, true);
}

void blcd_commutation_table_build(blcd_control_t *bldc, bool cw)
{
    if (bldc == NULL) return;
    bldc->table[0].state = 0; bldc->table[0].high_phase = 0; bldc->table[0].low_phase = 1;
    bldc->table[1].state = 1; bldc->table[1].high_phase = 0; bldc->table[1].low_phase = 2;
    bldc->table[2].state = 2; bldc->table[2].high_phase = 1; bldc->table[2].low_phase = 2;
    bldc->table[3].state = 3; bldc->table[3].high_phase = 1; bldc->table[3].low_phase = 0;
    bldc->table[4].state = 4; bldc->table[4].high_phase = 2; bldc->table[4].low_phase = 0;
    bldc->table[5].state = 5; bldc->table[5].high_phase = 2; bldc->table[5].low_phase = 1;
    if (!cw) {
        /* Swap high/low for CCW */
        for (int i = 0; i < 6; i++) {
            uint8_t tmp = bldc->table[i].high_phase;
            bldc->table[i].high_phase = bldc->table[i].low_phase;
            bldc->table[i].low_phase = tmp;
        }
    }
}

uint8_t blcd_hall_to_commutation_state(uint8_t hall)
{
    static const uint8_t map[8] = {0, 5, 3, 4, 1, 0, 2, 0};
    if (hall > 7) return 0;
    return map[hall];
}

void blcd_commutation_step(blcd_control_t *bldc, uint8_t hall_state,
                           double duty, double vdc)
{
    (void)vdc; /* Reserved for voltage compensation */
    if (bldc == NULL) return;
    uint8_t si = blcd_hall_to_commutation_state(hall_state);
    if (si >= 6) return;
    bldc->current_state = si;
    blcd_commutation_t *c = &bldc->table[si];
    bldc->duty_a = bldc->duty_b = bldc->duty_c = 0.0;
    switch (c->high_phase) {
    case 0: bldc->duty_a = duty; break;
    case 1: bldc->duty_b = duty; break;
    case 2: bldc->duty_c = duty; break;
    }
    switch (c->low_phase) {
    case 0: bldc->duty_a = 1.0 - duty; break;
    case 1: bldc->duty_b = 1.0 - duty; break;
    case 2: bldc->duty_c = 1.0 - duty; break;
    }
    if (bldc->duty_a < 0.0) bldc->duty_a = 0.0;
    if (bldc->duty_a > 1.0) bldc->duty_a = 1.0;
    if (bldc->duty_b < 0.0) bldc->duty_b = 0.0;
    if (bldc->duty_b > 1.0) bldc->duty_b = 1.0;
    if (bldc->duty_c < 0.0) bldc->duty_c = 0.0;
    if (bldc->duty_c > 1.0) bldc->duty_c = 1.0;
    bldc->electrical_angle = (double)si * M_PI / 3.0;
}

double dead_time_compensation_voltage(double dt_ns, double ts_ns,
                                      double vdc, double iphase_a)
{
    if (ts_ns <= 0.0) return 0.0;
    double verr = (dt_ns / ts_ns) * vdc;
    if (iphase_a > 0.01)       return  verr;
    else if (iphase_a < -0.01) return -verr;
    else                       return 0.0;
}
