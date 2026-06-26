/**
 * @file    thermal_model.c
 * @brief   Motor Thermal Modeling -- L4/L5 Implementation
 *
 * Implements thermal equivalent circuit models, steady-state and
 * transient temperature estimation, and insulation life prediction.
 *
 * Knowledge Points:
 *   1. Joule heating: P = I^2 * R
 *   2. Resistance temperature compensation
 *   3. Iron loss estimation from speed
 *   4. Total loss summation
 *   5. Steady-state temperature rise (Ohm's law thermal analog)
 *   6. Ambient temp derating per IEC 60034-1
 *   7. Altitude derating for reduced convection
 *   8. Max continuous current from insulation class
 *   9. First-order thermal transient (warm-up curve)
 *   10. Time to target temperature (overload prediction)
 *   11. RMS thermal loading from duty cycle
 *   12. 2-node discrete-time thermal simulation
 *   13. Thermal utilization ratio and margin
 *   14. Insulation life factor (Montsinger rule)
 *
 * References:
 *   Staton et al. (2005) Thermal Modelling of Electric Machines
 *   Mellor et al. (1991) Lumped Parameter Thermal Model
 *   IEC 60034-1 Thermal Tests
 *   IEEE Std 1-2000 Insulation Temperature Ratings
 */

#include "thermal_model.h"
#include "motor_types.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>


double thermal_copper_loss(double rms_current_A, double resistance_ohm)
{
    assert(rms_current_A >= 0.0);
    assert(resistance_ohm >= 0.0);
    return rms_current_A * rms_current_A * resistance_ohm;
}

double thermal_resistance_at_temperature(double R25, double temp_C)
{
    return R25 * (1.0 + COPPER_RESISTIVITY_TEMPCO * (temp_C - 25.0));
}

double thermal_iron_loss(double speed_rpm, double iron_loss_rated, double rated_speed)
{
    assert(speed_rpm >= 0.0);
    if (rated_speed <= 0.0 || iron_loss_rated <= 0.0) return 0.0;
    return iron_loss_rated * pow(speed_rpm / rated_speed, 1.6);
}

double thermal_total_loss(double copper_W, double iron_W, double windage_W)
{
    return copper_W + iron_W + windage_W;
}

double thermal_steady_state_rise(double total_loss_W, double r_th_total)
{
    assert(total_loss_W >= 0.0);
    assert(r_th_total >= 0.0);
    return total_loss_W * r_th_total;
}

double thermal_derate_for_ambient(double rated_torque_Nm, double amb_C, double max_wind_C)
{
    assert(max_wind_C > AMBIENT_REFERENCE_TEMP);
    double dT_rated = max_wind_C - AMBIENT_REFERENCE_TEMP;
    double dT_actual = max_wind_C - amb_C;
    if (dT_actual <= 0.0) return 0.0;
    return rated_torque_Nm * sqrt(dT_actual / dT_rated);
}

double thermal_derate_for_altitude(double rated_torque_Nm, double altitude_m)
{
    if (altitude_m <= 1000.0) return rated_torque_Nm;
    double derate = 1.0 - ALTITUDE_DERATE_PER_100M * ((altitude_m - 1000.0) / 100.0);
    if (derate < 0.0) derate = 0.0;
    return rated_torque_Nm * derate;
}

double thermal_max_continuous_current(double I_rated, double amb_C,
                                       insulation_class_t iclass)
{
    double max_temp;
    switch (iclass) {
        case INSULATION_CLASS_A: max_temp = INSULATION_MAX_TEMP_CLASS_A; break;
        case INSULATION_CLASS_B: max_temp = INSULATION_MAX_TEMP_CLASS_B; break;
        case INSULATION_CLASS_F: max_temp = INSULATION_MAX_TEMP_CLASS_F; break;
        case INSULATION_CLASS_H: max_temp = INSULATION_MAX_TEMP_CLASS_H; break;
        default: max_temp = INSULATION_MAX_TEMP_CLASS_F; break;
    }
    double dT_r = max_temp - AMBIENT_REFERENCE_TEMP;
    double dT_a = max_temp - amb_C;
    if (dT_a <= 0.0) return 0.0;
    return I_rated * sqrt(dT_a / dT_r);
}

double thermal_transient_temp(double t_sec, double T_init, double T_amb,
                               double dT_ss, double tau_s)
{
    assert(tau_s > 0.0);
    double exp_t = exp(-t_sec / tau_s);
    return T_amb + dT_ss * (1.0 - exp_t) + (T_init - T_amb) * exp_t;
}

double thermal_time_to_temperature(double T_target, double T_init, double T_amb,
                                    double dT_ss, double tau_s)
{
    assert(tau_s > 0.0);
    double T_max = T_amb + dT_ss;
    if (T_target <= T_init) return 0.0;
    if (T_target >= T_max) return -1.0;
    double num = T_target - T_amb - dT_ss;
    double den = T_init - T_amb - dT_ss;
    if (den == 0.0 || num/den <= 0.0) return -1.0;
    return -tau_s * log(num/den);
}

double thermal_temp_from_duty_cycle(const duty_cycle_profile_t *duty,
                                     double I_rms, double R, double Rth,
                                     double tau, double T_amb)
{
    assert(duty != NULL);
    double P_rms = I_rms * I_rms * R;

    /* Steady-state component: T_amb + P_rms * Rth */
    double T_ss = T_amb + P_rms * Rth;

    /* If the cycle time is much shorter than the thermal time constant,
       the temperature ripple is negligible and the steady-state value from
       RMS losses is accurate. When cycle time is comparable to tau, we
       compute the transient ripple envelope.

       T_peak = T_ss + (P_peak - P_rms) * Rth * (1 - exp(-t_on/tau))
                / (1 - exp(-t_cycle/tau))

       This is the peak temperature during intermittent load per
       IEC 60034-1 Annex B. The peak temperature must stay below the
       insulation class limit. */
    double T_cycle = duty->total_cycle_time_sec;
    if (T_cycle <= 0.0 || tau <= 0.0) return T_ss;
    if (T_cycle >= 5.0 * tau) return T_ss;

    /* Find peak segment loss */
    double P_peak = P_rms;
    for (uint8_t i = 0; i < duty->num_segments; i++) {
        double dt = duty->segment_time_sec[i];
        if (dt <= 0.0) continue;
        /* Approximate instantaneous loss from RMS current scaled by
           segment torque/force ratio relative to RMS */
        double seg_torque = fabs(duty->segment_torque_Nm[i]);
        double seg_force = fabs(duty->segment_force_N[i]);
        double seg_factor = 1.0;
        if (seg_torque > 0) {
            /* Loss scales with I², I scales with torque */
            seg_factor = (seg_torque * seg_torque) / (P_rms > 0 ? P_rms : 1.0);
        } else if (seg_force > 0) {
            seg_factor = (seg_force * seg_force) / (P_rms > 0 ? P_rms : 1.0);
        }
        double P_seg = P_rms * seg_factor;
        if (P_seg > P_peak) P_peak = P_seg;
    }

    /* Find longest segment time for peak hold duration approximation */
    double t_on = 0.0;
    for (uint8_t i = 0; i < duty->num_segments; i++) {
        if (duty->segment_time_sec[i] > t_on)
            t_on = duty->segment_time_sec[i];
    }
    if (t_on <= 0.0) t_on = T_cycle;

    /* The IEC 60034-1 intermittent duty temperature ripple */
    double exp_ton = exp(-t_on / tau);
    double exp_tcycle = exp(-T_cycle / tau);
    double denom = 1.0 - exp_tcycle;
    double peak_rise = (P_peak - P_rms) * Rth;
    if (denom > 1e-9) {
        peak_rise *= (1.0 - exp_ton) / denom;
    }
    double T_peak = T_ss + peak_rise;

    return T_peak;
}

void thermal_2node_init(thermal_2node_model_t *model,
                         double R_wh, double R_ha, double Cw, double Ch, double Ta)
{
    assert(model != NULL);
    memset(model, 0, sizeof(*model));
    model->r_th_winding_to_housing = R_wh;
    model->r_th_housing_to_ambient = R_ha;
    model->r_th_total = R_wh + R_ha;
    model->c_th_winding = Cw;
    model->c_th_housing = Ch;
    model->ambient_temp_c = Ta;
    model->thermal_time_constant_sec = Cw * R_wh + Ch * R_ha;
}

void thermal_2node_step(thermal_2node_model_t *model, thermal_state_t *state,
                         double P_loss, double dt)
{
    assert(model != NULL); assert(state != NULL); assert(dt > 0.0);
    double Tw = state->winding_temp_c;
    double Th = state->housing_temp_c;
    double Ta = model->ambient_temp_c;
    double Rwh = model->r_th_winding_to_housing;
    double Rha = model->r_th_housing_to_ambient;
    double Cw = model->c_th_winding;
    double Ch = model->c_th_housing;
    double Q_wh = (Tw - Th) / Rwh;
    double Q_ha = (Th - Ta) / Rha;
    double dTw = 0.0, dTh = 0.0;
    if (Cw > 0.0) dTw = (P_loss - Q_wh) / Cw;
    if (Ch > 0.0) dTh = (Q_wh - Q_ha) / Ch;
    state->winding_temp_c = Tw + dTw * dt;
    state->housing_temp_c = Th + dTh * dt;
    state->temp_rise_winding_K = state->winding_temp_c - Ta;
    state->temp_rise_housing_K = state->housing_temp_c - Ta;
    state->time_sec += dt;
    double dT_ss = P_loss * model->r_th_total;
    double tol = 0.01 * dT_ss;
    if (tol < 0.5) tol = 0.5;
    state->is_steady_state = (fabs(state->temp_rise_winding_K - dT_ss) < tol);
}

double thermal_utilization_ratio(double actual_rise_K, double max_rise_K)
{
    assert(max_rise_K > 0.0);
    return actual_rise_K / max_rise_K;
}

double thermal_life_factor(double T_actual, double T_rated, insulation_class_t iclass)
{
    (void)iclass;
    return pow(2.0, (T_rated - T_actual) / 10.0);
}
