#include "servo_core.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/*============================================================================
 * L1: Servo Drive Initialization
 *============================================================================*/

void servo_drive_init(servo_drive_config_t *drive, servo_motor_type_t type,
                      servo_feedback_type_t fb)
{
    if (drive == NULL) return;
    memset(drive, 0, sizeof(servo_drive_config_t));

    drive->drive_id = 1;
    snprintf(drive->drive_name, sizeof(drive->drive_name), "ServoDrive-Default");
    snprintf(drive->firmware_version, sizeof(drive->firmware_version), "1.0.0");
    drive->motor_type = type;
    drive->feedback_type = fb;
    drive->state = SERVO_STATE_NOT_READY;
    drive->operating_mode = SERVO_MODE_NO_MODE;

    drive->pos_to_user_ratio = 1.0;
    drive->vel_to_user_ratio = 1.0;
    drive->sw_limit_pos = 2147483647;
    drive->sw_limit_neg = -2147483647;

    drive->quick_stop_decel = 5000.0;
    drive->emergency_stop_decel = 10000.0;
    drive->enable = false;
    drive->fault_reset = false;
    drive->quick_stop_active = false;

    drive->active_fault_code = 0;
    drive->warning_code = 0;
    drive->fault_history_idx = 0;
    memset(drive->fault_history, 0, sizeof(drive->fault_history));

    drive->dc_bus_voltage_v = 325.0;
    drive->dc_bus_under_v = 200.0;
    drive->dc_bus_over_v = 420.0;
    drive->pwm_freq_hz = 16000.0;
    drive->dead_time_ns = 500.0;
    drive->current_sense_gain = 0.05;
    drive->current_sense_offset = 0.0;

    servo_motor_params_default(&drive->motor, type);
    mechanical_load_init(&drive->load);

    if (fb == SERVO_FB_INCREMENTAL || fb == SERVO_FB_SINCOS) {
        incremental_encoder_init(&drive->inc_encoder, 131072);
    }
    if (fb == SERVO_FB_RESOLVER) {
        resolver_init(&drive->resolver, drive->motor.pole_pairs);
    }
}
void servo_motor_params_default(servo_motor_params_t *m, servo_motor_type_t type)
{
    if (m == NULL) return;
    memset(m, 0, sizeof(servo_motor_params_t));

    switch (type) {
    case SERVO_MOTOR_PMSM_SPM:
        m->rated_torque_nm = 2.39;
        m->peak_torque_nm = 7.16;
        m->rated_speed_rpm = 3000.0;
        m->max_speed_rpm = 5000.0;
        m->rated_current_a = 3.0;
        m->peak_current_a = 9.0;
        m->rated_power_kw = 0.75;
        m->torque_constant_kt_nm_a = 0.797;
        m->back_emf_ke_vpk_per_krpm = 55.6;
        m->phase_resistance_ohm = 2.5;
        m->phase_inductance_mh = 5.0;
        m->pole_pairs = 4;
        m->rotor_inertia_kgcm2 = 1.82;
        m->thermal_resistance_cw = 0.92;
        m->thermal_time_constant_s = 1200.0;
        m->max_winding_temp_c = 155.0;
        m->cogging_torque_nm = 0.02;
        m->friction_torque_nm = 0.05;
        m->viscous_damping_nm_per_krpm = 0.01;
        m->ld_mh = 5.0;
        m->lq_mh = 5.0;
        m->flux_linkage_wb = 0.0597;
        break;

    case SERVO_MOTOR_PMSM_IPM:
        m->rated_torque_nm = 4.77;
        m->peak_torque_nm = 14.3;
        m->rated_speed_rpm = 2000.0;
        m->max_speed_rpm = 4000.0;
        m->rated_current_a = 5.5;
        m->peak_current_a = 16.5;
        m->rated_power_kw = 1.0;
        m->torque_constant_kt_nm_a = 0.867;
        m->back_emf_ke_vpk_per_krpm = 60.5;
        m->phase_resistance_ohm = 1.2;
        m->phase_inductance_mh = 6.0;
        m->pole_pairs = 4;
        m->rotor_inertia_kgcm2 = 1.82;
        m->thermal_resistance_cw = 0.85;
        m->thermal_time_constant_s = 1500.0;
        m->max_winding_temp_c = 155.0;
        m->cogging_torque_nm = 0.03;
        m->friction_torque_nm = 0.05;
        m->viscous_damping_nm_per_krpm = 0.01;
        m->ld_mh = 4.0;
        m->lq_mh = 8.0;
        m->flux_linkage_wb = 0.0650;
        break;

    case SERVO_MOTOR_BLDC:
        m->rated_torque_nm = 0.35;
        m->peak_torque_nm = 1.05;
        m->rated_speed_rpm = 4000.0;
        m->max_speed_rpm = 6000.0;
        m->rated_current_a = 2.0;
        m->peak_current_a = 6.0;
        m->rated_power_kw = 0.15;
        m->torque_constant_kt_nm_a = 0.175;
        m->back_emf_ke_vpk_per_krpm = 12.2;
        m->phase_resistance_ohm = 3.0;
        m->phase_inductance_mh = 1.5;
        m->pole_pairs = 4;
        m->rotor_inertia_kgcm2 = 0.20;
        m->thermal_resistance_cw = 1.5;
        m->thermal_time_constant_s = 600.0;
        m->max_winding_temp_c = 130.0;
        m->cogging_torque_nm = 0.01;
        m->friction_torque_nm = 0.02;
        m->viscous_damping_nm_per_krpm = 0.005;
        m->ld_mh = 1.5;
        m->lq_mh = 1.5;
        m->flux_linkage_wb = 0.0131;
        break;

    case SERVO_MOTOR_DC_BRUSHED:
        m->rated_torque_nm = 1.0;
        m->peak_torque_nm = 3.0;
        m->rated_speed_rpm = 2500.0;
        m->max_speed_rpm = 3500.0;
        m->rated_current_a = 5.0;
        m->peak_current_a = 15.0;
        m->rated_power_kw = 0.26;
        m->torque_constant_kt_nm_a = 0.2;
        m->back_emf_ke_vpk_per_krpm = 14.0;
        m->phase_resistance_ohm = 1.0;
        m->phase_inductance_mh = 2.0;
        m->pole_pairs = 1;
        m->rotor_inertia_kgcm2 = 0.50;
        m->thermal_resistance_cw = 1.2;
        m->thermal_time_constant_s = 800.0;
        m->max_winding_temp_c = 130.0;
        m->cogging_torque_nm = 0.0;
        m->friction_torque_nm = 0.03;
        m->viscous_damping_nm_per_krpm = 0.01;
        break;

    default:
        break;
    }
}

void mechanical_load_init(mechanical_load_t *load)
{
    if (load == NULL) return;
    memset(load, 0, sizeof(mechanical_load_t));
    load->inertia_ratio = 1.0;
    load->gear_ratio = 1.0;
    load->efficiency = 1.0;
    load->stiffness_nm_per_rad = 1e6;
}
/*============================================================================
 * L2/L4: CiA 402 Drive State Machine (IEC 61800-7-2)
 *
 * Transition rules from CiA 402 specification:
 *
 * State 0 (Not Ready): automatically transitions to 1 after init
 * State 1 (Switch On Disabled): CW bits 1,2 low
 * State 2 (Ready to Switch On): CW bits 1 high, 2 low
 * State 3 (Switched On): CW bits 1,2 high, 3 low
 * State 4 (Operation Enabled): CW bits 1,2,3 high
 * State 5 (Quick Stop Active): CW bit 2 low while in Operation Enabled
 * State 6 (Fault Reaction Active): fault detected, automatic transition to 7
 * State 7 (Fault): after fault reaction complete; exit via Fault Reset
 *============================================================================*/

bool servo_state_transition(servo_drive_config_t *d, uint16_t cw)
{
    if (d == NULL) return false;

    d->control_word = cw;

    /* Fault reset: any state -> Switch On Disabled (if no fault condition) */
    if ((cw & SERVO_CW_FAULT_RESET) && (d->state == SERVO_STATE_FAULT)) {
        if (d->active_fault_code == 0) {
            d->state = SERVO_STATE_SWITCH_ON_DISABLED;
            d->fault_reset = false;
            return true;
        }
        return false;
    }

    /* In fault: only fault reset allowed */
    if (d->state == SERVO_STATE_FAULT ||
        d->state == SERVO_STATE_FAULT_REACTION) {
        return false;
    }

    bool sw_on = (cw & SERVO_CW_SWITCH_ON) != 0;
    bool en_voltage = (cw & SERVO_CW_ENABLE_VOLTAGE) != 0;
    bool qs = (cw & SERVO_CW_QUICK_STOP) != 0;
    bool en_op = (cw & SERVO_CW_ENABLE_OPERATION) != 0;

    switch (d->state) {
    case SERVO_STATE_NOT_READY:
        d->state = SERVO_STATE_SWITCH_ON_DISABLED;
        return true;

    case SERVO_STATE_SWITCH_ON_DISABLED:
        if (sw_on && !en_voltage) {
            d->state = SERVO_STATE_READY_TO_SWITCH_ON;
            return true;
        }
        break;

    case SERVO_STATE_READY_TO_SWITCH_ON:
        if (!sw_on) {
            d->state = SERVO_STATE_SWITCH_ON_DISABLED;
            return true;
        }
        if (sw_on && en_voltage && qs) {
            d->state = SERVO_STATE_SWITCHED_ON;
            return true;
        }
        break;

    case SERVO_STATE_SWITCHED_ON:
        if (!sw_on) {
            d->state = SERVO_STATE_SWITCH_ON_DISABLED;
            return true;
        }
        if (sw_on && !en_voltage) {
            d->state = SERVO_STATE_READY_TO_SWITCH_ON;
            return true;
        }
        if (sw_on && en_voltage && qs && en_op) {
            d->state = SERVO_STATE_OPERATION_ENABLED;
            d->enable = true;
            return true;
        }
        break;

    case SERVO_STATE_OPERATION_ENABLED:
        if (!sw_on) {
            d->state = SERVO_STATE_SWITCH_ON_DISABLED;
            d->enable = false;
            return true;
        }
        if (sw_on && !en_voltage) {
            d->state = SERVO_STATE_READY_TO_SWITCH_ON;
            d->enable = false;
            return true;
        }
        if (!qs && en_op) {
            d->state = SERVO_STATE_QUICK_STOP_ACTIVE;
            return true;
        }
        if (!en_op) {
            d->state = SERVO_STATE_SWITCHED_ON;
            d->enable = false;
            return true;
        }
        break;

    case SERVO_STATE_QUICK_STOP_ACTIVE:
        if (!sw_on) {
            d->state = SERVO_STATE_SWITCH_ON_DISABLED;
            d->enable = false;
            return true;
        }
        if (sw_on && qs && en_op) {
            d->state = SERVO_STATE_OPERATION_ENABLED;
            d->enable = true;
            return true;
        }
        break;

    default:
        break;
    }

    return false;
}

uint16_t servo_status_word(const servo_drive_config_t *d)
{
    if (d == NULL) return 0;
    uint16_t sw = 0;

    switch (d->state) {
    case SERVO_STATE_READY_TO_SWITCH_ON: sw |= SERVO_SW_READY_TO_SW_ON; break;
    case SERVO_STATE_SWITCHED_ON:        sw |= SERVO_SW_SWITCHED_ON; break;
    case SERVO_STATE_OPERATION_ENABLED:  sw |= SERVO_SW_OP_ENABLED; break;
    case SERVO_STATE_FAULT:              sw |= SERVO_SW_FAULT; break;
    case SERVO_STATE_FAULT_REACTION:     sw |= SERVO_SW_FAULT; break;
    case SERVO_STATE_QUICK_STOP_ACTIVE:  sw |= SERVO_SW_QUICK_STOP; break;
    case SERVO_STATE_SWITCH_ON_DISABLED: sw |= SERVO_SW_SW_ON_DISABLED; break;
    default: break;
    }

    if (d->dc_bus_voltage_v > d->dc_bus_under_v) sw |= SERVO_SW_VOLTAGE_ENABLED;
    if (d->warning_code) sw |= SERVO_SW_WARNING;

    return sw;
}

const char* servo_state_name(servo_state_t s)
{
    static const char *names[] = {
        "Not Ready to Switch On", "Switch On Disabled",
        "Ready to Switch On", "Switched On",
        "Operation Enabled", "Quick Stop Active",
        "Fault Reaction Active", "Fault"
    };
    if (s <= SERVO_STATE_FAULT) return names[s];
    return "Unknown";
}
/*============================================================================
 * L2: Incremental Encoder Functions
 *
 * Quadrature decoding handles A/B signal transitions:
 *   Valid: 00->01->11->10->00 (CW) or 00->10->11->01->00 (CCW)
 *   Invalid: simultaneous transitions (00->11, 01->10, etc.)
 *
 * Velocity estimation using M-method (fixed sample time):
 *   v_rpm = (delta_counts / ppr) * (60 / Ts)
 *   with first-order low-pass filter:
 *     v_filt = alpha * v_raw + (1-alpha) * v_filt_prev
 *============================================================================*/

void incremental_encoder_init(incremental_encoder_t *enc, uint32_t ppr)
{
    if (enc == NULL) return;
    memset(enc, 0, sizeof(incremental_encoder_t));
    enc->counts_per_rev = ppr;
    enc->quadrature_valid = true;
}

void incremental_encoder_update(incremental_encoder_t *enc, int32_t new_pos, double dt_s)
{
    if (enc == NULL || dt_s <= 0.0) return;

    int32_t delta = new_pos - enc->last_raw_position;
    enc->raw_position = new_pos;

    /* Handle multi-turn rollover */
    if (enc->counts_per_rev > 0) {
        while (delta > (int32_t)(enc->counts_per_rev / 2)) {
            delta -= enc->counts_per_rev;
            enc->turns--;
        }
        while (delta < -(int32_t)(enc->counts_per_rev / 2)) {
            delta += enc->counts_per_rev;
            enc->turns++;
        }
    }

    /* Update absolute position */
    enc->absolute_position = (int64_t)enc->turns * enc->counts_per_rev + enc->raw_position;

    /* M-method velocity estimation [RPM] */
    if (dt_s > 0.0 && enc->counts_per_rev > 0) {
        double vel_raw = (double)delta / enc->counts_per_rev * 60.0 / dt_s;
        /* Exponential moving average filter: alpha = dt/(dt+tau), tau=1/(2*pi*fc) */
        double fc = 200.0; /* Default 200 Hz LPF cutoff */
        double alpha = dt_s / (dt_s + 1.0 / (2.0 * M_PI * fc));
        if (alpha > 1.0) alpha = 1.0;
        if (alpha < 0.0) alpha = 0.0;
        enc->velocity_rpm = vel_raw;
        enc->velocity_filtered_rpm = alpha * vel_raw + (1.0 - alpha) * enc->velocity_filtered_rpm;
    }

    /* Position in mechanical radians */
    if (enc->counts_per_rev > 0) {
        enc->position_rad = 2.0 * M_PI * (double)enc->raw_position / enc->counts_per_rev;
    }

    enc->last_raw_position = new_pos;

    /* Detect index pulse (simplified: raw_position near 0 indicates index) */
    if (!enc->index_found && abs(new_pos) < 10 && abs(delta) < 100) {
        enc->index_offset = new_pos;
        enc->index_found = true;
    }
}

double encoder_position_rad(const incremental_encoder_t *enc)
{
    if (enc == NULL || enc->counts_per_rev == 0) return 0.0;
    return 2.0 * M_PI * (double)(enc->raw_position - enc->index_offset)
           / enc->counts_per_rev;
}

double encoder_velocity_rpm(incremental_encoder_t *enc, double dt_s)
{
    if (enc == NULL || dt_s <= 0.0 || enc->counts_per_rev == 0) return 0.0;
    int32_t delta = enc->raw_position - enc->last_raw_position;
    return (double)delta / enc->counts_per_rev * 60.0 / dt_s;
}
/*============================================================================
 * L2: Resolver Functions
 *
 * A resolver outputs sin(theta) and cos(theta) modulated by an
 * excitation carrier. The resolved angle is:
 *   theta = atan2(sin_signal, cos_signal)
 *
 * Modern resolver-to-digital converters (RDC) use a Type-II tracking
 * loop to provide continuous angle output with low noise.
 *============================================================================*/

void resolver_init(resolver_t *res, uint32_t pole_pairs)
{
    if (res == NULL) return;
    memset(res, 0, sizeof(resolver_t));
    res->pole_pairs = pole_pairs;
    res->excitation_freq_hz = 10000.0;
    res->sin_gain = 1.0;
    res->cos_gain = 1.0;
    res->rdc_bandwidth_hz = 500.0;
}

void resolver_update(resolver_t *res, double sin_adc, double cos_adc, double dt_s)
{
    if (res == NULL) return;

    /* Remove DC offsets */
    double sin_cal = (sin_adc - res->sin_offset) * res->sin_gain;
    double cos_cal = (cos_adc - res->cos_offset) * res->cos_gain;

    /* Compute electrical angle from sin/cos signals */
    double elec_angle = atan2(sin_cal, cos_cal);
    /* Normalize to [0, 2*pi) */
    if (elec_angle < 0.0) elec_angle += 2.0 * M_PI;

    /* Simplified Type-II tracking loop (RDC emulation):
     *   error = sin(theta_actual - theta_estimated) ≈ sin_e * cos_est - cos_e * sin_est
     *   integrator += Ki * error * dt
     *   theta_est += (Kp * error + integrator) * dt
     */
    double sin_diff = sin_cal * cos(res->electrical_angle_rad)
                    - cos_cal * sin(res->electrical_angle_rad);
    /* sin_diff ≈ theta_actual - theta_estimated (for small angles) */

    double kp = 2.0 * M_PI * res->rdc_bandwidth_hz;
    double ki = kp * kp / 4.0; /* Critical damping */

    static double integrator = 0.0;
    integrator += ki * sin_diff * dt_s;
    double omega_est = kp * sin_diff + integrator;
    res->electrical_angle_rad += omega_est * dt_s;

    /* Normalize */
    while (res->electrical_angle_rad >= 2.0 * M_PI)
        res->electrical_angle_rad -= 2.0 * M_PI;
    while (res->electrical_angle_rad < 0.0)
        res->electrical_angle_rad += 2.0 * M_PI;

    /* Tracking error estimate */
    res->angle_error_rad = sin_diff;

    /* Convert electrical angle to mechanical */
    if (res->pole_pairs > 0) {
        res->mechanical_angle_rad = res->electrical_angle_rad / res->pole_pairs;
    }
}

double resolver_mechanical_angle_rad(const resolver_t *res)
{
    if (res == NULL) return 0.0;
    return res->mechanical_angle_rad;
}

/*============================================================================
 * L2: Hall Sensor Functions
 *
 * Three Hall sensors produce 6 unique states per electrical revolution,
 * providing 60-degree resolution for block commutation.
 *
 * Hall pattern to electrical angle mapping:
 *   101 (5) -> 30 deg   100 (4) -> 90 deg    110 (6) -> 150 deg
 *   010 (2) -> 210 deg  011 (3) -> 270 deg   001 (1) -> 330 deg
 *============================================================================*/

uint8_t hall_decode(uint8_t ha, uint8_t hb, uint8_t hc)
{
    return (ha ? 4 : 0) | (hb ? 2 : 0) | (hc ? 1 : 0);
}

double hall_electrical_angle(uint8_t state, double offset_rad)
{
    /* Standard BLDC Hall angle mapping (120-degree sensor placement) */
    static const double bldc_angles[8] = {
        0.0, M_PI / 3.0, 2.0 * M_PI / 3.0,
        M_PI, 4.0 * M_PI / 3.0, 5.0 * M_PI / 3.0,
        0.0, 0.0
    };

    /* Re-map: state 5->0, 4->1, 6->2, 2->3, 3->4, 1->5 */
    static const uint8_t remap[8] = {0, 5, 3, 4, 1, 0, 2, 0};

    if (state > 7) return 0.0;
    double angle = bldc_angles[remap[state]] + offset_rad;
    return angle;
}
/*============================================================================
 * L2: Motion Profile Generator
 *
 * Trapezoidal profile:
 *   Compute time for each phase based on distance, velocity, acceleration.
 *   If distance is too short for full velocity, profile becomes triangular.
 *
 * Critical distance for trapezoidal vs triangular:
 *   d_crit = v_max^2 / (2*a) + v_max^2 / (2*d)
 *   If target_distance > d_crit: trapezoidal (accel + const + decel)
 *   Else: triangular (accel + decel, no constant velocity phase)
 *
 * S-curve (simplified): uses sin^2 shaping of the acceleration for
 * smooth start and end of each phase. This produces zero jerk at
 * the profile boundaries.
 *
 * Cycloidal profile:
 *   Uses sinusoidal position trajectory:
 *   p(t) = p0 + (pf-p0)*(t/T - sin(2*pi*t/T)/(2*pi))
 *   Zero velocity and acceleration at start/end.
 *============================================================================*/

void profile_init(profile_generator_t *pg)
{
    if (pg == NULL) return;
    memset(pg, 0, sizeof(profile_generator_t));
    pg->type = PROFILE_TRAPEZOIDAL;
}

void profile_start_pos(profile_generator_t *pg, double start, double target,
                       double vmax, double a, double d, double j)
{
    if (pg == NULL) return;
    pg->start_position = start;
    pg->target_position = target;
    pg->max_velocity = fabs(vmax);
    pg->acceleration = fabs(a);
    if (pg->acceleration < 1.0) pg->acceleration = 1.0;
    pg->deceleration = fabs(d);
    if (pg->deceleration < 1.0) pg->deceleration = pg->acceleration;
    pg->jerk = fabs(j);
    pg->current_position = start;
    pg->current_velocity = 0.0;
    pg->current_accel = 0.0;
    pg->elapsed = 0.0;
    pg->profile_active = true;
    pg->target_reached = false;

    double distance = fabs(target - start);
    double sign = (target > start) ? 1.0 : -1.0;
    pg->max_velocity *= sign;

    /* Calculate phase times for trapezoidal profile */
    double t_a = fabs(pg->max_velocity) / pg->acceleration;
    double t_d = fabs(pg->max_velocity) / pg->deceleration;
    double d_a = 0.5 * pg->acceleration * t_a * t_a;
    double d_d = 0.5 * pg->deceleration * t_d * t_d;

    if (d_a + d_d <= distance) {
        /* Full trapezoidal: accel -> constant velocity -> decel */
        pg->t_accel = t_a;
        pg->t_flat  = (distance - d_a - d_d) / fabs(pg->max_velocity);
        pg->t_decel = t_d;
    } else {
        /* Triangular: reduce velocity */
        double v_tri = sqrt(2.0 * distance * pg->acceleration * pg->deceleration
                            / (pg->acceleration + pg->deceleration));
        pg->max_velocity = sign * v_tri;
        pg->t_accel = v_tri / pg->acceleration;
        pg->t_decel = v_tri / pg->deceleration;
        pg->t_flat  = 0.0;
    }
}

void profile_start_vel(profile_generator_t *pg, double target_vel,
                       double accel, double jerk)
{
    if (pg == NULL) return;
    pg->target_position = 0.0;
    pg->max_velocity = target_vel;
    pg->acceleration = fabs(accel);
    if (pg->acceleration < 1.0) pg->acceleration = 1.0;
    pg->deceleration = pg->acceleration;
    pg->jerk = fabs(jerk);
    pg->current_position = 0.0;
    pg->current_velocity = 0.0;
    pg->current_accel = 0.0;
    pg->elapsed = 0.0;
    pg->start_position = 0.0;
    pg->profile_active = true;
    pg->target_reached = false;
    pg->t_accel = fabs(target_vel) / pg->acceleration;
    pg->t_flat = 0.0;
    pg->t_decel = 0.0;
}

double profile_step(profile_generator_t *pg, double dt_s)
{
    if (pg == NULL || dt_s <= 0.0) return 0.0;
    if (!pg->profile_active) return pg->current_position;

    double sign = (pg->max_velocity > 0) ? 1.0 : -1.0;

    if (pg->type == PROFILE_TRAPEZOIDAL) {
        double elapsed = pg->elapsed;
        double t_a = pg->t_accel;
        double t_f = pg->t_flat;
        double t_d = pg->t_decel;

        if (elapsed < t_a) {
            /* Acceleration phase */
            pg->current_accel = sign * pg->acceleration;
            pg->current_velocity = sign * pg->acceleration * elapsed;
            pg->current_position = pg->start_position
                + 0.5 * sign * pg->acceleration * elapsed * elapsed;
        } else if (elapsed < t_a + t_f) {
            /* Constant velocity phase */
            double t_c = elapsed - t_a;
            pg->current_accel = 0.0;
            pg->current_velocity = pg->max_velocity;
            pg->current_position = pg->start_position
                + 0.5 * sign * pg->acceleration * t_a * t_a
                + pg->max_velocity * t_c;
        } else if (elapsed < t_a + t_f + t_d) {
            /* Deceleration phase */
            double t_dc = elapsed - t_a - t_f;
            pg->current_accel = -sign * pg->deceleration;
            double v_peak = fabs(pg->max_velocity);
            pg->current_velocity = sign * (v_peak - pg->deceleration * t_dc);
            if (sign > 0 && pg->current_velocity < 0) pg->current_velocity = 0;
            if (sign < 0 && pg->current_velocity > 0) pg->current_velocity = 0;
            pg->current_position = pg->start_position
                + 0.5 * sign * pg->acceleration * t_a * t_a
                + pg->max_velocity * t_f
                + v_peak * t_dc - 0.5 * pg->deceleration * t_dc * t_dc;
            /* Apply sign to deceleration distance */
            if (sign < 0) {
                pg->current_position = pg->start_position
                    - 0.5 * pg->acceleration * t_a * t_a
                    + pg->max_velocity * t_f
                    + v_peak * t_dc - 0.5 * pg->deceleration * t_dc * t_dc;
            }
        } else {
            /* Profile complete */
            pg->current_velocity = 0.0;
            pg->current_accel = 0.0;
            pg->current_position = pg->target_position;
            pg->profile_active = false;
            pg->target_reached = true;
        }
    } else if (pg->type == PROFILE_S_CURVE) {
        /* Simplified S-curve using sin^2 shaping */
        double total_time = pg->t_accel + pg->t_flat + pg->t_decel;
        if (total_time <= 0.0) {
            pg->current_position = pg->target_position;
            pg->current_velocity = 0.0;
            pg->profile_active = false;
            pg->target_reached = true;
        } else if (pg->elapsed >= total_time) {
            pg->current_position = pg->target_position;
            pg->current_velocity = 0.0;
            pg->current_accel = 0.0;
            pg->profile_active = false;
            pg->target_reached = true;
        } else {
            double t_norm = pg->elapsed / total_time;
            /* sin^2 profile: position = start + (end-start) * sin^2(pi*t/(2T)) */
            double p_profile = pg->start_position
                + (pg->target_position - pg->start_position)
                * sin(M_PI * 0.5 * t_norm) * sin(M_PI * 0.5 * t_norm);
            pg->current_position = p_profile;
            /* Approximate velocity and acceleration */
            pg->current_velocity = (pg->target_position - pg->start_position)
                * M_PI / total_time * sin(M_PI * 0.5 * t_norm)
                * cos(M_PI * 0.5 * t_norm);
            pg->current_accel = 0.0;
        }
    } else {
        /* Default: trapezoidal fallback */
        pg->type = PROFILE_TRAPEZOIDAL;
        return profile_step(pg, dt_s);
    }

    pg->elapsed += dt_s;
    return pg->current_position;
}
/*============================================================================
 * L1: Motor Calculations
 *
 * Synchronous speed:
 *   n_sync = 120 * f / P    [RPM]
 *   where f = electrical frequency [Hz], P = number of poles
 *
 * Electrical frequency from speed:
 *   f_e = n * P / 120      [Hz]
 *
 * Mechanical to electrical angle:
 *   theta_e = theta_m * Pp  [rad]
 *   where Pp = number of pole pairs = P / 2
 *
 * Kt from Ke:
 *   Kt [Nm/A] = Ke [Vpeak/kRPM] * sqrt(3)/2 * 60/(1000*2*pi)
 *              = Ke * 0.00827  (approx)
 *   More precisely: Kt = (3/2) * Ke_SI
 *   where Ke_SI [V/(rad/s)] = Ke [Vpk/kRPM] * 1000/60 * 1/(2*pi)
 *============================================================================*/

double motor_sync_speed_rpm(double freq_hz, uint8_t pp)
{
    if (pp < 2) return 0.0;
    return 120.0 * freq_hz / (double)pp;
}

double motor_electrical_freq_hz(double speed_rpm, uint8_t pp)
{
    if (pp < 2) return 0.0;
    return speed_rpm * (double)pp / 120.0;
}

double motor_mech_to_elec_angle(double mech_rad, uint8_t pp)
{
    double elec = mech_rad * (double)pp;
    /* Normalize to [0, 2*pi) */
    while (elec >= 2.0 * M_PI) elec -= 2.0 * M_PI;
    while (elec < 0.0) elec += 2.0 * M_PI;
    return elec;
}

double servo_kt_from_ke(double ke_vpk_per_krpm)
{
    /* Ke [Vpeak/kRPM] -> Ke [V/(rad/s)]:
     *   Ke_SI = Ke * (1000/60) / (2*pi/1) * (1/1)  [peak line-neutral voltage]
     *   Actually, Ke [Vpk/kRPM] = Vpeak_line-neutral per 1000 RPM
     *   Ke [Vpk/(rad/s)] = Ke * 1000 / 60 / (2*pi) = Ke / 377
     *   Kt = (3/2) * Pp * flux = (3/2) * Ke_SI_for_single_pole_pair
     *   For single pole pair: Kt = (3/2) * Ke_SI = (3/2)*Ke/376.99
     *   Or: Kt ≈ Ke * 0.00398 (for single pole pair)
     *   But for servo specs, Kt [Nm/A_rms] = Ke [Vpk/kRPM] * 0.00955
     */
    if (ke_vpk_per_krpm <= 0.0) return 0.0;
    return ke_vpk_per_krpm * 0.00955;
}

/*============================================================================
 * L4: Safety Functions (IEC 61800-5-2)
 *
 * STO (Safe Torque Off): removes power to motor, preventing torque
 *   generation. Achieved by disabling PWM outputs.
 *   SIL 3 capable when implemented with redundant channels.
 *
 * SS1 (Safe Stop 1): controlled deceleration (ramp) followed by STO.
 *   - Initiate controlled stop
 *   - Monitor deceleration
 *   - Activate STO after time delay or zero speed
 *
 * SS2 (Safe Stop 2): controlled deceleration followed by SOS.
 *   - Motor remains powered (SOS = Safe Operating Stop)
 *   - Position monitoring active but no movement allowed
 *
 * SOS (Safe Operating Stop): motor energized at zero speed.
 *   - Position monitoring window
 *   - Torque limited
 *============================================================================*/

bool servo_sto_active(const servo_drive_config_t *d)
{
    if (d == NULL) return true;
    return !d->enable;
}

void servo_safe_torque_off(servo_drive_config_t *d)
{
    if (d == NULL) return;
    d->enable = false;
    d->state = SERVO_STATE_SWITCH_ON_DISABLED;
    d->active_fault_code = 0x8000; /* STO activated fault */
}

void servo_ss1(servo_drive_config_t *d, double decel)
{
    if (d == NULL) return;
    /* Controlled stop then STO */
    d->quick_stop_active = true;
    d->quick_stop_decel = decel;
    /* After velocity reaches zero, activate STO */
    if (fabs(d->vel_actual_rpm) < 1.0) {
        servo_safe_torque_off(d);
    }
}

void servo_ss2(servo_drive_config_t *d)
{
    if (d == NULL) return;
    /* Controlled stop then SOS */
    d->quick_stop_active = true;
    /* After velocity reaches zero, enter SOS */
    if (fabs(d->vel_actual_rpm) < 1.0) {
        servo_sos(d);
    }
}

void servo_sos(servo_drive_config_t *d)
{
    if (d == NULL) return;
    /* Safe Operating Stop: motor powered, zero speed, position monitoring */
    d->enable = true;
    d->quick_stop_active = false;
    /* Position monitoring would be handled by external safety logic */
}
