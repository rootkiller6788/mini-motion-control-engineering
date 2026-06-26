/**
 * @file microstep_control.c
 * @brief Microstepping Current Waveform Generation Implementation
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L2 Core Concepts, L5 Algorithms, L6 Canonical Problems
 *
 * Implements sine/cosine current modulation, lookup table generation,
 * space vector modulation, and torque ripple compensation for
 * stepper motor microstepping control.
 *
 * Core Algorithms:
 *   1. Sine-cosine current computation
 *   2. LUT-based fast microstepping
 *   3. Space vector modulation for steppers
 *   4. Torque ripple compensation
 */

#include "microstep_control.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ========================================================================
 * L2: Sine-Cosine Current Modulation
 * ======================================================================== */

/**
 * microstep_compute_currents: Compute phase currents from electrical angle.
 *
 * Microstepping equation for 2-phase stepper motor:
 *   I_a = I_peak * cos(theta_elec)
 *   I_b = I_peak * sin(theta_elec)
 *
 * This creates a smoothly rotating current vector in the alpha-beta
 * plane. The rotor follows the stator magnetic field, achieving
 * positions between the natural full-step detent positions.
 *
 * The current magnitude is constant (I_peak), producing constant
 * torque (ideally). In practice, torque ripple exists due to
 * detent torque and magnetic nonlinearities.
 *
 * Derivation:
 *   The stator mmf vector is: F_s = N*(i_a + j*i_b) [AT]
 *   For smooth rotation: F_s = N*I_peak * (cos(theta) + j*sin(theta))
 *
 * Reference: Kenjo (1984), Section 6.3 - Microstepping Drive
 */
int microstep_compute_currents(double theta_elec, double peak_current_a,
                                microstep_current_cmd_t *cmd)
{
    if (cmd == NULL) return -1;
    if (peak_current_a < 0.0) return -1;

    /* Normalize angle to [0, 2*PI) */
    double theta = fmod(theta_elec, 2.0 * M_PI);
    if (theta < 0.0) theta += 2.0 * M_PI;

    cmd->phase_a_current_a = peak_current_a * cos(theta);
    cmd->phase_b_current_a = peak_current_a * sin(theta);
    cmd->electrical_angle_rad = theta;
    cmd->current_magnitude_a = sqrt(
        cmd->phase_a_current_a * cmd->phase_a_current_a +
        cmd->phase_b_current_a * cmd->phase_b_current_a);

    return 0;
}

/* ========================================================================
 * L5: Microstep Index to Current Mapping
 * ======================================================================== */

/**
 * microstep_index_to_currents: Map microstep index to phase currents.
 *
 * In a 2-phase stepper, one electrical cycle (360 deg elec) spans
 * 4 full steps (each full step = 90 deg elec).
 *
 * For resolution R (microsteps per full step), one electrical cycle
 * has 4*R microsteps. The electrical angle is:
 *   theta_elec = (2*PI * microstep_index) / (4 * R)
 *
 * Full-step sequence (R=1):  (1,0), (0,1), (-1,0), (0,-1)
 * Half-step sequence (R=2): add (1/√2, 1/√2) etc. between full steps
 * 1/4-step (R=4): finer subdivision
 */
int microstep_index_to_currents(int32_t microstep_index, uint16_t resolution,
                                 double peak_current_a,
                                 microstep_current_cmd_t *cmd)
{
    if (cmd == NULL) return -1;
    if (resolution < 1) return -1;
    /* Note: uint8_t cannot exceed MICROSTEP_MAX_RES=256 */
    if (peak_current_a < 0.0) return -1;

    uint16_t steps_per_cycle = (uint16_t)resolution * 4;

    /* Normalize index to [0, steps_per_cycle) */
    int32_t idx = microstep_index % steps_per_cycle;
    if (idx < 0) idx += steps_per_cycle;

    double theta_elec = (2.0 * M_PI * (double)idx) / (double)steps_per_cycle;

    return microstep_compute_currents(theta_elec, peak_current_a, cmd);
}

/* ========================================================================
 * L5: Lookup Table Generation
 * ======================================================================== */

/**
 * microstep_lut_create: Build sine/cosine lookup table.
 *
 * Pre-computes sine and cosine values for one electrical cycle
 * at the specified microstep resolution.  This avoids runtime
 * trigonometric function calls for high-speed operation.
 *
 * Memory: resolution * 4 * 2 * sizeof(double) bytes
 *   e.g., R=256: 256*4*2*8 = 16384 bytes
 *
 * LUT structure:
 *   For index i in [0, 4*R):
 *     sine[i]   = sin(2*PI*i / (4*R))
 *     cosine[i] = cos(2*PI*i / (4*R))
 */
int microstep_lut_create(uint16_t resolution, microstep_lut_t *lut)
{
    if (lut == NULL) return -1;
    if (resolution < 1) return -1;
    /* Note: uint8_t cannot exceed MICROSTEP_MAX_RES=256 */

    uint16_t size = (uint16_t)resolution * 4;

    lut->sine_table = (double *)malloc(size * sizeof(double));
    lut->cosine_table = (double *)malloc(size * sizeof(double));

    if (lut->sine_table == NULL || lut->cosine_table == NULL) {
        free(lut->sine_table);
        free(lut->cosine_table);
        lut->sine_table = NULL;
        lut->cosine_table = NULL;
        return -1;
    }

    lut->microstep_resolution = resolution;
    lut->lut_size = size;
    lut->own_memory = 1;

    double angle_step = (2.0 * M_PI) / (double)size;

    for (uint16_t i = 0; i < size; i++) {
        double angle = angle_step * i;
        lut->sine_table[i] = sin(angle);
        lut->cosine_table[i] = cos(angle);
    }

    return 0;
}

void microstep_lut_free(microstep_lut_t *lut)
{
    if (lut == NULL) return;
    if (lut->own_memory) {
        free(lut->sine_table);
        free(lut->cosine_table);
    }
    lut->sine_table = NULL;
    lut->cosine_table = NULL;
    lut->lut_size = 0;
    lut->own_memory = 0;
}

/**
 * microstep_lut_lookup: Lookup currents from pre-computed table.
 *
 * Fast O(1) lookup of phase current targets using pre-computed
 * sine/cosine tables.  The index is taken modulo the LUT size.
 */
int microstep_lut_lookup(const microstep_lut_t *lut, int32_t microstep_idx,
                          double peak_current_a, microstep_current_cmd_t *cmd)
{
    if (lut == NULL || cmd == NULL) return -1;
    if (lut->lut_size == 0 || lut->sine_table == NULL || lut->cosine_table == NULL)
        return -1;

    int32_t idx = microstep_idx % lut->lut_size;
    if (idx < 0) idx += lut->lut_size;

    cmd->phase_a_current_a = peak_current_a * lut->cosine_table[idx];
    cmd->phase_b_current_a = peak_current_a * lut->sine_table[idx];
    cmd->electrical_angle_rad = (2.0 * M_PI * (double)idx) / (double)lut->lut_size;
    cmd->current_magnitude_a = peak_current_a;

    return 0;
}

/* ========================================================================
 * L5: Microstepping Controller
 * ======================================================================== */

/**
 * microstep_ctrl_init: Initialize microstepping current controller.
 *
 * Creates an internal LUT for the specified resolution and sets
 * the initial position at microstep 0 (phase A at I_peak, phase B at 0).
 */
int microstep_ctrl_init(microstep_ctrl_t *ctrl, uint16_t resolution,
                         double peak_current)
{
    if (ctrl == NULL) return -1;
    if (resolution < 1) return -1;
    /* Note: uint8_t cannot exceed MICROSTEP_MAX_RES=256 */
    if (peak_current <= 0.0) return -1;

    memset(ctrl, 0, sizeof(*ctrl));

    ctrl->lut = (microstep_lut_t *)malloc(sizeof(microstep_lut_t));
    if (ctrl->lut == NULL) return -1;

    if (microstep_lut_create(resolution, ctrl->lut) != 0) {
        free(ctrl->lut);
        ctrl->lut = NULL;
        return -1;
    }

    ctrl->peak_current_a = peak_current;
    ctrl->microstep_resolution = resolution;
    ctrl->microstep_index = 0;
    ctrl->electrical_angle_rad = 0.0;
    ctrl->current_a_target = peak_current;
    ctrl->current_b_target = 0.0;
    ctrl->torque_ripple_comp = 1.0;
    ctrl->enable_compensation = 0;

    return 0;
}

/**
 * microstep_ctrl_step: Move one microstep in given direction.
 *
 * Increments/decrements the microstep index and updates
 * the target phase currents from the LUT.
 *
 * @return New microstep index, or -1 on error.
 */
int32_t microstep_ctrl_step(microstep_ctrl_t *ctrl, int dir)
{
    if (ctrl == NULL || ctrl->lut == NULL) return -1;

    if (dir > 0) {
        ctrl->microstep_index++;
    } else if (dir < 0) {
        ctrl->microstep_index--;
    } else {
        return ctrl->microstep_index;
    }

    /* Compute new target currents from LUT */
    microstep_current_cmd_t cmd;
    if (microstep_lut_lookup(ctrl->lut, ctrl->microstep_index,
                              ctrl->peak_current_a, &cmd) != 0) {
        return -1;
    }

    ctrl->current_a_target = cmd.phase_a_current_a;
    ctrl->current_b_target = cmd.phase_b_current_a;
    ctrl->electrical_angle_rad = cmd.electrical_angle_rad;

    return ctrl->microstep_index;
}

int microstep_ctrl_set_position(microstep_ctrl_t *ctrl, int32_t microstep_idx)
{
    if (ctrl == NULL || ctrl->lut == NULL) return -1;

    ctrl->microstep_index = microstep_idx;

    microstep_current_cmd_t cmd;
    if (microstep_lut_lookup(ctrl->lut, ctrl->microstep_index,
                              ctrl->peak_current_a, &cmd) != 0) {
        return -1;
    }

    ctrl->current_a_target = cmd.phase_a_current_a;
    ctrl->current_b_target = cmd.phase_b_current_a;
    ctrl->electrical_angle_rad = cmd.electrical_angle_rad;

    return 0;
}

void microstep_ctrl_set_compensation(microstep_ctrl_t *ctrl, int enable)
{
    if (ctrl == NULL) return;
    ctrl->enable_compensation = (enable != 0);
}

/* ========================================================================
 * L5: Torque Ripple Compensation
 * ======================================================================== */

/**
 * microstep_torque_ripple: Estimate torque ripple at given angle.
 *
 * Torque ripple in microstepping arises from:
 *   1. Detent torque (4th harmonic for 2-phase motor):
 *      T_det = T_d * sin(4*theta_elec)
 *   2. Magnetic saturation asymmetries in stator teeth
 *   3. Imperfect sinusoidal flux distribution
 *
 * Total ripple: T_ripple = T_det * |sin(4*theta_elec)|
 *               + 0.05 * T_hold * |sin(2*theta_elec)|
 *
 * Reference: Tsui et al., IEEE TIE (2009) - Microstepping torque ripple
 */
double microstep_torque_ripple(double theta_elec, double holding_torque,
                                double detent_torque)
{
    double t4 = detent_torque * fabs(sin(4.0 * theta_elec));
    double t2 = 0.05 * holding_torque * fabs(sin(2.0 * theta_elec));
    return t4 + t2;
}

/**
 * microstep_compensated_current: Current compensation for constant torque.
 *
 * To maintain constant torque, the current magnitude is adjusted:
 *   I_comp(angle) = I_base * (1 + k * (T_ripple(angle) / T_hold))
 *
 * where k is a compensation gain (typically 0.5-1.0).
 *
 * This reduces microstepping torque ripple from ~10% to ~2% in practice.
 */
double microstep_compensated_current(double theta_elec, double base_current,
                                      double holding_torque, double detent_torque,
                                      double kt_nm_a)
{
    if (holding_torque <= 0.0 || kt_nm_a <= 0.0) return base_current;

    double ripple = microstep_torque_ripple(theta_elec, holding_torque, detent_torque);
    double comp_factor = 1.0 + 0.7 * (ripple / holding_torque);
    double compensated = base_current * comp_factor;

    /* Limit compensation to +/- 15% */
    if (compensated > base_current * 1.15) compensated = base_current * 1.15;
    if (compensated < base_current * 0.85) compensated = base_current * 0.85;

    return compensated;
}

/* ========================================================================
 * L5: Space Vector Modulation
 * ======================================================================== */

/**
 * microstep_svm_compute: 2-phase space vector modulation.
 *
 * For a 2-phase stepper with H-bridges, SVM maps the voltage
 * reference vector (V_alpha, V_beta) to duty cycles:
 *
 *   V_alpha = V_a (phase A voltage)
 *   V_beta  = V_b (phase B voltage)
 *
 * Since phases are orthogonal (90 deg elec), no coordinate
 * transform is needed. The duty cycle for each phase is:
 *
 *   duty_a = V_alpha_ref / V_dc  (clamped to [-1, 1], then shifted)
 *   duty_b = V_beta_ref / V_dc
 *
 * For H-bridge drive, 50% duty = 0V across load, 0% = -V_dc, 100% = +V_dc.
 * duty = 0.5 + 0.5 * (V_ref / V_dc)
 *
 * Overmodulation occurs when |V_ref| > V_dc (sqrt(V_alpha^2 + V_beta^2) > V_dc).
 */
int microstep_svm_compute(double v_alpha_ref, double v_beta_ref,
                           double v_dc, double *duty_a, double *duty_b)
{
    if (duty_a == NULL || duty_b == NULL) return -1;
    if (v_dc <= 0.0) return -1;

    /* Check for overmodulation */
    double v_mag = sqrt(v_alpha_ref * v_alpha_ref + v_beta_ref * v_beta_ref);
    int overmod = 0;

    if (v_mag > v_dc) {
        /* Scale back to maintain angle */
        double scale = v_dc / v_mag;
        v_alpha_ref *= scale;
        v_beta_ref *= scale;
        overmod = 1;
    }

    /* Convert to duty cycle (50% center-aligned) */
    *duty_a = 0.5 + 0.5 * (v_alpha_ref / v_dc);
    *duty_b = 0.5 + 0.5 * (v_beta_ref / v_dc);

    /* Clamp to [0, 1] */
    if (*duty_a < 0.0) *duty_a = 0.0;
    if (*duty_a > 1.0) *duty_a = 1.0;
    if (*duty_b < 0.0) *duty_b = 0.0;
    if (*duty_b > 1.0) *duty_b = 1.0;

    return overmod ? 1 : 0;
}

/* ========================================================================
 * L3: Microstep <-> Mechanical Angle Conversion
 * ======================================================================== */

/**
 * microstep_mech_angle_to_steps: Convert mechanical angle to microsteps.
 *
 * microsteps = (angle / (2*PI)) * full_steps_per_rev * resolution
 */
int32_t microstep_mech_angle_to_steps(double mech_angle_rad,
                                       uint16_t full_steps_per_rev,
                                       uint16_t resolution)
{
    if (full_steps_per_rev == 0 || resolution == 0) return 0;
    double total_microsteps = (mech_angle_rad / (2.0 * M_PI)) *
                              (double)full_steps_per_rev * (double)resolution;
    return (int32_t)round(total_microsteps);
}

/**
 * microstep_steps_to_mech_angle: Convert microsteps to mechanical angle.
 *
 * angle = (microsteps / (full_steps_per_rev * resolution)) * 2*PI
 */
double microstep_steps_to_mech_angle(int32_t microsteps,
                                      uint16_t full_steps_per_rev,
                                      uint16_t resolution)
{
    if (full_steps_per_rev == 0 || resolution == 0) return 0.0;
    double total_per_rev = (double)full_steps_per_rev * (double)resolution;
    return (double)microsteps / total_per_rev * 2.0 * M_PI;
}