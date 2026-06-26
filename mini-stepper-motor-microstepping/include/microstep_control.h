/**
 * @file microstep_control.h
 * @brief Microstepping Current Waveform Generation
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L2 Core Concepts, L3 Engineering Structures, L5 Algorithms
 *
 * Sine-Cosine Current Modulation:
 *   I_a = I_peak * cos(theta_elec)
 *   I_b = I_peak * sin(theta_elec)
 *
 * Reference: Kenjo, Stepping Motors and Microprocessor Controls
 *            Trinamic App Note 001: Microstepping
 * Curriculum: MIT 2.171, Berkeley EE C128, Purdue ME 575
 */

#ifndef MICROSTEP_CONTROL_H
#define MICROSTEP_CONTROL_H

#include <stdint.h>
#include <stddef.h>
#include "stepper_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MICROSTEP_LUT_MAX_SIZE   1024
#define MICROSTEP_ELEC_CYCLES_PER_REV   50

typedef struct {
    uint16_t microstep_resolution;
    uint16_t  lut_size;
    double   *sine_table;
    double   *cosine_table;
    int       own_memory;
} microstep_lut_t;

typedef struct {
    microstep_lut_t  *lut;
    double            peak_current_a;
    double            current_a_target;
    double            current_b_target;
    double            electrical_angle_rad;
    int32_t           microstep_index;
    uint16_t microstep_resolution;
    double            torque_ripple_comp;
    int               enable_compensation;
} microstep_ctrl_t;

typedef struct {
    double v_dc_v;
    double v_alpha_v;
    double v_beta_v;
    double duty_a;
    double duty_b;
    double modulation_index;
    int    overmodulation;
    double svm_angle_rad;
} stepper_svm_state_t;

int microstep_compute_currents(double theta_elec, double peak_current_a,
                                microstep_current_cmd_t *cmd);

int microstep_index_to_currents(int32_t microstep_index, uint16_t resolution,
                                 double peak_current_a, microstep_current_cmd_t *cmd);

int microstep_lut_create(uint16_t resolution, microstep_lut_t *lut);

void microstep_lut_free(microstep_lut_t *lut);

int microstep_lut_lookup(const microstep_lut_t *lut, int32_t microstep_idx,
                          double peak_current_a, microstep_current_cmd_t *cmd);

int microstep_ctrl_init(microstep_ctrl_t *ctrl, uint16_t resolution,
                         double peak_current);

int32_t microstep_ctrl_step(microstep_ctrl_t *ctrl, int dir);

int microstep_ctrl_set_position(microstep_ctrl_t *ctrl, int32_t microstep_idx);

void microstep_ctrl_set_compensation(microstep_ctrl_t *ctrl, int enable);

double microstep_torque_ripple(double theta_elec, double holding_torque,
                                double detent_torque);

double microstep_compensated_current(double theta_elec, double base_current,
                                      double holding_torque, double detent_torque,
                                      double kt_nm_a);

int microstep_svm_compute(double v_alpha_ref, double v_beta_ref,
                           double v_dc, double *duty_a, double *duty_b);

int32_t microstep_mech_angle_to_steps(double mech_angle_rad,
                                       uint16_t full_steps_rev,
                                       uint16_t resolution);

double microstep_steps_to_mech_angle(int32_t microsteps,
                                      uint16_t full_steps_rev,
                                      uint16_t resolution);

#ifdef __cplusplus
}
#endif

#endif /* MICROSTEP_CONTROL_H */