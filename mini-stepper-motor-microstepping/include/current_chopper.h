/**
 * @file current_chopper.h
 * @brief PWM Current Chopping Control for Stepper Drivers
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L2 Core Concepts, L3 Engineering Structures, L5 Algorithms
 *
 * Current Chopping: H-bridge applies V_supply until current reaches
 * I_target + hysteresis, then recirculates until current decays.
 *
 * Decay Modes: Slow Decay (both low-side on), Fast Decay (reverse V_supply),
 * Mixed Decay (fast then slow).
 *
 * Reference: Trinamic TMC2209/TMC5160 Datasheets
 * Curriculum: Berkeley EE C128, Purdue ME 575, RWTH Aachen ICS
 */

#ifndef CURRENT_CHOPPER_H
#define CURRENT_CHOPPER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DECAY_MODE_SLOW = 0,
    DECAY_MODE_FAST = 1,
    DECAY_MODE_MIXED = 2,
    DECAY_MODE_AUTO = 3
} current_decay_mode_t;

typedef enum {
    CHOPPER_MODE_STANDARD = 0,
    CHOPPER_MODE_CONSTANT_OFFTIME = 1,
    CHOPPER_MODE_HYSTERESIS = 2,
    CHOPPER_MODE_SPREADCYCLE = 3,
    CHOPPER_MODE_STEALTHCHOP = 4
} chopper_mode_t;

typedef enum {
    H_BRIDGE_STATE_COAST = 0,
    H_BRIDGE_STATE_FORWARD = 1,
    H_BRIDGE_STATE_REVERSE = 2,
    H_BRIDGE_STATE_BRAKE = 3
} h_bridge_state_t;

typedef struct {
    chopper_mode_t        mode;
    current_decay_mode_t  decay_mode;
    double                target_current_a;
    double                hysteresis_a;
    double                off_time_us;
    double                mixed_decay_ratio;
    double                pwm_frequency_hz;
    double                supply_voltage_v;
    double                sense_resistor_ohm;
    uint8_t               sense_amplifier_gain;
    double                min_on_time_ns;
    double                max_on_time_us;
    double                blanking_time_ns;
    double                phase_inductance_h;
    double                phase_resistance_ohm;
    int                   enable_current_regulation;
} current_chopper_config_t;

typedef struct {
    current_chopper_config_t config;
    h_bridge_state_t         bridge_a_state;
    h_bridge_state_t         bridge_b_state;
    double                   measured_current_a;
    double                   measured_current_b;
    double                   duty_cycle_a;
    double                   duty_cycle_b;
    double                   current_error_a;
    double                   current_error_b;
    int                      pwm_counter;
    uint64_t                 total_switch_count_a;
    uint64_t                 total_switch_count_b;
    double                   power_loss_estimate_w;
    double                   ripple_current_a;
    double                   ripple_current_b;
} current_chopper_state_t;

#define CHOPPER_MAX_SENSE_GAIN    40
#define CHOPPER_DEFAULT_SENSE_R   0.100
#define CHOPPER_DEFAULT_HYST      0.025
#define CHOPPER_DEFAULT_OFFTIME_US 15.0

int current_chopper_init(current_chopper_state_t *state,
                          const current_chopper_config_t *config);

int current_chopper_set_target(current_chopper_state_t *state,
                                double current_a, double current_b);

int current_chopper_regulate(current_chopper_state_t *state,
                              double measured_current_a,
                              double measured_current_b,
                              double dt_s);

double current_chopper_compute_ripple(double supply_v, double inductance_h,
                                       double off_time_us, double target_current);

int current_chopper_select_decay_mode(current_chopper_state_t *state,
                                       double current_error,
                                       double current_derivative);

double current_chopper_estimate_power_loss(current_chopper_state_t *state,
                                            double phase_resistance);

double current_chopper_compute_optimal_offtime(double supply_v, double inductance_h,
                                                double target_current, double hysteresis);

int current_chopper_hysteresis_control(current_chopper_state_t *state,
                                        double target, double measured,
                                        uint8_t phase);

double current_chopper_pid_regulate(double setpoint, double measured,
                                     double kp, double ki, double kd,
                                     double dt, double *integral,
                                     double *prev_error);

int current_chopper_mixed_decay_timing(double current_error,
                                        double inductance_h, double supply_v,
                                        double *fast_decay_time_ns,
                                        double *slow_decay_time_ns);

#ifdef __cplusplus
}
#endif

#endif /* CURRENT_CHOPPER_H */