/**
 * @file stepper_driver.h
 * @brief Stepper Motor Driver Interface - SPI, Step/Dir, Configuration
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L3 Engineering Structures, L7 Industrial Applications
 *
 * Driver IC Interface Abstraction:
 *  - Step/Direction interface (legacy, universal)
 *  - SPI configuration interface (Trinamic, ST)
 *  - UART interface (TMC2209 UART mode)
 *
 * Supported Driver IC Families:
 *  - Trinamic TMC2209 (silent, UART)
 *  - Trinamic TMC5160 (high-power, SPI)
 *  - Allegro A4988 (basic, step/dir only)
 *  - ST L6470 (SPI with motion engine)
 *
 * Reference: TMC2209 Datasheet v1.08, TMC5160 Datasheet v1.14
 *            A4988 Datasheet, L6470 Datasheet
 * Curriculum: RWTH Aachen ICS, Purdue ME 575, Tsinghua Motion Control
 */

#ifndef STEPPER_DRIVER_H
#define STEPPER_DRIVER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * L3: Driver IC Types
 * ======================================================================== */

typedef enum {
    DRIVER_IC_NONE = 0,
    DRIVER_IC_TMC2209 = 1,
    DRIVER_IC_TMC5160 = 2,
    DRIVER_IC_TMC2130 = 3,
    DRIVER_IC_TMC2660 = 4,
    DRIVER_IC_A4988 = 5,
    DRIVER_IC_DRV8825 = 6,
    DRIVER_IC_L6470 = 7,
    DRIVER_IC_TB6600 = 8,
    DRIVER_IC_TB67S109 = 9
} stepper_driver_ic_t;

typedef enum {
    DRIVER_IFACE_STEP_DIR = 0,
    DRIVER_IFACE_SPI = 1,
    DRIVER_IFACE_UART = 2,
    DRIVER_IFACE_PULSE_DIR = 3
} driver_interface_type_t;

typedef enum {
    DRIVER_ENABLE_MODE_NORMAL = 0,
    DRIVER_ENABLE_MODE_LOW_POWER = 1,
    DRIVER_ENABLE_MODE_HOLD = 2,
    DRIVER_ENABLE_MODE_FREE_WHEEL = 3
} driver_enable_mode_t;

/* ========================================================================
 * L3: Trinamic-Specific Registers (TMC5160 as reference)
 * ======================================================================== */

#define TMC_REG_GCONF          0x00
#define TMC_REG_GSTAT          0x01
#define TMC_REG_IHOLD_IRUN     0x10
#define TMC_REG_TPOWERDOWN     0x11
#define TMC_REG_TSTEP          0x12
#define TMC_REG_TPWMTHRS       0x13
#define TMC_REG_TCOOLTHRS      0x14
#define TMC_REG_THIGH          0x15
#define TMC_REG_CHOPCONF       0x6C
#define TMC_REG_COOLCONF       0x6D
#define TMC_REG_DCCTRL         0x6E
#define TMC_REG_DRV_STATUS     0x6F
#define TMC_REG_PWMCONF        0x70
#define TMC_REG_PWM_SCALE      0x71
#define TMC_REG_PWM_AUTO       0x72
#define TMC_REG_LOST_STEPS     0x73

/* ========================================================================
 * L3: Driver Configuration Parameters
 * ======================================================================== */

typedef struct {
    stepper_driver_ic_t    ic_type;
    driver_interface_type_t iface;

    double  supply_voltage_v;
    double  sense_resistor_ohm;
    uint16_t microstep_resolution;
    int     interpolation_enable;

    double  run_current_a;
    double  hold_current_a;
    double  hold_delay_ms;

    int     stealthchop_enable;
    int     spreadcycle_enable;
    int     coolstep_enable;
    int     stallguard_enable;

    double  pwm_frequency_hz;
    double  pwm_gradient;
    double  pwm_amplitude;

    int     enable_pin_state;
    int     direction_pin_state;
    int     step_pin_state;
    int     diag_pin_state;

    uint32_t spi_clock_hz;
    uint8_t  spi_mode;
    uint32_t uart_baud;

    double  toff_time_us;
    uint8_t hysteresis_start;
    uint8_t hysteresis_end;

    int     short_protection_enable;
    int     open_load_detection_enable;
    int     overtemperature_protection;
} stepper_driver_config_t;

/* ========================================================================
 * L3: Driver Runtime State
 * ======================================================================== */

typedef struct {
    stepper_driver_config_t config;
    driver_enable_mode_t    enable_mode;

    int     initialized;
    int     error_flag;
    uint32_t error_code;

    uint32_t step_count;
    uint64_t step_total;

    double  measured_current_a;
    double  measured_current_b;
    double  measured_supply_voltage;
    double  driver_temperature_c;
    int     driver_temp_warning;
    int     driver_temp_shutdown;

    uint32_t stallguard_result;
    uint32_t sg_result_rolling[8];
    uint8_t  sg_index;

    uint32_t drv_status;
    int      open_load_a;
    int      open_load_b;
    int      short_to_gnd_a;
    int      short_to_gnd_b;
    int      short_to_vbb_a;
    int      short_to_vbb_b;
    int      overtemperature_flag;
    int      overtemperature_prewarning;

    uint32_t last_spi_write_addr;
    uint32_t last_spi_write_data;
    uint32_t last_spi_read_data;
} stepper_driver_state_t;

/* ========================================================================
 * L7: Driver API
 * ======================================================================== */

int stepper_driver_init(stepper_driver_state_t *state,
                         const stepper_driver_config_t *config);

int stepper_driver_enable(stepper_driver_state_t *state,
                           driver_enable_mode_t mode);

int stepper_driver_disable(stepper_driver_state_t *state);

int stepper_driver_set_current(stepper_driver_state_t *state,
                                double run_current, double hold_current);

int stepper_driver_set_microstep(stepper_driver_state_t *state,
                                  uint16_t resolution);

int stepper_driver_step_pulse(stepper_driver_state_t *state, int direction);

int stepper_driver_step_n_pulses(stepper_driver_state_t *state,
                                  int direction, uint32_t count);

int stepper_driver_read_status(stepper_driver_state_t *state);

int stepper_driver_spi_write(stepper_driver_state_t *state,
                              uint8_t reg_addr, uint32_t data);

int stepper_driver_spi_read(stepper_driver_state_t *state,
                             uint8_t reg_addr, uint32_t *data);

int stepper_driver_config_stealthchop(stepper_driver_state_t *state,
                                       int enable);

int stepper_driver_config_spreadcycle(stepper_driver_state_t *state,
                                       int enable);

int stepper_driver_config_coolstep(stepper_driver_state_t *state,
                                    int enable, uint8_t threshold);

int stepper_driver_config_stallguard(stepper_driver_state_t *state,
                                      int enable, int8_t threshold);

int stepper_driver_get_stallguard(stepper_driver_state_t *state,
                                   uint32_t *value);

int stepper_driver_clear_errors(stepper_driver_state_t *state);

int stepper_driver_self_test(stepper_driver_state_t *state);

int stepper_driver_emergency_stop(stepper_driver_state_t *state);

int stepper_driver_configure_toff(stepper_driver_state_t *state,
                                   double toff_time_us);

int stepper_driver_configure_hysteresis(stepper_driver_state_t *state,
                                         uint8_t hyst_start, uint8_t hyst_end);

int stepper_driver_configure_pwm(stepper_driver_state_t *state,
                                  double frequency_hz, double gradient,
                                  double amplitude);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_DRIVER_H */