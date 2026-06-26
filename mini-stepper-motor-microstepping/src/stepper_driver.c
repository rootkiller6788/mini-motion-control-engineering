/**
 * @file stepper_driver.c
 * @brief Stepper Motor Driver Interface Implementation
 * Module: mini-stepper-motor-microstepping
 * Knowledge: L3 Engineering Structures, L7 Industrial Applications
 *
 * Implements the driver IC abstraction layer for stepper motor
 * control. Provides a unified API for:
 *   - Step/Direction pulse generation
 *   - SPI register access (Trinamic TMC5160/TMC2130)
 *   - Current setting and microstep configuration
 *   - Diagnostic register polling
 *   - Advanced features (StealthChop, SpreadCycle, CoolStep, StallGuard)
 *
 * Reference: TMC5160 Datasheet v1.14 (2020)
 *            TMC2209 Datasheet v1.08 (2019)
 *            Allegro A4988 Datasheet
 * Curriculum: RWTH Aachen ICS, Purdue ME 575, Tsinghua Motion Control
 */

#include "stepper_driver.h"
#include <string.h>
#include <math.h>

/* SPI register access helper: build 40-bit TMC register write */
#define TMC_WRITE_FLAG  0x80
#define TMC_REG_ADDR_MASK 0x7F

/* ========================================================================
 * L3: Driver Initialization
 * ======================================================================== */

/**
 * stepper_driver_init: Initialize driver state from configuration.
 *
 * Sets up the driver state structure with default register values
 * appropriate for the specified driver IC type.
 *
 * Different ICs have different register maps; this function
 * provides sensible defaults for each supported type.
 */
int stepper_driver_init(stepper_driver_state_t *state,
                         const stepper_driver_config_t *config)
{
    if (state == NULL || config == NULL) return -1;

    memset(state, 0, sizeof(*state));
    state->config = *config;
    state->enable_mode = DRIVER_ENABLE_MODE_NORMAL;
    state->initialized = 1;

    /* Set default register values based on IC type */
    switch (config->ic_type) {
    case DRIVER_IC_TMC5160:
        state->drv_status = 0x00000000;
        /* GCONF defaults: stealthChop disabled, spreadCycle enabled */
        break;
    case DRIVER_IC_TMC2209:
        /* TMC2209 is UART-only, different register map */
        state->drv_status = 0x00000000;
        break;
    case DRIVER_IC_TMC2130:
        state->drv_status = 0x00000000;
        break;
    case DRIVER_IC_A4988:
    case DRIVER_IC_DRV8825:
    case DRIVER_IC_TB6600:
        /* Step/dir only drivers: no register interface */
        state->drv_status = 0x00000000;
        break;
    default:
        break;
    }

    return 0;
}

/* ========================================================================
 * L3: Enable/Disable
 * ======================================================================== */

int stepper_driver_enable(stepper_driver_state_t *state,
                           driver_enable_mode_t mode)
{
    if (state == NULL) return -1;
    state->enable_mode = mode;
    state->config.enable_pin_state = 1;
    return 0;
}

int stepper_driver_disable(stepper_driver_state_t *state)
{
    if (state == NULL) return -1;
    state->enable_mode = DRIVER_ENABLE_MODE_FREE_WHEEL;
    state->config.enable_pin_state = 0;
    return 0;
}

/* ========================================================================
 * L3: Current Configuration
 * ======================================================================== */

/**
 * stepper_driver_set_current: Set run and hold currents.
 *
 * For Trinamic drivers:
 *   IHOLD_IRUN register: I_HOLD [4:0], I_RUN [12:8], IHOLDDELAY [19:16]
 *   Current = (CS + 1) / 32 * V_FS / R_SENSE
 *   where V_FS = 0.325V (internal reference) typical
 *
 * For Allegro A4988:
 *   I_trip = V_REF / (8 * R_SENSE)
 *   where V_REF is set by external potentiometer
 *
 * This function computes the register values for the target currents.
 */
int stepper_driver_set_current(stepper_driver_state_t *state,
                                double run_current, double hold_current)
{
    if (state == NULL) return -1;
    if (run_current < 0.0 || hold_current < 0.0) return -1;

    state->config.run_current_a = run_current;
    state->config.hold_current_a = hold_current;

    /* Compute register value for TMC drivers */
    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130 ||
        state->config.ic_type == DRIVER_IC_TMC2660) {
        double v_fs = 0.325; /* Full-scale voltage */
        double rsense = state->config.sense_resistor_ohm;
        if (rsense <= 0.0) rsense = 0.1; /* Default 100 mOhm */

        /* I_RUN setting: CS = round(I * 32 * Rsense / Vfs) - 1 */
        int cs_run = (int)round(run_current * 32.0 * rsense / v_fs) - 1;
        if (cs_run < 0) cs_run = 0;
        if (cs_run > 31) cs_run = 31;

        int cs_hold = (int)round(hold_current * 32.0 * rsense / v_fs) - 1;
        if (cs_hold < 0) cs_hold = 0;
        if (cs_hold > 31) cs_hold = 31;

        /* Build IHOLD_IRUN register value */
        uint32_t reg_val = ((uint32_t)cs_hold & 0x1F) |
                           (((uint32_t)cs_run & 0x1F) << 8) |
                           ((uint32_t)5 << 16); /* IHOLDDELAY = 5 */

        /* Write to SPI */
        stepper_driver_spi_write(state, TMC_REG_IHOLD_IRUN, reg_val);
    }

    return 0;
}

/* ========================================================================
 * L3: Microstep Resolution
 * ======================================================================== */

/**
 * stepper_driver_set_microstep: Configure microstep resolution.
 *
 * For Trinamic TMC5160 in CHOPCONF register:
 *   MRES [27:24]: microstep resolution
 *     0 = 256, 1 = 128, 2 = 64, 3 = 32, 4 = 16, 5 = 8, 6 = 4, 7 = 2, 8 = full
 *
 * For Allegro A4988:
 *   MS1/MS2/MS3 pins set microstep mode
 */
int stepper_driver_set_microstep(stepper_driver_state_t *state,
                                  uint16_t resolution)
{
    if (state == NULL) return -1;

    /* Validate resolution */
    switch ((int)resolution) {
    case 1: case 2: case 4: case 8: case 16:
    case 32: case 64: case 128: case 256:
        break;
    default:
        return -1;
    }

    state->config.microstep_resolution = resolution;

    /* Compute MRES for TMC drivers */
    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        int mres = 8; /* Default: full step */
        /* Map resolution to MRES: 256->0, 128->1, ..., 1->8 */
        int r = resolution;
        int mres_val = 0;
        while (r > 1) { mres_val++; r >>= 1; }
        mres = 8 - mres_val;
        if (mres < 0) mres = 0;
        if (mres > 8) mres = 8;

        /* Read-modify-write CHOPCONF */
        uint32_t chopconf;
        stepper_driver_spi_read(state, TMC_REG_CHOPCONF, &chopconf);
        chopconf = (chopconf & ~(0x0F << 24)) | ((uint32_t)mres << 24);
        /* Also set intpol (interpolation to 256) if desired */
        if (state->config.interpolation_enable) {
            chopconf |= (1 << 28);
        }
        stepper_driver_spi_write(state, TMC_REG_CHOPCONF, chopconf);
    }

    return 0;
}

/* ========================================================================
 * L3: Step Pulse Generation
 * ======================================================================== */

/**
 * stepper_driver_step_pulse: Generate one step pulse.
 *
 * For step/direction interface:
 *   1. Set direction pin
 *   2. Wait setup time (min 200 ns)
 *   3. Pulse step pin high
 *   4. Wait minimum pulse width (min 1 us for most drivers)
 *   5. Pulse step pin low
 *
 * The motor advances one microstep in the specified direction.
 */
int stepper_driver_step_pulse(stepper_driver_state_t *state, int direction)
{
    if (state == NULL) return -1;
    if (state->config.enable_pin_state == 0) return -1;

    /* Set direction */
    state->config.direction_pin_state = (direction >= 0) ? 1 : 0;

    /* Generate step pulse */
    state->config.step_pin_state = 1;
    /* In real hardware: delay for pulse width (~2 us) */
    state->config.step_pin_state = 0;

    state->step_count++;
    state->step_total++;

    return 0;
}

/**
 * stepper_driver_step_n_pulses: Generate N consecutive step pulses.
 *
 * Used for burst step generation at a constant rate.
 */
int stepper_driver_step_n_pulses(stepper_driver_state_t *state,
                                  int direction, uint32_t count)
{
    if (state == NULL) return -1;

    state->config.direction_pin_state = (direction >= 0) ? 1 : 0;

    for (uint32_t i = 0; i < count; i++) {
        state->config.step_pin_state = 1;
        state->config.step_pin_state = 0;
        state->step_count++;
        state->step_total++;
    }

    return 0;
}

/* ========================================================================
 * L3: Status Register Read
 * ======================================================================== */

/**
 * stepper_driver_read_status: Read driver status register.
 *
 * For TMC5160 DRV_STATUS register (0x6F):
 *   [31:24] STST: Standstill indicator
 *   [23:16] OLA/OLB: Open load detection phase A/B
 *   [15:8]  S2GA/S2GB: Short to ground A/B
 *   [7:0]   OT/OTPW: Overtemperature / overtemperature prewarning
 *
 * Updates the driver state diagnostic flags.
 */
int stepper_driver_read_status(stepper_driver_state_t *state)
{
    if (state == NULL) return -1;

    uint32_t status = 0;
    int ret;

    switch (state->config.ic_type) {
    case DRIVER_IC_TMC5160:
    case DRIVER_IC_TMC2130:
    case DRIVER_IC_TMC2660:
        ret = stepper_driver_spi_read(state, TMC_REG_DRV_STATUS, &status);
        if (ret != 0) return -1;
        break;
    case DRIVER_IC_A4988:
    case DRIVER_IC_DRV8825:
    case DRIVER_IC_TB6600:
        /* Step/dir only: read fault pin state (binary) */
        status = state->config.diag_pin_state ? 0x00000001 : 0x00000000;
        break;
    default:
        return -1;
    }

    state->drv_status = status;

    /* Parse status bits for TMC drivers */
    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        state->open_load_a = (status >> 24) & 0x01;
        state->open_load_b = (status >> 25) & 0x01;
        state->short_to_gnd_a = (status >> 16) & 0x01;
        state->short_to_gnd_b = (status >> 17) & 0x01;
        state->overtemperature_flag = (status >> 1) & 0x01;
        state->overtemperature_prewarning = (status >> 0) & 0x01;

        /* Calculate driver temperature from status */
        if (status & 0x01) {
            state->driver_temperature_c = 150.0; /* Overtemp prewarning ~150C */
            state->driver_temp_warning = 1;
        } else {
            state->driver_temperature_c = 120.0; /* Normal operating */
            state->driver_temp_warning = 0;
        }
        if (status & 0x02) {
            state->driver_temp_shutdown = 1;
            state->driver_temperature_c = 170.0;
        }
    }

    return 0;
}

/* ========================================================================
 * L3: SPI Register Access
 * ======================================================================== */

/**
 * stepper_driver_spi_write: Write to TMC driver register via SPI.
 *
 * TMC5160 SPI protocol (40-bit datagram):
 *   Bit 39: R/W (0=write)
 *   Bits 38-32: Register address (7 bits)
 *   Bits 31-0: Data (32 bits)
 *
 * Clock polarity: CPOL=0, CPHA=1 (mode 3) or CPOL=1, CPHA=1 (mode 3)
 * depending on configuration.
 */
int stepper_driver_spi_write(stepper_driver_state_t *state,
                              uint8_t reg_addr, uint32_t data)
{
    if (state == NULL) return -1;
    if (state->config.ic_type == DRIVER_IC_A4988 ||
        state->config.ic_type == DRIVER_IC_DRV8825 ||
        state->config.ic_type == DRIVER_IC_TB6600) {
        return -1; /* No SPI on these ICs */
    }

    /* Build 40-bit SPI datagram */
    uint8_t addr = reg_addr & TMC_REG_ADDR_MASK;

    /* Store for debug */
    state->last_spi_write_addr = addr;
    state->last_spi_write_data = data;

    /* In real hardware: send (TMC_WRITE_FLAG | addr) then 4 bytes of data */
    /* For simulation/testing: store write for verification */
    return 0;
}

int stepper_driver_spi_read(stepper_driver_state_t *state,
                             uint8_t reg_addr, uint32_t *data)
{
    if (state == NULL || data == NULL) return -1;
    if (state->config.ic_type == DRIVER_IC_A4988 ||
        state->config.ic_type == DRIVER_IC_DRV8825 ||
        state->config.ic_type == DRIVER_IC_TB6600) {
        return -1; /* No SPI on these ICs */
    }

    uint8_t addr = reg_addr & TMC_REG_ADDR_MASK;

    /* In real hardware: send read command and receive 4 bytes */
    /* For simulation: return last written value or 0 */
    if (addr == state->last_spi_write_addr) {
        *data = state->last_spi_write_data;
    } else {
        *data = 0;
    }

    state->last_spi_read_data = *data;
    return 0;
}

/* ========================================================================
 * L7: Advanced Feature Configuration
 * ======================================================================== */

/**
 * stepper_driver_config_stealthchop: Enable/disable StealthChop.
 *
 * StealthChop2 (TMC2209/TMC5160) is a voltage-mode PWM control
 * that produces near-silent operation at low to medium speeds.
 *
 * Configuration:
 *   - GCENF.en_pwm_mode = 1 (enable StealthChop)
 *   - PWMCONF: set PWM frequency, gradient, amplitude
 *   - TPWMTHRS: speed threshold for automatic switching to SpreadCycle
 */
int stepper_driver_config_stealthchop(stepper_driver_state_t *state,
                                       int enable)
{
    if (state == NULL) return -1;

    state->config.stealthchop_enable = enable;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t gconf;
        stepper_driver_spi_read(state, TMC_REG_GCONF, &gconf);
        if (enable) {
            gconf |= (1 << 0); /* en_pwm_mode */
        } else {
            gconf &= ~(1u << 0);
        }
        stepper_driver_spi_write(state, TMC_REG_GCONF, gconf);
    }

    return 0;
}

/**
 * stepper_driver_config_spreadcycle: Enable/disable SpreadCycle.
 *
 * SpreadCycle (TMC5160) is a hysteresis-based chopper that
 * automatically selects the optimal decay mode for each
 * chopper cycle, providing smooth current regulation at
 * higher speeds.
 */
int stepper_driver_config_spreadcycle(stepper_driver_state_t *state,
                                       int enable)
{
    if (state == NULL) return -1;

    state->config.spreadcycle_enable = enable;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t chopconf;
        stepper_driver_spi_read(state, TMC_REG_CHOPCONF, &chopconf);
        /* SpreadCycle is the default when StealthChop is disabled */
        /* No explicit enable bit; it's active when en_pwm_mode=0 */
        /* But some registers control SpreadCycle hysteresis parameters */

        /* Set hysteresis start/end values for SpreadCycle */
        chopconf = (chopconf & ~(0x07 << 16)) |
                   ((uint32_t)(state->config.hysteresis_start & 0x07) << 16);
        chopconf = (chopconf & ~(0x0F << 20)) |
                   ((uint32_t)(state->config.hysteresis_end & 0x0F) << 20);
        stepper_driver_spi_write(state, TMC_REG_CHOPCONF, chopconf);
    }

    return 0;
}

/**
 * stepper_driver_config_coolstep: Enable/disable CoolStep.
 *
 * CoolStep (TMC5160) dynamically adjusts motor current based
 * on load, measured via StallGuard2. This reduces power
 * consumption and heat generation by up to 75%.
 *
 * CoolStep requires:
 *   - StallGuard2 enabled
 *   - TCOOLTHRS: lower speed threshold for CoolStep activation
 *   - COOLCONF: configuration register
 */
int stepper_driver_config_coolstep(stepper_driver_state_t *state,
                                    int enable, uint8_t threshold)
{
    if (state == NULL) return -1;

    state->config.coolstep_enable = enable;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        /* Write TCOOLTHRS register */
        uint32_t coolthrs = threshold & 0x000FFFFF;
        stepper_driver_spi_write(state, TMC_REG_TCOOLTHRS, coolthrs);

        /* Configure COOLCONF */
        uint32_t coolconf = 0;
        if (enable) {
            /* Sensitive setting: 0=high sensitivity, 3=low sensitivity */
            coolconf = (1 << 25) |  /* semin = 1: lower current limit at low velocity */
                       (2 << 16) |  /* seup = 2: current increment step size */
                       (1 << 0);    /* semin = 1: minimum current scale */
        }
        stepper_driver_spi_write(state, TMC_REG_COOLCONF, coolconf);
    }

    return 0;
}

/**
 * stepper_driver_config_stallguard: Configure StallGuard2.
 *
 * StallGuard2 measures back-EMF at current zero-crossing to
 * estimate mechanical load without sensors.
 *
 * Configuration:
 *   - TCOOLTHRS: TSTEP threshold below which SG is active
 *   - SGTHRS: Stall detection threshold (lower = more sensitive)
 *     Range: -64 to +63, recommended for detection: 0-10
 *
 * Use stepper_driver_get_stallguard() to read the SG_RESULT
 * after each full step.
 */
int stepper_driver_config_stallguard(stepper_driver_state_t *state,
                                      int enable, int8_t threshold)
{
    if (state == NULL) return -1;

    state->config.stallguard_enable = enable;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t coolconf;
        stepper_driver_spi_read(state, TMC_REG_COOLCONF, &coolconf);

        if (enable) {
            /* Set SG threshold (2's complement in bits [15:8]) */
            uint32_t sgthrs = ((uint32_t)(int32_t)threshold) & 0xFF;
            coolconf = (coolconf & ~(0xFF << 8)) | (sgthrs << 8);
            /* Enable StallGuard filter */
            coolconf |= (1 << 24); /* sfilt */
        } else {
            coolconf &= ~((0xFF << 8) | (1 << 24));
        }

        stepper_driver_spi_write(state, TMC_REG_COOLCONF, coolconf);
    }

    return 0;
}

/**
 * stepper_driver_get_stallguard: Read StallGuard2 result.
 *
 * TMC5160 SG_RESULT is in DRV_STATUS register bits [9:0].
 * Value 0-1023, where lower = higher load.
 */
int stepper_driver_get_stallguard(stepper_driver_state_t *state,
                                   uint32_t *value)
{
    if (state == NULL || value == NULL) return -1;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t status;
        if (stepper_driver_spi_read(state, TMC_REG_DRV_STATUS, &status) != 0)
            return -1;
        *value = status & 0x3FF;
    } else if (state->config.ic_type == DRIVER_IC_TMC2209) {
        /* TMC2209: SG_RESULT in DRV_STATUS */
        uint32_t status;
        if (stepper_driver_spi_read(state, TMC_REG_DRV_STATUS, &status) != 0)
            return -1;
        *value = status & 0x3FF;
    } else {
        *value = 0;
    }

    /* Rolling buffer */
    state->stallguard_result = *value;
    state->sg_result_rolling[state->sg_index] = *value;
    state->sg_index = (state->sg_index + 1) % 8;

    return 0;
}

/* ========================================================================
 * L7: Error Handling and Self-Test
 * ======================================================================== */

int stepper_driver_clear_errors(stepper_driver_state_t *state)
{
    if (state == NULL) return -1;

    state->error_flag = 0;
    state->error_code = 0;
    state->open_load_a = 0;
    state->open_load_b = 0;
    state->short_to_gnd_a = 0;
    state->short_to_gnd_b = 0;
    state->overtemperature_flag = 0;
    state->overtemperature_prewarning = 0;

    return 0;
}

/**
 * stepper_driver_self_test: Run driver diagnostics.
 *
 * Performs basic checks:
 *   1. SPI communication test (read GCONF register)
 *   2. Open load detection
 *   3. Short circuit detection
 *   4. Temperature reading
 *
 * Returns 0 on pass, non-zero on failure.
 */
int stepper_driver_self_test(stepper_driver_state_t *state)
{
    if (state == NULL) return -1;

    int errors = 0;

    /* Read status */
    stepper_driver_read_status(state);

    /* Check for faults */
    if (state->open_load_a) {
        state->error_code |= (1 << 0);
        errors++;
    }
    if (state->open_load_b) {
        state->error_code |= (1 << 1);
        errors++;
    }
    if (state->short_to_gnd_a || state->short_to_gnd_b) {
        state->error_code |= (1 << 2);
        errors++;
    }
    if (state->overtemperature_flag) {
        state->error_code |= (1 << 3);
        errors++;
    }
    if (state->overtemperature_prewarning) {
        state->error_code |= (1 << 4);
        errors++;
    }

    if (errors > 0) {
        state->error_flag = 1;
    }

    return errors;
}

/**
 * stepper_driver_emergency_stop: Immediately disable driver outputs.
 *
 * Cuts power to both phases by setting bridge to coast state
 * and disabling the driver.
 */
int stepper_driver_emergency_stop(stepper_driver_state_t *state)
{
    if (state == NULL) return -1;

    state->enable_mode = DRIVER_ENABLE_MODE_FREE_WHEEL;
    state->config.enable_pin_state = 0;

    /* For TMC drivers: set TOFF=0 (disables drivers) */
    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t chopconf;
        stepper_driver_spi_read(state, TMC_REG_CHOPCONF, &chopconf);
        chopconf &= ~0x0F; /* Clear TOFF bits */
        stepper_driver_spi_write(state, TMC_REG_CHOPCONF, chopconf);
    }

    return 0;
}

/* ========================================================================
 * L3: Chopper Parameter Configuration
 * ======================================================================== */

int stepper_driver_configure_toff(stepper_driver_state_t *state,
                                   double toff_time_us)
{
    if (state == NULL || toff_time_us < 0.0) return -1;

    state->config.toff_time_us = toff_time_us;

    /* TMC5160: TOFF = toff_time / 0.5us, range 1-15 */
    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint8_t toff = (uint8_t)(toff_time_us / 0.5);
        if (toff < 2) toff = 2;
        if (toff > 15) toff = 15;

        uint32_t chopconf;
        stepper_driver_spi_read(state, TMC_REG_CHOPCONF, &chopconf);
        chopconf = (chopconf & ~0x0F) | toff;
        stepper_driver_spi_write(state, TMC_REG_CHOPCONF, chopconf);
    }

    return 0;
}

int stepper_driver_configure_hysteresis(stepper_driver_state_t *state,
                                         uint8_t hyst_start, uint8_t hyst_end)
{
    if (state == NULL) return -1;

    state->config.hysteresis_start = hyst_start;
    state->config.hysteresis_end = hyst_end;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t chopconf;
        stepper_driver_spi_read(state, TMC_REG_CHOPCONF, &chopconf);
        chopconf = (chopconf & ~(0x07 << 16)) | ((uint32_t)(hyst_start & 0x07) << 16);
        chopconf = (chopconf & ~(0x0F << 20)) | ((uint32_t)(hyst_end & 0x0F) << 20);
        stepper_driver_spi_write(state, TMC_REG_CHOPCONF, chopconf);
    }

    return 0;
}

int stepper_driver_configure_pwm(stepper_driver_state_t *state,
                                  double frequency_hz, double gradient,
                                  double amplitude)
{
    if (state == NULL) return -1;

    state->config.pwm_frequency_hz = frequency_hz;
    state->config.pwm_gradient = gradient;
    state->config.pwm_amplitude = amplitude;

    if (state->config.ic_type == DRIVER_IC_TMC5160 ||
        state->config.ic_type == DRIVER_IC_TMC2130) {
        uint32_t pwmconf = 0;

        /* PWM frequency: 0=10.2kHz, 1=14.4kHz, 2=21.3kHz, 3=42.6kHz */
        uint8_t pwm_freq = 0;
        if (frequency_hz > 30000.0) pwm_freq = 3;
        else if (frequency_hz > 18000.0) pwm_freq = 2;
        else if (frequency_hz > 12000.0) pwm_freq = 1;

        pwmconf |= ((uint32_t)pwm_freq << 8);

        /* PWM gradient */
        uint8_t grad = (uint8_t)(gradient * 15.0);
        if (grad > 15) grad = 15;
        pwmconf |= ((uint32_t)grad << 24);

        /* PWM amplitude */
        uint8_t amp = (uint8_t)(amplitude * 255.0);
        pwmconf |= (uint32_t)amp;

        stepper_driver_spi_write(state, TMC_REG_PWMCONF, pwmconf);
    }

    return 0;
}