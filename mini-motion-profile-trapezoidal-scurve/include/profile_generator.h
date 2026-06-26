/**
 * @file profile_generator.h
 * @brief Real-Time Motion Profile Generator — Online Trajectory Execution
 *
 * Provides real-time profile generation for servo control loops. The generator
 * maintains state across control cycles and evaluates the trajectory at each
 * sample time, producing position, velocity, acceleration, and jerk setpoints.
 *
 * Reference:
 *   Lorenz, R.D. & Schmidt, P.B. (1989). "Synchronized Motion Control for
 *     Process Automation." IEEE IAS Annual Meeting.
 *   Koren, Y. (1980). "Cross-Coupled Biaxial Computer Control for Manufacturing
 *     Systems." ASME Journal of Dynamic Systems.
 *   Suh, S.H. et al. (2008). Theory and Design of CNC Systems, Ch. 3-4.
 *
 * Knowledge Coverage:
 *   L2 — Real-time trajectory generation concept
 *   L3 — Generator state machine, cycle-by-cycle update
 *   L5 — Feed-forward command generation for servo loops
 *   L6 — Multi-axis synchronization via common time base
 *
 * Course Alignment:
 *   MIT 2.171: Digital Control; CMU 24-677: Advanced Control Systems
 *   Stanford AA272: GNSS & Navigation; Berkeley EE C128: Mechatronics
 */

#ifndef PROFILE_GENERATOR_H
#define PROFILE_GENERATOR_H

#include "profile_types.h"
#include "motion_constraints.h"
#include "trapezoidal_profile.h"
#include "scurve_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 — Real-Time Generator Structure
 * ========================================================================= */

/**
 * Motion profile generator — real-time state machine that produces
 * trajectory setpoints at each control cycle.
 *
 * Usage pattern (per control cycle):
 *   1. Call mp_gen_set_profile() to load a computed profile
 *   2. Each cycle: mp_gen_update(generator, dt, &setpoints)
 *   3. Use setpoints as feed-forward to servo PID loop
 *   4. When mp_gen_is_done(): stop or load next profile
 */
typedef struct {
    /* --- Active profile references --- */
    mp_trap_profile_t  *trap_profile;    /**< Current trapezoidal profile (or NULL) */
    mp_scurve_profile_t *scurve_profile; /**< Current S-curve profile (or NULL) */
    mp_profile_type_t    active_type;

    /* --- Generator state --- */
    double elapsed_time;          /**< Time since profile start [s] */
    double cycle_count;           /**< Number of update cycles executed */
    mp_profile_status_t status;
    int is_running;

    /* --- Last computed setpoints (output) --- */
    mp_trajectory_point_t setpoint;  /**< Most recent setpoint */
    mp_trajectory_point_t prev_setpoint; /**< Previous setpoint (for derivative) */

    /* --- Limits for override --- */
    double velocity_override;     /**< 0 = no override, >0 = override v_max */
    double accel_override;        /**< 0 = no override, >0 = override a_max */
    int override_active;

    /* --- Diagnostics --- */
    double cycle_time_actual;     /**< Measured cycle time [s] */
    double position_error_cum;    /**< Cumulative tracking error [units] */
} mp_profile_generator_t;

/* =========================================================================
 * L2 — Generator Lifecycle API
 * ========================================================================= */

/**
 * Initialize a profile generator. Must be called before any other function.
 */
void mp_gen_init(mp_profile_generator_t *gen);

/**
 * Load a computed trapezoidal profile into the generator.
 * The profile must have been computed with mp_trap_compute() first.
 * The generator does NOT copy the profile — it stores a pointer.
 * Caller must ensure the profile remains valid during generation.
 *
 * Returns MP_OK on success.
 */
mp_result_code_t mp_gen_load_trap(mp_profile_generator_t *gen,
                                    mp_trap_profile_t *profile);

/**
 * Load a computed S-curve profile into the generator.
 */
mp_result_code_t mp_gen_load_scurve(mp_profile_generator_t *gen,
                                      mp_scurve_profile_t *profile);

/**
 * Execute one update cycle of the generator.
 *
 * @param gen     The profile generator
 * @param dt      Time step for this cycle [s]
 * @param output  Output trajectory point (position, velocity, acceleration, jerk)
 * @return        MP_OK if running normally, MP_STATUS_COMPLETE if profile finished
 *
 * The generator automatically handles:
 *   - Phase transitions (switching between accel/cruise/decel)
 *   - Profile completion detection
 *   - On-the-fly velocity/acceleration override (if enabled)
 *
 * For servo control integration:
 *   output->position is the position setpoint (feed-forward)
 *   output->velocity is the velocity setpoint (feed-forward + PID input)
 *   output->acceleration is the acceleration feed-forward term
 */
mp_result_code_t mp_gen_update(mp_profile_generator_t *gen,
                                 double dt,
                                 mp_trajectory_point_t *output);

/**
 * Set velocity override factor.
 *
 * @param factor  Velocity multiplier (0.0 = stop, 0.5 = half speed, 1.0 = normal, 2.0 = double)
 *                Setting factor=0 effectively pauses the profile.
 *                factor < 0 is invalid and clamped to 0.
 */
void mp_gen_set_velocity_override(mp_profile_generator_t *gen, double factor);

/**
 * Set acceleration override factor.
 * Useful for limiting jerk/acceleration during delicate operations.
 */
void mp_gen_set_accel_override(mp_profile_generator_t *gen, double factor);

/**
 * Check if the profile generation is complete.
 * Returns 1 if the profile has finished (elapsed_time >= total_time).
 */
int mp_gen_is_done(const mp_profile_generator_t *gen);

/**
 * Get remaining time in the current profile [s].
 * Returns 0 if idle or complete.
 */
double mp_gen_time_remaining(const mp_profile_generator_t *gen);

/**
 * Get progress as a fraction [0.0, 1.0].
 * 0.0 = not started, 1.0 = complete.
 */
double mp_gen_progress(const mp_profile_generator_t *gen);

/**
 * Stop the generator immediately.
 * Sets status to STOPPED. Does NOT command the axis to decelerate —
 * the caller is responsible for handling the stop transition safely.
 */
void mp_gen_stop(mp_profile_generator_t *gen);

/**
 * Reset the generator to initial state.
 */
void mp_gen_reset(mp_profile_generator_t *gen);

/* =========================================================================
 * L3 — Multi-Axis Synchronized Generator
 * ========================================================================= */

/**
 * Multi-axis profile generator for coordinated motion.
 * Ensures all axes start simultaneously and share a common time base.
 *
 * This is the foundation for:
 *   - CNC contouring (2-5 axes)
 *   - Robot arm trajectory (6+ axes)
 *   - Pick-and-place with synchronized conveyors
 */
typedef struct {
    mp_profile_generator_t *axes;   /**< Array of per-axis generators */
    int num_axes;                   /**< Number of axes */
    double common_time;             /**< Common elapsed time across all axes */
    int all_done;                   /**< 1 when all axes complete */
    double sync_tolerance;          /**< Max allowed time discrepancy [s] */
} mp_multi_axis_generator_t;

/**
 * Initialize a multi-axis generator.
 *
 * @param gen         Multi-axis generator to initialize
 * @param per_axis    Array of num_axes pre-initialized per-axis generators
 * @param num_axes    Number of coordinated axes
 */
void mp_multi_axis_init(mp_multi_axis_generator_t *gen,
                         mp_profile_generator_t *per_axis,
                         int num_axes);

/**
 * Update all axes with a common time step.
 * The slowest axis determines the actual time step applied to all axes.
 *
 * This implements time-coordinated motion — all axes share the same clock
 * even if individual profiles have different total durations. Axes that finish
 * early hold their final position until all axes are complete.
 */
mp_result_code_t mp_multi_axis_update(mp_multi_axis_generator_t *gen,
                                        double dt,
                                        mp_trajectory_point_t *outputs);

/**
 * Load a coordinated set of trapezoidal profiles.
 * All profiles must have the same t_total for strict coordination.
 *
 * If times differ, the function returns MP_ERR_CONSTRAINT_VIOLATION.
 * Use mp_multi_axis_time_align() to automatically align profiles.
 */
mp_result_code_t mp_multi_axis_load_trap(mp_multi_axis_generator_t *gen,
                                           mp_trap_profile_t *profiles);

/**
 * Load a coordinated set of S-curve profiles.
 */
mp_result_code_t mp_multi_axis_load_scurve(mp_multi_axis_generator_t *gen,
                                             mp_scurve_profile_t *profiles);

/**
 * Time-align multiple profiles by scaling the slowest axis.
 * All profiles are time-scaled so they share a common total time.
 *
 * @param profiles    Array of axis profiles
 * @param num_axes    Number of axes
 * @param aligned_time Output: the common total time for all axes [s]
 * @return            MP_OK if alignment succeeded
 *
 * Algorithm: find the maximum t_total among all profiles, then
 * time-scale the faster profiles by reducing their velocity/acceleration
 * proportionally.
 */
mp_result_code_t mp_multi_axis_time_align_trap(
    mp_trap_profile_t *profiles, int num_axes, double *aligned_time);

mp_result_code_t mp_multi_axis_time_align_scurve(
    mp_scurve_profile_t *profiles, int num_axes, double *aligned_time);

/**
 * Check if all axes in the multi-axis generator are done.
 */
int mp_multi_axis_is_done(const mp_multi_axis_generator_t *gen);

/**
 * Emergency stop — stop all axes, preserving their current state.
 * The caller is responsible for deceleration.
 */
void mp_multi_axis_stop(mp_multi_axis_generator_t *gen);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_GENERATOR_H */
