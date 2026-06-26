/**
 * @file profile_generator.c
 * @brief Real-Time Motion Profile Generator — Online Trajectory Execution
 *
 * Implements the cycle-by-cycle trajectory generator used in real-time
 * servo control loops. Maintains state, handles phase transitions, and
 * provides multi-axis coordination.
 *
 * Knowledge Coverage:
 *   L2 — Real-time trajectory generation concept
 *   L3 — Generator state machine with phase transitions
 *   L5 — Feed-forward setpoint generation for servo loops
 *   L6 — Multi-axis time-coordinated motion (CNC contouring)
 *
 * Course Alignment:
 *   MIT 2.171: Digital Control; CMU 24-677: Advanced Control Systems
 *   Stanford AA272: GNSS & Navigation
 */

#include "profile_generator.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* =========================================================================
 * L2 — Generator Initialization
 * ========================================================================= */

void mp_gen_init(mp_profile_generator_t *gen) {
    if (gen == NULL) return;
    memset(gen, 0, sizeof(*gen));
    gen->status = MP_STATUS_IDLE;
    gen->is_running = 0;
    gen->velocity_override = 1.0;  /* Default: 100% of profile velocity */
    gen->accel_override = 1.0;
    gen->override_active = 0;
}

/* =========================================================================
 * L2 — Profile Loading
 * ========================================================================= */

mp_result_code_t mp_gen_load_trap(mp_profile_generator_t *gen,
                                    mp_trap_profile_t *profile) {
    if (gen == NULL) return MP_ERR_NULL_POINTER;
    if (profile == NULL) return MP_ERR_NULL_POINTER;
    if (!profile->is_computed) return MP_ERR_PROFILE_INCOMPLETE;

    gen->trap_profile = profile;
    gen->scurve_profile = NULL;
    gen->active_type = MP_TYPE_TRAPEZOIDAL;
    gen->elapsed_time = 0.0;
    gen->cycle_count = 0;
    gen->is_running = 1;
    gen->status = MP_STATUS_ACCEL;

    /* Initialize setpoints */
    memset(&gen->setpoint, 0, sizeof(gen->setpoint));
    gen->setpoint.position = profile->start_position;
    gen->setpoint.velocity = profile->start_velocity;
    memset(&gen->prev_setpoint, 0, sizeof(gen->prev_setpoint));

    gen->position_error_cum = 0.0;
    return MP_OK;
}

mp_result_code_t mp_gen_load_scurve(mp_profile_generator_t *gen,
                                      mp_scurve_profile_t *profile) {
    if (gen == NULL) return MP_ERR_NULL_POINTER;
    if (profile == NULL) return MP_ERR_NULL_POINTER;
    if (!profile->is_computed) return MP_ERR_PROFILE_INCOMPLETE;

    gen->trap_profile = NULL;
    gen->scurve_profile = profile;
    gen->active_type = MP_TYPE_SCURVE;
    gen->elapsed_time = 0.0;
    gen->cycle_count = 0;
    gen->is_running = 1;
    gen->status = MP_STATUS_ACCEL;

    memset(&gen->setpoint, 0, sizeof(gen->setpoint));
    gen->setpoint.position = profile->start_position;
    gen->setpoint.velocity = profile->start_velocity;
    memset(&gen->prev_setpoint, 0, sizeof(gen->prev_setpoint));

    gen->position_error_cum = 0.0;
    return MP_OK;
}

/* =========================================================================
 * L3 — Cycle-by-Cycle Update
 * ========================================================================= */

mp_result_code_t mp_gen_update(mp_profile_generator_t *gen,
                                 double dt,
                                 mp_trajectory_point_t *output) {
    if (gen == NULL || output == NULL) return MP_ERR_NULL_POINTER;
    if (!gen->is_running) return MP_ERR_NOT_INITIALIZED;

    /* Clamp negative dt */
    if (dt < 0.0) dt = 0.0;

    /* Save previous setpoint */
    gen->prev_setpoint = gen->setpoint;

    /* Advance time */
    double t = gen->elapsed_time + dt;

    /* Check for profile completion */
    double t_total = 0.0;
    int done = 0;

    if (gen->active_type == MP_TYPE_TRAPEZOIDAL && gen->trap_profile != NULL) {
        t_total = gen->trap_profile->t_total;
        if (t >= t_total) {
            t = t_total;
            done = 1;
        }

        /* Evaluate profile */
        mp_trajectory_point_t raw = mp_trap_evaluate(gen->trap_profile, t);

        /* Apply overrides if active */
        if (gen->override_active) {
            raw.velocity *= gen->velocity_override;
            raw.acceleration *= gen->accel_override;
        }

        gen->setpoint = raw;
        gen->status = (done) ? MP_STATUS_COMPLETE : MP_STATUS_ACCEL;

    } else if (gen->active_type == MP_TYPE_SCURVE && gen->scurve_profile != NULL) {
        t_total = gen->scurve_profile->t_total;
        if (t >= t_total) {
            t = t_total;
            done = 1;
        }

        mp_trajectory_point_t raw = mp_scurve_evaluate(gen->scurve_profile, t);

        if (gen->override_active) {
            raw.velocity *= gen->velocity_override;
            raw.acceleration *= gen->accel_override;
        }

        gen->setpoint = raw;
        gen->status = (done) ? MP_STATUS_COMPLETE : MP_STATUS_ACCEL;

    } else {
        return MP_ERR_NOT_INITIALIZED;
    }

    gen->elapsed_time = t;
    gen->cycle_count++;
    gen->cycle_time_actual = dt;

    /* Compute tracking error (position only) */
    double pos_error = output->position - gen->setpoint.position;
    gen->position_error_cum += pos_error;

    /* Copy to output */
    *output = gen->setpoint;

    if (done) {
        gen->is_running = 0;
        return MP_OK;  /* Generator completed successfully; check mp_gen_is_done() */
    }

    return MP_OK;
}

/* =========================================================================
 * L5 — Velocity and Acceleration Override
 * ========================================================================= */

void mp_gen_set_velocity_override(mp_profile_generator_t *gen, double factor) {
    if (gen == NULL) return;
    if (factor < 0.0) factor = 0.0;
    gen->velocity_override = factor;
    gen->override_active = (fabs(factor - 1.0) > 1e-9);
}

void mp_gen_set_accel_override(mp_profile_generator_t *gen, double factor) {
    if (gen == NULL) return;
    if (factor < 0.0) factor = 0.0;
    gen->accel_override = factor;
    gen->override_active = gen->override_active || (fabs(factor - 1.0) > 1e-9);
}

/* =========================================================================
 * L3 — Status Queries
 * ========================================================================= */

int mp_gen_is_done(const mp_profile_generator_t *gen) {
    if (gen == NULL) return 1;
    return (!gen->is_running) || (gen->status == MP_STATUS_COMPLETE);
}

double mp_gen_time_remaining(const mp_profile_generator_t *gen) {
    if (gen == NULL || !gen->is_running) return 0.0;

    double t_total = 0.0;
    if (gen->active_type == MP_TYPE_TRAPEZOIDAL && gen->trap_profile != NULL) {
        t_total = gen->trap_profile->t_total;
    } else if (gen->active_type == MP_TYPE_SCURVE && gen->scurve_profile != NULL) {
        t_total = gen->scurve_profile->t_total;
    }

    double rem = t_total - gen->elapsed_time;
    return (rem > 0.0) ? rem : 0.0;
}

double mp_gen_progress(const mp_profile_generator_t *gen) {
    if (gen == NULL || !gen->is_running) return 1.0;

    double t_total = 0.0;
    if (gen->active_type == MP_TYPE_TRAPEZOIDAL && gen->trap_profile != NULL) {
        t_total = gen->trap_profile->t_total;
    } else if (gen->active_type == MP_TYPE_SCURVE && gen->scurve_profile != NULL) {
        t_total = gen->scurve_profile->t_total;
    }

    if (t_total <= 0.0) return 1.0;
    double prog = gen->elapsed_time / t_total;
    if (prog > 1.0) prog = 1.0;
    return prog;
}

void mp_gen_stop(mp_profile_generator_t *gen) {
    if (gen == NULL) return;
    gen->is_running = 0;
    gen->status = MP_STATUS_STOPPED;
}

void mp_gen_reset(mp_profile_generator_t *gen) {
    if (gen == NULL) return;
    mp_gen_init(gen);
}

/* =========================================================================
 * L6 — Multi-Axis Coordinated Generator
 * ========================================================================= */

void mp_multi_axis_init(mp_multi_axis_generator_t *gen,
                         mp_profile_generator_t *per_axis,
                         int num_axes) {
    if (gen == NULL) return;
    memset(gen, 0, sizeof(*gen));
    gen->axes = per_axis;
    gen->num_axes = num_axes;
    gen->common_time = 0.0;
    gen->all_done = 0;
    gen->sync_tolerance = 0.001;  /* 1 ms default */
}

mp_result_code_t mp_multi_axis_update(mp_multi_axis_generator_t *gen,
                                        double dt,
                                        mp_trajectory_point_t *outputs) {
    if (gen == NULL || outputs == NULL) return MP_ERR_NULL_POINTER;
    if (gen->num_axes <= 0) return MP_ERR_NOT_INITIALIZED;

    gen->common_time += dt;

    mp_result_code_t overall = MP_OK;
    int all_done_count = 0;

    for (int i = 0; i < gen->num_axes; i++) {
        mp_result_code_t ret = mp_gen_update(&gen->axes[i], dt, &outputs[i]);
        if (mp_gen_is_done(&gen->axes[i])) {
            all_done_count++;
        }
        if (ret != MP_OK) {
            overall = ret;
        }
    }

    if (all_done_count == gen->num_axes) {
        gen->all_done = 1;
    }

    return overall;
}

mp_result_code_t mp_multi_axis_load_trap(mp_multi_axis_generator_t *gen,
                                           mp_trap_profile_t *profiles) {
    if (gen == NULL || profiles == NULL) return MP_ERR_NULL_POINTER;
    if (gen->num_axes <= 0) return MP_ERR_NOT_INITIALIZED;

    /* Check time consistency */
    double t_ref = profiles[0].t_total;
    for (int i = 1; i < gen->num_axes; i++) {
        if (fabs(profiles[i].t_total - t_ref) > gen->sync_tolerance) {
            return MP_ERR_CONSTRAINT_VIOLATION;
        }
    }

    /* Load all profiles */
    for (int i = 0; i < gen->num_axes; i++) {
        mp_result_code_t ret = mp_gen_load_trap(&gen->axes[i], &profiles[i]);
        if (ret != MP_OK) return ret;
    }

    gen->common_time = 0.0;
    gen->all_done = 0;
    return MP_OK;
}

mp_result_code_t mp_multi_axis_load_scurve(mp_multi_axis_generator_t *gen,
                                             mp_scurve_profile_t *profiles) {
    if (gen == NULL || profiles == NULL) return MP_ERR_NULL_POINTER;
    if (gen->num_axes <= 0) return MP_ERR_NOT_INITIALIZED;

    double t_ref = profiles[0].t_total;
    for (int i = 1; i < gen->num_axes; i++) {
        if (fabs(profiles[i].t_total - t_ref) > gen->sync_tolerance) {
            return MP_ERR_CONSTRAINT_VIOLATION;
        }
    }

    for (int i = 0; i < gen->num_axes; i++) {
        mp_result_code_t ret = mp_gen_load_scurve(&gen->axes[i], &profiles[i]);
        if (ret != MP_OK) return ret;
    }

    gen->common_time = 0.0;
    gen->all_done = 0;
    return MP_OK;
}

/* =========================================================================
 * L6 — Time Alignment for Multi-Axis Trapezoidal Profiles
 * ========================================================================= */

mp_result_code_t mp_multi_axis_time_align_trap(
    mp_trap_profile_t *profiles, int num_axes, double *aligned_time) {
    if (profiles == NULL || aligned_time == NULL || num_axes <= 0) {
        return MP_ERR_NULL_POINTER;
    }

    /* Find the slowest axis (longest t_total) */
    double t_max = 0.0;
    for (int i = 0; i < num_axes; i++) {
        if (!profiles[i].is_computed) return MP_ERR_PROFILE_INCOMPLETE;
        if (profiles[i].t_total > t_max) {
            t_max = profiles[i].t_total;
        }
    }

    if (t_max <= 0.0) return MP_ERR_CONSTRAINT_VIOLATION;

    /* For time alignment, we scale the faster profiles by reducing
     * velocity and acceleration proportionally:
     *
     *   v_max_new = v_max * (t_original / t_max)
     *   a_max_new = a_max * (t_original / t_max)²
     *
     * This preserves the shape while extending the time.
     */
    for (int i = 0; i < num_axes; i++) {
        double ratio = profiles[i].t_total / t_max;
        if (ratio < 1.0) {
            double v_max_orig = profiles[i].velocity_max;
            double a_orig = profiles[i].acceleration;
            double d_orig = profiles[i].deceleration;

            profiles[i].velocity_max = v_max_orig * ratio;
            profiles[i].acceleration = a_orig * ratio * ratio;
            profiles[i].deceleration = d_orig * ratio * ratio;

            /* Recompute with new limits */
            mp_trap_compute(&profiles[i]);

            /* Verify time is now aligned (within tolerance) */
            if (fabs(profiles[i].t_total - t_max) > 0.001) {
                /* Further adjustment needed — iterate */
                profiles[i].velocity_max = v_max_orig * ratio;
                /* Keep one more iteration simple */
                mp_trap_compute(&profiles[i]);
            }
        }
    }

    *aligned_time = t_max;
    return MP_OK;
}

mp_result_code_t mp_multi_axis_time_align_scurve(
    mp_scurve_profile_t *profiles, int num_axes, double *aligned_time) {
    if (profiles == NULL || aligned_time == NULL || num_axes <= 0) {
        return MP_ERR_NULL_POINTER;
    }

    double t_max = 0.0;
    for (int i = 0; i < num_axes; i++) {
        if (!profiles[i].is_computed) return MP_ERR_PROFILE_INCOMPLETE;
        if (profiles[i].t_total > t_max) {
            t_max = profiles[i].t_total;
        }
    }

    if (t_max <= 0.0) return MP_ERR_CONSTRAINT_VIOLATION;

    for (int i = 0; i < num_axes; i++) {
        double ratio = profiles[i].t_total / t_max;
        if (ratio < 1.0) {
            double v_max_orig = profiles[i].velocity_max;
            double a_max_orig = profiles[i].acceleration_max;
            double j_max_orig = profiles[i].jerk_max;

            profiles[i].velocity_max = v_max_orig * ratio;
            profiles[i].acceleration_max = a_max_orig * ratio * ratio;
            profiles[i].deceleration_max = profiles[i].acceleration_max;
            profiles[i].jerk_max = j_max_orig * ratio * ratio * ratio;

            mp_scurve_compute(&profiles[i]);
        }
    }

    *aligned_time = t_max;
    return MP_OK;
}

int mp_multi_axis_is_done(const mp_multi_axis_generator_t *gen) {
    if (gen == NULL) return 1;
    return gen->all_done;
}

void mp_multi_axis_stop(mp_multi_axis_generator_t *gen) {
    if (gen == NULL) return;
    for (int i = 0; i < gen->num_axes; i++) {
        mp_gen_stop(&gen->axes[i]);
    }
    gen->all_done = 1;
}
