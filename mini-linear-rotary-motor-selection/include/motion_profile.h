/**
 * @file    motion_profile.h
 * @brief   Motion Profile Definitions and Operations -- L3/L5
 *
 * Motion profiles define position, velocity, acceleration over time for
 * point-to-point moves. This header covers trapezoidal, S-curve, and
 * custom multi-segment profiles essential for motor sizing.
 *
 * Knowledge Mapping:
 *   L3 (Engineering Structures):
 *     - Trapezoidal velocity profile (accel, cruise, decel phases)
 *     - Triangular profile (no cruise, pure accel-decel)
 *     - S-curve profile (jerk-limited, 7-segment)
 *     - Motion segment data structure
 *     - Time-optimal vs energy-optimal profiles
 *   L5 (Algorithms):
 *     - Profile parameter computation from distance, vmax, amax
 *     - Jerk-limited trajectory generation
 *     - RMS velocity for motor heating estimation
 *     - Position/velocity/acceleration at time t along profile
 *
 * References:
 *   "Trajectory Planning for Automatic Machines and Robots" -- Biagiotti & Melchiorri (2008)
 *   "Control of Robot Manipulators in Joint Space" -- Kelly, Santibanez, Loria (2005)
 */

#ifndef MOTION_PROFILE_H
#define MOTION_PROFILE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L3 -- Motion Profile Types
 * ========================================================================= */

typedef enum {
    PROFILE_TYPE_NONE          = 0,
    PROFILE_TYPE_TRIANGULAR    = 1,  /** Pure accel-decel, no cruise */
    PROFILE_TYPE_TRAPEZOIDAL   = 2,  /** Accel-cruise-decel symmetric */
    PROFILE_TYPE_TRAPEZOIDAL_ASYMMETRIC = 3, /** Asymmetric accel/decel rates */
    PROFILE_TYPE_S_CURVE       = 4,  /** Jerk-limited 7-segment profile */
    PROFILE_TYPE_S_CURVE_SMOOTH = 5  /** Continuous jerk derivative (snap-limited) */
} motion_profile_type_t;

typedef enum {
    PROFILE_PHASE_IDLE         = 0,
    PROFILE_PHASE_JERK_UP      = 1,  /** S-curve: increasing acceleration */
    PROFILE_PHASE_CONST_ACCEL  = 2,  /** Constant acceleration */
    PROFILE_PHASE_JERK_DOWN    = 3,  /** S-curve: decreasing acceleration to cruise */
    PROFILE_PHASE_CONST_VEL    = 4,  /** Constant velocity (cruise) */
    PROFILE_PHASE_JERK_DOWN_DECEL = 5, /** S-curve: increasing deceleration */
    PROFILE_PHASE_CONST_DECEL  = 6,  /** Constant deceleration */
    PROFILE_PHASE_JERK_UP_DECEL = 7  /** S-curve: decreasing deceleration to stop */
} motion_profile_phase_t;

/* =========================================================================
 * L3 -- Motion Profile Data Structures
 * ========================================================================= */

/**
 * @brief Parameters defining a motion profile.
 *
 * From these kinematic constraints, the full trajectory is computed.
 * The profile solves: given distance d, max velocity vmax, max
 * acceleration amax (and optionally max jerk jmax), find the
 * time-optimal trajectory that satisfies all constraints.
 */
typedef struct {
    motion_profile_type_t type;
    double total_distance_mm;           /** Total move distance */
    double vmax_mps;                    /** Constrained max velocity */
    double amax_mps2;                   /** Constrained max acceleration */
    double dmax_mps2;                   /** Constrained max deceleration (may differ) */
    double jmax_mps3;                   /** Constrained max jerk (S-curve only) */
    double initial_position_mm;
    double initial_velocity_mps;
    double final_velocity_mps;          /** Usually 0 for point-to-point */
} motion_profile_params_t;

/**
 * @brief Instantaneous kinematic state at time t along the profile.
 */
typedef struct {
    double position_mm;
    double velocity_mps;
    double acceleration_mps2;
    double jerk_mps3;
    motion_profile_phase_t current_phase;
    double total_time_sec;
} motion_state_t;

/**
 * @brief Computed profile segment durations and distances.
 *
 * For a trapezoidal profile:
 *   T_total = T_accel + T_cruise + T_decel
 *   d_total = d_accel + d_cruise + d_decel
 *
 * If d_total is too short for vmax, profile becomes triangular
 * (T_cruise = 0, v_peak < vmax).
 */
typedef struct {
    double t_accel_sec;                 /** Acceleration phase duration */
    double t_cruise_sec;                /** Constant velocity (cruise) duration */
    double t_decel_sec;                 /** Deceleration phase duration */
    double t_total_sec;                 /** Total move time */
    double d_accel_mm;                  /** Distance during acceleration */
    double d_cruise_mm;                 /** Distance during constant velocity */
    double d_decel_mm;                  /** Distance during deceleration */
    double v_peak_mps;                  /** Actual peak velocity (? vmax) */
    bool is_triangular;                 /** true if profile became triangular */
    double rms_velocity_mps;            /** RMS velocity for thermal estimation */
    double avg_velocity_mps;            /** Average velocity over move */
} trapezoidal_profile_t;

/**
 * @brief S-curve profile with explicit 7-segment jerk phases.
 *
 * Segments (7-phase S-curve from Biagiotti & Melchiorri):
 *   1. +jerk   to +amax  (jerk-up acceleration)
 *   2. 0 jerk  at +amax  (const acceleration)
 *   3. -jerk   to 0 accel (jerk-down to cruise)
 *   4. 0 jerk  at vmax    (const velocity cruise)
 *   5. -jerk   to -amax   (jerk-up deceleration)
 *   6. 0 jerk  at -amax   (const deceleration)
 *   7. +jerk   to 0       (jerk-down to stop)
 *
 * If distance insufficient, some phases collapse (similar to triangular
 * for trapezoidal). Jerk time Tj = amax / jmax.
 */
typedef struct {
    double tj_sec;                      /** Jerk time = amax / jmax */
    double ta_sec;                      /** Total acceleration time (includes jerk) */
    double tv_sec;                      /** Constant velocity (cruise) time */
    double td_sec;                      /** Total deceleration time (includes jerk) */
    double t_total_sec;                 /** Total move time */
    double v_peak_mps;                  /** Actual peak velocity */
    double d_accel_mm;                  /** Distance during acceleration phase */
    double d_cruise_mm;                 /** Distance during cruise phase */
    double d_decel_mm;                  /** Distance during deceleration phase */
    double rms_velocity_mps;            /** RMS velocity over move */
    double rms_acceleration_mps2;       /** RMS acceleration over move */
} scurve_profile_t;

/**
 * @brief Multi-segment duty cycle profile for cyclic applications.
 *
 * Real applications have repeated motion cycles with dwells.
 * This structure captures a full duty cycle for RMS torque computation.
 */
typedef struct {
    uint8_t num_segments;               /** Number of segments in cycle (max 20) */
    double segment_time_sec[20];        /** Duration of each segment */
    double segment_velocity_mps[20];    /** Average velocity in each segment */
    double segment_acceleration_mps2[20]; /** Acceleration during each segment */
    double segment_force_N[20];         /** Total force required in segment */
    double segment_torque_Nm[20];       /** Total torque required in segment */
    double segment_position_mm[20];     /** Position increment in segment */
    double total_cycle_time_sec;        /** Sum of all segment times */
    double rms_velocity_mps;            /** Computed RMS velocity */
    double rms_acceleration_mps2;       /** Computed RMS acceleration */
} duty_cycle_profile_t;

/* =========================================================================
 * L5 -- Motion Profile API Functions
 * ========================================================================= */

/**
 * Compute a trapezoidal (or triangular) velocity profile.
 *
 * @param params  Input constraints (distance, a, v_max).
 * @param result  Output: computed segment durations, distances, v_peak.
 *
 * Knowledge Point: Kinematic time-optimal trajectory with velocity and
 * acceleration bounds. Triangular case occurs when v_max unreachable.
 *
 * Algorithm: Check if v_max is reachable given d and a:
 *   d_min_for_vmax = v_max^2 / a
 *   if d < d_min_for_vmax ? triangular: v_peak = sqrt(d * a), t_cruise = 0
 *   else ? trapezoidal: t_accel = v_max / a, compute t_cruise from d
 */
void motion_profile_compute_trapezoidal(const motion_profile_params_t *params,
                                         trapezoidal_profile_t *result);

/**
 * Compute an S-curve (jerk-limited) velocity profile.
 *
 * @param params  Input constraints including jmax (jerk).
 * @param result  Output: computed 7-segment profile timing.
 *
 * Knowledge Point: Jerk-limited trajectory generation ? minimizes
 * mechanical shock and excitation of structural resonances. The
 * computation involves checking whether amax is reachable given jmax:
 *   Tj = amax / jmax
 *   If d insufficient, successively collapse: cruise ? const accel ? jerk phases.
 */
void motion_profile_compute_scurve(const motion_profile_params_t *params,
                                    scurve_profile_t *result);

/**
 * Compute instantaneous kinematic state at a given time t along a
 * trapezoidal profile.
 *
 * @param t_sec   Time along the profile (0 ? t ? T_total).
 * @param profile Pre-computed trapezoidal profile.
 * @param state   Output: position, velocity, acceleration at time t.
 *
 * Knowledge Point: Piecewise kinematic evaluation ? switch between
 * accel/cruise/decel segments, each with constant jerk (0 for trap).
 */
void motion_profile_state_at_time_trap(double t_sec,
                                        const trapezoidal_profile_t *profile,
                                        motion_state_t *state);

/**
 * Compute instantaneous kinematic state at time t along an S-curve profile.
 *
 * @param t_sec   Time along the profile.
 * @param profile Pre-computed S-curve profile with jerk times.
 * @param params  Original params (needed for amax, jmax).
 * @param state   Output: kinematic state.
 *
 * Knowledge Point: 7-segment jerk-limited kinematic integration.
 * Each jerk phase (const jerk) uses: 
 *   a(t) = a0 + j * t
 *   v(t) = v0 + a0*t + 0.5*j*t^2
 *   s(t) = s0 + v0*t + 0.5*a0*t^2 + (1/6)*j*t^3
 */
void motion_profile_state_at_time_scurve(double t_sec,
                                          const scurve_profile_t *profile,
                                          const motion_profile_params_t *params,
                                          motion_state_t *state);

/**
 * Compute RMS velocity for a trapezoidal profile.
 *
 * @param profile  Pre-computed trapezoidal profile.
 * @return         RMS velocity (m/s), used for motor force/torque RMS estimation.
 *
 * Knowledge Point: RMS (root mean square) computation from piecewise
 * velocity function ? essential for motor thermal sizing since heating
 * is proportional to I^2 and I ? force/torque ? velocity profile.
 *
 * v_rms^2 = (1/T_total) * integral of v(t)^2 from 0 to T_total
 * For trapezoidal: analytical formula using T_accel, T_cruise, T_decel.
 */
double motion_rms_velocity_trap(const trapezoidal_profile_t *profile);

/**
 * Compute RMS velocity for an S-curve profile.
 *
 * @param profile  Pre-computed S-curve profile.
 * @param params   Original params (for amax, jmax).
 * @return         RMS velocity (m/s).
 *
 * Knowledge Point: RMS velocity for jerk-limited profiles ?
 * closed-form solution involving proper integration of velocity^2
 * over all 7 jerk/accel/cruise segments.
 */
double motion_rms_velocity_scurve(const scurve_profile_t *profile,
                                   const motion_profile_params_t *params);

/**
 * Compute RMS acceleration for motor torque estimation.
 *
 * @param profile  Pre-computed trapezoidal profile.
 * @param params   Original profile parameters.
 * @return         RMS acceleration (m/s?).
 *
 * Knowledge Point: RMS acceleration captures the inertial force
 * component in motor sizing ? F_inertial = m * a, so RMS of a(t)
 * contributes to RMS torque/force in the motor.
 */
double motion_rms_acceleration_trap(const trapezoidal_profile_t *profile,
                                     const motion_profile_params_t *params);

/**
 * Build a complete duty cycle profile from a sequence of motion
 * profiles and dwell times. Used for multi-step cyclic applications.
 *
 * @param profiles      Array of pre-computed profiles.
 * @param num_profiles  Number of profiles in the sequence.
 * @param dwell_time_sec  Dwell time between profiles.
 * @param duty          Output: consolidated duty cycle with RMS computation.
 *
 * Knowledge Point: Duty cycle assembly ? concatenating move and
 * dwell segments into a single periodic cycle for RMS torque/force
 * sizing per IEC 60034-1 intermittent duty.
 */
void motion_build_duty_cycle(const trapezoidal_profile_t *profiles,
                              uint8_t num_profiles,
                              double dwell_time_sec,
                              duty_cycle_profile_t *duty);

/**
 * Verify that a profile satisfies all kinematic constraints.
 *
 * @param profile  Pre-computed profile.
 * @param params   Constraints to check against.
 * @return         true if all constraints satisfied within tolerance.
 *
 * Knowledge Point: Constraint verification ? ensures v ? vmax,
 * a ? amax, and position reaches target. Essential validation
 * before using profile for motor sizing.
 */
bool motion_verify_profile(const trapezoidal_profile_t *profile,
                           const motion_profile_params_t *params);

/**
 * Compute the minimum distance required to reach a target velocity
 * given acceleration limit. Used to determine if triangular or
 * trapezoidal profile is needed.
 *
 * @param v_target  Target velocity (m/s).
 * @param accel     Available acceleration (m/s?).
 * @return          Minimum distance (mm) to reach v_target.
 *
 * Knowledge Point: Kinematic reachability ? the fundamental
 * relationship d = v^2/(2a) determining whether a velocity is
 * achievable given distance and acceleration constraints.
 */
double motion_min_distance_for_velocity(double v_target, double accel);

/**
 * Compute peak power required during a motion profile.
 *
 * @param profile_trap  Trapezoidal profile timing.
 * @param params        Profile kinematic params.
 * @param moving_mass_kg Total moving mass (motor + load).
 * @param friction_force_N  Coulomb friction force.
 * @return              Peak mechanical power (W).
 *
 * Knowledge Point: Peak power estimation ? P = F * v at point of
 * maximum force ? velocity product, used for drive sizing and
 * DC bus capacitor selection.
 */
double motion_peak_power_trap(const trapezoidal_profile_t *profile_trap,
                               const motion_profile_params_t *params,
                               double moving_mass_kg,
                               double friction_force_N);

/**
 * Compute cycle time for a given production rate.
 *
 * @param parts_per_minute  Target production rate.
 * @param moves_per_part    Number of moves per part.
 * @return                  Required cycle time per move (seconds).
 *
 * Knowledge Point: Production throughput to cycle time conversion.
 * Common in industrial automation: desired PPM ? available time per motion.
 */
double motion_cycle_time_from_throughput(double parts_per_minute,
                                          uint8_t moves_per_part);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_PROFILE_H */
