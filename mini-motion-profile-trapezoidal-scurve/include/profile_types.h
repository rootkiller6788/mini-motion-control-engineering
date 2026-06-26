/**
 * @file profile_types.h
 * @brief Motion Profile Types — Fundamental Enumerations and Type Definitions
 *
 * Reference:
 *   Craig, J.J. (2005). Introduction to Robotics: Mechanics and Control, 3rd Ed.
 *   Biagiotti, L. & Melchiorri, C. (2008). Trajectory Planning for Automatic
 *     Machines and Robots. Springer.
 *   Khalil, W. & Dombre, E. (2002). Modeling, Identification and Control of Robots.
 *
 * Knowledge Coverage:
 *   L1 — Profile type definitions, segment types, start/end conditions
 *   L2 — Coordinate system conventions (joint space vs. task space)
 *   L3 — Enumeration as state machine foundations
 *
 * Course Alignment:
 *   Stanford AA272: GNSS & Navigation; Berkeley ME233: Advanced Control
 *   MIT 2.171: Digital Control; CMU 24-677: Advanced Control Systems
 */

#ifndef PROFILE_TYPES_H
#define PROFILE_TYPES_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 — Motion Profile Type Enumerations
 * ========================================================================= */

/** Fundamental motion profile categories */
typedef enum {
    MP_TYPE_TRAPEZOIDAL    = 0,
    MP_TYPE_SCURVE         = 1,
    MP_TYPE_TRIANGULAR     = 2,
    MP_TYPE_CUSTOM         = 3,
    MP_TYPE_COUNT          = 4
} mp_profile_type_t;

/** Individual segment phases within a motion profile */
typedef enum {
    MP_SEGMENT_NONE            = 0,
    MP_SEGMENT_ACCEL_JERK_UP   = 1,
    MP_SEGMENT_ACCEL_CONSTANT  = 2,
    MP_SEGMENT_ACCEL_JERK_DOWN = 3,
    MP_SEGMENT_VEL_CONSTANT    = 4,
    MP_SEGMENT_DECEL_JERK_UP   = 5,
    MP_SEGMENT_DECEL_CONSTANT  = 6,
    MP_SEGMENT_DECEL_JERK_DOWN = 7,
    MP_SEGMENT_DWELL           = 8,
    MP_SEGMENT_COUNT           = 9
} mp_segment_type_t;

/** Motion start/end condition specification */
typedef enum {
    MP_END_ZERO_VELOCITY     = 0,
    MP_END_NONZERO_VELOCITY  = 1,
    MP_END_ZERO_ACCELERATION = 2,
    MP_END_VELOCITY_MATCH    = 3,
    MP_END_COUNT             = 4
} mp_end_condition_t;

/** Coordinate space for the motion profile */
typedef enum {
    MP_SPACE_JOINT     = 0,
    MP_SPACE_TASK      = 1,
    MP_SPACE_LINEAR    = 2,
    MP_SPACE_ROTARY    = 3,
    MP_SPACE_COUNT     = 4
} mp_coordinate_space_t;

/** Execution status of a running profile */
typedef enum {
    MP_STATUS_IDLE       = 0,
    MP_STATUS_ACCEL      = 1,
    MP_STATUS_CONSTANT   = 2,
    MP_STATUS_DECEL      = 3,
    MP_STATUS_DWELLING   = 4,
    MP_STATUS_COMPLETE   = 5,
    MP_STATUS_STOPPED    = 6,
    MP_STATUS_ERROR      = 7
} mp_profile_status_t;

/** Result codes for profile operations */
typedef enum {
    MP_OK                      = 0,
    MP_ERR_NULL_POINTER        = -1,
    MP_ERR_INVALID_DISTANCE    = -2,
    MP_ERR_VELOCITY_UNREACHABLE = -3,
    MP_ERR_ACCEL_UNSATISFIABLE = -4,
    MP_ERR_JERK_UNSATISFIABLE  = -5,
    MP_ERR_TIME_NEGATIVE       = -6,
    MP_ERR_CONSTRAINT_VIOLATION = -7,
    MP_ERR_NOT_INITIALIZED     = -8,
    MP_ERR_PROFILE_INCOMPLETE   = -9,
    MP_ERR_COUNT               = 10
} mp_result_code_t;

/* =========================================================================
 * L1 — Core Scalar Types
 * ========================================================================= */

/** 1-DOF trajectory sample at a given time instant */
typedef struct {
    double position;       /**< Desired position [units] */
    double velocity;       /**< Desired velocity [units/s] */
    double acceleration;   /**< Desired acceleration [units/s²] */
    double jerk;           /**< Desired jerk [units/s³] */
    double time;           /**< Time from profile start [s] */
} mp_trajectory_point_t;

/** A single phase/segment of a motion profile */
typedef struct {
    mp_segment_type_t type;
    double duration;       /**< Segment duration [s] */
    double t_start;        /**< Segment start time within profile [s] */
    double t_end;          /**< Segment end time within profile [s] */
    double jerk_value;     /**< Jerk during this segment [units/s³] */
    double accel_start;    /**< Acceleration at segment start [units/s²] */
    double accel_end;      /**< Acceleration at segment end [units/s²] */
    double vel_start;      /**< Velocity at segment start [units/s] */
    double vel_end;        /**< Velocity at segment end [units/s] */
    double pos_start;      /**< Position at segment start [units] */
    double pos_end;        /**< Position at segment end [units] */
} mp_segment_t;

/** Timing breakdown of all profile phases */
typedef struct {
    double Tj1;  /**< Acceleration jerk-up time [s] */
    double Ta;   /**< Acceleration constant-accel time [s] */
    double Tj2;  /**< Acceleration jerk-down time [s] */
    double Tv;   /**< Constant velocity time [s] */
    double Tj3;  /**< Deceleration jerk-up time [s] */
    double Td;   /**< Deceleration constant-decel time [s] */
    double Tj4;  /**< Deceleration jerk-down time [s] */
    double Tdwell; /**< Dwell time at end [s] */
    double total_time; /**< Sum of all phases [s] */
} mp_phase_timing_t;

/* =========================================================================
 * L2 — String/Naming Utilities
 * ========================================================================= */

const char* mp_profile_type_name(mp_profile_type_t type);
const char* mp_segment_type_name(mp_segment_type_t seg);
const char* mp_end_condition_name(mp_end_condition_t cond);
const char* mp_coordinate_space_name(mp_coordinate_space_t space);
const char* mp_status_name(mp_profile_status_t status);
const char* mp_result_string(mp_result_code_t code);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_TYPES_H */
