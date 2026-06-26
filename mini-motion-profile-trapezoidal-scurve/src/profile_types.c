/**
 * @file profile_types.c
 * @brief Motion Profile Type Utilities — Enum to String Conversion
 *
 * Knowledge Coverage:
 *   L1 — String representation of all fundamental profile types
 *   L2 — Diagnostic string generation for result codes
 */

#include "profile_types.h"

/* =========================================================================
 * L1 — Enum to String Converters
 * ========================================================================= */

const char* mp_profile_type_name(mp_profile_type_t type) {
    switch (type) {
        case MP_TYPE_TRAPEZOIDAL: return "Trapezoidal";
        case MP_TYPE_SCURVE:      return "S-Curve (Jerk-Limited)";
        case MP_TYPE_TRIANGULAR:  return "Triangular";
        case MP_TYPE_CUSTOM:      return "Custom";
        default:                  return "Unknown Profile Type";
    }
}

const char* mp_segment_type_name(mp_segment_type_t seg) {
    switch (seg) {
        case MP_SEGMENT_NONE:             return "None (Idle/Complete)";
        case MP_SEGMENT_ACCEL_JERK_UP:    return "Acceleration Jerk-Up";
        case MP_SEGMENT_ACCEL_CONSTANT:   return "Constant Acceleration";
        case MP_SEGMENT_ACCEL_JERK_DOWN:  return "Acceleration Jerk-Down";
        case MP_SEGMENT_VEL_CONSTANT:     return "Constant Velocity (Cruise)";
        case MP_SEGMENT_DECEL_JERK_UP:    return "Deceleration Jerk-Up";
        case MP_SEGMENT_DECEL_CONSTANT:   return "Constant Deceleration";
        case MP_SEGMENT_DECEL_JERK_DOWN:  return "Deceleration Jerk-Down";
        case MP_SEGMENT_DWELL:            return "Dwell";
        default:                          return "Unknown Segment";
    }
}

const char* mp_end_condition_name(mp_end_condition_t cond) {
    switch (cond) {
        case MP_END_ZERO_VELOCITY:     return "Zero Final Velocity";
        case MP_END_NONZERO_VELOCITY:  return "Non-Zero Final Velocity";
        case MP_END_ZERO_ACCELERATION: return "Zero Final Acceleration";
        case MP_END_VELOCITY_MATCH:    return "Velocity Match";
        default:                       return "Unknown End Condition";
    }
}

const char* mp_coordinate_space_name(mp_coordinate_space_t space) {
    switch (space) {
        case MP_SPACE_JOINT:   return "Joint Space";
        case MP_SPACE_TASK:    return "Task Space (Cartesian)";
        case MP_SPACE_LINEAR:  return "Linear Axis";
        case MP_SPACE_ROTARY:  return "Rotary Axis";
        default:               return "Unknown Coordinate Space";
    }
}

const char* mp_status_name(mp_profile_status_t status) {
    switch (status) {
        case MP_STATUS_IDLE:      return "Idle";
        case MP_STATUS_ACCEL:     return "Accelerating";
        case MP_STATUS_CONSTANT:  return "Constant Velocity";
        case MP_STATUS_DECEL:     return "Decelerating";
        case MP_STATUS_DWELLING:  return "Dwelling";
        case MP_STATUS_COMPLETE:  return "Complete";
        case MP_STATUS_STOPPED:   return "Stopped";
        case MP_STATUS_ERROR:     return "Error";
        default:                  return "Unknown Status";
    }
}

const char* mp_result_string(mp_result_code_t code) {
    switch (code) {
        case MP_OK:                       return "Success";
        case MP_ERR_NULL_POINTER:         return "Null pointer argument";
        case MP_ERR_INVALID_DISTANCE:     return "Invalid (zero or negative) distance";
        case MP_ERR_VELOCITY_UNREACHABLE: return "Target velocity unreachable under constraints";
        case MP_ERR_ACCEL_UNSATISFIABLE:  return "Acceleration constraint cannot be satisfied";
        case MP_ERR_JERK_UNSATISFIABLE:   return "Jerk constraint cannot be satisfied";
        case MP_ERR_TIME_NEGATIVE:        return "Negative time encountered";
        case MP_ERR_CONSTRAINT_VIOLATION: return "Constraint set violation";
        case MP_ERR_NOT_INITIALIZED:      return "Structure not initialized";
        case MP_ERR_PROFILE_INCOMPLETE:   return "Profile computation incomplete";
        default:                          return "Unknown error code";
    }
}
