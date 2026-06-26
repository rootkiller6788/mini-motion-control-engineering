/**
 * @file maxis_sync.h
 * @brief Multi-Axis Synchronization -- Electronic Gearing and Camming
 *
 * Reference:
 *   PLCopen Motion Control Part 4 -- Coordinated Motion
 *   VDI 2143: Motion Design for Cam Mechanisms
 *   Lorenz, R.D. & Schmidt, P.B. (1989). "Synchronized Motion Control
 *     for Process Automation." IEEE IAS.
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: master-slave, gear ratio, cam curve, phase offset
 *   L2 -- Core Concepts: electronic gearing, electronic camming, registration
 *   L3 -- Engineering Structures: cam table, polynomial cam laws
 *   L4 -- Engineering Laws: VDI 2143 cam motion design rules
 *   L5 -- Algorithms: polynomial cam interpolation, master position tracking
 *
 * Course Alignment:
 *   Purdue ME 575: Industrial Process Control -- Synchronized motion
 *   RWTH Aachen: Motion Control -- Electronic cam design
 *   Tsinghua: Motion Control -- Electronic gearing and camming
 */

#ifndef MAXIS_SYNC_H
#define MAXIS_SYNC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Synchronization Types
 * ========================================================================= */

typedef enum {
    MAXIS_SYNC_GEARING    = 0,
    MAXIS_SYNC_CAMMING    = 1,
    MAXIS_SYNC_FLYING_SHEAR = 2,
    MAXIS_SYNC_REGISTRATION  = 3,
    MAXIS_SYNC_COUNT      = 4
} maxis_sync_type_t;

typedef enum {
    MAXIS_SYNC_POSITION   = 0,
    MAXIS_SYNC_VELOCITY   = 1,
    MAXIS_SYNC_TORQUE     = 2,
    MAXIS_SYNC_PHASE      = 3,
    MAXIS_SYNC_MODE_COUNT = 4
} maxis_sync_mode_t;

typedef enum {
    MAXIS_CAM_POLY3       = 0,
    MAXIS_CAM_POLY5       = 1,
    MAXIS_CAM_POLY7       = 2,
    MAXIS_CAM_MODIFIED_SINE = 3,
    MAXIS_CAM_MODIFIED_TRAPEZOID = 4,
    MAXIS_CAM_CYCLOIDAL   = 5,
    MAXIS_CAM_COUNT       = 6
} maxis_cam_curve_t;

/* =========================================================================
 * L1 -- Electronic Gearing (Gear Ratio)
 * ========================================================================= */

/**
 * Electronic gearing: slave(t) = gear_ratio * master(t) + offset
 *
 * The gear ratio can be rational (numerator/denominator) to support
 * exact fractional ratios (e.g., 17:23 thread cutting).
 */
typedef struct {
    int32_t numerator;
    int32_t denominator;
} maxis_gear_ratio_t;

typedef struct {
    maxis_gear_ratio_t ratio;
    double             offset;
    double             master_start;
    double             slave_start;
    int                engaged;
    int                direction;
} maxis_gearing_t;

/* =========================================================================
 * L1 -- Electronic Camming (Cam Table)
 * ========================================================================= */

/**
 * A single point in a cam profile table.
 *
 * The cam table defines the functional relationship:
 *   slave_position = f(master_position)
 *
 * Stored as an array of (master_position, slave_position) pairs.
 */
typedef struct {
    double master_position;
    double slave_position;
    double slope;       /**< Optional: desired slope dv/dm at this point */
} maxis_cam_point_t;

/**
 * Electronic cam profile.
 *
 * Defines a non-linear functional relationship between master and slave
 * positions. The cam curve law specifies the interpolation method between
 * table points.
 */
typedef struct {
    maxis_cam_point_t *table;
    uint32_t            num_points;
    maxis_cam_curve_t   curve_type;
    double              master_cycle;    /**< Master cycle length (0 = non-cyclic) */
    double              slave_min;       /**< Slave position clamping min */
    double              slave_max;       /**< Slave position clamping max */
    int                 cyclic;          /**< 1 = repeating cam cycle */
    int                 valid;
} maxis_cam_profile_t;

/* =========================================================================
 * L5 -- Electronic Gearing API
 * ========================================================================= */

int maxis_gearing_init(maxis_gearing_t *g,
                        int32_t num, int32_t den,
                        double offset, int direction);

double maxis_gearing_compute_slave(const maxis_gearing_t *g,
                                    double master_position);

int maxis_gearing_engage(maxis_gearing_t *g,
                          double current_master,
                          double current_slave);

int maxis_gearing_disengage(maxis_gearing_t *g);

int maxis_gearing_set_ratio(maxis_gearing_t *g, int32_t num, int32_t den);

/* =========================================================================
 * L5 -- Electronic Camming API
 * ========================================================================= */

int maxis_cam_profile_init(maxis_cam_profile_t *cam,
                            const maxis_cam_point_t *table,
                            uint32_t num_points,
                            maxis_cam_curve_t curve_type,
                            double master_cycle, int cyclic);

void maxis_cam_profile_free(maxis_cam_profile_t *cam);

int maxis_cam_profile_validate(const maxis_cam_profile_t *cam);

/**
 * Evaluate the cam profile at a given master position.
 *
 * For a given master position, this function:
 * 1. Handles cyclic wrapping if cam is cyclic.
 * 2. Finds the two bracketing table points.
 * 3. Interpolates using the selected cam curve law.
 * 4. Clamps the result to [slave_min, slave_max].
 *
 * Complexity: O(log n) for table search + O(1) for interpolation.
 *
 * @param cam             Valid cam profile
 * @param master_position Current master position
 * @param slave_position  Output slave position
 * @param slave_velocity  Output slave velocity (derivative) (can be NULL)
 * @return 0 on success, -1 on error
 */
int maxis_cam_evaluate(const maxis_cam_profile_t *cam,
                        double master_position,
                        double *slave_position,
                        double *slave_velocity);

/* =========================================================================
 * L5 -- Cam Curve Interpolation Functions
 * ========================================================================= */

/**
 * Polynomial cam law: slave = c0 + c1*x + c2*x^2 + c3*x^3
 * where x = (master - m0) / (m1 - m0) is normalized to [0,1].
 */
int maxis_cam_poly3(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                     double master, double *slave, double *slave_vel);

int maxis_cam_poly5(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                     double master, double *slave, double *slave_vel);

/**
 * Modified sine cam law from VDI 2143.
 * Provides very smooth acceleration characteristics with minimal
 * peak acceleration for a given lift and duration.
 */
int maxis_cam_modified_sine(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                             double master, double *slave, double *slave_vel);

/**
 * Modified trapezoid cam law from VDI 2143.
 * Uses constant acceleration segments with sine-shaped jerk transitions
 * for the lowest possible peak acceleration.
 */
int maxis_cam_modified_trapezoid(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                                  double master, double *slave, double *slave_vel);

/**
 * Cycloidal cam law: s = x - (1/(2*pi)) * sin(2*pi*x)
 * where x is normalized master position in [0,1].
 *
 * A cycloidal curve gives zero velocity and acceleration at start/end,
 * ideal for start-stop pick-and-place applications.
 */
int maxis_cam_cycloidal(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                         double master, double *slave, double *slave_vel);

const char* maxis_sync_type_name(maxis_sync_type_t st);
const char* maxis_sync_mode_name(maxis_sync_mode_t sm);
const char* maxis_cam_curve_name(maxis_cam_curve_t cc);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_SYNC_H */