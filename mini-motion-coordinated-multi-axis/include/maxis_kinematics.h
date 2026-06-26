/**
 * @file maxis_kinematics.h
 * @brief Multi-Axis Kinematics -- Forward and Inverse Kinematic Models
 *
 * Reference:
 *   Siciliano, Sciavicco, Villani, Oriolo (2009). Robotics: Modelling,
 *     Planning and Control. Springer.
 *   Denavit & Hartenberg (1955). "A kinematic notation for lower-pair
 *     mechanisms based on matrices." ASME J. Applied Mechanics.
 *
 * Knowledge Coverage:
 *   L1 -- Definitions: DH parameters, joint types, kinematic chains
 *   L2 -- Core Concepts: forward kinematics (FK), inverse kinematics (IK)
 *   L3 -- Engineering Structures: DH parameter table, Jacobian matrix
 *   L5 -- Algorithms: closed-form IK for 2-link, SCARA, Cartesian, gantry
 *
 * Course Alignment:
 *   Berkeley ME233: Advanced Control Systems -- Robot kinematics
 *   Stanford ENGR205: Process Control -- Multi-DOF motion
 *   MIT 2.171: Digital Control -- Kinematic transformations
 *   Tsinghua: Motion Control -- Kinematic transformations
 */

#ifndef MAXIS_KINEMATICS_H
#define MAXIS_KINEMATICS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- Kinematic Model Types
 * ========================================================================= */

typedef enum {
    MAXIS_KIN_2LINK_PLANAR = 0,
    MAXIS_KIN_3LINK_PLANAR = 1,
    MAXIS_KIN_SCARA        = 2,
    MAXIS_KIN_CARTESIAN    = 3,
    MAXIS_KIN_5BAR         = 4,
    MAXIS_KIN_DELTA        = 5,
    MAXIS_KIN_6DOF_SERIAL  = 6,
    MAXIS_KIN_COUNT        = 7
} maxis_kinematic_model_t;

/* =========================================================================
 * L1 -- DH Parameters (Denavit-Hartenberg Convention)
 * ========================================================================= */

/**
 * Standard DH parameter for a single joint.
 *
 * Transform from frame {i-1} to frame {i}:
 *   T_i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
 *
 * Revolute joints: theta_i is the joint variable.
 * Prismatic joints: d_i is the joint variable.
 */
typedef struct {
    double theta;
    double d;
    double a;
    double alpha;
    int    is_revolute;
    double joint_min;
    double joint_max;
    double joint_offset;
} maxis_dh_param_t;

typedef struct {
    maxis_dh_param_t *params;
    uint32_t           num_joints;
    maxis_kinematic_model_t model_type;
} maxis_dh_table_t;

/* =========================================================================
 * L1 -- Robot Geometry Models
 * ========================================================================= */

typedef struct {
    double L1;
    double L2;
    double q1_min, q1_max;
    double q2_min, q2_max;
} maxis_arm_2link_t;

typedef struct {
    double L1;
    double L2;
    double Z_max;
    double q1_min, q1_max;
    double q2_min, q2_max;
    double z_min, z_max;
    double theta_min, theta_max;
} maxis_arm_scara_t;

typedef struct {
    double stroke_x;
    double stroke_y;
    double stroke_z;
    double x_min, x_max;
    double y_min, y_max;
    double z_min, z_max;
} maxis_arm_cartesian_t;

/* =========================================================================
 * L3 -- Jacobian Matrix
 * ========================================================================= */

/**
 * Geometric Jacobian: maps joint velocities to end-effector velocities.
 *
 * For an N-DOF serial robot with end-effector in SE(3):
 *   [v; omega] = J(q) * q_dot
 *
 * Stored column-major: J[row + col*6] for row=0..5, col=0..N-1.
 */
typedef struct {
    double *data;
    uint32_t rows;
    uint32_t cols;
} maxis_jacobian_t;

/* =========================================================================
 * L1 -- End-Effector Pose
 * ========================================================================= */

typedef struct {
    double x, y, z;
    double roll, pitch, yaw;
} maxis_pose_t;

typedef struct {
    double *q;
    uint32_t num_joints;
} maxis_joint_config_t;

#define MAXIS_MAX_IK_SOLUTIONS 8

typedef struct {
    maxis_joint_config_t solutions[MAXIS_MAX_IK_SOLUTIONS];
    uint32_t             num_solutions;
    int                  reachable;
} maxis_ik_result_t;

/* =========================================================================
 * L1-L2 -- Kinematics API
 * ========================================================================= */

const char* maxis_kinematic_model_name(maxis_kinematic_model_t m);

void maxis_dh_transform(const maxis_dh_param_t *dh,
                         double joint_value,
                         double T[16]);

void maxis_dh_forward_kinematics(const maxis_dh_table_t *table,
                                  const double *joint_values,
                                  double T[16]);

/* -- 2-Link Planar Arm -- */

void maxis_arm_2link_fk(const maxis_arm_2link_t *arm,
                         double q1, double q2,
                         double *x, double *y);

int maxis_arm_2link_ik(const maxis_arm_2link_t *arm,
                        double x, double y,
                        double *q1, double *q2);

int maxis_arm_2link_ik_all(const maxis_arm_2link_t *arm,
                            double x, double y,
                            maxis_ik_result_t *result);

void maxis_arm_2link_jacobian(const maxis_arm_2link_t *arm,
                               double q1, double q2,
                               double J[4]);

int maxis_arm_2link_in_workspace(const maxis_arm_2link_t *arm,
                                  double x, double y);

/* -- SCARA Arm -- */

void maxis_arm_scara_fk(const maxis_arm_scara_t *arm,
                         double q1, double q2, double z, double theta_tool,
                         double *x, double *y, double *z_out, double *yaw_out);

int maxis_arm_scara_ik(const maxis_arm_scara_t *arm,
                        double x, double y, double z, double yaw,
                        double *q1, double *q2, double *z_out, double *theta_tool);

int maxis_arm_scara_ik_all(const maxis_arm_scara_t *arm,
                            double x, double y, double z, double yaw,
                            maxis_ik_result_t *result);

void maxis_arm_scara_jacobian(const maxis_arm_scara_t *arm,
                               double q1, double q2,
                               double J[8]);

int maxis_arm_scara_in_workspace(const maxis_arm_scara_t *arm,
                                  double x, double y, double z);

/* -- Cartesian Gantry -- */

void maxis_arm_cartesian_fk(const maxis_arm_cartesian_t *arm,
                             double x_joint, double y_joint, double z_joint,
                             double *x_tcp, double *y_tcp, double *z_tcp);

void maxis_arm_cartesian_ik(const maxis_arm_cartesian_t *arm,
                             double x_tcp, double y_tcp, double z_tcp,
                             double *x_joint, double *y_joint, double *z_joint);

#ifdef __cplusplus
}
#endif

#endif /* MAXIS_KINEMATICS_H */