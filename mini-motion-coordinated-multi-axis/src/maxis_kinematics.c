/**
 * @file maxis_kinematics.c
 * @brief Forward and Inverse Kinematic Implementations
 *
 * Knowledge Coverage:
 *   L1: DH parameter transformation computation
 *   L2: Forward kinematics for 2-link, SCARA, Cartesian
 *   L5: Closed-form inverse kinematics, Jacobian computation
 *
 * Reference:
 *   Siciliano et al. (2009). Robotics: Modelling, Planning and Control.
 *   Denavit & Hartenberg (1955).
 */

#include "maxis_kinematics.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Enumeration to String
 * ========================================================================= */

const char* maxis_kinematic_model_name(maxis_kinematic_model_t m) {
    switch (m) {
        case MAXIS_KIN_2LINK_PLANAR: return "2-Link Planar Arm (RR)";
        case MAXIS_KIN_3LINK_PLANAR: return "3-Link Planar Arm (RRR)";
        case MAXIS_KIN_SCARA:        return "SCARA Arm (RRPR)";
        case MAXIS_KIN_CARTESIAN:    return "Cartesian Gantry (PPP)";
        case MAXIS_KIN_5BAR:         return "5-Bar Parallel Linkage";
        case MAXIS_KIN_DELTA:        return "Delta Parallel Robot";
        case MAXIS_KIN_6DOF_SERIAL:  return "6-DOF Articulated Serial Arm";
        default:                     return "Unknown Model";
    }
}

/* =========================================================================
 * L3 -- DH Parameter Transform Computation
 * ========================================================================= */

void maxis_dh_transform(const maxis_dh_param_t *dh,
                         double joint_value,
                         double T[16]) {
    if (dh == NULL || T == NULL) return;

    double theta = dh->theta;
    double d_val = dh->d;

    if (dh->is_revolute) {
        theta = dh->theta + joint_value + dh->joint_offset;
        d_val = dh->d;
    } else {
        theta = dh->theta + dh->joint_offset;
        d_val = dh->d + joint_value;
    }

    double ct = cos(theta);
    double st = sin(theta);
    double ca = cos(dh->alpha);
    double sa = sin(dh->alpha);

    /* Standard DH transform: Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha) */
    /* Column-major 4x4: T[col*4 + row] */

    T[0] = ct;           /* col 0: r0 */
    T[1] = st;           /*        r1 */
    T[2] = 0.0;          /*        r2 */
    T[3] = 0.0;          /*        r3 */

    T[4] = -st * ca;     /* col 1: r0 */
    T[5] = ct * ca;      /*        r1 */
    T[6] = sa;           /*        r2 */
    T[7] = 0.0;          /*        r3 */

    T[8] = st * sa;      /* col 2: r0 */
    T[9] = -ct * sa;     /*        r1 */
    T[10] = ca;          /*        r2 */
    T[11] = 0.0;         /*        r3 */

    T[12] = dh->a * ct;  /* col 3: r0 */
    T[13] = dh->a * st;  /*        r1 */
    T[14] = d_val;       /*        r2 */
    T[15] = 1.0;         /*        r3 */
}

void maxis_dh_forward_kinematics(const maxis_dh_table_t *table,
                                  const double *joint_values,
                                  double T[16]) {
    if (table == NULL || joint_values == NULL || T == NULL) return;

    /* Start with identity */
    double accum[16] = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };

    for (uint32_t i = 0; i < table->num_joints; i++) {
        double Ti[16];

        /* Clamp joint value to limits */
        double q = joint_values[i];
        if (q < table->params[i].joint_min) q = table->params[i].joint_min;
        if (q > table->params[i].joint_max) q = table->params[i].joint_max;

        maxis_dh_transform(&table->params[i], q, Ti);

        /* Multiply: accum = accum * Ti */
        double next[16];
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                double sum = 0.0;
                for (int k = 0; k < 4; k++) {
                    sum += accum[k * 4 + r] * Ti[c * 4 + k];
                }
                next[c * 4 + r] = sum;
            }
        }
        memcpy(accum, next, sizeof(accum));
    }

    memcpy(T, accum, sizeof(accum));
}

/* =========================================================================
 * L5 -- 2-Link Planar Arm: Forward and Inverse Kinematics
 * ========================================================================= */

void maxis_arm_2link_fk(const maxis_arm_2link_t *arm,
                         double q1, double q2,
                         double *x, double *y) {
    if (arm == NULL || x == NULL || y == NULL) return;

    /* FK equations:
     *   x = L1 * cos(q1) + L2 * cos(q1 + q2)
     *   y = L1 * sin(q1) + L2 * sin(q1 + q2)
     */
    *x = arm->L1 * cos(q1) + arm->L2 * cos(q1 + q2);
    *y = arm->L1 * sin(q1) + arm->L2 * sin(q1 + q2);
}

int maxis_arm_2link_ik(const maxis_arm_2link_t *arm,
                        double x, double y,
                        double *q1, double *q2) {
    if (arm == NULL || q1 == NULL || q2 == NULL) return -1;
    if (!maxis_arm_2link_in_workspace(arm, x, y)) return -1;

    double L1 = arm->L1;
    double L2 = arm->L2;
    double r2 = x * x + y * y;
    double r = sqrt(r2);

    /* Cosine law: cos(q2) = (r^2 - L1^2 - L2^2) / (2 * L1 * L2) */
    double c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);

    /* Clamp to [-1, 1] to handle numerical errors */
    if (c2 > 1.0) c2 = 1.0;
    if (c2 < -1.0) c2 = -1.0;

    double s2 = sqrt(1.0 - c2 * c2);  /* Elbow-up: positive s2 */

    *q2 = atan2(s2, c2);

    /* q1 = atan2(y, x) - atan2(L2*s2, L1 + L2*c2) */
    *q1 = atan2(y, x) - atan2(L2 * s2, L1 + L2 * c2);

    return 0;
}

int maxis_arm_2link_ik_all(const maxis_arm_2link_t *arm,
                            double x, double y,
                            maxis_ik_result_t *result) {
    if (arm == NULL || result == NULL) return -1;

    memset(result, 0, sizeof(*result));
    result->reachable = 0;

    if (!maxis_arm_2link_in_workspace(arm, x, y)) return 0;

    result->reachable = 1;
    double L1 = arm->L1;
    double L2 = arm->L2;
    double r2 = x * x + y * y;

    double c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
    if (c2 > 1.0) c2 = 1.0;
    if (c2 < -1.0) c2 = -1.0;

    /* Elbow-up solution (q2 >= 0) */
    double s2_up = sqrt(1.0 - c2 * c2);
    result->num_solutions = 0;

    result->solutions[0].q = (double*)malloc(2 * sizeof(double));
    if (result->solutions[0].q == NULL) return -1;
    result->solutions[0].num_joints = 2;
    result->solutions[0].q[0] = atan2(y, x) - atan2(L2 * s2_up, L1 + L2 * c2);
    result->solutions[0].q[1] = atan2(s2_up, c2);
    result->num_solutions = 1;

    /* Elbow-down solution (q2 <= 0) */
    if (fabs(c2) < 1.0) {
        double s2_down = -s2_up;
        result->solutions[1].q = (double*)malloc(2 * sizeof(double));
        if (result->solutions[1].q == NULL) {
            free(result->solutions[0].q);
            return -1;
        }
        result->solutions[1].num_joints = 2;
        result->solutions[1].q[0] = atan2(y, x) - atan2(L2 * s2_down, L1 + L2 * c2);
        result->solutions[1].q[1] = atan2(s2_down, c2);
        result->num_solutions = 2;
    }

    return 0;
}

void maxis_arm_2link_jacobian(const maxis_arm_2link_t *arm,
                               double q1, double q2,
                               double J[4]) {
    if (arm == NULL || J == NULL) return;

    double L1 = arm->L1;
    double L2 = arm->L2;
    double s1 = sin(q1);
    double c1 = cos(q1);
    double s12 = sin(q1 + q2);
    double c12 = cos(q1 + q2);

    /* J = [ dx/dq1  dx/dq2 ]
     *     [ dy/dq1  dy/dq2 ]
     *
     * dx/dq1 = -L1*s1 - L2*s12
     * dx/dq2 = -L2*s12
     * dy/dq1 =  L1*c1 + L2*c12
     * dy/dq2 =  L2*c12
     */
    J[0] = -L1 * s1 - L2 * s12;   /* dx/dq1 */
    J[1] =  L1 * c1 + L2 * c12;   /* dy/dq1 */
    J[2] = -L2 * s12;              /* dx/dq2 */
    J[3] =  L2 * c12;              /* dy/dq2 */
}

int maxis_arm_2link_in_workspace(const maxis_arm_2link_t *arm,
                                  double x, double y) {
    if (arm == NULL) return 0;

    double r = sqrt(x * x + y * y);
    double L1 = arm->L1;
    double L2 = arm->L2;

    /* Reachable if |L1 - L2| <= r <= L1 + L2 */
    double r_min = fabs(L1 - L2);
    double r_max = L1 + L2;

    return (r >= r_min && r <= r_max) ? 1 : 0;
}

/* =========================================================================
 * L5 -- SCARA Arm: Forward and Inverse Kinematics
 * ========================================================================= */

void maxis_arm_scara_fk(const maxis_arm_scara_t *arm,
                         double q1, double q2, double z, double theta_tool,
                         double *x, double *y, double *z_out, double *yaw_out) {
    if (arm == NULL || x == NULL || y == NULL) return;

    /* FK for SCARA (RRPR):
     *   x = L1*cos(q1) + L2*cos(q1+q2)
     *   y = L1*sin(q1) + L2*sin(q1+q2)
     *   z = prismatic joint position
     *   yaw = q1 + q2 + theta_tool
     */
    *x = arm->L1 * cos(q1) + arm->L2 * cos(q1 + q2);
    *y = arm->L1 * sin(q1) + arm->L2 * sin(q1 + q2);

    if (z_out != NULL) {
        *z_out = z;
    }
    if (yaw_out != NULL) {
        *yaw_out = q1 + q2 + theta_tool;
    }
}

int maxis_arm_scara_ik(const maxis_arm_scara_t *arm,
                        double x, double y, double z, double yaw,
                        double *q1, double *q2, double *z_out, double *theta_tool) {
    if (arm == NULL || q1 == NULL || q2 == NULL) return -1;

    /* SCARA IK: same as 2-link planar for (x,y), plus decoupled z and yaw */
    double L1 = arm->L1;
    double L2 = arm->L2;
    double r2 = x * x + y * y;
    double r = sqrt(r2);

    /* Check reachability */
    double r_min = fabs(L1 - L2);
    double r_max = L1 + L2;
    if (r < r_min || r > r_max) return -1;

    /* Cosine law for q2 */
    double c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
    if (c2 > 1.0) c2 = 1.0;
    if (c2 < -1.0) c2 = -1.0;

    double s2 = sqrt(1.0 - c2 * c2);  /* Elbow up */
    *q2 = atan2(s2, c2);
    *q1 = atan2(y, x) - atan2(L2 * s2, L1 + L2 * c2);

    /* Decoupled Z: direct mapping */
    if (z_out != NULL) {
        *z_out = z;
    }

    /* Decoupled yaw/tool rotation */
    if (theta_tool != NULL) {
        *theta_tool = yaw - (*q1 + *q2);
    }

    return 0;
}

int maxis_arm_scara_ik_all(const maxis_arm_scara_t *arm,
                            double x, double y, double z, double yaw,
                            maxis_ik_result_t *result) {
    if (arm == NULL || result == NULL) return -1;

    memset(result, 0, sizeof(*result));
    result->reachable = 0;

    double L1 = arm->L1;
    double L2 = arm->L2;
    double r2 = x * x + y * y;
    double r = sqrt(r2);

    double r_min = fabs(L1 - L2);
    double r_max = L1 + L2;
    if (r < r_min || r > r_max) return 0;

    result->reachable = 1;
    double c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
    if (c2 > 1.0) c2 = 1.0;
    if (c2 < -1.0) c2 = -1.0;

    /* Elbow up */
    double s2_up = sqrt(1.0 - c2 * c2);
    result->solutions[0].q = (double*)malloc(4 * sizeof(double));
    if (result->solutions[0].q == NULL) return -1;
    result->solutions[0].num_joints = 4;
    result->solutions[0].q[0] = atan2(y, x) - atan2(L2 * s2_up, L1 + L2 * c2);
    result->solutions[0].q[1] = atan2(s2_up, c2);
    result->solutions[0].q[2] = z;
    result->solutions[0].q[3] = yaw - (result->solutions[0].q[0] + result->solutions[0].q[1]);
    result->num_solutions = 1;

    /* Elbow down */
    if (fabs(c2) < 1.0) {
        double s2_down = -s2_up;
        result->solutions[1].q = (double*)malloc(4 * sizeof(double));
        if (result->solutions[1].q == NULL) {
            free(result->solutions[0].q);
            return -1;
        }
        result->solutions[1].num_joints = 4;
        result->solutions[1].q[0] = atan2(y, x) - atan2(L2 * s2_down, L1 + L2 * c2);
        result->solutions[1].q[1] = atan2(s2_down, c2);
        result->solutions[1].q[2] = z;
        result->solutions[1].q[3] = yaw - (result->solutions[1].q[0] + result->solutions[1].q[1]);
        result->num_solutions = 2;
    }

    return 0;
}

void maxis_arm_scara_jacobian(const maxis_arm_scara_t *arm,
                               double q1, double q2,
                               double J[8]) {
    if (arm == NULL || J == NULL) return;

    double L1 = arm->L1;
    double L2 = arm->L2;
    double s1 = sin(q1);
    double c1 = cos(q1);
    double s12 = sin(q1 + q2);
    double c12 = cos(q1 + q2);

    /* SCARA geometric Jacobian (6x4), stored as 8 doubles for the
     * (x,y) translational part which is the most commonly used: */
    J[0] = -L1 * s1 - L2 * s12;   /* dx/dq1 */
    J[1] =  L1 * c1 + L2 * c12;   /* dy/dq1 */
    J[2] = -L2 * s12;              /* dx/dq2 */
    J[3] =  L2 * c12;              /* dy/dq2 */
    J[4] = 0.0;                    /* dx/dz */
    J[5] = 0.0;                    /* dy/dz */
    J[6] = 0.0;                    /* dx/dtheta */
    J[7] = 0.0;                    /* dy/dtheta */
}

int maxis_arm_scara_in_workspace(const maxis_arm_scara_t *arm,
                                  double x, double y, double z) {
    if (arm == NULL) return 0;

    double r = sqrt(x * x + y * y);
    double r_min = fabs(arm->L1 - arm->L2);
    double r_max = arm->L1 + arm->L2;

    if (r < r_min || r > r_max) return 0;
    if (z < arm->z_min || z > arm->z_max) return 0;

    return 1;
}

/* =========================================================================
 * L5 -- Cartesian Gantry: FK and IK (1:1 identity mapping)
 * ========================================================================= */

void maxis_arm_cartesian_fk(const maxis_arm_cartesian_t *arm,
                             double x_joint, double y_joint, double z_joint,
                             double *x_tcp, double *y_tcp, double *z_tcp) {
    if (arm == NULL || x_tcp == NULL || y_tcp == NULL || z_tcp == NULL) return;

    /* Cartesian gantry: FK is identity */
    *x_tcp = x_joint;
    *y_tcp = y_joint;
    *z_tcp = z_joint;
}

void maxis_arm_cartesian_ik(const maxis_arm_cartesian_t *arm,
                             double x_tcp, double y_tcp, double z_tcp,
                             double *x_joint, double *y_joint, double *z_joint) {
    if (arm == NULL || x_joint == NULL || y_joint == NULL || z_joint == NULL) return;

    /* Clamp to limits */
    if (x_tcp < arm->x_min) x_tcp = arm->x_min;
    if (x_tcp > arm->x_max) x_tcp = arm->x_max;
    if (y_tcp < arm->y_min) y_tcp = arm->y_min;
    if (y_tcp > arm->y_max) y_tcp = arm->y_max;
    if (z_tcp < arm->z_min) z_tcp = arm->z_min;
    if (z_tcp > arm->z_max) z_tcp = arm->z_max;

    /* Cartesian gantry: IK is identity with limit clamping */
    *x_joint = x_tcp;
    *y_joint = y_tcp;
    *z_joint = z_tcp;
}