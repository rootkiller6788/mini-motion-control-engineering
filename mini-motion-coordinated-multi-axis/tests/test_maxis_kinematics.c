/**
 * @file test_maxis_kinematics.c
 * @brief Tests for multi-axis kinematics
 */

#include "maxis_kinematics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0;
static int tests_passed = 0;
#define TEST(n) do { tests_run++; printf("  %s ... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)

static void test_2link_fk(void) {
    TEST("2-link FK at zero");
    maxis_arm_2link_t arm = {100.0, 50.0, -M_PI, M_PI, -M_PI, M_PI};
    double x, y;
    maxis_arm_2link_fk(&arm, 0.0, 0.0, &x, &y);
    assert(fabs(x - 150.0) < 1e-9);
    assert(fabs(y - 0.0) < 1e-9);
    PASS();

    TEST("2-link FK at 90/0 degrees");
    maxis_arm_2link_fk(&arm, M_PI/2.0, 0.0, &x, &y);
    assert(fabs(x) < 1e-9);
    assert(fabs(y - 150.0) < 1e-9);
    PASS();

    TEST("2-link FK at 90/-90 degrees (folded)");
    maxis_arm_2link_fk(&arm, M_PI/2.0, -M_PI/2.0, &x, &y);
    assert(fabs(x - 50.0) < 1e-9);
    assert(fabs(y - 100.0) < 1e-9);
    PASS();
}

static void test_2link_ik(void) {
    TEST("2-link IK reachable point");
    maxis_arm_2link_t arm = {100.0, 50.0, -M_PI, M_PI, -M_PI, M_PI};
    double q1, q2;
    int r = maxis_arm_2link_ik(&arm, 150.0, 0.0, &q1, &q2);
    assert(r == 0);
    /* Verify FK gives back the point */
    double x, y;
    maxis_arm_2link_fk(&arm, q1, q2, &x, &y);
    assert(fabs(x - 150.0) < 1e-6);
    assert(fabs(y - 0.0) < 1e-6);
    PASS();

    TEST("2-link IK unreachable");
    r = maxis_arm_2link_ik(&arm, 200.0, 0.0, &q1, &q2);
    assert(r == -1);
    PASS();

    TEST("2-link IK all solutions");
    maxis_ik_result_t result;
    r = maxis_arm_2link_ik_all(&arm, 100.0, 50.0, &result);
    assert(r == 0);
    assert(result.reachable == 1);
    assert(result.num_solutions >= 1);
    /* Verify first solution via FK */
    maxis_arm_2link_fk(&arm, result.solutions[0].q[0], result.solutions[0].q[1], &x, &y);
    assert(fabs(x - 100.0) < 1e-6);
    assert(fabs(y - 50.0) < 1e-6);
    /* Free allocated memory */
    for (uint32_t i = 0; i < result.num_solutions; i++) {
        free(result.solutions[i].q);
    }
    PASS();
}

static void test_2link_workspace(void) {
    TEST("2-link workspace check");
    maxis_arm_2link_t arm = {100.0, 50.0, -M_PI, M_PI, -M_PI, M_PI};
    assert(maxis_arm_2link_in_workspace(&arm, 150.0, 0.0) == 1);
    assert(maxis_arm_2link_in_workspace(&arm, 50.0, 0.0) == 1);
    assert(maxis_arm_2link_in_workspace(&arm, 200.0, 0.0) == 0);
    assert(maxis_arm_2link_in_workspace(&arm, 30.0, 0.0) == 0);
    PASS();
}

static void test_2link_jacobian(void) {
    TEST("2-link Jacobian at zero");
    maxis_arm_2link_t arm = {100.0, 50.0, -M_PI, M_PI, -M_PI, M_PI};
    double J[4];
    maxis_arm_2link_jacobian(&arm, 0.0, 0.0, J);
    /* At q1=0, q2=0: J = [0, 0; 150, 50] */
    assert(fabs(J[0] - 0.0) < 1e-9);
    assert(fabs(J[1] - 150.0) < 1e-9);
    assert(fabs(J[2] - 0.0) < 1e-9);
    assert(fabs(J[3] - 50.0) < 1e-9);
    PASS();
}

static void test_cartesian_fk_ik(void) {
    TEST("Cartesian FK/IK identity");
    maxis_arm_cartesian_t arm = {500, 400, 300, 0, 500, 0, 400, 0, 300};
    double x_j, y_j, z_j;
    maxis_arm_cartesian_ik(&arm, 100, 200, 50, &x_j, &y_j, &z_j);
    assert(fabs(x_j - 100.0) < 1e-9);
    assert(fabs(y_j - 200.0) < 1e-9);
    assert(fabs(z_j - 50.0) < 1e-9);

    double x_tcp, y_tcp, z_tcp;
    maxis_arm_cartesian_fk(&arm, x_j, y_j, z_j, &x_tcp, &y_tcp, &z_tcp);
    assert(fabs(x_tcp - 100.0) < 1e-9);
    assert(fabs(y_tcp - 200.0) < 1e-9);
    assert(fabs(z_tcp - 50.0) < 1e-9);
    PASS();

    TEST("Cartesian IK clamping");
    maxis_arm_cartesian_ik(&arm, 600, -50, 400, &x_j, &y_j, &z_j);
    assert(x_j <= arm.x_max);
    assert(y_j >= arm.y_min);
    assert(z_j <= arm.z_max);
    PASS();
}

static void test_scara_fk_ik(void) {
    TEST("SCARA FK at zero");
    maxis_arm_scara_t arm = {200.0, 150.0, 100.0,
                              -M_PI, M_PI, -M_PI, M_PI, 0, 100, -M_PI, M_PI};
    double x, y, z, yaw;
    maxis_arm_scara_fk(&arm, 0.0, 0.0, 50.0, 0.0, &x, &y, &z, &yaw);
    assert(fabs(x - 350.0) < 1e-9);
    assert(fabs(y - 0.0) < 1e-9);
    assert(fabs(z - 50.0) < 1e-9);
    PASS();

    TEST("SCARA IK reachable");
    double q1, q2, z_out, theta;
    int r = maxis_arm_scara_ik(&arm, 350.0, 0.0, 50.0, 0.0, &q1, &q2, &z_out, &theta);
    assert(r == 0);
    maxis_arm_scara_fk(&arm, q1, q2, z_out, theta, &x, &y, &z, &yaw);
    assert(fabs(x - 350.0) < 1e-6);
    assert(fabs(y - 0.0) < 1e-6);
    PASS();
}

static void test_dh_transform(void) {
    TEST("DH transform identity");
    maxis_dh_param_t dh = {0.0, 0.0, 0.0, 0.0, 1, -M_PI, M_PI, 0.0};
    double T[16];
    maxis_dh_transform(&dh, 0.0, T);
    assert(fabs(T[0] - 1.0) < 1e-12);
    assert(fabs(T[5] - 1.0) < 1e-12);
    assert(fabs(T[10] - 1.0) < 1e-12);
    assert(fabs(T[15] - 1.0) < 1e-12);
    PASS();

    TEST("DH transform translation along Z");
    maxis_dh_param_t dh2 = {0.0, 50.0, 0.0, 0.0, 0, 0, 100, 0.0};
    double T2[16];
    maxis_dh_transform(&dh2, 0.0, T2);
    assert(fabs(T2[14] - 50.0) < 1e-12);
    PASS();

    TEST("DH FK 2-link chain");
    maxis_dh_param_t params[2] = {
        {0.0, 0.0, 100.0, 0.0, 1, -M_PI, M_PI, 0.0},
        {0.0, 0.0, 50.0, 0.0, 1, -M_PI, M_PI, 0.0}
    };
    maxis_dh_table_t table = {params, 2, MAXIS_KIN_2LINK_PLANAR};
    double q[2] = {0.0, 0.0};
    double T3[16];
    maxis_dh_forward_kinematics(&table, q, T3);
    assert(fabs(T3[12] - 150.0) < 1e-9);
    assert(fabs(T3[13] - 0.0) < 1e-9);
    PASS();
}

int main(void) {
    printf("=== test_maxis_kinematics ===\n");
    test_2link_fk();
    test_2link_ik();
    test_2link_workspace();
    test_2link_jacobian();
    test_cartesian_fk_ik();
    test_scara_fk_ik();
    test_dh_transform();
    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}