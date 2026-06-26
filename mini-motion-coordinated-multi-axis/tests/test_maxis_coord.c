/**
 * @file test_maxis_coord.c
 * @brief Tests for coordinated multi-axis core module
 */

#include "maxis_coord.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0;
static int tests_passed = 0;

#define TEST(name) do { tests_run++; printf("  %s ... ", name); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)
#define FAIL(msg) do { printf("FAIL: %s\n", msg); } while(0)

static void test_enum_names(void) {
    TEST("enum names are non-NULL");
    assert(maxis_coord_system_name(MAXIS_CS_CARTESIAN) != NULL);
    assert(maxis_coord_system_name(MAXIS_CS_SCARA) != NULL);
    assert(maxis_frame_name(MAXIS_FRAME_WORLD) != NULL);
    assert(maxis_frame_name(MAXIS_FRAME_TOOL) != NULL);
    assert(maxis_axis_type_name(MAXIS_AXIS_LINEAR) != NULL);
    assert(maxis_axis_type_name(MAXIS_AXIS_ROTARY) != NULL);
    assert(maxis_unit_name(MAXIS_UNIT_MM) != NULL);
    assert(maxis_group_state_name(MAXIS_GROUP_IDLE) != NULL);
    assert(maxis_group_state_name(MAXIS_GROUP_MOVING) != NULL);
    assert(maxis_buffer_mode_name(MAXIS_BUF_ABORTING) != NULL);
    assert(maxis_transition_name(MAXIS_TRANS_NONE) != NULL);
    PASS();
}

static void test_group_init(void) {
    TEST("group init valid");
    maxis_axis_group_t group;
    uint32_t axes[] = {1, 2, 3};
    int r = maxis_group_init(&group, 100, axes, 3, MAXIS_CS_CARTESIAN);
    assert(r == 0);
    assert(group.group_id == 100);
    assert(group.num_axes == 3);
    assert(group.coord_system == MAXIS_CS_CARTESIAN);
    assert(group.state == MAXIS_GROUP_IDLE);
    assert(group.override_velocity == 1.0);
    PASS();

    TEST("group init null");
    assert(maxis_group_init(NULL, 0, axes, 1, MAXIS_CS_CARTESIAN) == -1);
    PASS();

    TEST("group init zero axes");
    assert(maxis_group_init(&group, 0, axes, 0, MAXIS_CS_CARTESIAN) == -1);
    PASS();

    TEST("group init too many axes");
    uint32_t big[33];
    assert(maxis_group_init(&group, 0, big, 33, MAXIS_CS_CARTESIAN) == -1);
    PASS();
}

static void test_group_state_machine(void) {
    TEST("group enable");
    maxis_axis_group_t group;
    uint32_t axes[] = {1, 2};
    maxis_group_init(&group, 1, axes, 2, MAXIS_CS_CARTESIAN);
    assert(maxis_group_enable(&group) == 0);
    assert(group.state == MAXIS_GROUP_STANDSTILL);
    assert(!group.error);
    PASS();

    TEST("group disable");
    assert(maxis_group_disable(&group) == 0);
    assert(group.state == MAXIS_GROUP_DISABLED);
    PASS();

    TEST("group stop");
    maxis_axis_group_t g2;
    maxis_group_init(&g2, 2, axes, 2, MAXIS_CS_CARTESIAN);
    maxis_group_enable(&g2);
    assert(maxis_group_stop(&g2, 5000.0) == 0);
    assert(g2.state == MAXIS_GROUP_STOPPING);
    PASS();

    TEST("group emergency stop");
    maxis_axis_group_t g3;
    maxis_group_init(&g3, 3, axes, 2, MAXIS_CS_CARTESIAN);
    maxis_group_enable(&g3);
    assert(maxis_group_emergency_stop(&g3) == 0);
    assert(g3.state == MAXIS_GROUP_ERROR_STOP);
    assert(g3.error == 1);
    PASS();

    TEST("group reset from error");
    assert(maxis_group_reset(&g3) == 0);
    assert(g3.state == MAXIS_GROUP_STANDSTILL);
    assert(g3.error == 0);
    PASS();

    TEST("group reset from non-error fails");
    maxis_axis_group_t g4;
    maxis_group_init(&g4, 4, axes, 2, MAXIS_CS_CARTESIAN);
    maxis_group_enable(&g4);
    assert(maxis_group_reset(&g4) == -1);
    PASS();

    TEST("group set override");
    maxis_axis_group_t g5;
    maxis_group_init(&g5, 5, axes, 2, MAXIS_CS_CARTESIAN);
    assert(maxis_group_set_override(&g5, 1.5, 0.8) == 0);
    assert(g5.override_velocity == 1.5);
    assert(g5.override_accel == 0.8);
    PASS();

    TEST("group set override invalid");
    assert(maxis_group_set_override(&g5, -0.5, 1.0) == -1);
    assert(maxis_group_set_override(&g5, 1.0, 3.0) == -1);
    PASS();

    TEST("group get state");
    assert(maxis_group_get_state(&g3) == MAXIS_GROUP_STANDSTILL);
    assert(maxis_group_get_state(NULL) == MAXIS_GROUP_DISABLED);
    PASS();
}

static void test_ht_matrix(void) {
    TEST("ht identity");
    maxis_ht_matrix_t T;
    maxis_ht_identity(&T);
    assert(fabs(T.m[0] - 1.0) < 1e-12);
    assert(fabs(T.m[5] - 1.0) < 1e-12);
    assert(fabs(T.m[10] - 1.0) < 1e-12);
    assert(fabs(T.m[15] - 1.0) < 1e-12);
    assert(fabs(T.m[1]) < 1e-12);
    PASS();

    TEST("ht translate");
    maxis_ht_translate(&T, 10.0, 20.0, 30.0);
    assert(fabs(T.m[12] - 10.0) < 1e-12);
    assert(fabs(T.m[13] - 20.0) < 1e-12);
    assert(fabs(T.m[14] - 30.0) < 1e-12);
    PASS();

    TEST("ht rotate Z 90deg");
    maxis_ht_rotate_z(&T, M_PI / 2.0);
    assert(fabs(T.m[0]) < 1e-12);
    assert(fabs(T.m[1] - 1.0) < 1e-12);
    assert(fabs(T.m[4] + 1.0) < 1e-12);
    assert(fabs(T.m[5]) < 1e-12);
    PASS();

    TEST("ht multiply identity");
    maxis_ht_matrix_t A, B, C;
    maxis_ht_translate(&A, 5, 0, 0);
    maxis_ht_identity(&B);
    maxis_ht_multiply(&A, &B, &C);
    assert(fabs(C.m[12] - 5.0) < 1e-12);
    PASS();

    TEST("ht transform point");
    maxis_ht_translate(&T, 3, 4, 5);
    double ox, oy, oz;
    maxis_ht_transform_point(&T, 1, 1, 1, &ox, &oy, &oz);
    assert(fabs(ox - 4.0) < 1e-12);
    assert(fabs(oy - 5.0) < 1e-12);
    assert(fabs(oz - 6.0) < 1e-12);
    PASS();

    TEST("ht invert");
    maxis_ht_matrix_t Tinv;
    maxis_ht_translate(&T, 10, 20, 30);
    assert(maxis_ht_invert(&T, &Tinv) == 0);
    maxis_ht_transform_point(&Tinv, 10, 20, 30, &ox, &oy, &oz);
    assert(fabs(ox) < 1e-10);
    assert(fabs(oy) < 1e-10);
    assert(fabs(oz) < 1e-10);
    PASS();
}

static void test_dc_offset(void) {
    TEST("dc compute offset symmetric");
    int64_t offset;
    uint64_t delay;
    /* Simulated: master sends at t1=1000, slave receives at t2=1050
     * slave sends at t3=2000, master receives at t4=2050
     * offset = ((1050-1000) - (2050-2000)) / 2 = (50 - 50)/2 = 0 */
    int r = maxis_dc_compute_offset(1000, 1050, 2000, 2050, &offset, &delay);
    assert(r == 0);
    assert(offset == 0);
    assert(delay == 50);
    PASS();

    TEST("dc compute offset slave behind");
    /* t1=1000, t2=1100 (offset=50, delay=50 -> t2-t1=offset+delay=100)
     * t3=2000, t4=2000 (offset=-50, delay=50 -> t4-t3=-offset+delay=0) */
    r = maxis_dc_compute_offset(1000, 1100, 2000, 2000, &offset, &delay);
    assert(r == 0);
    assert(offset == 50);
    assert(delay == 50);
    PASS();

    TEST("dc compensate time");
    uint64_t comp;
    comp = maxis_dc_compensate_time(5000, 100);
    assert(comp == 5100);
    comp = maxis_dc_compensate_time(5000, -100);
    assert(comp == 4900);
    PASS();

    TEST("dc compute offset invalid");
    r = maxis_dc_compute_offset(2000, 1000, 3000, 4000, &offset, &delay);
    assert(r == -1);
    PASS();
}

int main(void) {
    printf("=== test_maxis_coord ===\n");
    test_enum_names();
    test_group_init();
    test_group_state_machine();
    test_ht_matrix();
    test_dc_offset();
    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}