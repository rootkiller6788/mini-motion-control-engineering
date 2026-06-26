/**
 * @file test_maxis_sync.c
 * @brief Tests for electronic gearing and camming
 */

#include "maxis_sync.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int tests_run = 0, tests_passed = 0;
#define TEST(n) do { tests_run++; printf("  %s ... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)

static void test_gearing(void) {
    TEST("gearing init");
    maxis_gearing_t g;
    assert(maxis_gearing_init(&g, 2, 1, 0.0, 1) == 0);
    assert(!g.engaged);
    PASS();

    TEST("gearing engage and compute");
    maxis_gearing_engage(&g, 100.0, 0.0);
    assert(g.engaged);
    double slave = maxis_gearing_compute_slave(&g, 200.0);
    /* gear ratio = 2/1, master moved 100, slave should move 200 */
    assert(fabs(slave - 200.0) < 1e-9);
    PASS();

    TEST("gearing direction");
    maxis_gearing_t g2;
    maxis_gearing_init(&g2, 1, 1, 0.0, -1);
    maxis_gearing_engage(&g2, 0.0, 0.0);
    slave = maxis_gearing_compute_slave(&g2, 100.0);
    assert(fabs(slave + 100.0) < 1e-9);
    PASS();

    TEST("gearing disengage");
    maxis_gearing_disengage(&g);
    assert(!g.engaged);
    PASS();
}

static void test_camming(void) {
    TEST("cam profile init");
    maxis_cam_point_t table[] = {
        {0.0, 0.0, 0.0},
        {90.0, 50.0, 0.0},
        {180.0, 100.0, 0.0},
        {270.0, 50.0, 0.0},
        {360.0, 0.0, 0.0}
    };
    maxis_cam_profile_t cam;
    int r = maxis_cam_profile_init(&cam, table, 5, MAXIS_CAM_POLY5, 360.0, 1);
    assert(r == 0);
    assert(cam.valid);
    PASS();

    TEST("cam evaluate cyclic");
    double slave, vel;
    r = maxis_cam_evaluate(&cam, 45.0, &slave, &vel);
    assert(r == 0);
    assert(slave > 0.0);
    PASS();

    TEST("cam evaluate at master cycle wrap");
    r = maxis_cam_evaluate(&cam, 360.0, &slave, NULL);
    assert(r == 0);
    assert(fabs(slave - 0.0) < 1e-6);
    PASS();

    TEST("cam poly5 endpoints");
    maxis_cam_point_t p0 = {0.0, 0.0, 0.0};
    maxis_cam_point_t p1 = {1.0, 10.0, 0.0};
    r = maxis_cam_poly5(&p0, &p1, 0.0, &slave, &vel);
    assert(r == 0);
    assert(fabs(slave - 0.0) < 1e-9);
    r = maxis_cam_poly5(&p0, &p1, 1.0, &slave, &vel);
    assert(r == 0);
    assert(fabs(slave - 10.0) < 1e-9);
    PASS();

    TEST("cam cycloidal");
    r = maxis_cam_cycloidal(&p0, &p1, 0.5, &slave, NULL);
    assert(r == 0);
    assert(slave > 0.0 && slave < 10.0);
    PASS();

    maxis_cam_profile_free(&cam);
}

int main(void) {
    printf("=== test_maxis_sync ===\n");
    test_gearing();
    test_camming();
    printf("Results: %d/%d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}