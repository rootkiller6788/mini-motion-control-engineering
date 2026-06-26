/**
 * @file maxis_sync.c
 * @brief Multi-Axis Synchronization -- Electronic Gearing and Camming
 *
 * Knowledge Coverage:
 *   L5: Electronic gearing with rational gear ratios
 *   L5: Electronic camming -- polynomial, modified sine, modified trapezoid,
 *       cycloidal cam laws per VDI 2143
 *
 * Reference:
 *   VDI 2143: Motion Design for Cam Mechanisms.
 *   PLCopen Motion Control Part 4.
 */

#include "maxis_sync.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * L1 -- Enumeration to String
 * ========================================================================= */

const char* maxis_sync_type_name(maxis_sync_type_t st) {
    switch (st) {
        case MAXIS_SYNC_GEARING:       return "Electronic Gearing";
        case MAXIS_SYNC_CAMMING:       return "Electronic Camming";
        case MAXIS_SYNC_FLYING_SHEAR:  return "Flying Shear";
        case MAXIS_SYNC_REGISTRATION:  return "Registration";
        default:                       return "Unknown";
    }
}

const char* maxis_sync_mode_name(maxis_sync_mode_t sm) {
    switch (sm) {
        case MAXIS_SYNC_POSITION: return "Position Synchronization";
        case MAXIS_SYNC_VELOCITY: return "Velocity Synchronization";
        case MAXIS_SYNC_TORQUE:   return "Torque Synchronization";
        case MAXIS_SYNC_PHASE:    return "Phase Synchronization";
        default:                  return "Unknown";
    }
}

const char* maxis_cam_curve_name(maxis_cam_curve_t cc) {
    switch (cc) {
        case MAXIS_CAM_POLY3:              return "Cubic Polynomial";
        case MAXIS_CAM_POLY5:              return "Quintic Polynomial";
        case MAXIS_CAM_POLY7:              return "7th-Order Polynomial";
        case MAXIS_CAM_MODIFIED_SINE:      return "Modified Sine (VDI 2143)";
        case MAXIS_CAM_MODIFIED_TRAPEZOID: return "Modified Trapezoid (VDI 2143)";
        case MAXIS_CAM_CYCLOIDAL:          return "Cycloidal";
        default:                           return "Unknown";
    }
}

/* =========================================================================
 * L5 -- Electronic Gearing
 * ========================================================================= */

int maxis_gearing_init(maxis_gearing_t *g,
                        int32_t num, int32_t den,
                        double offset, int direction) {
    if (g == NULL) return -1;
    if (den == 0) return -1;

    memset(g, 0, sizeof(*g));
    g->ratio.numerator = num;
    g->ratio.denominator = den;
    g->offset = offset;
    g->direction = (direction >= 0) ? 1 : -1;
    g->engaged = 0;
    g->master_start = 0.0;
    g->slave_start = 0.0;

    return 0;
}

double maxis_gearing_compute_slave(const maxis_gearing_t *g,
                                    double master_position) {
    if (g == NULL) return 0.0;
    if (!g->engaged) return g->slave_start;

    double master_delta = master_position - g->master_start;
    double gear = (double)g->ratio.numerator / (double)g->ratio.denominator;
    double slave = g->slave_start
                   + (double)g->direction * gear * master_delta
                   + g->offset;

    return slave;
}

int maxis_gearing_engage(maxis_gearing_t *g,
                          double current_master,
                          double current_slave) {
    if (g == NULL) return -1;

    g->master_start = current_master;
    g->slave_start = current_slave;
    g->engaged = 1;

    return 0;
}

int maxis_gearing_disengage(maxis_gearing_t *g) {
    if (g == NULL) return -1;
    g->engaged = 0;
    return 0;
}

int maxis_gearing_set_ratio(maxis_gearing_t *g, int32_t num, int32_t den) {
    if (g == NULL) return -1;
    if (den == 0) return -1;

    g->ratio.numerator = num;
    g->ratio.denominator = den;
    return 0;
}

/* =========================================================================
 * L5 -- Electronic Camming
 * ========================================================================= */

int maxis_cam_profile_init(maxis_cam_profile_t *cam,
                            const maxis_cam_point_t *table,
                            uint32_t num_points,
                            maxis_cam_curve_t curve_type,
                            double master_cycle, int cyclic) {
    if (cam == NULL) return -1;
    if (table == NULL && num_points > 0) return -1;
    if (num_points < 2 && !cyclic) return -1;
    if (master_cycle <= 0.0 && cyclic) return -1;

    memset(cam, 0, sizeof(*cam));

    cam->table = (maxis_cam_point_t*)malloc(num_points * sizeof(maxis_cam_point_t));
    if (cam->table == NULL) return -1;

    memcpy(cam->table, table, num_points * sizeof(maxis_cam_point_t));
    cam->num_points = num_points;
    cam->curve_type = curve_type;
    cam->master_cycle = master_cycle;
    cam->slave_min = -1e12;
    cam->slave_max = 1e12;
    cam->cyclic = cyclic;
    cam->valid = 1;

    return 0;
}

void maxis_cam_profile_free(maxis_cam_profile_t *cam) {
    if (cam == NULL) return;
    free(cam->table);
    cam->table = NULL;
    cam->num_points = 0;
    cam->valid = 0;
}

int maxis_cam_profile_validate(const maxis_cam_profile_t *cam) {
    if (cam == NULL) return 0;
    if (!cam->valid) return 0;
    if (cam->num_points < 2) return 0;

    /* For non-cyclic cams, verify master positions are strictly increasing */
    if (!cam->cyclic) {
        for (uint32_t i = 1; i < cam->num_points; i++) {
            if (cam->table[i].master_position <= cam->table[i - 1].master_position) {
                return 0;
            }
        }
    }

    return 1;
}

/**
 * Find the bracket indices for a given master position in the cam table.
 *
 * Returns the indices i, i+1 such that:
 *   table[i].master <= master_pos < table[i+1].master
 *
 * Uses binary search: O(log n).
 */
static int cam_find_bracket(const maxis_cam_profile_t *cam,
                             double master_pos,
                             uint32_t *idx) {
    if (cam->num_points == 0) return -1;

    /* Handle cyclic wrapping */
    if (cam->cyclic && cam->master_cycle > 0.0) {
        master_pos = fmod(master_pos, cam->master_cycle);
        if (master_pos < 0.0) master_pos += cam->master_cycle;
    }

    /* Check bounds for non-cyclic */
    if (!cam->cyclic) {
        if (master_pos < cam->table[0].master_position) {
            *idx = 0;
            return 0;
        }
        if (master_pos >= cam->table[cam->num_points - 1].master_position) {
            *idx = cam->num_points - 1;
            return 0;
        }
    }

    /* Binary search */
    uint32_t lo = 0, hi = cam->num_points - 1;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (cam->table[mid].master_position <= master_pos) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }

    *idx = (lo > 0) ? (lo - 1) : 0;
    return 0;
}

int maxis_cam_evaluate(const maxis_cam_profile_t *cam,
                        double master_position,
                        double *slave_position,
                        double *slave_velocity) {
    if (cam == NULL || slave_position == NULL) return -1;
    if (!cam->valid) return -1;

    /* Handle cyclic wrapping */
    double m = master_position;
    if (cam->cyclic && cam->master_cycle > 0.0) {
        m = fmod(m, cam->master_cycle);
        if (m < 0.0) m += cam->master_cycle;
    }

    /* Find bracket */
    uint32_t idx;
    if (cam_find_bracket(cam, m, &idx) != 0) return -1;

    uint32_t idx_next;
    if (cam->cyclic) {
        idx_next = (idx + 1) % cam->num_points;
    } else {
        if (idx >= cam->num_points - 1) {
            /* Beyond last point: return last point value */
            *slave_position = cam->table[idx].slave_position;
            if (slave_velocity != NULL) *slave_velocity = 0.0;
            /* Clamp */
            if (*slave_position < cam->slave_min) *slave_position = cam->slave_min;
            if (*slave_position > cam->slave_max) *slave_position = cam->slave_max;
            return 0;
        }
        idx_next = idx + 1;
    }

    /* Interpolate based on curve type */
    const maxis_cam_point_t *p0 = &cam->table[idx];
    const maxis_cam_point_t *p1 = &cam->table[idx_next];

    int result;
    switch (cam->curve_type) {
        case MAXIS_CAM_POLY3:
            result = maxis_cam_poly3(p0, p1, m, slave_position, slave_velocity);
            break;
        case MAXIS_CAM_POLY5:
            result = maxis_cam_poly5(p0, p1, m, slave_position, slave_velocity);
            break;
        case MAXIS_CAM_MODIFIED_SINE:
            result = maxis_cam_modified_sine(p0, p1, m, slave_position, slave_velocity);
            break;
        case MAXIS_CAM_MODIFIED_TRAPEZOID:
            result = maxis_cam_modified_trapezoid(p0, p1, m, slave_position, slave_velocity);
            break;
        case MAXIS_CAM_CYCLOIDAL:
            result = maxis_cam_cycloidal(p0, p1, m, slave_position, slave_velocity);
            break;
        default:
            /* Default to linear interpolation */
            {
                double m0 = p0->master_position;
                double m1 = p1->master_position;
                double dm = (fabs(m1 - m0) > 1e-12) ? (m1 - m0) : 1.0;
                double x = (m - m0) / dm;
                *slave_position = p0->slave_position
                                + x * (p1->slave_position - p0->slave_position);
                if (slave_velocity != NULL) {
                    *slave_velocity = (p1->slave_position - p0->slave_position) / dm;
                }
            }
            result = 0;
            break;
    }

    /* Clamp output */
    if (*slave_position < cam->slave_min) *slave_position = cam->slave_min;
    if (*slave_position > cam->slave_max) *slave_position = cam->slave_max;

    return result;
}

/* =========================================================================
 * L5 -- Cam Curve Interpolation Functions
 * ========================================================================= */

int maxis_cam_poly3(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                     double master, double *slave, double *slave_vel) {
    if (p0 == NULL || p1 == NULL || slave == NULL) return -1;

    double m0 = p0->master_position;
    double m1 = p1->master_position;
    double dm = m1 - m0;
    if (fabs(dm) < 1e-12) return -1;

    double x = (master - m0) / dm;  /* Normalized parameter [0, 1] */
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;

    double s0 = p0->slave_position;
    double s1 = p1->slave_position;

    /* Use boundary slopes if available, else compute from neighbors */
    double v0 = p0->slope;
    double v1 = p1->slope;

    /* Cubic Hermite interpolation:
     *   h00 = 2t^3 - 3t^2 + 1
     *   h10 = t^3 - 2t^2 + t
     *   h01 = -2t^3 + 3t^2
     *   h11 = t^3 - t^2
     *
     *   s(t) = h00*s0 + h10*v0*dm + h01*s1 + h11*v1*dm
     */
    double x2 = x * x;
    double x3 = x2 * x;

    double h00 =  2.0 * x3 - 3.0 * x2 + 1.0;
    double h10 =        x3 - 2.0 * x2 + x;
    double h01 = -2.0 * x3 + 3.0 * x2;
    double h11 =        x3 -       x2;

    *slave = h00 * s0 + h10 * v0 + h01 * s1 + h11 * v1;

    if (slave_vel != NULL) {
        double dh00 =  6.0 * x2 - 6.0 * x;
        double dh10 =  3.0 * x2 - 4.0 * x + 1.0;
        double dh01 = -6.0 * x2 + 6.0 * x;
        double dh11 =  3.0 * x2 - 2.0 * x;
        *slave_vel = (dh00 * s0 + dh10 * v0 + dh01 * s1 + dh11 * v1) / dm;
    }

    return 0;
}

int maxis_cam_poly5(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                     double master, double *slave, double *slave_vel) {
    if (p0 == NULL || p1 == NULL || slave == NULL) return -1;

    double m0 = p0->master_position;
    double m1 = p1->master_position;
    double dm = m1 - m0;
    if (fabs(dm) < 1e-12) return -1;

    double x = (master - m0) / dm;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;

    double s0 = p0->slave_position;
    double s1 = p1->slave_position;

    /* Quintic polynomial: s(x) = c0 + c1*x + c2*x^2 + c3*x^3 + c4*x^4 + c5*x^5
     * With boundary conditions: s(0)=s0, s'(0)=0, s''(0)=0,
     *                           s(1)=s1, s'(1)=0, s''(1)=0
     *
     * Solution: c0=s0, c1=0, c2=0
     *           c3=10*(s1-s0), c4=-15*(s1-s0), c5=6*(s1-s0)
     */

    double ds = s1 - s0;
    double x2 = x * x;
    double x3 = x2 * x;
    double x4 = x3 * x;
    double x5 = x4 * x;

    *slave = s0 + ds * (10.0 * x3 - 15.0 * x4 + 6.0 * x5);

    if (slave_vel != NULL) {
        *slave_vel = ds * (30.0 * x2 - 60.0 * x3 + 30.0 * x4) / dm;
    }

    return 0;
}

int maxis_cam_modified_sine(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                             double master, double *slave, double *slave_vel) {
    if (p0 == NULL || p1 == NULL || slave == NULL) return -1;

    double m0 = p0->master_position;
    double m1 = p1->master_position;
    double dm = m1 - m0;
    if (fabs(dm) < 1e-12) return -1;

    double x = (master - m0) / dm;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;

    double ds = p1->slave_position - p0->slave_position;

    /* Modified sine curve (VDI 2143):
     * s(x) = s0 + ds * f(x)
     *
     * where f(x) for region A (0 <= x < 1/8):
     *   f = (1/(4+pi)) * (pi*x - sin(4*pi*x)/4)
     *
     * Full VDI 2143 modified sine acceleration curve:
     * Piecewise defined with smooth jerk. Here we implement a
     * simplified but representative version.
     */

    /* Standard modified sine:
     *   f(x) = x - sin(2*pi*x) / (2*pi)
     * This gives zero velocity and acceleration at boundaries with
     * smooth transition.
     *
     * For the true VDI 2143 modified sine, a more elaborate piecewise
     * function is used with 3 regions. We implement it below:
     */

    double f, df;

    if (x < 0.125) {
        /* Region I: 0 <= x < 1/8 */
        double c1 = 1.0 / (4.0 + M_PI);
        f = c1 * (M_PI * x - 0.25 * sin(4.0 * M_PI * x));
        df = c1 * (M_PI - M_PI * cos(4.0 * M_PI * x));
    } else if (x < 0.875) {
        /* Region II: 1/8 <= x < 7/8 */
        double c1 = 1.0 / (4.0 + M_PI);
        f = c1 * (2.0 + M_PI * x - (9.0/4.0) * sin(M_PI/3.0 + 4.0*M_PI*x/3.0));
        df = c1 * (M_PI - 3.0 * M_PI * cos(M_PI/3.0 + 4.0*M_PI*x/3.0));
    } else {
        /* Region III: 7/8 <= x <= 1 */
        double c1 = 1.0 / (4.0 + M_PI);
        f = c1 * (4.0 + M_PI * x - 0.25 * sin(4.0 * M_PI * x));
        df = c1 * (M_PI - M_PI * cos(4.0 * M_PI * x));
    }

    *slave = p0->slave_position + ds * f;

    if (slave_vel != NULL) {
        *slave_vel = ds * df / dm;
    }

    return 0;
}

int maxis_cam_modified_trapezoid(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                                  double master, double *slave, double *slave_vel) {
    if (p0 == NULL || p1 == NULL || slave == NULL) return -1;

    double m0 = p0->master_position;
    double m1 = p1->master_position;
    double dm = m1 - m0;
    if (fabs(dm) < 1e-12) return -1;

    double x = (master - m0) / dm;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;

    double ds = p1->slave_position - p0->slave_position;

    /* Modified trapezoid acceleration curve (VDI 2143):
     *
     * Uses constant acceleration segments with sinusoidal jerk transitions.
     * Provides the lowest theoretical peak acceleration for a given
     * lift height and duration.
     *
     * Parameter:
     *   b = 1/8 (transition region fraction)
     *
     * Regions:
     *   I:   0 <= x < b      -- sinusoidal jerk up
     *   II:  b <= x < 1-b    -- constant velocity
     *   III: 1-b <= x <= 1   -- sinusoidal jerk down
     */

    double b = 0.125;  /* Transition fraction per VDI 2143 */
    double f, df;

    if (x < b) {
        /* Region I: Jerk up with sine transition */
        double xi = x / b;  /* [0, 1] */
        f = (b / (2.0 - 2.0 * b)) * (xi - sin(M_PI * xi) / M_PI);
        df = (1.0 / (2.0 - 2.0 * b)) * (1.0 - cos(M_PI * xi));
    } else if (x < 1.0 - b) {
        /* Region II: Constant velocity */
        double f_b = (b / (2.0 - 2.0 * b));
        f = f_b + (x - b) / (1.0 - 2.0 * b) * (1.0 - 2.0 * f_b);
        df = (1.0 - 2.0 * f_b) / (1.0 - 2.0 * b);
    } else {
        /* Region III: Jerk down with sine transition */
        double xi = (1.0 - x) / b;  /* [0, 1] */
        double f_b = (b / (2.0 - 2.0 * b));
        f = 1.0 - f_b * (1.0 - xi + sin(M_PI * xi) / M_PI);
        df = (1.0 / (2.0 - 2.0 * b)) * (1.0 - cos(M_PI * xi));
    }

    *slave = p0->slave_position + ds * f;

    if (slave_vel != NULL) {
        *slave_vel = ds * df / dm;
    }

    return 0;
}

int maxis_cam_cycloidal(const maxis_cam_point_t *p0, const maxis_cam_point_t *p1,
                         double master, double *slave, double *slave_vel) {
    if (p0 == NULL || p1 == NULL || slave == NULL) return -1;

    double m0 = p0->master_position;
    double m1 = p1->master_position;
    double dm = m1 - m0;
    if (fabs(dm) < 1e-12) return -1;

    double x = (master - m0) / dm;
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;

    double ds = p1->slave_position - p0->slave_position;

    /* Cycloidal curve:
     *   f(x) = x - sin(2*pi*x) / (2*pi)
     *   f'(x) = 1 - cos(2*pi*x)
     *   f''(x) = 2*pi*sin(2*pi*x)
     *
     * Properties:
     *   f(0)=0, f(1)=1
     *   f'(0)=0, f'(1)=0
     *   f''(0)=0, f''(1)=0
     *
     * Ideal for pick-and-place: zero vel/accel at start and end.
     */

    double f = x - sin(2.0 * M_PI * x) / (2.0 * M_PI);
    *slave = p0->slave_position + ds * f;

    if (slave_vel != NULL) {
        double df = 1.0 - cos(2.0 * M_PI * x);
        *slave_vel = ds * df / dm;
    }

    return 0;
}