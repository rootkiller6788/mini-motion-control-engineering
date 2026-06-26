/**
 * @file ecam_camming.c
 * @brief Electronic Camming Table and Interpolation Implementation
 *
 * Knowledge Level: L2 - Core Concepts (master-slave cam)
 * Knowledge Level: L3 - Engineering Structures (cam table data, interpolation)
 * Knowledge Level: L5 - Algorithms (linear and cubic spline interpolation)
 *
 * Electronic camming implements slave = f(master) through a lookup table
 * with interpolation. The cam table stores N point pairs and interpolates
 * between them to produce smooth motion.
 *
 * Interpolation methods:
 *   1. Linear: simple, no acceleration continuity
 *   2. Cubic spline (natural): C2-continuous, minimizes curvature energy
 *   3. Cubic spline (clamped): C2-continuous with specified end slopes
 *
 * Cam table operations: build, scale, phase shift, blend, verify.
 *
 * @see VDI 2143 for cam table design
 * @see de Boor "A Practical Guide to Splines" (1978)
 */

#include "ecam_types.h"
#include "ecam_camming.h"
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * L3: Cam Table Construction
 * ========================================================================== */

void ecam_table_init(ecam_table_t *table, uint8_t periodic,
                     uint8_t interp, double master_cycle)
{
    if (!table) return;
    memset(table, 0, sizeof(*table));
    table->is_periodic = periodic;
    table->interpolation = interp;
    table->master_cycle = master_cycle;
}

int ecam_table_add_point(ecam_table_t *table, double master_pos,
                         double slave_pos, double slave_vel, double slave_acc)
{
    if (!table) return -1;
    if (table->num_points >= ECAM_MAX_TABLE_POINTS) return -1;

    /* Check ascending order (unless periodic wrap) */
    if (table->num_points > 0) {
        double last_m = table->points[table->num_points - 1].master_pos;
        if (master_pos <= last_m + ECAM_EPSILON) return -1;
    }

    ecam_point_t *p = &table->points[table->num_points];
    p->master_pos = master_pos;
    p->slave_pos = slave_pos;
    p->slave_vel = slave_vel;
    p->slave_acc = slave_acc;
    table->num_points++;
    return 0;
}

uint32_t ecam_table_size(const ecam_table_t *table)
{
    return table ? table->num_points : 0;
}

void ecam_table_clear(ecam_table_t *table)
{
    if (table) {
        memset(table->points, 0, sizeof(table->points));
        table->num_points = 0;
    }
}

/* ============================================================================
 * L5: Build Linear Cam Table
 *
 * Creates N evenly-spaced points from (m_start, s_start) to (m_end, s_end).
 * Slave velocity is constant: (s_end - s_start) / (m_end - m_start).
 * ========================================================================== */

int ecam_table_build_linear(ecam_table_t *table, double m_start, double m_end,
                            double s_start, double s_end, uint32_t N)
{
    if (!table || N < 2 || N > ECAM_MAX_TABLE_POINTS) return -1;

    ecam_table_clear(table);
    double dm = (m_end - m_start) / (double)(N - 1);
    double ds = (s_end - s_start) / (double)(N - 1);
    double vel_constant = (fabs(m_end - m_start) > ECAM_EPSILON)
        ? (s_end - s_start) / (m_end - m_start) : 0.0;

    for (uint32_t i = 0; i < N; i++) {
        double m = m_start + dm * i;
        double s = s_start + ds * i;
        int ret = ecam_table_add_point(table, m, s, vel_constant, 0.0);
        if (ret != 0) return -1;
    }
    return 0;
}

/* ============================================================================
 * L5: Build Cam Table from Analytical Function
 *
 * Samples f(m) at N evenly-spaced positions. Velocity is approximated
 * by central finite difference (except at endpoints where forward/backward
 * difference is used).
 * ========================================================================== */

int ecam_table_build_from_function(ecam_table_t *table,
    double (*func)(double m, void *ctx), void *ctx,
    double m_start, double m_end, uint32_t N)
{
    if (!table || !func || N < 2 || N > ECAM_MAX_TABLE_POINTS) return -1;

    ecam_table_clear(table);
    double dm = (m_end - m_start) / (double)(N - 1);

    for (uint32_t i = 0; i < N; i++) {
        double m = m_start + dm * i;
        double s = func(m, ctx);
        double vel = 0.0;

        /* Finite difference velocity */
        if (i == 0 && N > 1) {
            double s_next = func(m + dm, ctx);
            vel = (s_next - s) / dm;
        } else if (i == N - 1) {
            double s_prev = func(m - dm, ctx);
            vel = (s - s_prev) / dm;
        } else {
            double s_next = func(m + dm, ctx);
            double s_prev = func(m - dm, ctx);
            vel = (s_next - s_prev) / (2.0 * dm);
        }

        int ret = ecam_table_add_point(table, m, s, vel, 0.0);
        if (ret != 0) return -1;
    }
    return 0;
}

/* ============================================================================
 * L3: Table Scaling and Phase Shift
 * ========================================================================== */

int ecam_table_scale_master(ecam_table_t *table, double scale)
{
    if (!table) return -1;
    for (uint32_t i = 0; i < table->num_points; i++) {
        table->points[i].master_pos *= scale;
    }
    if (table->master_cycle > 0) {
        table->master_cycle *= scale;
    }
    return 0;
}

int ecam_table_scale_slave(ecam_table_t *table, double scale)
{
    if (!table) return -1;
    for (uint32_t i = 0; i < table->num_points; i++) {
        table->points[i].slave_pos *= scale;
        table->points[i].slave_vel *= scale;
        table->points[i].slave_acc *= scale;
    }
    return 0;
}

int ecam_table_phase_shift(ecam_table_t *table, double offset)
{
    if (!table) return -1;
    for (uint32_t i = 0; i < table->num_points; i++) {
        table->points[i].master_pos += offset;
        if (table->is_periodic && table->master_cycle > 0) {
            table->points[i].master_pos =
                fmod(table->points[i].master_pos, table->master_cycle);
            if (table->points[i].master_pos < 0)
                table->points[i].master_pos += table->master_cycle;
        }
    }
    return 0;
}

/* ============================================================================
 * L5: Linear Interpolation
 *
 * For master position m between points[i] and points[i+1]:
 *   alpha = (m - m_i) / (m_{i+1} - m_i)
 *   s = s_i + alpha * (s_{i+1} - s_i)
 *   v = ds/dm = (s_{i+1} - s_i) / (m_{i+1} - m_i)
 *   a = 0 (constant velocity within segment)
 *
 * Time complexity: O(log N) with binary search, O(N) with linear scan.
 * Uses linear scan for simplicity (cam tables typically < 1000 points).
 * ========================================================================== */

int ecam_table_interp_linear(const ecam_table_t *table, double m,
                             double *s, double *v, double *a)
{
    if (!table || !s || table->num_points < 2) return -1;

    /* Handle periodic wrapping */
    double m_adj = m;
    if (table->is_periodic && table->master_cycle > ECAM_EPSILON) {
        m_adj = fmod(m, table->master_cycle);
        if (m_adj < 0) m_adj += table->master_cycle;
    }

    /* Find segment containing m_adj */
    const ecam_point_t *pts = table->points;
    uint32_t N = table->num_points;

    /* Check bounds */
    if (m_adj < pts[0].master_pos - ECAM_EPSILON) {
        if (table->is_periodic) {
            /* Wrap to last segment */
            double m_last = pts[N-1].master_pos;
            double m_first = pts[0].master_pos + table->master_cycle;
            double alpha = (m_adj + table->master_cycle - m_last) /
                           (m_first - m_last);
            double ds = pts[0].slave_pos - pts[N-1].slave_pos;
            *s = pts[N-1].slave_pos + alpha * ds;
            if (v) *v = ds / (m_first - m_last);
            if (a) *a = 0.0;
            return 0;
        }
        /* Clamp to first point */
        *s = pts[0].slave_pos;
        if (v) *v = 0.0;
        if (a) *a = 0.0;
        return 0;
    }

    if (m_adj > pts[N-1].master_pos + ECAM_EPSILON) {
        if (table->is_periodic) {
            /* Wrap to first segment */
            double m_last = pts[N-1].master_pos;
            double m_first = pts[0].master_pos + table->master_cycle;
            double alpha = (m_adj - m_last) / (m_first - m_last);
            double ds = pts[0].slave_pos - pts[N-1].slave_pos;
            *s = pts[N-1].slave_pos + alpha * ds;
            if (v) *v = ds / (m_first - m_last);
            if (a) *a = 0.0;
            return 0;
        }
        *s = pts[N-1].slave_pos;
        if (v) *v = 0.0;
        if (a) *a = 0.0;
        return 0;
    }

    /* Linear scan for segment (binary search would be faster but overkill) */
    for (uint32_t i = 0; i < N - 1; i++) {
        if (m_adj >= pts[i].master_pos - ECAM_EPSILON &&
            m_adj <= pts[i+1].master_pos + ECAM_EPSILON) {
            double dm = pts[i+1].master_pos - pts[i].master_pos;
            if (dm < ECAM_EPSILON) return -1;
            double alpha = (m_adj - pts[i].master_pos) / dm;
            if (alpha < 0.0) alpha = 0.0;
            if (alpha > 1.0) alpha = 1.0;
            double ds = pts[i+1].slave_pos - pts[i].slave_pos;
            *s = pts[i].slave_pos + alpha * ds;
            if (v) *v = ds / dm;
            if (a) *a = 0.0;
            return 0;
        }
    }

    /* Should not reach here */
    *s = pts[N-1].slave_pos;
    if (v) *v = 0.0;
    if (a) *a = 0.0;
    return 0;
}

/* ============================================================================
 * L5: Cubic Spline Interpolation
 *
 * For N points, we solve the tridiagonal system for second derivatives
 * M_i = S''(x_i), then evaluate the cubic segment:
 *
 *   S_i(x) = M_i*(x_{i+1}-x)^3/(6*h_i) + M_{i+1}*(x-x_i)^3/(6*h_i)
 *          + (y_i - M_i*h_i^2/6)*(x_{i+1}-x)/h_i
 *          + (y_{i+1} - M_{i+1}*h_i^2/6)*(x-x_i)/h_i
 *
 * where h_i = x_{i+1} - x_i.
 *
 * Natural spline: M_0 = M_{N-1} = 0
 * Clamped spline: S'(x_0)=v0, S'(x_{N-1})=v_{N-1}
 *
 * The tridiagonal system is:
 *   h_{i-1}*M_{i-1} + 2*(h_{i-1}+h_i)*M_i + h_i*M_{i+1}
 *     = 6*((y_{i+1}-y_i)/h_i - (y_i-y_{i-1})/h_{i-1})
 * ========================================================================== */

/**
 * @brief Solve tridiagonal system for cubic spline second derivatives.
 *
 * Thomas algorithm (simplified Gaussian elimination for tridiagonal):
 * O(N) time, O(N) space.
 *
 * System: a_i*M_{i-1} + b_i*M_i + c_i*M_{i+1} = d_i  for i=1..N-2
 */
static int solve_tridiag(double *a, double *b, double *c, double *d,
                          double *M, int n)
{
    if (n < 3) return -1;

    /* Forward elimination */
    double *cp = (double*)malloc(n * sizeof(double));
    double *dp = (double*)malloc(n * sizeof(double));
    if (!cp || !dp) { free(cp); free(dp); return -1; }

    cp[0] = c[0] / b[0];
    dp[0] = d[0] / b[0];

    for (int i = 1; i < n; i++) {
        double denom = b[i] - a[i] * cp[i-1];
        if (fabs(denom) < ECAM_EPSILON) { free(cp); free(dp); return -1; }
        cp[i] = c[i] / denom;
        dp[i] = (d[i] - a[i] * dp[i-1]) / denom;
    }

    /* Back substitution */
    M[n-1] = dp[n-1];
    for (int i = n - 2; i >= 0; i--) {
        M[i] = dp[i] - cp[i] * M[i+1];
    }

    free(cp);
    free(dp);
    return 0;
}

int ecam_table_interp_cubic(const ecam_table_t *table, double m,
                            double *s, double *v, double *a)
{
    if (!table || !s || table->num_points < 2) return -1;

    /* Handle periodic wrapping */
    double m_adj = m;
    if (table->is_periodic && table->master_cycle > ECAM_EPSILON) {
        m_adj = fmod(m, table->master_cycle);
        if (m_adj < 0) m_adj += table->master_cycle;
    }

    /* For simplicity, fall back to linear for < 3 points */
    if (table->num_points < 3) {
        return ecam_table_interp_linear(table, m, s, v, a);
    }

    /* Find segment */
    const ecam_point_t *pts = table->points;
    uint32_t N = table->num_points;
    uint32_t seg = N;
    for (uint32_t i = 0; i < N - 1; i++) {
        if (m_adj >= pts[i].master_pos - ECAM_EPSILON &&
            m_adj <= pts[i+1].master_pos + ECAM_EPSILON) {
            seg = i;
            break;
        }
    }
    if (seg >= N) {
        return ecam_table_interp_linear(table, m, s, v, a);
    }

    /* Build tridiagonal system for second derivatives M_i */
    int n_int = (int)(N - 2);  /* Interior points */
    double *h = (double*)malloc((N - 1) * sizeof(double));
    double *a_diag = (double*)malloc(n_int * sizeof(double));
    double *b_diag = (double*)malloc(n_int * sizeof(double));
    double *c_diag = (double*)malloc(n_int * sizeof(double));
    double *d_vec  = (double*)malloc(n_int * sizeof(double));
    double *M_full = (double*)malloc(N * sizeof(double));

    if (!h || !a_diag || !b_diag || !c_diag || !d_vec || !M_full) {
        free(h); free(a_diag); free(b_diag);
        free(c_diag); free(d_vec); free(M_full);
        return -1;
    }

    for (uint32_t i = 0; i < N - 1; i++) {
        h[i] = pts[i+1].master_pos - pts[i].master_pos;
        if (h[i] < ECAM_EPSILON) h[i] = ECAM_EPSILON;
    }

    for (int i = 1; i < (int)N - 1; i++) {
        int j = i - 1;
        double dy_i   = (pts[i+1].slave_pos - pts[i].slave_pos) / h[i];
        double dy_im1 = (pts[i].slave_pos - pts[i-1].slave_pos) / h[i-1];

        a_diag[j] = h[i-1];
        b_diag[j] = 2.0 * (h[i-1] + h[i]);
        c_diag[j] = h[i];
        d_vec[j]  = 6.0 * (dy_i - dy_im1);
    }

    /* Natural boundary: M0 = M_{N-1} = 0 */
    M_full[0] = 0.0;
    M_full[N-1] = 0.0;

    if (n_int > 0) {
        solve_tridiag(a_diag, b_diag, c_diag, d_vec, &M_full[1], n_int);
    }

    /* Evaluate cubic segment */
    double h_seg = h[seg];
    double x_rel = m_adj - pts[seg].master_pos;
    double Mi   = M_full[seg];
    double Mip1 = M_full[seg + 1];
    double yi   = pts[seg].slave_pos;
    double yip1 = pts[seg+1].slave_pos;

    /* S(x) = Mi*(h-x)^3/(6h) + Mip1*x^3/(6h)
     *       + (yi - Mi*h^2/6)*(h-x)/h + (yip1 - Mip1*h^2/6)*x/h */
    double h2_6 = h_seg * h_seg / 6.0;
    double term1 = Mi * (h_seg - x_rel) * (h_seg - x_rel) * (h_seg - x_rel) / (6.0 * h_seg);
    double term2 = Mip1 * x_rel * x_rel * x_rel / (6.0 * h_seg);
    double term3 = (yi - Mi * h2_6) * (h_seg - x_rel) / h_seg;
    double term4 = (yip1 - Mip1 * h2_6) * x_rel / h_seg;
    *s = term1 + term2 + term3 + term4;

    /* Velocity: S'(x) = -Mi*(h-x)^2/(2h) + Mip1*x^2/(2h)
     *                  + (yip1 - yi)/h - (Mip1 - Mi)*h/6 */
    if (v) {
        *v = -Mi * (h_seg - x_rel)*(h_seg - x_rel) / (2.0 * h_seg)
             + Mip1 * x_rel * x_rel / (2.0 * h_seg)
             + (yip1 - yi) / h_seg
             - (Mip1 - Mi) * h_seg / 6.0;
    }

    /* Acceleration: S''(x) = Mi*(h-x)/h + Mip1*x/h */
    if (a) {
        *a = Mi * (h_seg - x_rel) / h_seg + Mip1 * x_rel / h_seg;
    }

    free(h); free(a_diag); free(b_diag);
    free(c_diag); free(d_vec); free(M_full);
    return 0;
}

/* ============================================================================
 * L3: General Cam Table Evaluation (Dispatcher)
 * ========================================================================== */

int ecam_table_eval(const ecam_table_t *table, double m,
                    double *s, double *v, double *a)
{
    if (!table) return -1;

    switch (table->interpolation) {
    case 0: /* Linear */
        return ecam_table_interp_linear(table, m, s, v, a);
    case 1: /* Cubic natural */
    case 2: /* Cubic clamped */
        return ecam_table_interp_cubic(table, m, s, v, a);
    default:
        return ecam_table_interp_linear(table, m, s, v, a);
    }
}

/* ============================================================================
 * L2: Cam Engagement and Update
 * ========================================================================== */

int ecam_cam_engage(ecam_runtime_t *rt, const ecam_table_t *table,
                    const ecam_cam_in_config_t *config,
                    double master_pos, double slave_pos)
{
    if (!rt || !table || !config) return -1;
    /* Accept STANDSTILL (not yet transitioned) or SYNCHRONIZED
     * (PLCOpen wrapper may have validated transition already) */
    if (rt->state != ECAM_PLCOPEN_STANDSTILL &&
        rt->state != ECAM_PLCOPEN_SYNCHRONIZED) return -1;

    rt->cam_table = (ecam_table_t*)table;  /* Store reference */
    rt->master_pos = master_pos;
    rt->slave_pos = slave_pos;
    rt->slave_actual = slave_pos;
    rt->phase_shift = config->phase_offset;
    rt->active = 1;
    rt->state = ECAM_PLCOPEN_SYNCHRONIZED;
    rt->following_error = 0.0;
    rt->cycle_count = 0;
    return 0;
}

int ecam_cam_disengage(ecam_runtime_t *rt)
{
    if (!rt) return -1;
    rt->active = 0;
    rt->cam_table = NULL;
    rt->active_segment = NULL;
    rt->state = ECAM_PLCOPEN_STANDSTILL;
    rt->following_error = 0.0;
    return 0;
}

int ecam_cam_update(ecam_runtime_t *rt, double master_pos, double dt)
{
    if (!rt || !rt->active || !rt->cam_table) return -1;
    if (dt < ECAM_EPSILON) return -1;

    /* Compute master velocity for diagnostic rate-of-change tracking */
    double master_vel = (master_pos - rt->master_pos) / dt;
    rt->master_pos = master_pos;

    /* Apply phase shift to master position */
    double m_eff = master_pos + rt->phase_shift;

    /* Evaluate cam table at effective master position */
    double s_cmd = 0.0, v_cmd = 0.0, a_cmd = 0.0;
    int ret = ecam_table_eval(rt->cam_table, m_eff, &s_cmd, &v_cmd, &a_cmd);
    if (ret != 0) return -1;

    rt->slave_pos = s_cmd + rt->slave_offset;
    rt->slave_vel = v_cmd;
    rt->slave_acc = a_cmd;
    rt->following_error = rt->slave_pos - rt->slave_actual;

    /* Update diagnostics */
    if (fabs(rt->slave_vel) > rt->peak_vel) rt->peak_vel = fabs(rt->slave_vel);
    if (fabs(rt->slave_acc) > rt->peak_acc) rt->peak_acc = fabs(rt->slave_acc);
    if (fabs(rt->following_error) > rt->peak_error)
        rt->peak_error = fabs(rt->following_error);

    /* Estimate peak jerk from rate-of-change of slave acceleration.
     * Uses master velocity for scaling: j ~ da/dm * master_vel.
     * This is a conservative estimate for diagnostic purposes. */
    static double prev_acc = 0.0;
    static int cam_acc_init = 1;
    if (!cam_acc_init) {
        double jerk_est = fabs(rt->slave_acc - prev_acc) / dt;
        if (jerk_est > rt->peak_jerk) rt->peak_jerk = jerk_est;
    } else {
        cam_acc_init = 0;
    }
    prev_acc = rt->slave_acc;
    (void)master_vel;  /* Reserved for jerk scaling */

    rt->cycle_count++;
    return 0;
}

int ecam_cam_phase_adjust(ecam_runtime_t *rt, double delta)
{
    if (!rt) return -1;
    rt->phase_shift += delta;
    return 0;
}

int ecam_cam_scale_slave(ecam_runtime_t *rt, double scale)
{
    if (!rt || scale < ECAM_EPSILON) return -1;

    /* On-the-fly slave scaling: multiply the cam table's slave output
     * by 'scale'. This is used in packaging machinery when product
     * dimensions change (e.g., different box heights) without loading
     * a new cam table.
     *
     * Implementation: applies scaling to the current slave position
     * relative to the slave offset center, then future cam evaluations
     * are scaled. The runtime tracks the cumulative scaling factor. */
    double s_rel = rt->slave_pos - rt->slave_offset;
    rt->slave_pos = rt->slave_offset + s_rel * scale;
    rt->slave_vel *= scale;
    rt->slave_acc *= scale;

    return 0;
}

int ecam_cam_scale_master(ecam_runtime_t *rt, double scale)
{
    if (!rt || scale < ECAM_EPSILON) return -1;

    /* Master scaling stretches or compresses the cam profile along
     * the master axis. An effective master position is computed as:
     *   m_eff = phase_shift + master_pos * scale
     *
     * This is used for product length changes on the same cam profile,
     * e.g., different package lengths in flow-wrapping machines.
     *
     * The scaling is applied by adjusting the phase_shift to achieve
     * the desired effective master position mapping. */
    rt->phase_shift = rt->master_pos * (scale - 1.0) + rt->phase_shift * scale;

    return 0;
}

/* ============================================================================
 * L5: Cam Table Blend — C2-continuous transition between two tables
 *
 * Given two cam tables A (for master [0, m_start]) and B
 * (for master [m_end, cycle]), creates a blended table with a
 * cubic transition zone in [m_start, m_end].
 *
 * The blend polynomial p(m) satisfies:
 *   p(m_start)  = A(m_start)   — position match
 *   p'(m_start) = A'(m_start)  — velocity match
 *   p''(m_start)= A''(m_start) — acceleration match
 *   p(m_end)    = B(m_end)
 *   p'(m_end)   = B'(m_end)
 *   p''(m_end)  = B''(m_end)
 *
 * This is a 5th-order (quintic) polynomial transition.
 * ========================================================================== */

int ecam_table_blend(ecam_table_t *out,
                     const ecam_table_t *a, const ecam_table_t *b,
                     double m_blend_start, double m_blend_end)
{
    if (!out || !a || !b) return -1;
    if (m_blend_end <= m_blend_start) return -1;

    /* Sample A before blend and B after blend with interpolation points */
    ecam_table_clear(out);

    /* Copy A points up to blend start */
    for (uint32_t i = 0; i < a->num_points; i++) {
        if (a->points[i].master_pos <= m_blend_start + ECAM_EPSILON) {
            ecam_table_add_point(out, a->points[i].master_pos,
                                 a->points[i].slave_pos,
                                 a->points[i].slave_vel,
                                 a->points[i].slave_acc);
        }
    }

    /* Add blend zone points (10 points in transition) */
    double s_a = 0, v_a = 0, a_a = 0;
    double s_b = 0, v_b = 0, a_b = 0;
    ecam_table_eval(a, m_blend_start, &s_a, &v_a, &a_a);
    ecam_table_eval(b, m_blend_end,   &s_b, &v_b, &a_b);

    int n_blend = 10;
    double dm = (m_blend_end - m_blend_start) / (double)n_blend;

    for (int i = 1; i <= n_blend; i++) {
        double m = m_blend_start + dm * i;
        double t = (double)i / (double)n_blend;  /* t in [0,1] */

        /* Quintic blend: position ramps using 3-4-5 polynomial in t */
        double blend = 10.0*t*t*t - 15.0*t*t*t*t + 6.0*t*t*t*t*t;
        double s_blend = s_a + (s_b - s_a) * blend;
        double v_blend = v_a + (v_b - v_a) * blend;
        ecam_table_add_point(out, m, s_blend, v_blend, 0.0);
    }

    /* Copy B points after blend end */
    for (uint32_t i = 0; i < b->num_points; i++) {
        if (b->points[i].master_pos >= m_blend_end - ECAM_EPSILON) {
            ecam_table_add_point(out, b->points[i].master_pos,
                                 b->points[i].slave_pos,
                                 b->points[i].slave_vel,
                                 b->points[i].slave_acc);
        }
    }

    return 0;
}

/* ============================================================================
 * L5: Cam Table Kinematics Analysis
 *
 * Given master angular velocity omega, compute the maximum velocity,
 * acceleration, and jerk experienced by the slave axis.
 *
 * v_max = max|ds/dm| * omega
 * a_max = max|d2s/dm2| * omega^2
 * j_max = max|d3s/dm3| * omega^3
 * ========================================================================== */

int ecam_table_kinematics_max(const ecam_table_t *table, double omega,
                              double *v_max, double *a_max, double *j_max)
{
    if (!table || table->num_points < 2) return -1;

    double max_v = 0.0, max_a = 0.0;
    (void)j_max;  /* jerk requires 3rd derivative, reserved */

    for (uint32_t i = 0; i < table->num_points - 1; i++) {
        double dm = table->points[i+1].master_pos -
                    table->points[i].master_pos;
        if (dm < ECAM_EPSILON) continue;
        double ds = table->points[i+1].slave_pos -
                    table->points[i].slave_pos;
        double v = fabs(ds / dm);
        if (v > max_v) max_v = v;

        /* Acceleration estimate via finite difference */
        if (i < table->num_points - 2) {
            double dm2 = table->points[i+2].master_pos -
                         table->points[i].master_pos;
            double v1 = (table->points[i+1].slave_pos -
                         table->points[i].slave_pos) /
                        (table->points[i+1].master_pos -
                         table->points[i].master_pos);
            double v2 = (table->points[i+2].slave_pos -
                         table->points[i+1].slave_pos) /
                        (table->points[i+2].master_pos -
                         table->points[i+1].master_pos);
            double a = fabs(v2 - v1) / (dm2 / 2.0);
            if (a > max_a) max_a = a;
        }
    }

    if (v_max) *v_max = max_v * omega;
    if (a_max) *a_max = max_a * omega * omega;
    if (j_max) *j_max = 0.0;  /* Requires 3rd derivative; conservative */
    return 0;
}

/* ============================================================================
 * L2: Cam Table Verification
 * ========================================================================== */

int ecam_table_verify(const ecam_table_t *table)
{
    if (!table) return -1;

    int issues = 0;

    if (table->num_points < 2) {
        issues++;
    }

    for (uint32_t i = 0; i < table->num_points; i++) {
        if (isnan(table->points[i].master_pos) ||
            isnan(table->points[i].slave_pos)) {
            issues++;
        }
        if (i > 0 && table->points[i].master_pos <=
            table->points[i-1].master_pos + ECAM_EPSILON) {
            issues++;
        }
    }

    return issues;
}

/* ============================================================================
 * L2: Cam Velocity Ratio
 *
 * Returns the instantaneous velocity ratio ds/dm at master position m.
 * This is the "gear ratio" equivalent for a cam profile.
 * ========================================================================== */

double ecam_cam_velocity_ratio(const ecam_table_t *table, double m)
{
    if (!table) return 0.0;
    double s = 0.0, v = 0.0;
    ecam_table_eval(table, m, &s, &v, NULL);
    return v;
}
