/**
 * sto_bench_pfdavg.c — PFDavg Computation Benchmark Suite
 *
 * Benchmarks the STO safety function computational kernels:
 *   - PFDavg for 1oo1, 1oo2, 2oo3, 2oo4 architectures
 *   - Generalized MooN binomial model
 *   - Markov chain time-varying model
 *   - Monte Carlo uncertainty quantification
 *   - Golden-section proof test optimization
 *
 * Each benchmark runs N_ITER iterations and reports:
 *   - Total execution time (clock cycles / wall time)
 *   - Operations per second
 *   - Numerical stability (variance across iterations)
 */
#include <stdio.h>
#include <math.h>
#include <time.h>
#include <string.h>
#include "sto_core.h"

#define N_ITER          100000
#define N_MONTE_CARLO   10000
#define N_MARKOV_SAMPLES 5000

static double get_time_sec(void) {
    return (double)clock() / (double)CLOCKS_PER_SEC;
}

static void bench_pfdavg_1oo1(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    for (int i = 0; i < N_ITER; i++) {
        double ldu = 1e-6 + 1e-12 * (double)(i % 100);
        double t1  = 8760.0;
        sum += sto_pfdavg_1oo1(ldu, t1);
    }
    double dt = get_time_sec() - t0;
    printf("  PFDavg 1oo1:         %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_ITER, dt, (double)N_ITER / dt, sum);
}

static void bench_pfdavg_1oo2(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    for (int i = 0; i < N_ITER; i++) {
        sum += sto_pfdavg_1oo2(1e-6, 8760.0, 0.05);
    }
    double dt = get_time_sec() - t0;
    printf("  PFDavg 1oo2:         %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_ITER, dt, (double)N_ITER / dt, sum);
}

static void bench_pfdavg_general(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    for (int i = 0; i < N_ITER; i++) {
        sum += sto_pfdavg_general(2, 3, 1e-6, 8760.0, 0.05);
    }
    double dt = get_time_sec() - t0;
    printf("  PFDavg 2oo3 (gen):   %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_ITER, dt, (double)N_ITER / dt, sum);
}

static void bench_pfdavg_markov(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    for (int i = 0; i < N_MARKOV_SAMPLES; i++) {
        sum += sto_pfdavg_1oo2_markov(1e-6, 8760.0, 8760.0, 100.0);
    }
    double dt = get_time_sec() - t0;
    printf("  Markov 1oo2:         %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_MARKOV_SAMPLES, dt, (double)N_MARKOV_SAMPLES / dt, sum);
}

static void bench_monte_carlo(void) {
    STO_MonteCarloResult mc_result;
    double t0 = get_time_sec();
    int total = 0;
    for (int i = 0; i < 50; i++) {
        int rc = sto_monte_carlo_pfdavg(
            1e-6, 1e-7, 8760.0, 0.05, 0.02, 2, N_MONTE_CARLO, &mc_result);
        if (rc == 0) total++;
    }
    double dt = get_time_sec() - t0;
    printf("  Monte Carlo 50x%d:   %9d ops in %.4f s  (%8.0f calls/s)  [pass=%d, mean=%.2e]\n",
           N_MONTE_CARLO, 50 * N_MONTE_CARLO, dt,
           (double)(50 * N_MONTE_CARLO) / dt, total, mc_result.pfdavg_mean);
}

static void bench_optimal_proof_test(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    for (int i = 0; i < N_ITER / 10; i++) {
        sum += sto_optimal_proof_test_interval(
            1e-6, 0.05, 2, 200.0, 500000.0, 1000.0, 87600.0);
    }
    double dt = get_time_sec() - t0;
    printf("  Golden-section opt:  %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_ITER / 10, dt, (double)(N_ITER / 10) / dt, sum);
}

static void bench_sil_classification(void) {
    double t0 = get_time_sec();
    volatile int sum = 0;
    for (int i = 0; i < N_ITER * 10; i++) {
        double pfd = 1e-6 * (double)(i % 1000 + 1);
        sum += (int)sto_pfdavg_to_sil(pfd);
    }
    double dt = get_time_sec() - t0;
    printf("  SIL classification:  %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%d]\n",
           N_ITER * 10, dt, (double)(N_ITER * 10) / dt, sum);
}

static void bench_all_architectures(void) {
    double t0 = get_time_sec();
    volatile double sum = 0.0;
    double ldu = 1e-6, t1 = 8760.0, beta = 0.05, mttr = 8.0;
    for (int i = 0; i < N_ITER; i++) {
        sum += sto_pfdavg_1oo1(ldu, t1);
        sum += sto_pfdavg_1oo2(ldu, t1, beta);
        sum += sto_pfdavg_2oo3(ldu, t1, beta);
        sum += sto_pfdavg_2oo2(ldu, t1);
        sum += sto_pfdavg_2oo4(ldu, t1, beta);
        sum += sto_pfh_1oo1(ldu);
        sum += sto_pfh_1oo2(ldu, mttr, beta);
        sum += sto_pfh_2oo3(ldu, mttr, beta);
        sum += sto_pfh_2oo4(ldu, mttr, beta);
    }
    double dt = get_time_sec() - t0;
    printf("  All 9 arch formulas: %9d ops in %.4f s  (%8.0f ops/s)  [volatile sum=%.2e]\n",
           N_ITER * 9, dt, (double)(N_ITER * 9) / dt, sum);
}

int main(void) {
    printf("=== STO PFDavg Computational Benchmark Suite ===\n");
    printf("Reference: IEC 61508-6:2010 Annex B, IEC 61800-5-2:2016\n\n");

    printf("--- PFDavg Formula Kernels ---\n");
    bench_pfdavg_1oo1();
    bench_pfdavg_1oo2();
    bench_pfdavg_general();

    printf("\n--- Advanced Analysis Methods ---\n");
    bench_pfdavg_markov();
    bench_monte_carlo();
    bench_optimal_proof_test();

    printf("\n--- Batch Processing ---\n");
    bench_sil_classification();
    bench_all_architectures();

    printf("\n=== Benchmark Complete ===\n");
    return 0;
}
