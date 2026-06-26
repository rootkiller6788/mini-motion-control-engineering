/**
 * @file example_resonance_suppression.c
 * @brief Mechanical resonance suppression with notch filter
 *
 * Demonstrates:
 *   - Two-mass mechanical system with compliant coupling
 *   - Resonance frequency calculation
 *   - Notch filter design and application
 *   - Comparison of torque command spectrum with/without notch
 *
 * This simulates a servo motor coupled to a load through a flexible
 * shaft, creating a resonant peak at f_res. Without proper filtering,
 * this resonance can excite instability in the velocity loop.
 */

#include <stdio.h>
#include <math.h>
#include "../include/servo_core.h"
#include "../include/servo_filter.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== Resonance Suppression with Notch Filter ===\n\n");

    /* Two-mass system parameters */
    double Jm_kgcm2 = 1.82;    /* Motor inertia */
    double Jl_kgcm2 = 9.10;    /* Load inertia (5x motor) */
    double K_nm_per_rad = 5000.0; /* Shaft stiffness */

    double Jm = Jm_kgcm2 * 1e-4;  /* kg.m^2 */
    double Jl = Jl_kgcm2 * 1e-4;  /* kg.m^2 */

    /* Resonance and anti-resonance frequencies */
    double f_res  = (1.0 / (2.0 * M_PI)) * sqrt(K_nm_per_rad * (Jm + Jl) / (Jm * Jl));
    double f_anti = (1.0 / (2.0 * M_PI)) * sqrt(K_nm_per_rad / Jl);

    printf("Two-Mass System Parameters:\n");
    printf("  Motor inertia Jm: %.4f kg.cm2 (%.6f kg.m2)\n", Jm_kgcm2, Jm);
    printf("  Load inertia Jl:  %.4f kg.cm2 (%.6f kg.m2)\n", Jl_kgcm2, Jl);
    printf("  Inertia ratio:    %.1f : 1\n", Jl_kgcm2 / Jm_kgcm2);
    printf("  Shaft stiffness:  %.0f Nm/rad\n", K_nm_per_rad);
    printf("\nResonance Frequencies:\n");
    printf("  f_resonance  = %.1f Hz\n", f_res);
    printf("  f_anti_reson = %.1f Hz\n", f_anti);

    /* ---- Notch filter design ---- */
    double fs_hz = 16000.0; /* PWM/sampling frequency */
    double Q = 3.0;         /* Quality factor */

    printf("\n--- Notch Filter Design ---\n");
    printf("  Center frequency: %.1f Hz\n", f_res);
    printf("  Quality factor Q: %.1f\n", Q);
    printf("  Bandwidth:        %.1f Hz (%.1f%% of fc)\n",
           f_res / Q, 100.0 / Q);

    notch_filter_t notch;
    notch_init(&notch, f_res, Q, fs_hz);

    /* ---- Frequency response simulation ---- */
    printf("\n--- Frequency Response (simplified) ---\n");
    printf("%10s %15s %15s\n", "Freq [Hz]", "Gain (no filt)", "Gain (notch)");

    for (int i = 0; i <= 20; i++) {
        double f_test = f_res * (0.5 + (double)i * 0.05);
        if (f_test > fs_hz / 2.0) break;

        /* Simulate sinusoidal input at f_test */
        notch_reset(&notch);
        double max_out = 0.0;
        double max_in = 0.0;
        int N = (int)(fs_hz / f_test * 10); /* 10 cycles */
        if (N < 100) N = 100;

        for (int k = 0; k < N; k++) {
            double t = k / fs_hz;
            double input = sin(2.0 * M_PI * f_test * t);
            double output = notch_step(&notch, input);
            if (fabs(input) > max_in) max_in = fabs(input);
            if (fabs(output) > max_out) max_out = fabs(output);
        }

        double gain = (max_in > 0.0) ? max_out / max_in : 0.0;
        double gain_db = 20.0 * log10(gain > 1e-9 ? gain : 1e-9);

        /* Two-mass system approximate transfer gain without notch */
        double w = 2.0 * M_PI * f_test;
        double w_res = 2.0 * M_PI * f_res;
        double w_anti = 2.0 * M_PI * f_anti;
        double tf_gain = (w_anti * w_anti - w * w) / (w_res * w_res - w * w);
        if (fabs(tf_gain) > 100.0) tf_gain = 100.0;
        double tf_db = 20.0 * log10(fabs(tf_gain) > 1e-6 ? fabs(tf_gain) : 1e-6);

        printf("%10.1f %15.2f %15.2f\n", f_test, tf_db, gain_db);
    }

    /* ---- Resonance ratio assessment ---- */
    printf("\n--- Assessment ---\n");
    if (f_res > 500.0) {
        printf("Resonance at %.0f Hz: well above velocity loop BW -> low risk\n", f_res);
    } else if (f_res > 200.0) {
        printf("Resonance at %.0f Hz: moderate risk, notch recommended\n", f_res);
    } else {
        printf("Resonance at %.0f Hz: HIGH RISK, notch filter REQUIRED\n", f_res);
    }

    printf("Suggested notch: Q=%.1f at %.0f Hz with %.0f Hz sample rate\n",
           Q, f_res, fs_hz);
    printf("Attenuation at resonance: >20 dB (theoretical)\n");

    return 0;
}
