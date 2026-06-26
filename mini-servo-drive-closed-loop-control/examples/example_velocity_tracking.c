/**
 * @file example_velocity_tracking.c
 * @brief Velocity tracking with disturbance rejection demo
 *
 * Demonstrates velocity control loop with:
 *   - Velocity step response
 *   - Torque feedforward for inertia compensation
 *   - Disturbance observer for load torque estimation
 *   - Friction compensation
 *
 * Simulates a 1kW IPMSM servo motor driving a conveyor belt
 * with sudden load disturbance (package placed on belt).
 */

#include <stdio.h>
#include <math.h>
#include "../include/servo_core.h"
#include "../include/servo_control.h"
#include "../include/servo_filter.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double simulate_plant(double torque_cmd, double load_torque,
                             double prev_vel, double inertia, double dt)
{
    double accel = (torque_cmd - load_torque) / inertia;
    return prev_vel + accel * dt;
}

int main(void)
{
    printf("=== Velocity Tracking with Disturbance Rejection ===\n\n");

    /* IPMSM motor parameters */
    servo_motor_params_t motor;
    servo_motor_params_default(&motor, SERVO_MOTOR_PMSM_IPM);
    double J_kgm2 = motor.rotor_inertia_kgcm2 * 1e-4; /* kg.cm^2 -> kg.m^2 */
    double Kt = motor.torque_constant_kt_nm_a;

    printf("Motor: %.1f kW IPMSM, J=%.6f kg.m2, Kt=%.3f Nm/A\n",
           motor.rated_power_kw, J_kgm2, Kt);

    /* ---- Velocity loop setup ---- */
    double dt = 0.00025; /* 4 kHz velocity loop */
    velocity_loop_t vl;
    velocity_loop_init(&vl, J_kgm2, Kt, dt);
    velocity_loop_set_bandwidth(&vl, 200.0, 1.0);
    vl.output_max_nm = motor.peak_torque_nm;
    vl.output_min_nm = -motor.peak_torque_nm;
    vl.pi.output_max = motor.peak_torque_nm;
    vl.pi.output_min = -motor.peak_torque_nm;
    vl.feedforward_enabled = true;
    vl.friction_comp_enabled = true;
    vl.coulomb_friction = motor.friction_torque_nm;
    vl.viscous_coeff = motor.viscous_damping_nm_per_krpm * 1e-3;

    /* ---- Disturbance observer ---- */
    disturbance_observer_t dob;
    dob_init(&dob, J_kgm2, Kt, 0.01, dt);

    /* ---- Simulation ---- */
    double vel_ref = 2000.0; /* Target 2000 RPM */
    double vel_actual = 0.0;
    double vel_actual_dob = 0.0;
    double load_disturbance = 0.0;

    printf("\n--- Velocity Step to %.0f RPM ---\n", vel_ref);
    printf("\n%8s %12s %12s %12s %12s %12s\n",
           "Time[s]", "Vel Ref", "Vel FB", "Torque", "T_load", "Vel DOB");

    for (int step = 0; step <= 1000; step++) {
        double t = step * dt;

        /* Apply load disturbance at 0.05s (package on conveyor) */
        if (t >= 0.05 && t < 0.08) {
            load_disturbance = 3.0; /* 3 Nm disturbance */
        } else {
            load_disturbance = 0.0;
        }

        /* Velocity loop execution */
        double torque_cmd = velocity_loop_step(&vl, vel_ref, vel_actual, 0.0);

        /* DOB: estimate then compensate */
        (void)dob_step(&dob, torque_cmd / Kt, vel_actual);
        double dob_comp = dob_get_load_torque(&dob);
        torque_cmd += dob_comp;
        (void)dob_step(&dob, torque_cmd / Kt, vel_actual_dob);

        /* Plant simulation */
        vel_actual = simulate_plant(torque_cmd, load_disturbance,
                                     vel_actual, J_kgm2, dt);
        vel_actual_dob = simulate_plant(torque_cmd, load_disturbance,
                                         vel_actual_dob, J_kgm2, dt);

        if (step % 100 == 0) {
            printf("%8.3f %12.0f %12.1f %12.3f %12.3f %12.1f\n",
                   t, vel_ref, vel_actual, torque_cmd,
                   load_disturbance, vel_actual_dob);
        }
    }

    double steady_state_error = fabs(vel_ref - vel_actual);
    printf("\n--- Results ---\n");
    printf("Final velocity: %.1f RPM (target: %.0f)\n", vel_actual, vel_ref);
    printf("Steady-state error: %.2f RPM (%.2f%%)\n",
           steady_state_error, steady_state_error / vel_ref * 100.0);
    printf("DOB load estimate: %.3f Nm\n", dob_get_load_torque(&dob));

    return 0;
}
