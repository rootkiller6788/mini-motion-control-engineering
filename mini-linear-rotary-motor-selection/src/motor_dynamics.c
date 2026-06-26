/**
 * @file    motor_dynamics.c
 * @brief   Motor Dynamics: Force, Torque, Power, and Load Mechanics -- L1/L4
 *
 * Implements the physics of electric motors: Newton's and Euler's laws
 * for force/torque computation, motor parameter relationships, inertia
 * conversion, and mechanical power calculations.
 *
 * Knowledge Points (one per function):
 *   1. Force from Newton's 2nd Law: F = m*a + friction + gravity + external
 *   2. Torque from rotational version of Newton's 2nd: T = J*alpha + friction
 *   3. Force during constant velocity (no inertial term)
 *   4. Torque-to-force conversion through mechanical transmission
 *   5. Force-to-torque conversion (inverse)
 *   6. Motor shaft speed from linear velocity through mechanism
 *   7. Motor electrical-mechanical relationship: Kt = Ke (SI units)
 *   8. Motor power: P = T*omega = F*v
 *   9. Back-EMF vs speed relationship: V_emf = Ke * omega
 *   10. Motor regulation: speed drop under load (R/(Ke*Kt) relationship)
 *   11. Motor efficiency computation from losses
 *   12. Copper loss vs speed-independent torque relationship
 *
 * References:
 *   "Electric Motors and Drives" -- Hughes & Drury (2013), Ch. 2-3
 *   "Permanent Magnet Motor Technology" -- Gieras & Wing (2002)
 *   Lorentz Force: F = I * L x B (for linear motors)
 *   Faraday's Law: emf = -dPhi/dt (back-EMF generation)
 */

#include "motor_types.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>

/* =========================================================================
 * L1.1: Total Force from Newton's Second Law (Translational)
 *
 * F_total = m·a + mu·m·g·cos(theta) + m·g·sin(theta) + F_external
 *
 * Components:
 *   - Inertial: ma (must overcome inertia to accelerate)
 *   - Coulomb friction: mu * N = mu * m*g*cos(theta)
 *   - Gravity: m*g*sin(theta) — zero for horizontal, positive for lifting
 *   - External: process force (cutting, pressing, etc.)
 *
 * This is THE fundamental equation for linear motor sizing.
 * ========================================================================= */

double sizing_force_required(double mass_kg,
                              double acceleration_mps2,
                              double friction_coeff,
                              double gravity_angle_deg,
                              double external_force_N)
{
    assert(mass_kg >= 0.0);
    assert(friction_coeff >= 0.0);

    double g = GRAVITY_ACCEL_MPSS;
    double theta_rad = gravity_angle_deg * M_PI / 180.0;

    double inertial_force = mass_kg * acceleration_mps2;
    double normal_force = mass_kg * g * cos(theta_rad);
    double friction_force = friction_coeff * normal_force;
    double gravity_force = mass_kg * g * sin(theta_rad);

    return inertial_force + friction_force + gravity_force + external_force_N;
}

/* =========================================================================
 * L1.2: Force During Constant Velocity
 *
 * At constant velocity, acceleration = 0, so inertial term vanishes.
 * However viscous friction (proportional to velocity) is added.
 *
 * F_cv = mu_coulomb·m·g·cos(theta) + b_viscous·v + m·g·sin(theta) + F_ext
 * ========================================================================= */

double sizing_force_constant_velocity(double mass_kg,
                                       double friction_coeff,
                                       double viscous_friction,
                                       double velocity_mps,
                                       double gravity_angle_deg,
                                       double external_force_N)
{
    assert(mass_kg >= 0.0);
    assert(friction_coeff >= 0.0);
    assert(viscous_friction >= 0.0);

    double g = GRAVITY_ACCEL_MPSS;
    double theta_rad = gravity_angle_deg * M_PI / 180.0;

    double coulomb_force = friction_coeff * mass_kg * g * cos(theta_rad);
    double viscous_force = viscous_friction * velocity_mps;
    double gravity_force = mass_kg * g * sin(theta_rad);

    return coulomb_force + viscous_force + gravity_force + external_force_N;
}

/* =========================================================================
 * L1.3: Torque from Rotational Dynamics (Euler's Equation)
 *
 * T_total = J·alpha + T_friction + b·omega + T_external
 *
 * J in kg·m² (converted from kg·cm²),
 * alpha in rad/s²,
 * omega in rad/s.
 *
 * Note: inertia in motor catalogs is typically kg·cm².
 * Conversion: 1 kg·cm² = 1e-4 kg·m².
 * ========================================================================= */

double sizing_torque_required(double inertia_kgcm2,
                               double angular_accel_rad_per_s2,
                               double friction_torque_Nm,
                               double viscous_damping,
                               double speed_rpm,
                               double external_torque_Nm)
{
    assert(inertia_kgcm2 >= 0.0);
    assert(friction_torque_Nm >= 0.0);

    /* Convert kg·cm² to kg·m²: multiply by 1e-4 */
    double J_kgm2 = inertia_kgcm2 * 1e-4;

    /* Convert rpm to rad/s */
    double omega_rad_per_s = speed_rpm * 2.0 * M_PI / 60.0;

    double inertial_torque = J_kgm2 * angular_accel_rad_per_s2;
    double viscous_torque = viscous_damping * omega_rad_per_s;

    return inertial_torque + friction_torque_Nm + viscous_torque + external_torque_Nm;
}

/* =========================================================================
 * L3.1: Torque to Force Conversion through Mechanical Transmission
 *
 * For a ball screw with lead L (mm/rev):
 *   F = (2*pi * T * eta) / (L/1000)
 *
 * For a belt/pulley with radius r (mm):
 *   F = T * eta / (r/1000)
 *
 * The fundamental concept: rotary motor torque produces linear force
 * through a mechanism. Efficiency eta accounts for friction losses
 * in the transmission (ballscrew: 0.85-0.95, leadscrew: 0.3-0.6,
 * belt drive: 0.90-0.98).
 * ========================================================================= */

double sizing_torque_to_force(double torque_Nm,
                               double lead_mm,
                               double efficiency)
{
    assert(lead_mm > 0.0);
    assert(efficiency > 0.0 && efficiency <= 1.0);

    double lead_m = lead_mm / 1000.0;
    return (2.0 * M_PI * torque_Nm * efficiency) / lead_m;
}

/* =========================================================================
 * L3.2: Force to Torque Conversion (Inverse)
 *
 * T = (F * L) / (2*pi * eta)
 *
 * Used when a known linear force requirement must be translated
 * to a rotary motor torque specification.
 * ========================================================================= */

double sizing_force_to_torque(double force_N,
                               double lead_mm,
                               double efficiency)
{
    assert(lead_mm > 0.0);
    assert(efficiency > 0.0 && efficiency <= 1.0);

    double lead_m = lead_mm / 1000.0;
    return (force_N * lead_m) / (2.0 * M_PI * efficiency);
}

/* =========================================================================
 * L3.3: Motor Speed from Linear Velocity
 *
 * For a mechanism with lead L (mm/rev) and gear ratio n (>=1):
 *   RPM = (v_linear * 60 * 1000) / (L * n)
 *
 * The gearbox reduces speed (and increases torque) by factor n.
 * ========================================================================= */

double sizing_linear_velocity_to_rpm(double linear_velocity_mps,
                                      double lead_mm,
                                      double gear_ratio)
{
    assert(lead_mm > 0.0);
    assert(gear_ratio >= 1.0);

    return (linear_velocity_mps * 60.0 * 1000.0) / (lead_mm / gear_ratio);
}

/* =========================================================================
 * L2.1: Inertia Reflection through Gearbox
 *
 * J_reflected = J_load / n² + J_gearbox
 *
 * The load inertia is "reduced" by the square of the gear ratio when
 * seen from the motor shaft. This is the single most important concept
 * in inertia matching: a 5:1 gearbox makes the load feel 25x lighter
 * (inertia-wise) to the motor.
 *
 * Derivation: Energy conservation
 *   E_rotational = (1/2) * J_motor * omega_motor²
 *   E_load = (1/2) * J_load * omega_load²
 *   omega_load = omega_motor / n
 *   => E_load = (1/2) * (J_load / n²) * omega_motor²
 *   => J_effective = J_load / n²
 *
 * Reference: Hughes & Drury, §3.4 "Reflected Inertia"
 * ========================================================================= */

double sizing_reflect_inertia(double load_inertia_kgcm2,
                               double gear_ratio,
                               double gearbox_inertia_kgcm2)
{
    assert(load_inertia_kgcm2 >= 0.0);
    assert(gear_ratio >= 1.0);
    assert(gearbox_inertia_kgcm2 >= 0.0);

    return (load_inertia_kgcm2 / (gear_ratio * gear_ratio)) + gearbox_inertia_kgcm2;
}

/* =========================================================================
 * L2.2: Ball Screw Reflected Inertia
 *
 * Translating mass (kg) to rotary inertia (kg·cm²) at the screw:
 *
 *   J_eq = m * (L/(2*pi))² + J_screw
 *
 * where:
 *   L = lead (m/rev)
 *   J_screw = (pi/32) * rho * L_screw * d⁴  (solid cylinder)
 *
 * Derivation: Same energy method as gearbox reflection.
 *   E_linear = (1/2) * m * v²
 *   v = (L/(2*pi)) * omega
 *   => E_linear = (1/2) * m * (L/(2*pi))² * omega²
 *   => J_equivalent = m * (L/(2*pi))²
 *
 * Reference: "Precision Machine Design" -- Slocum, §8.4
 * ========================================================================= */

double sizing_ballscrew_reflected_inertia(double payload_mass_kg,
                                           double screw_lead_mm,
                                           double screw_diameter_mm,
                                           double screw_length_mm)
{
    assert(payload_mass_kg >= 0.0);
    assert(screw_lead_mm > 0.0);
    assert(screw_diameter_mm > 0.0);

    double lead_m = screw_lead_mm / 1000.0;

    /* Translational mass -> rotary inertia */
    double J_translational_kgm2 = payload_mass_kg * (lead_m / (2.0 * M_PI))
                                  * (lead_m / (2.0 * M_PI));

    /* Screw inertia (solid cylinder approximation) */
    /* J_cylinder = (pi/32) * rho * L * d⁴ */
    double rho = STEEL_DENSITY_KG_PER_M3;
    double d_m = screw_diameter_mm / 1000.0;
    double L_m = screw_length_mm / 1000.0;
    double J_screw_kgm2 = (M_PI / 32.0) * rho * L_m * pow(d_m, 4.0);

    double J_total_kgm2 = J_translational_kgm2 + J_screw_kgm2;

    /* Convert to kg·cm² for catalog compatibility */
    return J_total_kgm2 * 10000.0;
}

/* =========================================================================
 * L2.3: Belt Drive Reflected Inertia
 *
 * J_eq = m * r² + J_pulley
 *
 * where r is pulley radius in meters.
 * The belt drive is simpler than a ballscrew because there's no
 * rotary-to-linear conversion factor — the radius directly maps
 * rotational to linear motion.
 * ========================================================================= */

double sizing_belt_drive_reflected_inertia(double payload_mass_kg,
                                            double pulley_radius_mm,
                                            double pulley_inertia_kgcm2)
{
    assert(payload_mass_kg >= 0.0);
    assert(pulley_radius_mm > 0.0);
    assert(pulley_inertia_kgcm2 >= 0.0);

    double r_m = pulley_radius_mm / 1000.0;
    double J_translational_kgm2 = payload_mass_kg * r_m * r_m;
    double J_translational_kgcm2 = J_translational_kgm2 * 10000.0;

    return J_translational_kgcm2 + pulley_inertia_kgcm2;
}

/* =========================================================================
 * L2.4: Total System Inertia
 *
 * J_total = J_motor_rotor + J_load_reflected + J_coupling
 *
 * All on the motor shaft side. This is the inertia the motor must
 * accelerate. The ratio J_total / J_motor determines control performance.
 * ========================================================================= */

double sizing_total_system_inertia(double motor_inertia_kgcm2,
                                    double reflected_load_kgcm2,
                                    double coupling_inertia_kgcm2)
{
    assert(motor_inertia_kgcm2 >= 0.0);
    assert(reflected_load_kgcm2 >= 0.0);
    assert(coupling_inertia_kgcm2 >= 0.0);

    return motor_inertia_kgcm2 + reflected_load_kgcm2 + coupling_inertia_kgcm2;
}

/* =========================================================================
 * L2.5: Inertia Ratio Check
 *
 * Ratio = J_load_reflected / J_motor
 *
 * The inertia ratio is THE key parameter for servo system stability.
 * A high ratio means the motor is trying to control a much heavier load,
 * leading to:
 *   - Reduced bandwidth
 *   - Increased settling time
 *   - Potential instability
 *   - Difficulty in tuning
 *
 * Rule-of-thumb from industry:
 *   <= 3:1  — High-performance tracking, fast point-to-point
 *   <= 5:1  — Standard industrial servo
 *   <= 10:1 — Lower-performance, cost-constrained
 *   <= 1:1  — Stepper motor (no closed-loop stabilization of resonance)
 *
 * Direct-drive (frameless torque) motors can handle >100:1 because
 * they have very high torque density and stiff direct coupling.
 *
 * Reference: Yaskawa Sigma-7 Sizing Guide, Parker Compumotor Handbook
 * ========================================================================= */

bool sizing_check_inertia_ratio(double j_load_reflected_kgcm2,
                                 double j_motor_kgcm2,
                                 double max_ratio)
{
    assert(j_motor_kgcm2 > 0.0);
    assert(max_ratio > 0.0);

    double ratio = j_load_reflected_kgcm2 / j_motor_kgcm2;
    return (ratio <= max_ratio);
}


/* =========================================================================
 * L1.4: Motor Torque Constant and Back-EMF Constant Relationship
 *
 * In SI units, for an ideal permanent magnet motor:
 *   Kt (N.m/A) = Ke (V.s/rad)
 *
 * This is a fundamental relationship from energy conservation.
 * ========================================================================= */

double motor_ke_to_si(double ke_Vpk_per_krpm)
{
    double rad_per_sec_per_krpm = 1000.0 * 2.0 * M_PI / 60.0;
    return ke_Vpk_per_krpm / rad_per_sec_per_krpm;
}

double motor_ke_to_kt(double ke_Vpk_per_krpm)
{
    double ke_si = motor_ke_to_si(ke_Vpk_per_krpm);
    return ke_si * sqrt(1.5);
}

double motor_compute_Km(double kt_Nm_per_A, double resistance_ohm)
{
    assert(resistance_ohm > 0.0);
    return kt_Nm_per_A / sqrt(resistance_ohm);
}

/* =========================================================================
 * L4.1: Motor Mechanical Power
 * ========================================================================= */

double motor_mechanical_power_rotary(double torque_Nm, double speed_rpm)
{
    double omega_rad_per_s = speed_rpm * 2.0 * M_PI / 60.0;
    return torque_Nm * omega_rad_per_s;
}

double motor_mechanical_power_linear(double force_N, double velocity_mps)
{
    return force_N * velocity_mps;
}

/* =========================================================================
 * L4.2: Back-EMF Voltage at Speed
 * ========================================================================= */

double motor_back_emf_voltage(double ke_Vpk_per_krpm, double speed_rpm)
{
    double ke_si = motor_ke_to_si(ke_Vpk_per_krpm);
    double omega = speed_rpm * 2.0 * M_PI / 60.0;
    return ke_si * omega;
}

double motor_max_speed_from_voltage(double dc_bus_voltage_V,
                                     double current_A,
                                     double resistance_ohm,
                                     double ke_Vpk_per_krpm)
{
    double ke_si = motor_ke_to_si(ke_Vpk_per_krpm);
    double v_drop = current_A * resistance_ohm;
    double v_available = dc_bus_voltage_V - v_drop;
    if (v_available <= 0) return 0;
    double omega_max_rad_per_s = v_available / ke_si;
    return omega_max_rad_per_s * 60.0 / (2.0 * M_PI);
}

/* =========================================================================
 * L4.3: Motor Time Constants
 * ========================================================================= */

double motor_electrical_time_constant(double inductance_mH, double resistance_ohm)
{
    assert(resistance_ohm > 0.0);
    return (inductance_mH / 1000.0) / resistance_ohm;
}

double motor_mechanical_time_constant(double inertia_kgcm2,
                                       double resistance_ohm,
                                       double kt_Nm_per_A,
                                       double ke_Vpk_per_krpm)
{
    double J_kgm2 = inertia_kgcm2 * 1e-4;
    double ke_si = motor_ke_to_si(ke_Vpk_per_krpm);
    assert(kt_Nm_per_A * ke_si > 0.0);
    return (J_kgm2 * resistance_ohm) / (kt_Nm_per_A * ke_si);
}

/* =========================================================================
 * L4.4: Motor Efficiency
 * ========================================================================= */

double motor_efficiency(double torque_Nm,
                         double speed_rpm,
                         double current_A,
                         double resistance_ohm,
                         double iron_loss_W,
                         double windage_loss_W)
{
    double omega = speed_rpm * 2.0 * M_PI / 60.0;
    double P_mech = torque_Nm * omega;
    double P_copper = current_A * current_A * resistance_ohm;
    double P_total = P_mech + P_copper + iron_loss_W + windage_loss_W;
    if (P_total <= 0) return 0;
    return P_mech / P_total;
}

/* =========================================================================
 * L4.5: Motor Speed Regulation
 * ========================================================================= */

double motor_speed_regulation_pct(double no_load_speed_rpm,
                                   double full_load_speed_rpm)
{
    assert(no_load_speed_rpm > 0.0);
    return (no_load_speed_rpm - full_load_speed_rpm) / no_load_speed_rpm * 100.0;
}

/* =========================================================================
 * L3.4: Winding Resistance Temperature Compensation
 * ========================================================================= */

double winding_resistance_at_temperature(double R_25C, double temp_C)
{
    return R_25C * (1.0 + COPPER_RESISTIVITY_TEMPCO * (temp_C - 25.0));
}

/* =========================================================================
 * L1.5: Verify Motor Constant Consistency
 * ========================================================================= */

bool motor_verify_kt_ke_consistency(double kt_Nm_per_Arms,
                                     double ke_Vpk_per_krpm)
{
    double ke_si = motor_ke_to_si(ke_Vpk_per_krpm);
    double ke_equiv_times_sqrt_1_5 = ke_si * sqrt(1.5);
    double error = fabs(kt_Nm_per_Arms - ke_equiv_times_sqrt_1_5) / ke_equiv_times_sqrt_1_5;
    return (error < 0.15);
}
