/**
 * @file    motor_analysis.c
 * @brief   Advanced Motor Analysis Implementation -- L8/L9
 * Implements iron-core vs ironless comparison, cogging spectrum,
 * motor KPI computation, technology selection guide, thermal estimation,
 * gearbox selection, and cost-performance Pareto frontier analysis.
 * Knowledge Points (one per function):
 *   1. Iron-core vs ironless quantitative comparison
 *   2. Cogging force harmonic spectrum from pole/slot combination
 *   3. Cogging force estimation from geometry (Zhu & Howe model)
 *   4. Rotary motor KPI computation
 *   5. Linear motor KPI computation
 *   6. Motor technology selection guide (9 types rated)
 *   7. Thermal time constant estimation from mass/geometry
 *   8. Thermal resistance estimation from surface area
 *   9. Gearbox type and ratio selection for servo applications
 *   10. Cost-performance Pareto frontier analysis
 * References: Hughes & Drury (2013), Zhu & Howe (2000), ISO 281
 */

#include "motor_analysis.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>

static uint8_t gcd_u8(uint8_t a, uint8_t b) {
    while (b) { uint8_t t = b; b = a % b; a = t; }
    return a;
}
static uint8_t lcm_u8(uint8_t a, uint8_t b) {
    if (a == 0 || b == 0) return 0;
    return (a / gcd_u8(a, b)) * b;
}

/* =========================================================================
 * L8.1: Iron-Core vs Ironless Topology Comparison
 * ========================================================================= */
void motor_compare_iron_core_vs_ironless(
    const linear_motor_catalog_entry_t *iron_core,
    const linear_motor_catalog_entry_t *ironless,
    iron_core_vs_ironless_t *result)
{
    assert(iron_core && ironless && result);
    memset(result, 0, sizeof(*result));
    double F_ic = iron_core->mechanical.continuous_force_N;
    double F_il = ironless->mechanical.continuous_force_N;
    double m_ic = iron_core->mechanical.forcer_mass_kg;
    double m_il = ironless->mechanical.forcer_mass_kg;

    double fd_ic = (m_ic > 0) ? F_ic / m_ic : 0;
    double fd_il = (m_il > 0) ? F_il / m_il : 0;
    result->force_density_ratio = (fd_il > 0) ? fd_ic / fd_il : 999.0;

    double cog_ic = iron_core->mechanical.cogging_force_N;
    double cog_il = ironless->mechanical.cogging_force_N;
    result->cogging_force_ratio = (cog_il > 1e-6) ? cog_ic / cog_il : (cog_ic > 1e-6 ? 999.0 : 1.0);

    double Rth_ic = iron_core->mechanical.thermal_resistance_Rth;
    double Rth_il = ironless->mechanical.thermal_resistance_Rth;
    result->thermal_resistance_ratio = (Rth_il > 0) ? Rth_ic / Rth_il : 1.0;

    double cpn_ic = (F_ic > 0) ? iron_core->cost_factor / F_ic : 999;
    double cpn_il = (F_il > 0) ? ironless->cost_factor / F_il : 999;
    result->cost_per_newton_ratio = (cpn_il > 0) ? cpn_ic / cpn_il : 1.0;

    double attr_ic = iron_core->mechanical.attractive_force_N;
    double attr_il = ironless->mechanical.attractive_force_N;
    result->attractive_force_ratio = (attr_il > 1e-6) ? attr_ic / attr_il : (attr_ic > 1e-6 ? 999.0 : 1.0);
    result->forcer_mass_ratio = (m_il > 0) ? m_ic / m_il : 1.0;

    double R_ic = iron_core->electrical.winding_resistance_ohm;
    double R_il = ironless->electrical.winding_resistance_ohm;
    double Kf_ic = iron_core->mechanical.force_constant_N_per_Arms;
    double Kf_il = ironless->mechanical.force_constant_N_per_Arms;
    double eff_ic = (R_ic > 0 && Kf_ic > 0) ? (Kf_ic*Kf_ic/R_ic) / (Kf_ic*Kf_ic/R_ic + 1.0) : 0.85;
    double eff_il = (R_il > 0 && Kf_il > 0) ? (Kf_il*Kf_il/R_il) / (Kf_il*Kf_il/R_il + 1.0) : 0.80;
    result->efficiency_at_rated = (eff_il > 0) ? eff_ic / eff_il : 1.0;

    double score_ic = 0.0, score_il = 0.0;
    if (fd_ic > fd_il * 1.3) score_ic += 2.0; else if (fd_il > fd_ic * 1.3) score_il += 2.0;
    if (cog_il < 0.1) score_il += 3.0;
    if (cog_ic > 1.0) score_ic -= 1.0;
    if (cpn_ic < cpn_il * 0.8) score_ic += 1.5; else if (cpn_il < cpn_ic * 0.8) score_il += 1.5;
    if (attr_il < 1.0) score_il += 2.0;
    if (attr_ic > 100.0) score_ic -= 1.0;
    if (Rth_ic < Rth_il * 0.8) score_ic += 1.0; else if (Rth_il < Rth_ic * 0.8) score_il += 1.0;
    result->recommended_topology = score_ic - score_il;

    strncpy(result->best_for_precision, "Ironless: zero cogging, zero attractive, nm-level precision", 63);
    strncpy(result->best_for_high_force, "Iron-core: 1.5-3x higher force density for industrial loads", 63);
    strncpy(result->best_for_cost, "Iron-core: higher force density means cheaper motor per N", 63);

    if (result->recommended_topology > 1.0)
        snprintf(result->recommendation, sizeof(result->recommendation),
            "Iron-core recommended: %.1fx higher force density.", result->force_density_ratio);
    else if (result->recommended_topology < -1.0)
        snprintf(result->recommendation, sizeof(result->recommendation),
            "Ironless recommended: zero cogging. Essential for sub-micron precision.");
    else
        snprintf(result->recommendation, sizeof(result->recommendation),
            "Application-dependent. Precision: ironless. Industrial: iron-core.");
}

/* =========================================================================
 * L8.3: Cogging Force Estimation (Zhu & Howe model)
 * Cogging ~ (Br^2 / g^2) * geometric_factor * F_rated
 * ========================================================================= */
double motor_estimate_cogging_force(double magnetic_pitch_mm,
                                     double forcer_length_mm,
                                     double air_gap_mm,
                                     uint8_t poles,
                                     uint8_t slots,
                                     double continuous_force_N)
{
    assert(continuous_force_N >= 0.0);
    if (air_gap_mm <= 0.0 || forcer_length_mm <= 0.0 || poles == 0) return 0.0;
    double base_pct = 6.0;
    double g_factor = 1.0 / (air_gap_mm * air_gap_mm);
    uint8_t lcm_ps = lcm_u8(poles, slots);
    uint8_t gcd_ps = gcd_u8(poles, slots);
    double ps_factor = (double)gcd_ps / (double)lcm_ps * 10.0;
    double n_periods = forcer_length_mm / magnetic_pitch_mm;
    double L_factor = (n_periods > 1.0) ? 1.0 / sqrt(n_periods) : 1.0;
    double q = (double)slots / ((double)poles * 3.0);
    double frac_factor = ((q - floor(q)) > 0.1) ? 0.5 : 1.0;
    double cog_pct = base_pct * g_factor * ps_factor * L_factor * frac_factor;
    if (cog_pct > 20.0) cog_pct = 20.0;
    if (cog_pct < 0.1) cog_pct = 0.1;
    return continuous_force_N * cog_pct / 100.0;
}

/* =========================================================================
 * L8.4: Rotary Motor KPI Computation
 * ========================================================================= */
void motor_compute_kpi_rotary(const rotary_motor_catalog_entry_t *motor,
                               motor_kpi_t *kpi)
{
    assert(motor && kpi);
    memset(kpi, 0, sizeof(*kpi));
    const rotary_mechanical_params_t *m = &motor->mechanical;
    const motor_electrical_params_t *e = &motor->electrical;
    double mass = m->motor_mass_kg;
    double Tr = m->rated_torque_Nm;
    double wr = m->rated_speed_rpm * 2.0 * M_PI / 60.0;
    double Pr = Tr * wr;
    double Tpk = m->peak_torque_Nm;
    double Jr = m->rotor_inertia_kgcm2 * 1e-4;
    if (mass > 0) {
        kpi->power_density_W_per_kg = Pr / mass;
        kpi->torque_density_Nm_per_kg = Tr / mass;
    }
    kpi->motor_constant_Nm_per_sqrtW = e->motor_constant_Nm_per_sqrtW;
    if (kpi->motor_constant_Nm_per_sqrtW <= 0 && e->winding_resistance_ohm > 0)
        kpi->motor_constant_Nm_per_sqrtW = e->torque_constant_Nm_per_A
                                           / sqrt(e->winding_resistance_ohm);
    double R = e->winding_resistance_ohm;
    double Ir = e->rated_current_Arms;
    double Pcu = Ir * Ir * R;
    double Pfe = Pr * 0.03;
    double Pmech = Tr * wr;
    if (Pmech + Pcu + Pfe > 0)
        kpi->efficiency_at_rated_pct = 100.0 * Pmech / (Pmech + Pcu + Pfe);
    kpi->peak_efficiency_pct = kpi->efficiency_at_rated_pct * 1.04;
    if (kpi->peak_efficiency_pct > 98.0) kpi->peak_efficiency_pct = 98.0;
    kpi->cost_per_watt = (Pr > 0) ? motor->cost_factor / Pr : 0;
    kpi->cost_per_Nm = (Tr > 0) ? motor->cost_factor / Tr : 0;
    if (Jr > 0) {
        kpi->torque_to_inertia_ratio = Tpk / Jr;
        double tau_m = m->thermal_time_constant_sec > 0
            ? m->thermal_time_constant_sec : (Jr * R) / (e->torque_constant_Nm_per_A
            * e->torque_constant_Nm_per_A + 1e-9);
        if (tau_m > 0) kpi->mechanical_bandwidth_Hz = 1.0 / (2.0 * M_PI * tau_m);
    }
    double sp = kpi->power_density_W_per_kg / 500.0;
    double skm = kpi->motor_constant_Nm_per_sqrtW / 1.0;
    double sc = 1.0 / (kpi->cost_per_watt * 10.0 + 0.1);
    double sd = kpi->torque_to_inertia_ratio / 100.0;
    kpi->overall_quality_score = 2.5 * (sp + skm + sc + sd);
    if (kpi->overall_quality_score > 10.0) kpi->overall_quality_score = 10.0;
    if (kpi->overall_quality_score < 0.0) kpi->overall_quality_score = 0.0;
}

/* =========================================================================
 * L8.5: Linear Motor KPI Computation
 * ========================================================================= */
void motor_compute_kpi_linear(const linear_motor_catalog_entry_t *motor,
                               motor_kpi_t *kpi)
{
    assert(motor && kpi);
    memset(kpi, 0, sizeof(*kpi));
    const linear_mechanical_params_t *m = &motor->mechanical;
    const motor_electrical_params_t *e = &motor->electrical;
    double mass = m->forcer_mass_kg;
    double Fc = m->continuous_force_N;
    double Fpk = m->peak_force_N;
    double Kf = m->force_constant_N_per_Arms;
    double R = e->winding_resistance_ohm;
    if (mass > 0) {
        kpi->force_density_N_per_kg = Fc / mass;
        kpi->force_to_mass_ratio = Fpk / mass;
    }
    if (R > 0) kpi->motor_constant_Nm_per_sqrtW = Kf / sqrt(R);
    double Pr = Fc * m->max_speed_mps;
    if (mass > 0) kpi->power_density_W_per_kg = Pr / mass;
    double Ir = e->rated_current_Arms;
    double Pcu = Ir * Ir * R;
    double Pmech = Fc * m->max_speed_mps * 0.7;
    if (Pmech + Pcu > 0)
        kpi->efficiency_at_rated_pct = 100.0 * Pmech / (Pmech + Pcu);
    kpi->peak_efficiency_pct = kpi->efficiency_at_rated_pct * 1.03;
    if (kpi->peak_efficiency_pct > 97.0) kpi->peak_efficiency_pct = 97.0;
    kpi->cost_per_watt = (Pr > 0) ? motor->cost_factor / Pr : 0;
    kpi->cost_per_newton = (Fc > 0) ? motor->cost_factor / Fc : 0;
    double tau_e = e->electrical_time_constant_ms / 1000.0;
    if (tau_e > 0) kpi->mechanical_bandwidth_Hz = 1.0 / (2.0 * M_PI * tau_e * 3.0);
    double sf = kpi->force_density_N_per_kg / 100.0;
    double skm = kpi->motor_constant_Nm_per_sqrtW / 15.0;
    double sc = 1.0 / (kpi->cost_per_newton * 5.0 + 0.1);
    double sd = kpi->force_to_mass_ratio / 200.0;
    kpi->overall_quality_score = 2.5 * (sf + skm + sc + sd);
    if (kpi->overall_quality_score > 10.0) kpi->overall_quality_score = 10.0;
    if (kpi->overall_quality_score < 0.0) kpi->overall_quality_score = 0.0;
}

static void add_tech(motor_technology_guide_t *g, rotary_motor_type_t rt,
    const char *name, double td, double eff, double cost, double ctrl,
    double spd, double prec, double rel, const char *app, const char *lim)
{
    int i = g->num_profiles;
    if (i >= 9) return;
    g->profiles[i].rtype = rt;
    strncpy(g->profiles[i].technology_name, name, 31);
    g->profiles[i].torque_density_rating = td;
    g->profiles[i].efficiency_rating = eff;
    g->profiles[i].cost_rating = cost;
    g->profiles[i].control_complexity = ctrl;
    g->profiles[i].speed_range_rating = spd;
    g->profiles[i].precision_rating = prec;
    g->profiles[i].reliability_rating = rel;
    strncpy(g->profiles[i].best_application, app, 63);
    strncpy(g->profiles[i].limitations, lim, 63);
    g->num_profiles++;
}

/* =========================================================================
 * L8.6: Motor Technology Selection Guide
 * ========================================================================= */
void motor_generate_technology_guide(motor_technology_guide_t *guide)
{
    assert(guide);
    memset(guide, 0, sizeof(*guide));
    add_tech(guide, ROTARY_MOTOR_PMSM, "PMSM Servo",
        9.0, 9.0, 6.0, 5.0, 8.0, 9.0, 8.0,
        "CNC, robots, packaging, general servo",
        "Requires rare-earth magnets");
    add_tech(guide, ROTARY_MOTOR_BLDC, "BLDC",
        8.0, 8.0, 7.0, 4.0, 8.0, 7.0, 8.0,
        "Fans, pumps, power tools, e-bikes",
        "Torque ripple at low speed");
    add_tech(guide, ROTARY_MOTOR_AC_INDUCTION, "AC Induction",
        5.0, 7.0, 9.0, 7.0, 9.0, 5.0, 9.0,
        "Pumps, compressors, conveyors, fans",
        "Lower efficiency, complex vector control");
    add_tech(guide, ROTARY_MOTOR_DC_BRUSHED, "DC Brushed",
        4.0, 6.0, 8.0, 2.0, 6.0, 4.0, 4.0,
        "Low-cost positioning, automotive",
        "Brush wear, EMI, declining availability");
    add_tech(guide, ROTARY_MOTOR_STEPPER_PM, "Stepper PM",
        5.0, 4.0, 9.0, 1.0, 4.0, 5.0, 7.0,
        "3D printers, medical pumps, open-loop",
        "Resonance, low efficiency");
    add_tech(guide, ROTARY_MOTOR_STEPPER_VR, "Stepper VR",
        3.0, 3.0, 8.0, 1.0, 6.0, 4.0, 6.0,
        "High-speed stepping, instrumentation",
        "Low torque density, noisy");
    add_tech(guide, ROTARY_MOTOR_STEPPER_HYBRID, "Stepper Hybrid",
        6.0, 5.0, 8.0, 2.0, 4.0, 6.0, 7.0,
        "Lab automation, camera gimbals, printers",
        "Resonance zones, mid-band instability");
    add_tech(guide, ROTARY_MOTOR_TORQUE_DIRECT, "Torque(Frameless)",
        10.0, 8.0, 3.0, 6.0, 7.0, 10.0, 9.0,
        "Robot joints, rotary tables, gimbals",
        "High cost, integration complexity");
    add_tech(guide, ROTARY_MOTOR_SYNCH_RELUCTANCE, "SynRM",
        6.0, 8.0, 7.0, 7.0, 7.0, 6.0, 8.0,
        "Pumps, fans, traction, magnet-free",
        "Lower power factor, emerging technology");
    guide->recommended_for_high_dynamic = ROTARY_MOTOR_TORQUE_DIRECT;
    guide->recommended_for_low_cost = ROTARY_MOTOR_AC_INDUCTION;
    guide->recommended_for_high_precision = ROTARY_MOTOR_PMSM;
    guide->recommended_for_harsh_environment = ROTARY_MOTOR_AC_INDUCTION;
    snprintf(guide->summary, sizeof(guide->summary),
        "PMSM/BLDC dominate servo (>70%%). Torque: direct-drive. AC induction: fixed-speed. SynRM: emerging.");
}

void motor_print_technology_guide(const motor_technology_guide_t *guide)
{
    assert(guide);
    printf("\n=== Motor Technology Selection Guide ===\n\n");
    printf("%-20s %6s %6s %6s %6s %6s %6s %6s\n",
           "Technology", "T-Dens", "Eff.", "Cost", "Ctrl", "Speed", "Prec.", "Rel.");
    for (int i = 0; i < guide->num_profiles; i++) {
        const motor_technology_profile_t *p = &guide->profiles[i];
        printf("%-20s %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  %5.1f\n",
               p->technology_name, p->torque_density_rating, p->efficiency_rating,
               p->cost_rating, p->control_complexity, p->speed_range_rating,
               p->precision_rating, p->reliability_rating);
        printf("  Best: %s\n", p->best_application);
        printf("  Limit: %s\n", p->limitations);
    }
    printf("\nRecommend: HiDyn=%d LoCost=%d HiPrec=%d Harsh=%d\n",
           (int)guide->recommended_for_high_dynamic, (int)guide->recommended_for_low_cost,
           (int)guide->recommended_for_high_precision, (int)guide->recommended_for_harsh_environment);
    printf("\nSummary: %s\n\n", guide->summary);
}

/* =========================================================================
 * L8.7: Thermal Time Constant from Geometry
 * tau_th_sec ~ mass_kg^0.67 * 1200 (empirical from catalog data)
 * ========================================================================= */
double motor_estimate_thermal_time_constant(double motor_mass_kg,
                                              double motor_diameter_mm,
                                              double motor_length_mm)
{
    (void)motor_length_mm;
    if (motor_mass_kg <= 0.0) return 600.0;
    double tau = pow(motor_mass_kg, 0.67) * 1200.0;
    double d_m = motor_diameter_mm / 1000.0;
    if (d_m > 0.01) tau *= pow(0.08 / d_m, 0.3);
    if (tau < 120.0) tau = 120.0;
    if (tau > 14400.0) tau = 14400.0;
    return tau;
}

/* =========================================================================
 * L8.8: Thermal Resistance from Surface Area
 * R_th = 1 / (h * A) where A = pi*D*L, h ~ 20/cooling_factor
 * ========================================================================= */
double motor_estimate_thermal_resistance(double motor_diameter_mm,
                                           double motor_length_mm,
                                           double cooling_factor)
{
    double D_m = motor_diameter_mm / 1000.0;
    double L_m = motor_length_mm / 1000.0;
    if (D_m <= 0.0 || L_m <= 0.0) return 1.0;
    double A = M_PI * D_m * L_m;
    double h = 20.0 / cooling_factor;
    double R_th = 1.0 / (h * A);
    if (R_th > 10.0) R_th = 10.0;
    if (R_th < 0.05) R_th = 0.05;
    return R_th;
}

/* =========================================================================
 * L8.2: Cogging Force Harmonic Spectrum
 * ========================================================================= */
void motor_compute_cogging_spectrum(
    const linear_motor_catalog_entry_t *motor,
    uint8_t slots,
    cogging_spectrum_t *spectrum)
{
    assert(motor && spectrum);
    memset(spectrum, 0, sizeof(*spectrum));
    uint8_t poles = (uint8_t)motor->electrical.pole_pairs * 2;
    if (poles == 0) poles = 2;
    if (slots == 0) slots = 3;
    spectrum->poles = poles;
    spectrum->slots = slots;
    if (motor->motor_type == LINEAR_MOTOR_IRONLESS ||
        motor->motor_type == LINEAR_MOTOR_VOICE_COIL) {
        spectrum->num_harmonics = 0;
        spectrum->total_cogging_N = 0.0;
        spectrum->cogging_to_continuous_pct = 0.0;
        strncpy(spectrum->severity, "Zero (ironless)", 31);
        return;
    }
    double Lp = motor->mechanical.magnetic_pitch_mm / 1000.0;
    double cog_base = motor->mechanical.cogging_force_N;
    uint8_t lps = lcm_u8(poles, slots);
    spectrum->fundamental_freq_at_1ms_Hz = (Lp > 0 && poles > 0)
        ? 1.0 * (double)lps / ((double)poles * 2.0 * Lp) : 0.0;
    uint8_t nh = 10;
    spectrum->num_harmonics = nh;
    for (uint8_t h = 0; h < nh; h++) {
        uint8_t order = h + 1;
        double amp = cog_base / ((double)order * (double)order);
        double q = (double)slots / ((double)poles * 3.0);
        double fp = q - floor(q);
        if (fp > 0.4 && fp < 0.6) amp *= (order > 1) ? 1.2 : 0.5;
        spectrum->harmonics[h].harmonic_order = order;
        spectrum->harmonics[h].frequency_Hz = spectrum->fundamental_freq_at_1ms_Hz * order;
        spectrum->harmonics[h].amplitude_N = amp;
    }
    if (spectrum->harmonics[0].amplitude_N > 1e-9) {
        for (uint8_t h = 0; h < nh; h++)
            spectrum->harmonics[h].relative_pct = 100.0
                * spectrum->harmonics[h].amplitude_N / spectrum->harmonics[0].amplitude_N;
        spectrum->harmonics[0].relative_pct = 100.0;
    }
    spectrum->total_cogging_N = cog_base;
    double cp = (motor->mechanical.continuous_force_N > 0)
        ? 100.0 * cog_base / motor->mechanical.continuous_force_N : 0;
    spectrum->cogging_to_continuous_pct = cp;
    if (cp < 0.5) strncpy(spectrum->severity, "Negligible", 31);
    else if (cp < 3.0) strncpy(spectrum->severity, "Low", 31);
    else if (cp < 8.0) strncpy(spectrum->severity, "Moderate", 31);
    else strncpy(spectrum->severity, "High", 31);
}

/* =========================================================================
 * L8.9: Gearbox Selection
 * ========================================================================= */
void motor_select_gearbox(double motor_rated_speed_rpm,
                           double load_required_speed_rpm,
                           double load_torque_Nm,
                           bool precision_required,
                           bool self_locking_required,
                           gearbox_selection_t *result)
{
    assert(result);
    memset(result, 0, sizeof(*result));
    double ratio = (load_required_speed_rpm > 0)
        ? motor_rated_speed_rpm / load_required_speed_rpm : 1.0;
    if (ratio < 1.0) ratio = 1.0;
    result->recommended_ratio = ratio;
    if (self_locking_required) {
        result->selected_type = GEARBOX_WORM;
        strncpy(result->gearbox_name, "Worm Gearbox (self-locking)", 63);
        result->efficiency = 0.45;
        result->backlash_arcmin = 10.0;
        result->cost_factor = 1.5;
        snprintf(result->rationale, sizeof(result->rationale),
            "Worm gear: self-locking prevents backdriving. Ratio %.0f:1. Vertical lifts.", ratio);
    } else if (precision_required) {
        result->selected_type = GEARBOX_HARMONIC;
        strncpy(result->gearbox_name, "Harmonic Drive (Strain Wave)", 63);
        result->efficiency = 0.80;
        result->backlash_arcmin = 0.5;
        result->cost_factor = 3.5;
        snprintf(result->rationale, sizeof(result->rationale),
            "Harmonic drive: <0.5 arcmin backlash. Ratio %.0f:1. Robots, semi.", ratio);
    } else if (load_torque_Nm > 500.0) {
        result->selected_type = GEARBOX_CYCLOIDAL;
        strncpy(result->gearbox_name, "Cycloidal Gearbox", 63);
        result->efficiency = 0.85;
        result->backlash_arcmin = 1.0;
        result->cost_factor = 4.0;
        snprintf(result->rationale, sizeof(result->rationale),
            "Cycloidal: high overload capacity. Ratio %.0f:1. Heavy industrial.", ratio);
    } else {
        result->selected_type = GEARBOX_PLANETARY;
        strncpy(result->gearbox_name, "Planetary Gearbox", 63);
        result->efficiency = 0.94;
        result->backlash_arcmin = 5.0;
        result->cost_factor = 1.0;
        snprintf(result->rationale, sizeof(result->rationale),
            "Planetary: best all-around servo. Ratio %.0f:1. 94%% efficient.", ratio);
    }
    result->is_suitable = true;
    double life_factor = pow(1.5 * load_torque_Nm / (load_torque_Nm + 0.01), 10.0/3.0);
    result->estimated_life_hours = 20000.0 * life_factor;
    if (result->estimated_life_hours > 100000.0) result->estimated_life_hours = 100000.0;
}

/* =========================================================================
 * L8.10: Cost-Performance Pareto Frontier
 * ========================================================================= */
void motor_compute_pareto_frontier(const motor_sizing_result_t *results,
                                    const double *costs,
                                    int num_motors,
                                    const rotary_motor_catalog_t *catalog,
                                    pareto_analysis_t *analysis)
{
    assert(results && costs && catalog && analysis);
    memset(analysis, 0, sizeof(*analysis));
    int n = (num_motors < 32) ? num_motors : 32;
    analysis->num_points = n;
    for (int i = 0; i < n; i++) {
        analysis->points[i].motor_index = i;
        analysis->points[i].cost = costs[i];
        double perf = 0.0;
        if (results[i].motor_selection_pass) {
            perf += results[i].thermal_margin_pct * 0.3;
            perf += results[i].speed_torque_margin_pct * 0.2;
            double iscore = (results[i].inertia_ratio > 0) ? 50.0 / results[i].inertia_ratio : 50.0;
            if (iscore > 30.0) iscore = 30.0;
            perf += iscore * 0.3;
            perf += results[i].safety_factor * 5.0 * 0.2;
        }
        analysis->points[i].performance = perf;
        if (catalog && i < catalog->count)
            snprintf(analysis->points[i].label, 63, "%s %s",
                     catalog->entries[i].manufacturer, catalog->entries[i].model_number);
        else
            snprintf(analysis->points[i].label, 63, "Motor #%d", i);
    }
    for (int i = 0; i < n; i++) {
        if (!results[i].motor_selection_pass) continue;
        bool dominated = false;
        for (int j = 0; j < n; j++) {
            if (i == j || !results[j].motor_selection_pass) continue;
            if (analysis->points[j].cost <= analysis->points[i].cost &&
                analysis->points[j].performance >= analysis->points[i].performance &&
                (analysis->points[j].cost < analysis->points[i].cost ||
                 analysis->points[j].performance > analysis->points[i].performance)) {
                dominated = true;
                break;
            }
        }
        analysis->points[i].is_pareto_optimal = !dominated;
        if (analysis->points[i].is_pareto_optimal) analysis->num_pareto_optimal++;
    }
    double best_ratio = 0.0;
    for (int i = 0; i < n; i++) {
        if (!analysis->points[i].is_pareto_optimal) continue;
        double r = (analysis->points[i].cost > 0)
            ? analysis->points[i].performance / analysis->points[i].cost : 0;
        if (r > best_ratio) best_ratio = r;
    }
    analysis->best_cost_efficiency = best_ratio;
    snprintf(analysis->summary, sizeof(analysis->summary),
        "%d candidates, %d Pareto-optimal. Best cost-eff: %.1f.",
        n, analysis->num_pareto_optimal, best_ratio);
}

void motor_print_pareto_analysis(const pareto_analysis_t *analysis)
{
    assert(analysis);
    printf("\n=== Cost-Performance Pareto Frontier ===\n\n");
    printf("%-3s %-24s %8s %10s %s\n", "Idx", "Motor", "Cost", "Perf.", "Pareto?");
    for (int i = 0; i < analysis->num_points; i++)
        printf("%-3d %-24s %8.2f %10.2f %s\n",
               i, analysis->points[i].label,
               analysis->points[i].cost, analysis->points[i].performance,
               analysis->points[i].is_pareto_optimal ? "YES" : "no");
    printf("\n%d Pareto-optimal. Best cost-efficiency: %.2f\n\n",
           analysis->num_pareto_optimal, analysis->best_cost_efficiency);
}
