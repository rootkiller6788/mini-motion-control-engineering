/** sto_diagnostics.c */
#include "sto_diagnostics.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

void sto_diag_log_init(STO_DiagnosticLog *log, STO_DiagnosticRecord *buffer, int max_records) {
    if (!log) return;
    memset(log, 0, sizeof(*log));
    log->records = buffer;
    log->max_records = max_records;
    log->all_required_passed = true;
}

void sto_diag_log_record(STO_DiagnosticLog *log, STO_DiagnosticTestType test_type,
                          STO_DiagnosticResult result, double measured, double expected,
                          double tolerance, const char *msg) {
    if (!log || !log->records || log->max_records <= 0) return;
    int idx = log->current_index % log->max_records;
    STO_DiagnosticRecord *r = &log->records[idx];
    r->test_type = test_type;
    r->result = result;
    r->measured_value = measured;
    r->expected_value = expected;
    r->tolerance = tolerance;
    r->message = msg;
    log->current_index++;
    if (result == DIAG_PASSED) log->passed_count++;
    else if (result == DIAG_FAILED) log->failed_count++;
    else if (result == DIAG_SKIPPED) log->skipped_count++;
}

STO_DiagnosticResult sto_diag_last_result(const STO_DiagnosticLog *log,
                                           STO_DiagnosticTestType test_type) {
    if (!log || log->current_index <= 0) return DIAG_NOT_RUN;
    int idx = (log->current_index - 1) % log->max_records;
    if (log->records[idx].test_type == test_type)
        return log->records[idx].result;
    /* Search backwards for last matching test */
    for (int i = 1; i < log->max_records && i <= log->current_index; i++) {
        idx = (log->current_index - 1 - i) % log->max_records;
        if (log->records[idx].test_type == test_type)
            return log->records[idx].result;
    }
    return DIAG_NOT_RUN;
}

bool sto_diag_all_required_passed(const STO_DiagnosticLog *log,
                                   const STO_DiagnosticSchedule *schedule) {
    if (!log || !schedule) return false;
    for (int i = 0; i < schedule->num_required; i++) {
        if (sto_diag_last_result(log, schedule->required_tests[i]) != DIAG_PASSED)
            return false;
    }
    return true;
}

STO_DiagnosticResult sto_diag_execute_test(STO_DiagnosticTestType test_type,
                                            void *hardware_context, double *measured_value) {
    (void)hardware_context;
    /* In a real implementation, this would interact with hardware.
     * For the reference implementation, simulate nominal behavior. */
    if (measured_value) *measured_value = 0.0;

    switch (test_type) {
        case STO_DIAG_TEST_PULSE:
        case STO_DIAG_CROSS_MONITOR:
        case STO_DIAG_WATCHDOG:
        case STO_DIAG_EDM_FEEDBACK:
            if (measured_value) *measured_value = 1.0;
            return DIAG_PASSED;
        case STO_DIAG_VOLTAGE_MONITOR:
            if (measured_value) *measured_value = 24.0;
            return DIAG_PASSED;
        case STO_DIAG_CURRENT_MONITOR:
            if (measured_value) *measured_value = 0.001;
            return DIAG_PASSED;
        case STO_DIAG_RELAY_MONITOR:
            if (measured_value) *measured_value = 1.0;
            return DIAG_PASSED;
        case STO_DIAG_TEMPERATURE:
            if (measured_value) *measured_value = 45.0;
            return DIAG_PASSED;
        case STO_DIAG_POWER_SEQUENCE:
            if (measured_value) *measured_value = 24.0;
            return DIAG_PASSED;
        default:
            return DIAG_FAILED;
    }
}

double sto_diag_compute_combined_dc(const double *dc_per_test, int num_tests,
                                     const bool *independent) {
    if (!dc_per_test || num_tests <= 0) return 0.0;
    double combined = 0.0;
    double product_independent = 1.0;
    bool has_independent = false;

    for (int i = 0; i < num_tests; i++) {
        bool indep = (independent) ? independent[i] : true;
        if (indep) {
            product_independent *= (1.0 - dc_per_test[i]);
            has_independent = true;
        } else {
            if (dc_per_test[i] > combined) combined = dc_per_test[i];
        }
    }
    if (has_independent) combined = 1.0 - product_independent;
    if (combined > 1.0) combined = 1.0;
    return combined;
}

double sto_diag_nominal_dc(STO_DiagnosticTestType test_type) {
    switch (test_type) {
        case STO_DIAG_TEST_PULSE:      return 0.52;
        case STO_DIAG_CROSS_MONITOR:   return 0.99;
        case STO_DIAG_VOLTAGE_MONITOR: return 0.60;
        case STO_DIAG_CURRENT_MONITOR: return 0.99;
        case STO_DIAG_RELAY_MONITOR:   return 0.99;
        case STO_DIAG_WATCHDOG:        return 0.99;
        case STO_DIAG_TEMPERATURE:     return 0.30;
        case STO_DIAG_POWER_SEQUENCE:  return 0.60;
        case STO_DIAG_EDM_FEEDBACK:    return 0.99;
        default: return 0.0;
    }
}

STO_DiagnosticCoverageClass sto_diag_classify(double dc) {
    if (dc >= 0.99) return DC_VERY_HIGH;
    if (dc >= 0.90) return DC_HIGH;
    if (dc >= 0.60) return DC_MEDIUM;
    if (dc > 0.0)   return DC_LOW;
    return DC_NONE;
}

bool sto_diag_verify_schedule(const STO_DiagnosticSchedule *schedule,
                               double proof_test_interval_h,
                               double process_safety_time_h) {
    if (!schedule) return false;
    if (schedule->min_interval_h > proof_test_interval_h) return false;
    if (schedule->max_interval_h < schedule->min_interval_h) return false;
    if (process_safety_time_h > 0.0 && schedule->max_interval_h > process_safety_time_h / 2.0)
        return false;
    return schedule->num_required > 0;
}

void sto_diag_record_fault(STO_FaultRecord *fault, STO_FaultType type,
                            int channel_id, const char *desc) {
    if (!fault) return;
    fault->fault_type = type;
    fault->channel_id = channel_id;
    fault->fault_latched = true;
    fault->fault_acknowledged = false;
    fault->description = desc;
}

double sto_diag_estimate_failure_rate(const char *component_type,
                                       double operating_temp_c, double stress_factor) {
    if (!component_type) return 0.0;
    /* Base failure rates per IEC 61508-6 / PDS method (SINTEF) */
    double base_rate = 1e-6;
    if (strstr(component_type, "relay"))       base_rate = 5e-7;
    else if (strstr(component_type, "contact")) base_rate = 1e-6;
    else if (strstr(component_type, "igbt"))    base_rate = 2e-6;
    else if (strstr(component_type, "gate"))    base_rate = 1e-6;
    else if (strstr(component_type, "sensor"))  base_rate = 5e-7;
    else if (strstr(component_type, "logic"))   base_rate = 1e-7;

    /* Temperature acceleration: Arrhenius model with Ea = 0.7 eV */
    double temp_factor = exp(0.7 / 8.617e-5 * (1.0/298.0 - 1.0/(operating_temp_c + 273.0)));
    if (temp_factor < 1.0) temp_factor = 1.0;

    return base_rate * temp_factor * stress_factor;
}

double sto_diag_required_interval(double lambda_du, double beta,
                                   double proof_test_interval_h, double pfdavg_target) {
    if (lambda_du <= 0.0 || proof_test_interval_h <= 0.0) return 0.0;
    double ccf = beta * lambda_du * proof_test_interval_h / 2.0;
    double remaining = pfdavg_target - ccf;
    if (remaining <= 0.0) return 0.0;
    return 2.0 * remaining / lambda_du;
}

double sto_diag_fault_detection_probability(double diagnostic_interval_h,
                                              double mtbf_fault_h) {
    if (diagnostic_interval_h <= 0.0 || mtbf_fault_h <= 0.0) return 0.0;
    double rate = 1.0 / mtbf_fault_h;
    return 1.0 - exp(-rate * diagnostic_interval_h);
}


bool sto_diag_verify_channel_integrity(const STO_ChannelParams *ch, double required_mttfd, double required_dc) {
    if (!ch) return false;
    if (ch->mttfd_hours < required_mttfd * 8760.0) return false;
    if (ch->diagnostic_coverage < required_dc) return false;
    return true;
}

int sto_diag_count_faults_by_type(const STO_FaultRecord *faults, int n_faults, STO_FaultType type) {
    if (!faults) return 0;
    int count = 0;
    for (int i = 0; i < n_faults; i++) {
        if (faults[i].fault_type == type) count++;
    }
    return count;
}

double sto_diag_mtbf_from_faults(const STO_FaultRecord *faults, int n_faults, double observation_period_h) {
    if (!faults || n_faults <= 0 || observation_period_h <= 0.0) return -1.0;
    return observation_period_h / (double)n_faults;
}

double sto_diag_availability_from_downtime(double total_uptime_h, double total_downtime_h) {
    if (total_uptime_h + total_downtime_h <= 0.0) return 0.0;
    return total_uptime_h / (total_uptime_h + total_downtime_h);
}

int sto_diag_optimize_schedule(STO_DiagnosticSchedule *schedule, int max_tests, const double *dc_values, const bool *is_available, const double *cost_per_test) {
    if (!schedule || !dc_values || max_tests <= 0) return 0;
    int selected = 0;
    for (int i = 0; i < max_tests && selected < 16; i++) {
        if (is_available && !is_available[i]) continue;
        if (dc_values[i] < 0.3) continue;
        schedule->required_tests[selected] = (STO_DiagnosticTestType)i;
        selected++;
    }
    schedule->num_required = selected;
    (void)cost_per_test;
    return selected;
}

bool sto_diag_predict_fault(const double *measurements, int n_measurements,
                             double warning_threshold, double alarm_threshold,
                             double *trend_slope, double *ttf_estimate_h) {
    if (!measurements || n_measurements < 3) return false;
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
    for (int i = 0; i < n_measurements; i++) {
        sum_x += (double)i;
        sum_y += measurements[i];
        sum_xy += (double)i * measurements[i];
        sum_x2 += (double)i * (double)i;
    }
    double n = (double)n_measurements;
    double denom = n * sum_x2 - sum_x * sum_x;
    double slope = 0.0, intercept = 0.0;
    if (fabs(denom) > 1e-12) {
        slope = (n * sum_xy - sum_x * sum_y) / denom;
        intercept = (sum_y - slope * sum_x) / n;
    } else {
        intercept = sum_y / n;
    }
    if (trend_slope) *trend_slope = slope;
    if (ttf_estimate_h) {
        double last_val = measurements[n_measurements - 1];
        if (slope > 0.0 && alarm_threshold > last_val) {
            *ttf_estimate_h = (alarm_threshold - last_val) / (slope + 1e-12);
        } else {
            *ttf_estimate_h = -1.0;
        }
    }
    double last_val = measurements[n_measurements - 1];
    /* intercept represents baseline measurement; if trend slope is positive
     * and the projected value crosses the alarm threshold, fault is predicted */
    (void)intercept; /* retained for diagnostic traceback in real systems */
    return last_val >= warning_threshold || (slope > 0.0 && last_val + slope * 10.0 >= alarm_threshold);
}
