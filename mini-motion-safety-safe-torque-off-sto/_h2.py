import os
def w(p,c):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p,'w') as f: f.write(c)
    print(f'Ok {p} ({len(c)} chars)')

w('include/sto_timing.h', r'''#ifndef STO_TIMING_H
#define STO_TIMING_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double t_input_min_ms, t_input_max_ms, t_input_typical_ms;
    double t_logic_min_ms, t_logic_max_ms, t_logic_typical_ms;
    double t_power_min_ms, t_power_max_ms, t_power_typical_ms;
    double t_total_min_ms, t_total_max_ms, t_total_typical_ms;
    double t_specified_max_ms;
    bool meets_specification;
} STO_TimingBudget;

typedef struct {
    double t_ch1_activation_ms, t_ch2_activation_ms, delta_t_ms;
    bool simultaneous_within_tolerance;
    double tolerance_window_ms;
} STO_ChannelTimingPair;

typedef struct {
    double stop_category_0_time_ms, stop_category_1_time_ms;
    double stop_category_2_time_ms, deceleration_time_ms;
    double coasting_time_ms, braking_time_ms;
    double total_stop_time_ms, safe_distance_mm, approach_speed_mm_s;
} STO_StopTiming;

typedef enum {
    STO_TIMING_CONSTRAINT_RESPONSE = 0,
    STO_TIMING_CONSTRAINT_CROSS_MONITOR = 1,
    STO_TIMING_CONSTRAINT_RESTART = 2,
    STO_TIMING_CONSTRAINT_SAFE_DISTANCE = 3,
    STO_TIMING_CONSTRAINT_SPURIOUS_TRIP = 4
} STO_TimingConstraintType;

typedef struct {
    STO_TimingConstraintType type;
    double limit_ms, measured_ms, margin_ms;
    bool passed;
    const char *description;
} STO_TimingConstraint;

void sto_timing_compute_budget(STO_TimingBudget *budget);
void sto_timing_analyze_skew(double ch1_ms, double ch2_ms, STO_ChannelTimingPair *result);
double sto_timing_safe_distance(double sto_time_s, double brake_time_s, double approach_speed_mm_s, double intrusion_distance_mm);
void sto_timing_compute_stop_sequence(double initial_speed_rpm, double load_inertia_kgm2, double friction_torque_Nm, double brake_torque_Nm, STO_StopTiming *timing);
int sto_timing_verify_constraints(const STO_TimingBudget *budget, const STO_TimingConstraint *constraints, int num_constraints, bool *all_passed);
double sto_timing_max_approach_speed(double safe_distance_mm, double sto_time_s, double brake_time_s, double intrusion_distance_mm);
double sto_timing_worst_case_aged(const STO_TimingBudget *budget, double input_aging, double logic_aging, double power_aging);
double sto_timing_exceedance_probability(double mu_input, double sigma_input, double mu_logic, double sigma_logic, double mu_power, double sigma_power, double threshold_ms);
double sto_timing_optimal_test_pulse_us(double t_input_filter_us, double t_power_response_us);
double sto_timing_slack_ms(const STO_TimingBudget *budget);

#ifdef __cplusplus
}
#endif
#endif
''')

w('include/sto_diagnostics.h', r'''#ifndef STO_DIAGNOSTICS_H
#define STO_DIAGNOSTICS_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STO_DIAG_TEST_PULSE = 0, STO_DIAG_CROSS_MONITOR = 1,
    STO_DIAG_VOLTAGE_MONITOR = 2, STO_DIAG_CURRENT_MONITOR = 3,
    STO_DIAG_RELAY_MONITOR = 4, STO_DIAG_WATCHDOG = 5,
    STO_DIAG_TEMPERATURE = 6, STO_DIAG_POWER_SEQUENCE = 7,
    STO_DIAG_EDM_FEEDBACK = 8
} STO_DiagnosticTestType;

typedef enum {
    DIAG_NOT_RUN = 0, DIAG_RUNNING = 1, DIAG_PASSED = 2,
    DIAG_FAILED = 3, DIAG_SKIPPED = 4, DIAG_TIMED_OUT = 5
} STO_DiagnosticResult;

typedef enum {
    FAULT_NONE = 0, FAULT_STUCK_AT_HIGH = 1, FAULT_STUCK_AT_LOW = 2,
    FAULT_OPEN_CIRCUIT = 3, FAULT_SHORT_CIRCUIT = 4, FAULT_DRIFT = 5,
    FAULT_INTERMITTENT = 6, FAULT_POWER_LOSS = 7, FAULT_OVERTEMPERATURE = 8,
    FAULT_WATCHDOG_TIMEOUT = 9, FAULT_CHANNEL_MISMATCH = 10,
    FAULT_EDM_TIMEOUT = 11, FAULT_SELF_TEST_FAILED = 12, FAULT_UNKNOWN = 13
} STO_FaultType;

typedef struct {
    STO_DiagnosticTestType test_type;
    STO_DiagnosticResult result;
    double timestamp_h, duration_ms, measured_value, expected_value, tolerance;
    const char *message;
} STO_DiagnosticRecord;

typedef struct {
    STO_FaultType fault_type;
    int channel_id;
    double timestamp_h, recovery_time_h;
    bool fault_latched, fault_acknowledged;
    const char *description;
} STO_FaultRecord;

typedef struct {
    int max_records, current_index, passed_count, failed_count, skipped_count;
    STO_DiagnosticRecord *records;
    double last_complete_test_h;
    bool all_required_passed;
} STO_DiagnosticLog;

typedef struct {
    STO_DiagnosticTestType required_tests[16];
    int num_required;
    double min_interval_h, max_interval_h;
    bool require_sequence;
    int fail_threshold;
    bool latch_on_failure;
} STO_DiagnosticSchedule;

void sto_diag_log_init(STO_DiagnosticLog *log, STO_DiagnosticRecord *buffer, int max_records);
void sto_diag_log_record(STO_DiagnosticLog *log, STO_DiagnosticTestType test_type, STO_DiagnosticResult result, double measured, double expected, double tolerance, const char *msg);
STO_DiagnosticResult sto_diag_last_result(const STO_DiagnosticLog *log, STO_DiagnosticTestType test_type);
bool sto_diag_all_required_passed(const STO_DiagnosticLog *log, const STO_DiagnosticSchedule *schedule);
STO_DiagnosticResult sto_diag_execute_test(STO_DiagnosticTestType test_type, void *hardware_context, double *measured_value);
double sto_diag_compute_combined_dc(const double *dc_per_test, int num_tests, const bool *independent);
double sto_diag_nominal_dc(STO_DiagnosticTestType test_type);
STO_DiagnosticCoverageClass sto_diag_classify(double dc);
bool sto_diag_verify_schedule(const STO_DiagnosticSchedule *schedule, double proof_test_interval_h, double process_safety_time_h);
void sto_diag_record_fault(STO_FaultRecord *fault, STO_FaultType type, int channel_id, const char *desc);
double sto_diag_estimate_failure_rate(const char *component_type, double operating_temp_c, double stress_factor);
double sto_diag_required_interval(double lambda_du, double beta, double proof_test_interval_h, double pfdavg_target);
double sto_diag_fault_detection_probability(double diagnostic_interval_h, double mtbf_fault_h);

#ifdef __cplusplus
}
#endif
#endif
''')
