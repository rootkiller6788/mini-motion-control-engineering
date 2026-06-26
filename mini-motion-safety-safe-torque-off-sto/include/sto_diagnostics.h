#ifndef STO_DIAGNOSTICS_H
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

/* Additional diagnostic management and analysis functions */
bool sto_diag_verify_channel_integrity(const STO_ChannelParams *ch,
    double required_mttfd, double required_dc);
int sto_diag_count_faults_by_type(const STO_FaultRecord *faults, int n_faults,
    STO_FaultType type);
double sto_diag_mtbf_from_faults(const STO_FaultRecord *faults, int n_faults,
    double observation_period_h);
double sto_diag_availability_from_downtime(double total_uptime_h,
    double total_downtime_h);
int sto_diag_optimize_schedule(STO_DiagnosticSchedule *schedule, int max_tests,
    const double *dc_values, const bool *is_available, const double *cost_per_test);
bool sto_diag_predict_fault(const double *measurements, int n_measurements,
    double warning_threshold, double alarm_threshold,
    double *trend_slope, double *ttf_estimate_h);

#ifdef __cplusplus
}
#endif
#endif
