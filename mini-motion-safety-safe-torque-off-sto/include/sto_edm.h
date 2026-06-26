#ifndef STO_EDM_H
#define STO_EDM_H
#include <stdint.h>
#include <stdbool.h>
#include "sto_core.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EDM_STATE_IDLE = 0, EDM_STATE_WAITING_OPEN = 1,
    EDM_STATE_OPEN_CONFIRMED = 2, EDM_STATE_WAITING_CLOSE = 3,
    EDM_STATE_CLOSED_CONFIRMED = 4, EDM_STATE_FAULT_WELDED = 5,
    EDM_STATE_FAULT_TIMEOUT = 6, EDM_STATE_FAULT_WIRING = 7,
    EDM_STATE_DISABLED = 8
} STO_EDM_State;

typedef enum { EDM_NORMALLY_OPEN = 0, EDM_NORMALLY_CLOSED = 1 } STO_EDM_ContactType;

typedef struct {
    int num_contactors;
    STO_EDM_ContactType contact_type;
    double open_timeout_ms, close_timeout_ms, debounce_ms;
    bool enable_on_sto_activation, enable_on_sto_clearing;
    bool latch_on_fault;
    int max_consecutive_faults;
} STO_EDM_Config;

typedef struct {
    int contactor_id;
    const char *name;
    double rated_current_a, rated_voltage_v;
    double mechanical_life_cycles, electrical_life_cycles;
    double b10d_cycles, cycles_accumulated, last_maintenance_h;
    bool feedback_healthy;
} STO_EDM_Contactor;

typedef struct {
    STO_EDM_State state;
    STO_EDM_Config config;
    STO_EDM_Contactor *contactors;
    int num_contactors;
    double sto_activation_timestamp_h;
    double feedback_received_timestamp_h;
    double open_response_ms, close_response_ms;
    bool all_feedback_healthy;
    int consecutive_fault_count;
    double accumulated_on_time_h;
    uint32_t cycle_count;
} STO_EDM_System;

void sto_edm_init(STO_EDM_System *edm, const STO_EDM_Config *config, STO_EDM_Contactor *contactors, int num_contactors);
void sto_edm_on_sto_activated(STO_EDM_System *edm);
void sto_edm_on_sto_cleared(STO_EDM_System *edm);
STO_EDM_State sto_edm_process_feedback(STO_EDM_System *edm, const bool *feedback_signals);
bool sto_edm_is_faulted(const STO_EDM_System *edm);
bool sto_edm_reset(STO_EDM_System *edm);
double sto_edm_contactor_life_remaining_pct(const STO_EDM_Contactor *c);
double sto_edm_contactor_b10d_effective(const STO_EDM_Contactor *c, double load_factor, double freq_factor, double env_factor);
double sto_edm_proof_test_interval(const STO_EDM_Contactor *c, double annual_operations);
double sto_edm_contactor_pfdavg(const STO_EDM_Contactor *c, double cycles_per_hour, double proof_test_interval_h);
bool sto_edm_is_required(STO_Category category, bool has_external_contactors);
const char *sto_edm_state_name(STO_EDM_State state);
const char *sto_edm_contact_type_name(STO_EDM_ContactType type);

#ifdef __cplusplus
}
#endif
#endif
