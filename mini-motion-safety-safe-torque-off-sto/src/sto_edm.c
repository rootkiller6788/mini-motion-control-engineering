#include "sto_edm.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

void sto_edm_init(STO_EDM_System *edm, const STO_EDM_Config *config,
                   STO_EDM_Contactor *contactors, int num_contactors) {
    if (!edm) return;
    memset(edm, 0, sizeof(*edm));
    if (config) edm->config = *config;
    edm->contactors = contactors;
    edm->num_contactors = num_contactors;
    edm->state = EDM_STATE_IDLE;
    edm->all_feedback_healthy = true;
}

void sto_edm_on_sto_activated(STO_EDM_System *edm) {
    if (!edm) return;
    if (!edm->config.enable_on_sto_activation) return;
    edm->state = EDM_STATE_WAITING_OPEN;
}

void sto_edm_on_sto_cleared(STO_EDM_System *edm) {
    if (!edm) return;
    if (!edm->config.enable_on_sto_clearing) return;
    edm->state = EDM_STATE_WAITING_CLOSE;
}

STO_EDM_State sto_edm_process_feedback(STO_EDM_System *edm,
                                        const bool *feedback_signals) {
    if (!edm || !feedback_signals) return EDM_STATE_FAULT_WIRING;
    if (edm->state == EDM_STATE_DISABLED) return EDM_STATE_DISABLED;

    /* Check all feedback signals */
    int healthy_count = 0;
    for (int i = 0; i < edm->num_contactors; i++) {
        bool fb = feedback_signals[i];
        /* For NC contactors (normally closed), feedback=true when closed.
         * For NO contactors, feedback=true when open. */
        bool expected;
        if (edm->state == EDM_STATE_WAITING_OPEN || edm->state == EDM_STATE_OPEN_CONFIRMED) {
            expected = (edm->config.contact_type == EDM_NORMALLY_CLOSED) ? false : true;
        } else {
            expected = (edm->config.contact_type == EDM_NORMALLY_CLOSED) ? true : false;
        }
        if (fb == expected) healthy_count++;
        edm->contactors[i].feedback_healthy = (fb == expected);
    }

    edm->all_feedback_healthy = (healthy_count == edm->num_contactors);

    /* State transitions */
    switch (edm->state) {
        case EDM_STATE_WAITING_OPEN:
            if (edm->all_feedback_healthy) {
                edm->state = EDM_STATE_OPEN_CONFIRMED;
                edm->open_response_ms = 50.0; /* typical contactor open response time */
            }
            break;

        case EDM_STATE_WAITING_CLOSE:
            if (edm->all_feedback_healthy) {
                edm->state = EDM_STATE_CLOSED_CONFIRMED;
                edm->close_response_ms = 80.0;
            }
            break;

        case EDM_STATE_OPEN_CONFIRMED:
        case EDM_STATE_CLOSED_CONFIRMED:
            /* Steady states — check for unexpected feedback change */
            if (!edm->all_feedback_healthy) {
                edm->state = EDM_STATE_FAULT_WELDED;
                edm->consecutive_fault_count++;
            }
            break;

        default:
            break;
    }

    /* Check for consecutive fault threshold */
    if (edm->consecutive_fault_count > edm->config.max_consecutive_faults) {
        edm->state = EDM_STATE_FAULT_WIRING;
    }

    /* Update cycle count on CLOSE→OPEN transition */
    static bool prev_waiting = false;
    if (edm->state == EDM_STATE_OPEN_CONFIRMED && !prev_waiting) {
        edm->cycle_count++;
    }

    return edm->state;
}

bool sto_edm_is_faulted(const STO_EDM_System *edm) {
    if (!edm) return true;
    return edm->state == EDM_STATE_FAULT_WELDED ||
           edm->state == EDM_STATE_FAULT_TIMEOUT ||
           edm->state == EDM_STATE_FAULT_WIRING;
}

bool sto_edm_reset(STO_EDM_System *edm) {
    if (!edm) return false;
    if (edm->state != EDM_STATE_FAULT_WELDED &&
        edm->state != EDM_STATE_FAULT_TIMEOUT &&
        edm->state != EDM_STATE_FAULT_WIRING) {
        return true;
    }
    if (!edm->all_feedback_healthy) return false;
    edm->state = EDM_STATE_IDLE;
    edm->consecutive_fault_count = 0;
    return true;
}

double sto_edm_contactor_life_remaining_pct(const STO_EDM_Contactor *c) {
    if (!c) return 0.0;
    if (c->electrical_life_cycles <= 0.0) return 0.0;
    double remaining = c->electrical_life_cycles - c->cycles_accumulated;
    if (remaining <= 0.0) return 0.0;
    return remaining / c->electrical_life_cycles * 100.0;
}

double sto_edm_contactor_b10d_effective(const STO_EDM_Contactor *c,
                                         double load_factor, double freq_factor,
                                         double env_factor) {
    if (!c) return 0.0;
    return c->b10d_cycles * load_factor * freq_factor * env_factor;
}

double sto_edm_proof_test_interval(const STO_EDM_Contactor *c,
                                    double annual_operations) {
    if (!c || annual_operations <= 0.0 || c->b10d_cycles <= 0.0) return 0.0;
    /* Per IEC 62061: T1 <= B10d / (0.1 * n_op) */
    return c->b10d_cycles / (0.1 * annual_operations);
}

double sto_edm_contactor_pfdavg(const STO_EDM_Contactor *c,
                                 double cycles_per_hour,
                                 double proof_test_interval_h) {
    if (!c || c->b10d_cycles <= 0.0) return 0.0;
    /* lambda_DU ≈ 0.1 * C / B10d */
    double lambda_du = 0.1 * cycles_per_hour / c->b10d_cycles;
    return lambda_du * proof_test_interval_h / 2.0;
}

bool sto_edm_is_required(STO_Category category, bool has_external_contactors) {
    if (!has_external_contactors) return false;
    return category == STO_CAT_3 || category == STO_CAT_4;
}

const char *sto_edm_state_name(STO_EDM_State state) {
    static const char *names[] = {
        "IDLE", "WAITING_OPEN", "OPEN_CONFIRMED", "WAITING_CLOSE",
        "CLOSED_CONFIRMED", "FAULT_WELDED", "FAULT_TIMEOUT",
        "FAULT_WIRING", "DISABLED"
    };
    if (state < 0 || state > 8) return "UNKNOWN";
    return names[state];
}

const char *sto_edm_contact_type_name(STO_EDM_ContactType type) {
    return (type == EDM_NORMALLY_CLOSED) ? "NC" : "NO";
}

void sto_edm_update_contactor_cycles(STO_EDM_Contactor *c, double cycles) {
    if (!c) return;
    c->cycles_accumulated += cycles;
}

void sto_edm_contactor_init(STO_EDM_Contactor *c, int id, const char *name,
                              double rated_i, double rated_v, double b10d) {
    if (!c) return;
    memset(c, 0, sizeof(*c));
    c->contactor_id = id;
    c->name = name;
    c->rated_current_a = rated_i;
    c->rated_voltage_v = rated_v;
    c->b10d_cycles = b10d;
    c->mechanical_life_cycles = b10d * 10.0;
    c->electrical_life_cycles = b10d * 2.0;
    c->feedback_healthy = true;
}

double sto_edm_mttfd_from_b10d(const STO_EDM_Contactor *c, double cycles_per_year) {
    if (!c || c->b10d_cycles <= 0.0) return 0.0;
    if (cycles_per_year <= 0.0) return c->b10d_cycles / (0.1 * 1.0);
    return c->b10d_cycles / (0.1 * cycles_per_year);
}

double sto_edm_dcavg_contactor_monitoring(bool edm_enabled, bool relay_monitor,
                                           bool test_pulse_enabled) {
    double dc = 0.0;
    if (edm_enabled) dc += 0.99;
    if (relay_monitor) dc += 0.90;
    if (test_pulse_enabled) dc += 0.60;
    if (dc > 0.99) dc = 0.99;
    return dc;
}

void sto_edm_set_contactor_feedback(STO_EDM_Contactor *c, bool healthy) {
    if (!c) return;
    c->feedback_healthy = healthy;
}

bool sto_edm_all_contactors_healthy(const STO_EDM_System *edm) {
    if (!edm) return false;
    for (int i = 0; i < edm->num_contactors; i++) {
        if (!edm->contactors[i].feedback_healthy) return false;
    }
    return true;
}

int sto_edm_count_faulty_contactors(const STO_EDM_System *edm) {
    if (!edm) return -1;
    int count = 0;
    for (int i = 0; i < edm->num_contactors; i++) {
        if (!edm->contactors[i].feedback_healthy) count++;
    }
    return count;
}

double sto_edm_system_pfdavg(const STO_EDM_System *edm, double proof_test_interval_h) {
    if (!edm || edm->num_contactors <= 0) return 0.0;
    double total_pfdavg = 0.0;
    for (int i = 0; i < edm->num_contactors; i++) {
        double cph = 0.0;
        if (edm->accumulated_on_time_h > 0.0) {
            cph = (double)edm->cycle_count / edm->accumulated_on_time_h;
        }
        total_pfdavg += sto_edm_contactor_pfdavg(&edm->contactors[i], cph, proof_test_interval_h);
    }
    return total_pfdavg;
}

int sto_edm_maintenance_schedule(const STO_EDM_System *edm,
                                  double *maintenance_due_h, int max_entries) {
    if (!edm || !maintenance_due_h || max_entries <= 0) return -1;
    int count = 0;
    for (int i = 0; i < edm->num_contactors && count < max_entries; i++) {
        double life = sto_edm_contactor_life_remaining_pct(&edm->contactors[i]);
        if (life < 20.0) {
            maintenance_due_h[count++] = 1000.0;
        }
    }
    return count;
}
