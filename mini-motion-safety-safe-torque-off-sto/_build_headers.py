import os

def w(path, content):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(content)
    print(f'Ok {path} ({len(content)} chars)')

# sto_channel.h
w('include/sto_channel.h', r'''/**
 * sto_channel.h - Dual-Channel STO Architecture
 *
 * Domain: Motion Control Safety - Safe Torque Off
 * Reference: IEC 61800-5-2, ISO 13849-1 Annex E
 *
 * Knowledge Coverage:
 *   L1: Dual-channel architecture definitions (1oo1, 1oo2, 2oo2)
 *   L2: Channel state machine, cross-monitoring concept
 *   L3: C struct for dual-channel STO implementation
 *   L4: ISO 13849-1 Category 3/4 requirements
 *   L8: Diagnostic interval for channel comparison
 */

#ifndef STO_CHANNEL_H
#define STO_CHANNEL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STO_ARCH_1oo1 = 0,
    STO_ARCH_1oo2 = 1,
    STO_ARCH_2oo2 = 2,
    STO_ARCH_CUSTOM = 3
} STO_ChannelArchitecture;

typedef enum {
    CHAN_STATE_OK          = 0,
    CHAN_STATE_FAULT_DD    = 1,
    CHAN_STATE_FAULT_DU    = 2,
    CHAN_STATE_FAULT_SAFE  = 3,
    CHAN_STATE_DISABLED    = 4,
    CHAN_STATE_STARTUP     = 5,
    CHAN_STATE_TEST        = 6
} STO_ChannelState;

typedef struct {
    int channel_id;
    const char *channel_name;
    bool input_active;
    bool output_healthy;
    bool diagnostic_pass;
    bool cross_monitor_ok;
    bool test_pulse_enabled;
    double input_voltage;
    double output_voltage;
    double last_test_time_h;
    double lambda_du;
    double lambda_dd;
    double lambda_s;
    uint32_t fault_counter;
    uint32_t test_counter;
    bool fault_latched;
} STO_Channel;

typedef struct {
    STO_Channel channels[2];
    int num_channels;
    STO_ChannelArchitecture architecture;
    double cross_monitor_interval_ms;
    double cross_monitor_tolerance;
    bool cross_monitor_enabled;
    bool restart_acknowledge_required;
    double restart_delay_ms;
    double diagnostic_interval_ms;
    bool safe_state_on_discrepancy;
    int max_discrepancy_count;
    int current_discrepancy_count;
} STO_DualChannel;

typedef struct {
    bool enabled;
    double interval_ms;
    double max_deviation;
    int max_discrepancies;
    bool discrepancy_triggers_safe_state;
    bool discrepancy_latches;
    double discrepancy_window_ms;
} STO_CrossMonitorConfig;

typedef struct {
    bool enabled;
    double pulse_width_us;
    double pulse_interval_ms;
    double pulse_max_duration_us;
    bool pulse_on_both_channels;
    bool staggered_pulses;
} STO_TestPulseConfig;

void sto_channel_init(STO_Channel *ch, int id, const char *name);
void sto_dual_channel_init(STO_DualChannel *dc, STO_ChannelArchitecture arch);
bool sto_channel_assert_sto(STO_Channel *ch);
bool sto_channel_clear_sto(STO_Channel *ch);
bool sto_dual_channel_assert_sto(STO_DualChannel *dc);
bool sto_dual_channel_clear_sto(STO_DualChannel *dc);
bool sto_channel_is_safe(const STO_Channel *ch);
bool sto_dual_channel_is_safe(const STO_DualChannel *dc);
bool sto_dual_channel_is_healthy(const STO_DualChannel *dc);
bool sto_cross_monitor_check(const STO_DualChannel *dc);
bool sto_channel_self_test(STO_Channel *ch);
bool sto_dual_channel_self_test(STO_DualChannel *dc);
void sto_cross_monitor_configure(STO_DualChannel *dc, const STO_CrossMonitorConfig *cfg);
void sto_test_pulse_configure(STO_DualChannel *dc, const STO_TestPulseConfig *cfg);
int sto_channel_iso_category(const STO_DualChannel *dc);
int sto_channel_compute_hft(const STO_DualChannel *dc);
bool sto_channel_single_fault_tolerant(const STO_DualChannel *dc);
double sto_channel_accumulated_risk(const STO_DualChannel *dc, double elapsed_time_h);
const char *sto_channel_state_name(STO_ChannelState state);
double sto_channel_activation_time_ms(const STO_Channel *ch, double input_filter_ms, double logic_delay_ms, double gate_turnoff_ms);
bool sto_channel_verify_dc(const STO_Channel *ch, double required_dc);

#ifdef __cplusplus
}
#endif

#endif /* STO_CHANNEL_H */
''')
