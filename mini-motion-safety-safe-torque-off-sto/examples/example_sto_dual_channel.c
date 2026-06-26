#include <stdio.h>
#include <string.h>
#include "sto_core.h"
#include "sto_channel.h"

int main(void) {
    printf("=== STO Dual-Channel Architecture Example ===\n\n");

    STO_DualChannel dc;
    sto_dual_channel_init(&dc, STO_ARCH_1oo2);

    printf("Architecture: 1oo2 (dual channel, any channel trips)\n");
    printf("Number of channels: %d\n", dc.num_channels);
    printf("Cross-monitoring: %s\n", dc.cross_monitor_enabled ? "Enabled" : "Disabled");
    printf("Restart delay: %.0f ms\n", dc.restart_delay_ms);
    printf("ISO 13849-1 Category: %d\n", sto_channel_iso_category(&dc));
    printf("HFT: %d\n", sto_channel_compute_hft(&dc));
    printf("Single fault tolerant: %s\n",
           sto_channel_single_fault_tolerant(&dc) ? "YES" : "NO");

    printf("\nInitial state: %s\n", sto_dual_channel_is_safe(&dc) ? "SAFE" : "ENABLED");
    sto_dual_channel_assert_sto(&dc);
    printf("After STO assert: %s\n", sto_dual_channel_is_safe(&dc) ? "SAFE" : "ENABLED");

    STO_CrossMonitorConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.enabled = true;
    cfg.discrepancy_triggers_safe_state = true;
    sto_cross_monitor_configure(&dc, &cfg);
    printf("Cross-monitor check: %s\n",
           sto_cross_monitor_check(&dc) ? "PASS" : "FAIL");

    sto_dual_channel_clear_sto(&dc);
    printf("After STO clear: %s\n", sto_dual_channel_is_safe(&dc) ? "SAFE" : "ENABLED");

    return 0;
}
