/**
 * @file frame_analysis.h
 * @brief Frame analysis types and diagnostics for real-time Ethernet buses.
 *
 * Exports types and functions from frame_analysis.c for use in tests and examples.
 */

#ifndef FRAME_ANALYSIS_H
#define FRAME_ANALYSIS_H

#include "fieldbus_common.h"
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Frame utilization statistics */
typedef struct {
    double    utilization_percent;
    uint32_t  bytes_per_cycle;
    uint32_t  cycles_analyzed;
    uint32_t  cycles_with_errors;
    uint64_t  total_bytes;
} frame_utilization_t;

/* Protocol timing comparison result */
typedef struct {
    fieldbus_protocol_t protocol;
    uint32_t cycle_time_ns;
    uint32_t process_data_bits;
    uint32_t overhead_bytes;
    double   efficiency_percent;
} protocol_timing_t;

/* Error pattern tracking */
typedef struct {
    uint32_t consecutive_errors;
    uint32_t max_burst_length;
    uint32_t error_free_cycles;
    uint32_t periodic_interval;
    uint32_t total_errors;
    uint32_t total_cycles;
} error_pattern_t;

/* Link health classification */
typedef enum {
    LINK_HEALTH_GOOD      = 0,
    LINK_HEALTH_DEGRADED  = 1,
    LINK_HEALTH_CRITICAL  = 2,
    LINK_HEALTH_DOWN      = 3
} link_health_t;

void frame_update_utilization(frame_utilization_t *util,
                              uint32_t bytes_this_cycle,
                              uint32_t cycle_time_ns,
                              uint8_t link_speed_mbps);

void error_pattern_init(error_pattern_t *pattern);
void error_pattern_record(error_pattern_t *pattern, int has_error);
void error_pattern_diagnose(const error_pattern_t *pattern,
                            char *buf, size_t buf_size);

void compare_protocol_efficiency(uint16_t num_slaves, uint16_t data_bytes,
                                 uint32_t cycle_time_ns,
                                 protocol_timing_t *ec_result,
                                 protocol_timing_t *sercos_result);

link_health_t link_health_evaluate(uint32_t rx_errors, uint32_t lost_links,
                                   uint64_t total_frames);

const char *link_health_str(link_health_t health);

#ifdef __cplusplus
}
#endif

#endif /* FRAME_ANALYSIS_H */