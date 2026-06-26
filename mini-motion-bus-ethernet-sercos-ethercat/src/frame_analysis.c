#include "frame_analysis.h"
/**
 * @file frame_analysis.c
 * @brief Diagnostic frame analysis for real-time Ethernet motion buses.
 *
 * Provides tools for analyzing captured EtherCAT and SERCOS III frames:
 * frame timing statistics, error detection patterns, and health monitoring.
 *
 * L7 Application: This module implements industrial diagnostic patterns
 * used by tools like Beckhoff TwinCAT System Manager and Hilscher netAnalyzer.
 */

#include "ethercat_frame.h"
#include "sercos_iii_frame.h"
#include "fieldbus_timing.h"
#include "fieldbus_common.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

void frame_update_utilization(frame_utilization_t *util,
                              uint32_t bytes_this_cycle,
                              uint32_t cycle_time_ns,
                              uint8_t link_speed_mbps)
{
    if (!util) return;
    util->bytes_per_cycle = bytes_this_cycle;
    util->cycles_analyzed++;
    util->total_bytes += bytes_this_cycle;
    if (cycle_time_ns > 0 && link_speed_mbps > 0) {
        double cycle_time_s = (double)cycle_time_ns / 1.0e9;
        double link_speed_bps = (double)link_speed_mbps * 1.0e6;
        util->utilization_percent = ((double)bytes_this_cycle * 8.0)
                                  / (cycle_time_s * link_speed_bps) * 100.0;
    }
}

void error_pattern_init(error_pattern_t *pattern)
{
    if (!pattern) return;
    memset(pattern, 0, sizeof(error_pattern_t));
}

void error_pattern_record(error_pattern_t *pattern, int has_error)
{
    if (!pattern) return;
    pattern->total_cycles++;
    if (has_error) {
        pattern->consecutive_errors++;
        pattern->total_errors++;
        pattern->error_free_cycles = 0;
        if (pattern->consecutive_errors > pattern->max_burst_length) {
            pattern->max_burst_length = pattern->consecutive_errors;
        }
    } else {
        pattern->consecutive_errors = 0;
        pattern->error_free_cycles++;
    }
}

void error_pattern_diagnose(const error_pattern_t *pattern,
                            char *buf, size_t buf_size)
{
    if (!pattern || !buf) return;
    double error_rate;
    if (pattern->total_cycles > 0) {
        error_rate = (double)pattern->total_errors / (double)pattern->total_cycles * 100.0;
    } else {
        error_rate = 0.0;
    }
    snprintf(buf, buf_size,
        "Error Rate: %.2f%% (%u/%u cycles)\n"
        "  Max burst length: %u consecutive errors\n"
        "  Cycles since last error: %u\n"
        "  Pattern: %s",
        error_rate,
        pattern->total_errors, pattern->total_cycles,
        pattern->max_burst_length,
        pattern->error_free_cycles,
        (pattern->max_burst_length > 10) ? "Burst (likely cable/PHY issue)"
        : (error_rate > 5.0) ? "High error rate (check signal quality)"
        : (pattern->total_errors > 0) ? "Low random errors (normal/EMC)"
        : "Error-free"
    );
}

void compare_protocol_efficiency(uint16_t num_slaves, uint16_t data_bytes,
                                 uint32_t cycle_time_ns,
                                 protocol_timing_t *ec_result,
                                 protocol_timing_t *sercos_result)
{
    if (!ec_result || !sercos_result) return;
    uint16_t ec_overhead = 38 + 2 + (uint16_t)(num_slaves * 12);
    uint16_t ec_total_bits = (uint16_t)(ec_overhead + num_slaves * data_bytes) * 8;
    double link_bps = 100.0e6;
    double ec_time_ns = (double)ec_total_bits / link_bps * 1.0e9;
    ec_result->protocol = FIELDBUS_ETHERCAT;
    ec_result->cycle_time_ns = cycle_time_ns;
    ec_result->process_data_bits = (uint32_t)num_slaves * (uint32_t)data_bytes * 8;
    ec_result->overhead_bytes = ec_overhead;
    ec_result->efficiency_percent = (ec_time_ns > 0)
        ? ((double)ec_result->process_data_bits / (ec_total_bits)) * 100.0 : 0.0;
    uint16_t sercos_overhead = 46 + 8 + 6 + (uint16_t)(num_slaves * 20);
    uint16_t sercos_total_bits = (uint16_t)(sercos_overhead + num_slaves * data_bytes * 2) * 8;
    double sercos_time_ns = (double)sercos_total_bits / link_bps * 1.0e9;
    sercos_result->protocol = FIELDBUS_SERCOS_III;
    sercos_result->cycle_time_ns = cycle_time_ns;
    sercos_result->process_data_bits = (uint32_t)num_slaves * (uint32_t)data_bytes * 8 * 2;
    sercos_result->overhead_bytes = sercos_overhead;
    sercos_result->efficiency_percent = (sercos_time_ns > 0)
        ? ((double)sercos_result->process_data_bits / (sercos_total_bits)) * 100.0 : 0.0;
}

link_health_t link_health_evaluate(uint32_t rx_errors, uint32_t lost_links,
                                   uint64_t total_frames)
{
    if (lost_links > 0) return LINK_HEALTH_DEGRADED;
    if (total_frames == 0) return LINK_HEALTH_DOWN;
    double error_rate = (double)rx_errors / (double)total_frames;
    if (error_rate > 1.0e-7) return LINK_HEALTH_CRITICAL;
    if (error_rate > 1.0e-9) return LINK_HEALTH_DEGRADED;
    return LINK_HEALTH_GOOD;
}

const char *link_health_str(link_health_t health)
{
    switch (health) {
    case LINK_HEALTH_GOOD:     return "Good (error rate < 1 ppb)";
    case LINK_HEALTH_DEGRADED: return "Degraded (check cables/connectors)";
    case LINK_HEALTH_CRITICAL: return "CRITICAL (immediate attention required)";
    case LINK_HEALTH_DOWN:     return "Link DOWN (no frames received)";
    default:                   return "Unknown";
    }
}