/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_a2dp_api.h"
#include "esp_err.h"

typedef struct {
    uint32_t tx_pkts_sent;
    uint32_t tx_queue_retries;
    uint32_t tx_queue_overflows;
    uint32_t target_interval_us;
    uint32_t avg_interval_us;
    uint32_t max_interval_us;
    uint32_t negotiated_bitrate_kbps;
    uint32_t actual_bitrate_kbps;
    uint16_t audio_mtu;
    uint16_t frames_per_pkt;
    int sample_rate_hz;
    int channel_count;
} encode_stats_t;

void encode_task_set_a2dp_link(esp_a2d_conn_hdl_t conn_hdl, uint16_t audio_mtu);
void encode_task_set_stream_config(const esp_a2d_mcc_t *mcc);
bool encode_task_has_stream_config(void);
esp_err_t encode_task_launch(void);
void encode_task_stop(void);
bool encode_task_is_running(void);
void encode_task_get_stats(encode_stats_t *out);
void encode_task_reset_stats(void);
