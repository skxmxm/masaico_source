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

void encode_task_set_a2dp_link(esp_a2d_conn_hdl_t conn_hdl, uint16_t audio_mtu);
void encode_task_set_stream_config(const esp_a2d_mcc_t *mcc);
bool encode_task_has_stream_config(void);
esp_err_t encode_task_launch(void);
void encode_task_stop(void);
bool encode_task_is_running(void);
