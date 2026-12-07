/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdint.h>
#include "esp_bt_defs.h"

void ui_init(void);
void ui_request_ssp_confirm(const esp_bd_addr_t bda, uint32_t num_val);
