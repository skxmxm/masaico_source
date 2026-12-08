/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#define BT_EVT_LOG_MAX      20
#define BT_EVT_LOG_MSG_LEN  64

typedef enum {
    BT_EVT_CAT_GAP = 0,
    BT_EVT_CAT_A2DP,
    BT_EVT_CAT_AVRC,
    BT_EVT_CAT_ENC,
    BT_EVT_CAT_SYS,
} bt_evt_cat_t;

typedef enum {
    BT_EVT_LVL_INFO = 0,
    BT_EVT_LVL_WARN,
    BT_EVT_LVL_ERR,
} bt_evt_lvl_t;

typedef struct {
    uint32_t ts_ms;
    bt_evt_cat_t cat;
    bt_evt_lvl_t lvl;
    char msg[BT_EVT_LOG_MSG_LEN];
} bt_evt_log_entry_t;

void bt_evt_log_init(void);
void bt_evt_log_add(bt_evt_cat_t cat, bt_evt_lvl_t lvl, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
void bt_evt_log_clear(void);
uint32_t bt_evt_log_seq(void);
/* Copies entries newest-first into out[0..max_count-1]. Returns number copied. */
int bt_evt_log_snapshot(bt_evt_log_entry_t *out, int max_count);
const char *bt_evt_cat_str(bt_evt_cat_t cat);
