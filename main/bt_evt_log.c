/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "bt_evt_log.h"

static bt_evt_log_entry_t s_ring[BT_EVT_LOG_MAX];
static int s_head;   /* next write index */
static int s_count;  /* valid entries, 0..BT_EVT_LOG_MAX */
static uint32_t s_seq;
static SemaphoreHandle_t s_lock;

void bt_evt_log_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
}

void bt_evt_log_add(bt_evt_cat_t cat, bt_evt_lvl_t lvl, const char *fmt, ...)
{
    if (!fmt) {
        return;
    }
    if (!s_lock) {
        bt_evt_log_init();
    }

    char buf[BT_EVT_LOG_MSG_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        bt_evt_log_entry_t *e = &s_ring[s_head];
        e->ts_ms = now_ms;
        e->cat = cat;
        e->lvl = lvl;
        strlcpy(e->msg, buf, sizeof(e->msg));

        s_head = (s_head + 1) % BT_EVT_LOG_MAX;
        if (s_count < BT_EVT_LOG_MAX) {
            s_count++;
        }
        s_seq++;
        xSemaphoreGive(s_lock);
    }
}

void bt_evt_log_clear(void)
{
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_head = 0;
        s_count = 0;
        s_seq++;
        xSemaphoreGive(s_lock);
    }
}

uint32_t bt_evt_log_seq(void)
{
    return s_seq;
}

int bt_evt_log_snapshot(bt_evt_log_entry_t *out, int max_count)
{
    if (!out || max_count <= 0) {
        return 0;
    }
    int copied = 0;
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        int n = s_count < max_count ? s_count : max_count;
        for (int i = 0; i < n; i++) {
            int idx = (s_head - 1 - i + BT_EVT_LOG_MAX) % BT_EVT_LOG_MAX;
            out[i] = s_ring[idx];
        }
        copied = n;
        xSemaphoreGive(s_lock);
    }
    return copied;
}

const char *bt_evt_cat_str(bt_evt_cat_t cat)
{
    switch (cat) {
    case BT_EVT_CAT_GAP:
        return "GAP";
    case BT_EVT_CAT_A2DP:
        return "A2DP";
    case BT_EVT_CAT_AVRC:
        return "AVRC";
    case BT_EVT_CAT_ENC:
        return "ENC";
    case BT_EVT_CAT_SYS:
    default:
        return "SYS";
    }
}
