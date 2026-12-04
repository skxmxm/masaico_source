/*
 * SPDX-FileCopyrightText: 2021-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "bt_app_core.h"

static QueueHandle_t s_queue;
static TaskHandle_t s_task;

static bool bt_app_send_msg(bt_app_msg_t *msg)
{
    if (msg == NULL || s_queue == NULL) {
        return false;
    }
    if (xQueueSend(s_queue, msg, pdMS_TO_TICKS(10)) != pdTRUE) {
        ESP_LOGE(BT_APP_CORE_TAG, "work queue full");
        return false;
    }
    return true;
}

static void bt_app_task_handler(void *arg)
{
    bt_app_msg_t msg;

    (void)arg;
    for (;;) {
        if (xQueueReceive(s_queue, &msg, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (msg.sig == BT_APP_SIG_WORK_DISPATCH && msg.cb) {
            msg.cb(msg.event, msg.param);
        }
        if (msg.param) {
            if (msg.free_cb) {
                msg.free_cb(msg.param);
            }
            free(msg.param);
        }
    }
}

bool bt_app_work_dispatch(bt_app_cb_t p_cback, uint16_t event, void *p_params, int param_len,
                          bt_app_copy_cb_t p_copy_cback, bt_app_free_cb_t p_free_cback)
{
    bt_app_msg_t msg;

    memset(&msg, 0, sizeof(msg));
    msg.sig = BT_APP_SIG_WORK_DISPATCH;
    msg.event = event;
    msg.cb = p_cback;
    msg.free_cb = p_free_cback;

    if (param_len == 0) {
        return bt_app_send_msg(&msg);
    }
    if (p_params == NULL || param_len < 0) {
        return false;
    }
    msg.param = malloc(param_len);
    if (msg.param == NULL) {
        return false;
    }
    memcpy(msg.param, p_params, param_len);
    if (p_copy_cback) {
        p_copy_cback(msg.param, p_params, param_len);
    }
    if (!bt_app_send_msg(&msg)) {
        if (p_free_cback) {
            p_free_cback(msg.param);
        }
        free(msg.param);
        return false;
    }
    return true;
}

void bt_app_task_start_up(void)
{
    s_queue = xQueueCreate(24, sizeof(bt_app_msg_t));
    xTaskCreate(bt_app_task_handler, "BtAppTask", 10240, NULL, 10, &s_task);
}

void bt_app_task_shut_down(void)
{
    bt_app_msg_t msg;

    if (s_task) {
        vTaskDelete(s_task);
        s_task = NULL;
    }
    if (s_queue) {
        while (xQueueReceive(s_queue, &msg, 0) == pdTRUE) {
            if (msg.param) {
                if (msg.free_cb) {
                    msg.free_cb(msg.param);
                }
                free(msg.param);
            }
        }
        vQueueDelete(s_queue);
        s_queue = NULL;
    }
}
