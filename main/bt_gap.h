/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_bt_defs.h"

#define BT_GAP_MAX_DEVICES 16
#define BT_GAP_NAME_LEN    48

typedef struct {
    esp_bd_addr_t bda;
    char name[BT_GAP_NAME_LEN];
    uint32_t cod;
    int8_t rssi;
    bool audio;
} bt_gap_device_t;

void bt_gap_init(void);
void bt_gap_on_stack_up(void);
void bt_gap_set_inquiry_stopped_cb(void (*cb)(void));
void bt_gap_set_ssp_confirm_cb(void (*cb)(const esp_bd_addr_t bda, uint32_t num_val));
void bt_gap_ssp_reply(const esp_bd_addr_t bda, bool accept);

bool bt_gap_is_discovering(void);
bool bt_gap_scan_start(void);
void bt_gap_scan_cancel(void);
void bt_gap_print_devices(void);
int bt_gap_device_count(void);
bool bt_gap_get_device(int index, bt_gap_device_t *out);
bool bt_gap_lookup_name(const esp_bd_addr_t bda, char *name, size_t name_len);
void bt_gap_save_name(const esp_bd_addr_t bda, const char *name);

void bt_gap_print_bonds(void);
int bt_gap_bond_count(void);
bool bt_gap_get_bond(int index, esp_bd_addr_t out);
bool bt_gap_unbond(const esp_bd_addr_t bda);

bool bt_gap_parse_addr(const char *text, esp_bd_addr_t out);
void bt_gap_addr_to_str(const esp_bd_addr_t bda, char *str, size_t size);
bool bt_gap_resolve(const char *text, bool bond_list, esp_bd_addr_t out);
