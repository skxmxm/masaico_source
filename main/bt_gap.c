/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

#include "bt_evt_log.h"
#include "bt_gap.h"

#define BT_GAP_TAG      "BT_GAP"
#define BT_NVS_NS_NAMES "bt_names"

static bt_gap_device_t s_devices[BT_GAP_MAX_DEVICES];
static int s_device_count;
static bool s_discovering;
static void (*s_inquiry_stopped_cb)(void);
static void (*s_ssp_confirm_cb)(const esp_bd_addr_t bda, uint32_t num_val);
static SemaphoreHandle_t s_lock;

static void nvs_key_from_bda(const esp_bd_addr_t bda, char key[13])
{
    snprintf(key, 13, "%02x%02x%02x%02x%02x%02x",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

void bt_gap_save_name(const esp_bd_addr_t bda, const char *name)
{
    if (!bda || !name || name[0] == '\0') {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(BT_NVS_NS_NAMES, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    char key[13];
    nvs_key_from_bda(bda, key);
    char existing[BT_GAP_NAME_LEN] = {0};
    size_t len = sizeof(existing);
    if (nvs_get_str(h, key, existing, &len) != ESP_OK || strcmp(existing, name) != 0) {
        if (nvs_set_str(h, key, name) == ESP_OK) {
            nvs_commit(h);
        }
    }
    nvs_close(h);
}

static bool nvs_load_name(const esp_bd_addr_t bda, char *name, size_t name_len)
{
    if (!bda || !name || name_len == 0) {
        return false;
    }
    nvs_handle_t h;
    if (nvs_open(BT_NVS_NS_NAMES, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    char key[13];
    nvs_key_from_bda(bda, key);
    size_t len = name_len;
    bool ok = (nvs_get_str(h, key, name, &len) == ESP_OK && name[0] != '\0');
    nvs_close(h);
    return ok;
}

static void nvs_erase_name(const esp_bd_addr_t bda)
{
    if (!bda) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(BT_NVS_NS_NAMES, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    char key[13];
    nvs_key_from_bda(bda, key);
    if (nvs_erase_key(h, key) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void lock_take(void)
{
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void lock_give(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

void bt_gap_addr_to_str(const esp_bd_addr_t bda, char *str, size_t size)
{
    if (bda == NULL || str == NULL || size < 18) {
        if (str && size > 0) {
            str[0] = '\0';
        }
        return;
    }
    snprintf(str, size, "%02x:%02x:%02x:%02x:%02x:%02x",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

bool bt_gap_parse_addr(const char *text, esp_bd_addr_t out)
{
    unsigned int b[6];

    if (text == NULL || out == NULL) {
        return false;
    }
    if (sscanf(text, "%2x:%2x:%2x:%2x:%2x:%2x",
               &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        out[i] = (uint8_t)b[i];
    }
    return true;
}

static bool extract_name_from_eir(uint8_t *eir, char *name, size_t name_len)
{
    uint8_t *rmt_bdname = NULL;
    uint8_t rmt_bdname_len = 0;

    if (!eir || !name || name_len == 0) {
        return false;
    }
    rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &rmt_bdname_len);
    if (!rmt_bdname) {
        rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &rmt_bdname_len);
    }
    if (!rmt_bdname || rmt_bdname_len == 0) {
        return false;
    }
    size_t copy_len = rmt_bdname_len;
    if (copy_len >= name_len) {
        copy_len = name_len - 1;
    }
    memcpy(name, rmt_bdname, copy_len);
    name[copy_len] = '\0';
    return true;
}

static void handle_disc_res(esp_bt_gap_cb_param_t *param)
{
    char bda_str[18];
    uint32_t cod = 0;
    int8_t rssi = -127;
    char name[BT_GAP_NAME_LEN] = {0};
    bool has_cod = false;
    bool has_rssi = false;
    bool has_name = false;

    for (int i = 0; i < param->disc_res.num_prop; i++) {
        esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
        switch (p->type) {
        case ESP_BT_GAP_DEV_PROP_COD:
            cod = *(uint32_t *)p->val;
            has_cod = true;
            break;
        case ESP_BT_GAP_DEV_PROP_RSSI:
            rssi = *(int8_t *)p->val;
            has_rssi = true;
            break;
        case ESP_BT_GAP_DEV_PROP_BDNAME: {
            size_t copy_len = p->len < (int)sizeof(name) ? (size_t)p->len : sizeof(name) - 1;
            memcpy(name, p->val, copy_len);
            name[copy_len] = '\0';
            if (copy_len > 0) {
                has_name = true;
            }
            break;
        }
        case ESP_BT_GAP_DEV_PROP_EIR:
            if (!has_name && p->val) {
                has_name = extract_name_from_eir((uint8_t *)p->val, name, sizeof(name));
            }
            break;
        default:
            break;
        }
    }

    bool is_audio = has_cod && esp_bt_gap_is_valid_cod(cod) &&
                    ((esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING) != 0);

    lock_take();
    int idx = -1;
    for (int i = 0; i < s_device_count; i++) {
        if (memcmp(s_devices[i].bda, param->disc_res.bda, sizeof(esp_bd_addr_t)) == 0) {
            idx = i;
            break;
        }
    }
    bool is_new = false;
    if (idx < 0 && s_device_count < BT_GAP_MAX_DEVICES) {
        idx = s_device_count++;
        memset(&s_devices[idx], 0, sizeof(s_devices[idx]));
        memcpy(s_devices[idx].bda, param->disc_res.bda, sizeof(esp_bd_addr_t));
        s_devices[idx].rssi = -127;
        is_new = true;
    }
    if (idx >= 0) {
        if (has_cod) {
            s_devices[idx].cod = cod;
            s_devices[idx].audio = is_audio;
        }
        if (has_rssi) {
            s_devices[idx].rssi = rssi;
        }
        if (has_name) {
            strlcpy(s_devices[idx].name, name, sizeof(s_devices[idx].name));
        }
    }
    lock_give();

    bt_gap_addr_to_str(param->disc_res.bda, bda_str, sizeof(bda_str));
    if (is_new || has_name) {
        ESP_LOGI(BT_GAP_TAG, "DISC_RES [%s] addr=%s rssi=%d cod=0x%06" PRIx32 " rendering=%d name=%s",
                 is_new ? "NEW" : "UPD", bda_str, rssi, cod, is_audio ? 1 : 0,
                 has_name ? name : "<unknown>");
    }
}

static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    char bda_str[18];

    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        handle_disc_res(param);
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            s_discovering = false;
            ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_DISC_STATE_CHANGED_EVT: STOPPED (found %d devices)", s_device_count);
            bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_INFO, "DISC_STOP found=%d", s_device_count);
            if (s_inquiry_stopped_cb) {
                s_inquiry_stopped_cb();
            }
        } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            s_discovering = true;
            ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_DISC_STATE_CHANGED_EVT: STARTED");
            bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_INFO, "DISC_START");
        }
        break;
    case ESP_BT_GAP_RMT_SRVCS_EVT:
        bt_gap_addr_to_str(param->rmt_srvcs.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_RMT_SRVCS_EVT: bda=%s stat=%d num_uuids=%d",
                 bda_str, param->rmt_srvcs.stat, param->rmt_srvcs.num_uuids);
        break;
    case ESP_BT_GAP_RMT_SRVC_REC_EVT:
        bt_gap_addr_to_str(param->rmt_srvc_rec.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_RMT_SRVC_REC_EVT: bda=%s stat=%d",
                 bda_str, param->rmt_srvc_rec.stat);
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        bt_gap_addr_to_str(param->auth_cmpl.bda, bda_str, sizeof(bda_str));
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_AUTH_CMPL_EVT: success bda=%s name=%s",
                     bda_str, param->auth_cmpl.device_name);
            bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_INFO, "AUTH_CMPL OK %s",
                           param->auth_cmpl.device_name[0] ? (const char *)param->auth_cmpl.device_name : bda_str);
            if (param->auth_cmpl.device_name[0] != '\0') {
                bt_gap_save_name(param->auth_cmpl.bda, (const char *)param->auth_cmpl.device_name);
            } else {
                char cached[BT_GAP_NAME_LEN];
                if (bt_gap_lookup_name(param->auth_cmpl.bda, cached, sizeof(cached))) {
                    bt_gap_save_name(param->auth_cmpl.bda, cached);
                }
            }
        } else {
            ESP_LOGW(BT_GAP_TAG, "ESP_BT_GAP_AUTH_CMPL_EVT: failed bda=%s stat=%d",
                     bda_str, param->auth_cmpl.stat);
            bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_ERR, "AUTH_CMPL FAIL stat=%d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT:
        bt_gap_addr_to_str(param->pin_req.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_PIN_REQ_EVT: bda=%s min_16_digit=%d",
                 bda_str, param->pin_req.min_16_digit);
        bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_INFO, "PIN_REQ 16d=%d", param->pin_req.min_16_digit);
        if (param->pin_req.min_16_digit) {
            esp_bt_pin_code_t pin_code = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
        } else {
            esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        bt_gap_addr_to_str(param->cfm_req.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_CFM_REQ_EVT: bda=%s compare numeric value: %06" PRIu32,
                 bda_str, param->cfm_req.num_val);
        bt_evt_log_add(BT_EVT_CAT_GAP, BT_EVT_LVL_INFO, "CFM_REQ pin=%06" PRIu32, param->cfm_req.num_val);
        if (s_ssp_confirm_cb) {
            s_ssp_confirm_cb(param->cfm_req.bda, param->cfm_req.num_val);
        } else {
#if CONFIG_MASAICO_SSP_ENABLED
            esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
#else
            esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, false);
#endif
        }
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        bt_gap_addr_to_str(param->key_notif.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_KEY_NOTIF_EVT: bda=%s passkey=%06" PRIu32,
                 bda_str, param->key_notif.passkey);
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        bt_gap_addr_to_str(param->key_req.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_KEY_REQ_EVT: bda=%s", bda_str);
        break;
    case ESP_BT_GAP_MODE_CHG_EVT:
        bt_gap_addr_to_str(param->mode_chg.bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_MODE_CHG_EVT: bda=%s mode=%d",
                 bda_str, param->mode_chg.mode);
        break;
    case ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT:
        if (param->get_dev_name_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(BT_GAP_TAG, "ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT: local name=%s",
                     param->get_dev_name_cmpl.name);
        } else {
            ESP_LOGW(BT_GAP_TAG, "ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT: failed stat=%d",
                     param->get_dev_name_cmpl.status);
        }
        break;
    default:
        ESP_LOGI(BT_GAP_TAG, "GAP event: %d", event);
        break;
    }
}

void bt_gap_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    s_device_count = 0;
    s_discovering = false;
}

void bt_gap_on_stack_up(void)
{
    esp_bt_gap_set_device_name(CONFIG_MASAICO_DEVICE_NAME);
    esp_bt_gap_register_callback(bt_gap_cb);
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    esp_bt_gap_get_device_name();
}

void bt_gap_set_inquiry_stopped_cb(void (*cb)(void))
{
    s_inquiry_stopped_cb = cb;
}

void bt_gap_set_ssp_confirm_cb(void (*cb)(const esp_bd_addr_t bda, uint32_t num_val))
{
    s_ssp_confirm_cb = cb;
}

void bt_gap_ssp_reply(const esp_bd_addr_t bda, bool accept)
{
    if (bda) {
        esp_bt_gap_ssp_confirm_reply((uint8_t *)bda, accept);
    }
}

bool bt_gap_is_discovering(void)
{
    return s_discovering;
}

bool bt_gap_scan_start(void)
{
    lock_take();
    s_device_count = 0;
    lock_give();

    esp_err_t err = esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
    if (err != ESP_OK) {
        ESP_LOGE(BT_GAP_TAG, "start_discovery failed: %s", esp_err_to_name(err));
        return false;
    }
    s_discovering = true;
    return true;
}

void bt_gap_scan_cancel(void)
{
    if (s_discovering) {
        esp_bt_gap_cancel_discovery();
    }
}

int bt_gap_device_count(void)
{
    lock_take();
    int count = s_device_count;
    lock_give();
    return count;
}

bool bt_gap_get_device(int index, bt_gap_device_t *out)
{
    if (out == NULL) {
        return false;
    }
    lock_take();
    bool ok = (index >= 0 && index < s_device_count);
    if (ok) {
        *out = s_devices[index];
    }
    lock_give();
    return ok;
}

bool bt_gap_lookup_name(const esp_bd_addr_t bda, char *name, size_t name_len)
{
    if (!bda || !name || name_len == 0) {
        return false;
    }
    lock_take();
    bool found = false;
    for (int i = 0; i < s_device_count; i++) {
        if (memcmp(s_devices[i].bda, bda, sizeof(esp_bd_addr_t)) == 0 && s_devices[i].name[0] != '\0') {
            strlcpy(name, s_devices[i].name, name_len);
            found = true;
            break;
        }
    }
    lock_give();
    if (!found) {
        found = nvs_load_name(bda, name, name_len);
    }
    return found;
}

void bt_gap_print_devices(void)
{
    char bda_str[18];

    lock_take();
    printf("Scanned devices (%d):\n", s_device_count);
    for (int i = 0; i < s_device_count; i++) {
        bt_gap_addr_to_str(s_devices[i].bda, bda_str, sizeof(bda_str));
        printf("  [%d] %s  RSSI=%4d  COD=0x%06" PRIx32 "  %-9s  %s\n",
               i, bda_str, s_devices[i].rssi, s_devices[i].cod,
               s_devices[i].audio ? "[RENDER]" : "[OTHER]",
               s_devices[i].name[0] ? s_devices[i].name : "<unknown>");
    }
    lock_give();
}

int bt_gap_bond_count(void)
{
    int count = esp_bt_gap_get_bond_device_num();
    return count > 0 ? count : 0;
}

bool bt_gap_get_bond(int index, esp_bd_addr_t out)
{
    if (index < 0 || out == NULL) {
        return false;
    }
    int count = esp_bt_gap_get_bond_device_num();
    if (count <= 0 || index >= count) {
        return false;
    }
    esp_bd_addr_t *list = calloc((size_t)count, sizeof(esp_bd_addr_t));
    if (!list) {
        return false;
    }
    bool ok = false;
    if (esp_bt_gap_get_bond_device_list(&count, list) == ESP_OK && index < count) {
        memcpy(out, list[index], sizeof(esp_bd_addr_t));
        ok = true;
    }
    free(list);
    return ok;
}

void bt_gap_print_bonds(void)
{
    int count = esp_bt_gap_get_bond_device_num();
    if (count <= 0) {
        printf("Bonded devices (0).\n");
        return;
    }
    esp_bd_addr_t *list = calloc((size_t)count, sizeof(esp_bd_addr_t));
    if (!list) {
        printf("Out of memory listing bonds.\n");
        return;
    }
    if (esp_bt_gap_get_bond_device_list(&count, list) != ESP_OK) {
        free(list);
        printf("Failed to get bond list.\n");
        return;
    }
    printf("Bonded devices (%d):\n", count);
    char bda_str[18];
    for (int i = 0; i < count; i++) {
        bt_gap_addr_to_str(list[i], bda_str, sizeof(bda_str));
        printf("  [%d] %s\n", i, bda_str);
    }
    free(list);
}

bool bt_gap_unbond(const esp_bd_addr_t bda)
{
    if (!bda) {
        return false;
    }
    nvs_erase_name(bda);
    return esp_bt_gap_remove_bond_device((uint8_t *)bda) == ESP_OK;
}

bool bt_gap_resolve(const char *text, bool bond_list, esp_bd_addr_t out)
{
    if (!text || !out) {
        return false;
    }
    if (bt_gap_parse_addr(text, out)) {
        return true;
    }
    char *end = NULL;
    long idx = strtol(text, &end, 10);
    if (end == text || *end != '\0' || idx < 0) {
        return false;
    }
    if (bond_list) {
        return bt_gap_get_bond((int)idx, out);
    }
    bt_gap_device_t dev;
    if (!bt_gap_get_device((int)idx, &dev)) {
        return false;
    }
    memcpy(out, dev.bda, sizeof(esp_bd_addr_t));
    return true;
}
