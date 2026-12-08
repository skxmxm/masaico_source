/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/battery.h"
#include "bsp/display.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lvgl.h"

#include "bt_evt_log.h"
#include "bt_gap.h"
#include "bt_player.h"
#include "encode_task.h"
#include "player.h"
#include "ui.h"

LV_FONT_DECLARE(lv_font_gb2312_16);

#define UI_TAG "MASAICO_UI"

#define COL_BG      lv_color_hex(0x101318)
#define COL_CARD    lv_color_hex(0x1B212B)
#define COL_ACCENT  lv_color_hex(0x2F81F7)
#define COL_GREEN   lv_color_hex(0x2EA043)
#define COL_WARN    lv_color_hex(0xD29922)
#define COL_RED     lv_color_hex(0xDA3633)
#define COL_MUTED   lv_color_hex(0x8B949E)
#define COL_TEXT    lv_color_hex(0xF0F6FC)

typedef struct {
    bool pending;
    esp_bd_addr_t bda;
    uint32_t num_val;
} ssp_pending_t;

static SemaphoreHandle_t s_ssp_lock;
static ssp_pending_t s_ssp_pending;
static esp_bd_addr_t s_active_ssp_bda;

/* Scan page */
static lv_obj_t *s_scan_btn_label;
static lv_obj_t *s_codec_btn;
static lv_obj_t *s_codec_btn_label;
static lv_obj_t *s_scan_status_label;
static lv_obj_t *s_scan_list;
static int s_last_scan_count = -1;
static bool s_last_discovering = false;

/* Bond page */
static lv_obj_t *s_bond_count_label;
static lv_obj_t *s_bond_list;
static int s_last_bond_count = -1;
static bt_player_conn_state_t s_last_bond_a2dp_state = BT_PLAYER_A2DP_DISCONNECTED;
static bool s_bond_dirty = true;

/* Player page */
static lv_obj_t *s_play_peer_label;
static lv_obj_t *s_play_track_label;
static lv_obj_t *s_play_state_label;
static lv_obj_t *s_play_pos_label;
static lv_obj_t *s_play_pos_bar;
static lv_obj_t *s_play_btn_label;
static lv_obj_t *s_rep_btn_label;
static lv_obj_t *s_vol_slider;
static lv_obj_t *s_vol_label;
static bool s_vol_dragging;

/* Status page */
static lv_obj_t *s_status_label;

/* Log page */
static lv_obj_t *s_log_count_label;
static lv_obj_t *s_log_list;
static uint32_t s_last_log_seq = UINT32_MAX;

/* Top bar */
static lv_obj_t *s_bat_label;
static bool s_bat_ok;
static uint8_t s_bat_tick;
static bsp_battery_status_t s_bat_status;

/* SSP modal */
static lv_obj_t *s_ssp_modal;
static lv_obj_t *s_ssp_msg_label;

/* Codec Config modal */
static lv_obj_t *s_codec_modal;
static bt_player_codec_cfg_t s_modal_cfg;
static lv_obj_t *s_cm_codec_btns[2];
static lv_obj_t *s_cm_sr_btns[3];
static lv_obj_t *s_cm_ch_btns[4];
static lv_obj_t *s_cm_bp_btns[3];

static lv_obj_t *make_btn(lv_obj_t *parent, const char *text, lv_color_t bg, int w, int h,
                          lv_event_cb_t cb, void *user_data, lv_obj_t **out_label)
{
    lv_obj_t *btn = lv_button_create(parent);
    if (w > 0) {
        lv_obj_set_width(btn, w);
    }
    if (h > 0) {
        lv_obj_set_height(btn, h);
    }
    lv_obj_set_style_bg_color(btn, bg, 0);
    lv_obj_set_style_radius(btn, 10, 0);
    lv_obj_set_style_pad_hor(btn, 6, 0);
    lv_obj_set_style_pad_ver(btn, 4, 0);
    if (cb) {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    }
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, COL_TEXT, 0);
    lv_obj_center(lbl);
    if (out_label) {
        *out_label = lbl;
    }
    return btn;
}

static void refresh_codec_modal_buttons(void)
{
    for (int i = 0; i < 2; i++) {
        lv_obj_set_style_bg_color(s_cm_codec_btns[i],
                                  (int)s_modal_cfg.codec_pref == i ? COL_ACCENT : COL_BG, 0);
    }
    for (int i = 0; i < 3; i++) {
        lv_obj_set_style_bg_color(s_cm_sr_btns[i],
                                  (int)s_modal_cfg.sample_rate == i ? COL_ACCENT : COL_BG, 0);
    }
    for (int i = 0; i < 4; i++) {
        lv_obj_set_style_bg_color(s_cm_ch_btns[i],
                                  (int)s_modal_cfg.ch_mode == i ? COL_ACCENT : COL_BG, 0);
    }
    bool is_sbc = (s_modal_cfg.codec_pref == BT_PLAYER_CODEC_PREF_SBC);
    for (int i = 0; i < 3; i++) {
        lv_color_t bg = (is_sbc && (int)s_modal_cfg.sbc_bp == i) ? COL_ACCENT : COL_BG;
        lv_obj_set_style_bg_color(s_cm_bp_btns[i], bg, 0);
        lv_obj_set_style_opa(s_cm_bp_btns[i], is_sbc ? LV_OPA_COVER : LV_OPA_40, 0);
    }
}

static void on_open_codec_modal(lv_event_t *e)
{
    (void)e;
    bt_player_get_codec_cfg(&s_modal_cfg);
    refresh_codec_modal_buttons();
    lv_obj_remove_flag(s_codec_modal, LV_OBJ_FLAG_HIDDEN);
}

static void on_cm_codec_sel(lv_event_t *e)
{
    s_modal_cfg.codec_pref = (bt_player_codec_pref_t)(intptr_t)lv_event_get_user_data(e);
    refresh_codec_modal_buttons();
}

static void on_cm_sr_sel(lv_event_t *e)
{
    s_modal_cfg.sample_rate = (bt_player_sr_pref_t)(intptr_t)lv_event_get_user_data(e);
    refresh_codec_modal_buttons();
}

static void on_cm_ch_sel(lv_event_t *e)
{
    s_modal_cfg.ch_mode = (bt_player_ch_pref_t)(intptr_t)lv_event_get_user_data(e);
    refresh_codec_modal_buttons();
}

static void on_cm_bp_sel(lv_event_t *e)
{
    if (s_modal_cfg.codec_pref != BT_PLAYER_CODEC_PREF_SBC) {
        return;
    }
    s_modal_cfg.sbc_bp = (bt_player_bp_pref_t)(intptr_t)lv_event_get_user_data(e);
    refresh_codec_modal_buttons();
}

static void on_cm_apply(lv_event_t *e)
{
    (void)e;
    bt_player_apply_codec_cfg(&s_modal_cfg, true);
    lv_obj_add_flag(s_codec_modal, LV_OBJ_FLAG_HIDDEN);
}

static void on_cm_close(lv_event_t *e)
{
    (void)e;
    lv_obj_add_flag(s_codec_modal, LV_OBJ_FLAG_HIDDEN);
}

static void on_scan_toggle(lv_event_t *e)
{
    (void)e;
    if (bt_gap_is_discovering()) {
        bt_gap_scan_cancel();
    } else {
        s_last_scan_count = -1;
        bt_gap_scan_start();
    }
}

static void on_scan_item_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    bt_gap_device_t dev;
    if (bt_gap_get_device(idx, &dev)) {
        bt_player_connect(dev.bda);
    }
}

static void on_bond_refresh(lv_event_t *e)
{
    (void)e;
    s_bond_dirty = true;
}

static void on_bond_connect(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    esp_bd_addr_t bda;
    if (bt_gap_get_bond(idx, bda)) {
        bt_player_connect(bda);
    }
}

static void on_bond_remove(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    esp_bd_addr_t bda;
    if (bt_gap_get_bond(idx, bda)) {
        bt_gap_unbond(bda);
        s_bond_dirty = true;
    }
}

static void on_bond_disconnect(lv_event_t *e)
{
    (void)e;
    bt_player_disconnect();
}

static void on_play_pause(lv_event_t *e)
{
    (void)e;
    bt_player_status_t st;
    bt_player_get_status(&st);
    if (st.media_started) {
        bt_player_media_suspend();
    } else {
        bt_player_media_start();
    }
}

static void on_prev_track(lv_event_t *e)
{
    (void)e;
    player_prev();
}

static void on_next_track(lv_event_t *e)
{
    (void)e;
    player_next();
}

static void on_repeat_toggle(lv_event_t *e)
{
    (void)e;
    player_info_t pinfo;
    player_get_info(&pinfo);
    player_repeat_t next = (player_repeat_t)((pinfo.repeat + 1) % 3);
    player_set_repeat(next);
}

static void on_vol_event(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSING) {
        s_vol_dragging = true;
        int32_t v = lv_slider_get_value(s_vol_slider);
        lv_label_set_text_fmt(s_vol_label, "Volume: %d / 127", (int)v);
    } else if (code == LV_EVENT_RELEASED) {
        s_vol_dragging = false;
        int32_t v = lv_slider_get_value(s_vol_slider);
        lv_label_set_text_fmt(s_vol_label, "Volume: %d / 127", (int)v);
        bt_player_set_abs_volume((uint8_t)v);
    }
}

static void on_log_clear(lv_event_t *e)
{
    (void)e;
    bt_evt_log_clear();
}

static void on_ssp_accept(lv_event_t *e)
{
    (void)e;
    bt_gap_ssp_reply(s_active_ssp_bda, true);
    lv_obj_add_flag(s_ssp_modal, LV_OBJ_FLAG_HIDDEN);
}

static void on_ssp_reject(lv_event_t *e)
{
    (void)e;
    bt_gap_ssp_reply(s_active_ssp_bda, false);
    lv_obj_add_flag(s_ssp_modal, LV_OBJ_FLAG_HIDDEN);
}

static void rebuild_scan_list(void)
{
    lv_obj_clean(s_scan_list);
    int count = bt_gap_device_count();
    char bda_str[18];

    for (int i = 0; i < count; i++) {
        bt_gap_device_t dev;
        if (!bt_gap_get_device(i, &dev)) {
            continue;
        }
        bt_gap_addr_to_str(dev.bda, bda_str, sizeof(bda_str));

        lv_obj_t *row = lv_button_create(s_scan_list);
        lv_obj_set_size(row, LV_PCT(100), 62);
        lv_obj_set_style_bg_color(row, COL_CARD, 0);
        lv_obj_set_style_radius(row, 10, 0);
        lv_obj_set_style_pad_all(row, 10, 0);
        lv_obj_add_event_cb(row, on_scan_item_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);

        lv_obj_t *lbl = lv_label_create(row);
        lv_label_set_text_fmt(lbl, "%s %s\n%s  RSSI:%d",
                              dev.audio ? "[AUDIO]" : "[DEV]",
                              dev.name[0] ? dev.name : "<unknown>",
                              bda_str, dev.rssi);
        lv_obj_set_style_text_font(lbl, &lv_font_gb2312_16, 0);
        lv_obj_set_style_text_color(lbl, dev.audio ? COL_TEXT : COL_MUTED, 0);
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 0, 0);
    }
}

static void rebuild_bond_list(void)
{
    lv_obj_clean(s_bond_list);
    int count = bt_gap_bond_count();
    lv_label_set_text_fmt(s_bond_count_label, "Bonded: %d", count);

    bt_player_status_t st;
    bt_player_get_status(&st);

    char bda_str[18];
    char name[BT_GAP_NAME_LEN];
    for (int i = 0; i < count; i++) {
        esp_bd_addr_t bda;
        if (!bt_gap_get_bond(i, bda)) {
            continue;
        }
        bt_gap_addr_to_str(bda, bda_str, sizeof(bda_str));
        bool is_peer = (memcmp(bda, st.peer_bda, sizeof(esp_bd_addr_t)) == 0);
        bool is_connected = is_peer && (st.a2dp_state == BT_PLAYER_A2DP_CONNECTED);
        bool has_name = bt_gap_lookup_name(bda, name, sizeof(name));

        lv_obj_t *card = lv_obj_create(s_bond_list);
        lv_obj_set_size(card, LV_PCT(100), 68);
        lv_obj_set_style_bg_color(card, COL_CARD, 0);
        lv_obj_set_style_border_color(card, is_connected ? COL_GREEN : COL_CARD, 0);
        lv_obj_set_style_border_width(card, is_connected ? 2 : 0, 0);
        lv_obj_set_style_radius(card, 10, 0);
        lv_obj_set_style_pad_hor(card, 10, 0);
        lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *lbl = lv_label_create(card);
        lv_obj_set_style_text_font(lbl, &lv_font_gb2312_16, 0);
        if (is_connected) {
            lv_label_set_text_fmt(lbl, "%s\n[CONNECTED] %s", has_name ? name : bda_str, has_name ? bda_str : "");
            lv_obj_set_style_text_color(lbl, COL_GREEN, 0);
        } else {
            lv_label_set_text_fmt(lbl, "%s%s%s", has_name ? name : bda_str,
                                  has_name ? "\n" : "", has_name ? bda_str : "");
            lv_obj_set_style_text_color(lbl, COL_TEXT, 0);
        }
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 0, 0);

        lv_obj_t *btn_del = make_btn(card, "Del", COL_RED, 60, 40, on_bond_remove, (void *)(intptr_t)i, NULL);
        lv_obj_align(btn_del, LV_ALIGN_RIGHT_MID, 0, 0);

        if (is_connected) {
            lv_obj_t *btn_disc = make_btn(card, "Disc", COL_RED, 74, 40, on_bond_disconnect, NULL, NULL);
            lv_obj_align(btn_disc, LV_ALIGN_RIGHT_MID, -68, 0);
        } else {
            lv_obj_t *btn_conn = make_btn(card, "Conn", COL_ACCENT, 74, 40, on_bond_connect, (void *)(intptr_t)i, NULL);
            lv_obj_align(btn_conn, LV_ALIGN_RIGHT_MID, -68, 0);
        }
    }
}

static void rebuild_log_list(void)
{
    static bt_evt_log_entry_t entries[BT_EVT_LOG_MAX];
    int n = bt_evt_log_snapshot(entries, BT_EVT_LOG_MAX);

    lv_label_set_text_fmt(s_log_count_label, "Events: %d/%d", n, BT_EVT_LOG_MAX);
    lv_obj_clean(s_log_list);

    if (n == 0) {
        lv_obj_t *empty = lv_label_create(s_log_list);
        lv_label_set_text(empty, "No events recorded yet.");
        lv_obj_set_style_text_color(empty, COL_MUTED, 0);
        return;
    }

    for (int i = 0; i < n; i++) {
        const bt_evt_log_entry_t *e = &entries[i];
        lv_obj_t *row = lv_obj_create(s_log_list);
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_bg_color(row, COL_CARD, 0);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_radius(row, 8, 0);
        lv_obj_set_style_pad_hor(row, 10, 0);
        lv_obj_set_style_pad_ver(row, 6, 0);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *lbl = lv_label_create(row);
        lv_obj_set_width(lbl, LV_PCT(100));
        lv_obj_set_style_text_font(lbl, &lv_font_gb2312_16, 0);
        lv_label_set_text_fmt(lbl, "%4" PRIu32 ".%" PRIu32 "s [%s] %s",
                              e->ts_ms / 1000U, (e->ts_ms % 1000U) / 100U,
                              bt_evt_cat_str(e->cat), e->msg);
        lv_color_t col = COL_TEXT;
        if (e->lvl == BT_EVT_LVL_ERR) {
            col = COL_RED;
        } else if (e->lvl == BT_EVT_LVL_WARN) {
            col = COL_WARN;
        }
        lv_obj_set_style_text_color(lbl, col, 0);
    }
}

static const char *a2dp_state_str(bt_player_conn_state_t s)
{
    switch (s) {
    case BT_PLAYER_A2DP_DISCONNECTED:
        return "DISCONNECTED";
    case BT_PLAYER_A2DP_CONNECTING:
        return "CONNECTING";
    case BT_PLAYER_A2DP_CONNECTED:
        return "CONNECTED";
    case BT_PLAYER_A2DP_DISCONNECTING:
        return "DISCONNECTING";
    default:
        return "UNKNOWN";
    }
}

static const char *tg_play_str(uint8_t s)
{
    switch (s) {
    case 0:
        return "STOPPED";
    case 1:
        return "PLAYING";
    case 2:
        return "PAUSED";
    default:
        return "OTHER";
    }
}

static const char *repeat_short_str(player_repeat_t rep)
{
    switch (rep) {
    case PLAYER_REPEAT_OFF:
        return "Off";
    case PLAYER_REPEAT_SINGLE:
        return "Single";
    case PLAYER_REPEAT_ALL:
    default:
        return "All";
    }
}

static void ui_refresh_cb(lv_timer_t *t)
{
    (void)t;

    /* Check pending SSP confirmation */
    ssp_pending_t ssp = {0};
    if (s_ssp_lock && xSemaphoreTake(s_ssp_lock, 0) == pdTRUE) {
        if (s_ssp_pending.pending) {
            ssp = s_ssp_pending;
            s_ssp_pending.pending = false;
        }
        xSemaphoreGive(s_ssp_lock);
    }
    if (ssp.pending) {
        char bda_str[18];
        memcpy(s_active_ssp_bda, ssp.bda, sizeof(esp_bd_addr_t));
        bt_gap_addr_to_str(ssp.bda, bda_str, sizeof(bda_str));
        lv_label_set_text_fmt(s_ssp_msg_label, "Confirm Pairing?\n\n%s\n\nPasskey: %06" PRIu32,
                              bda_str, ssp.num_val);
        lv_obj_remove_flag(s_ssp_modal, LV_OBJ_FLAG_HIDDEN);
    }

    /* Refresh Battery every ~2s (8 ticks * 250ms) */
    if (s_bat_ok && (s_bat_tick++ % 8 == 0)) {
        if (bsp_battery_read(&s_bat_status) == ESP_OK) {
            bool chg = s_bat_status.current_ma > 10;
            lv_label_set_text_fmt(s_bat_label, "%s%u%% %.2fV",
                                  chg ? "CHG " : "",
                                  s_bat_status.state_of_charge,
                                  s_bat_status.voltage_mv / 1000.0);
            lv_color_t col = COL_GREEN;
            if (!chg && s_bat_status.state_of_charge < 20) {
                col = COL_RED;
            } else if (!chg && s_bat_status.state_of_charge < 50) {
                col = COL_WARN;
            }
            lv_obj_set_style_text_color(s_bat_label, col, 0);
        }
    }

    /* Refresh Scan page */
    bool discovering = bt_gap_is_discovering();
    int scan_count = bt_gap_device_count();
    if (discovering != s_last_discovering) {
        s_last_discovering = discovering;
        lv_label_set_text(s_scan_btn_label, discovering ? "Stop" : "Scan");
    }

    bt_player_status_t st;
    bt_player_get_status(&st);

    if (s_codec_btn_label) {
        bool is_aac = (st.codec_cfg.codec_pref == BT_PLAYER_CODEC_PREF_AAC);
        const char *sr_s = st.codec_cfg.sample_rate == BT_PLAYER_SR_44K ? " 44k"
                           : (st.codec_cfg.sample_rate == BT_PLAYER_SR_48K ? " 48k" : "");
        lv_label_set_text_fmt(s_codec_btn_label, "Cfg: %s%s", is_aac ? "AAC" : "SBC", sr_s);
        lv_obj_set_style_bg_color(s_codec_btn, is_aac ? COL_GREEN : COL_CARD, 0);
    }
    if (scan_count != s_last_scan_count || discovering) {
        lv_label_set_text_fmt(s_scan_status_label, "%s (%d)",
                              discovering ? "Scanning..." : "Idle", scan_count);
    }
    if (scan_count != s_last_scan_count) {
        s_last_scan_count = scan_count;
        rebuild_scan_list();
    }

    /* Refresh Bond page */
    int bond_count = bt_gap_bond_count();
    if (s_bond_dirty || bond_count != s_last_bond_count || st.a2dp_state != s_last_bond_a2dp_state) {
        s_last_bond_count = bond_count;
        s_last_bond_a2dp_state = st.a2dp_state;
        s_bond_dirty = false;
        rebuild_bond_list();
    }

    /* Refresh Player page */
    player_info_t pinfo;
    player_get_info(&pinfo);

    char bda_str[18];
    char peer_name[BT_GAP_NAME_LEN] = {0};
    bt_gap_addr_to_str(st.peer_bda, bda_str, sizeof(bda_str));
    if (st.a2dp_state == BT_PLAYER_A2DP_CONNECTED) {
        if (bt_gap_lookup_name(st.peer_bda, peer_name, sizeof(peer_name))) {
            lv_label_set_text_fmt(s_play_peer_label, "%s (%s)", peer_name, bda_str);
        } else {
            lv_label_set_text(s_play_peer_label, bda_str);
        }
    } else {
        lv_label_set_text(s_play_peer_label, a2dp_state_str(st.a2dp_state));
    }

    lv_label_set_text_fmt(s_play_track_label, "[%d/%d] %s",
                          pinfo.index + 1, pinfo.count,
                          pinfo.track ? pinfo.track->title : "<none>");
    const char *active_codec = st.has_codec_caps
                                   ? (st.codec_type == ESP_A2D_MCT_M24 ? "AAC" : (st.codec_type == ESP_A2D_MCT_SBC ? "SBC" : "OTHER"))
                                   : "N/A";
    lv_label_set_text_fmt(s_play_state_label, "%s  |  %s  %dHz",
                          st.media_started ? "PLAYING" : "PAUSED / IDLE",
                          active_codec, pinfo.sample_rate);

    uint32_t pos_s = pinfo.position_ms / 1000U;
    uint32_t dur_s = pinfo.duration_ms / 1000U;
    lv_label_set_text_fmt(s_play_pos_label, "%02" PRIu32 ":%02" PRIu32 " / %02" PRIu32 ":%02" PRIu32,
                          pos_s / 60U, pos_s % 60U, dur_s / 60U, dur_s % 60U);
    int32_t pct = (pinfo.duration_ms > 0) ? (int32_t)((pinfo.position_ms * 100ULL) / pinfo.duration_ms) : 0;
    if (pct > 100) {
        pct = 100;
    }
    lv_bar_set_value(s_play_pos_bar, pct, LV_ANIM_OFF);

    lv_label_set_text(s_play_btn_label, st.media_started ? "Pause" : "Play");
    lv_label_set_text_fmt(s_rep_btn_label, "Rep: %s", repeat_short_str(pinfo.repeat));

    if (!s_vol_dragging) {
        lv_slider_set_value(s_vol_slider, st.volume, LV_ANIM_OFF);
        lv_label_set_text_fmt(s_vol_label, "Volume: %u / 127", st.volume);
    }

    /* Refresh Status page */
    encode_stats_t est;
    encode_task_get_stats(&est);

    lv_label_set_text_fmt(
        s_status_label,
        "Peer:        %s (%s)\n"
        "A2DP:        %s  hdl=%u  MTU=%u\n"
        "Media:       %s  Delay=%.1f ms\n"
        "Codec:       Pref=%s  Active=%s\n"
        "Sink Caps:   AAC=%s  SBC=%s\n"
        "SBC Caps:    freq=0x%02x ch=0x%02x blk=0x%02x\n"
        "SBC Detail:  sub=0x%02x alloc=0x%02x bp=%u..%u\n"
        "--- Link Quality ---\n"
        "Bitrate:     Neg=%" PRIu32 "k  Act=%" PRIu32 "k  FPP=%u\n"
        "Pkt Intv:    Avg=%.1f  Max=%.1f  Tgt=%.1f ms\n"
        "TX Queue:    Sent=%" PRIu32 "  Retry=%" PRIu32 "  Ovf=%" PRIu32 "\n"
        "--- AVRCP ---\n"
        "AVRCP CT:    %s  hdl=%u\n"
        "CT Feat:     0x%" PRIx32 "  TG Flag: 0x%x\n"
        "Peer RN Cap: 0x%" PRIx32 "  AbsVol: %s (%u/127)\n"
        "AVRCP TG:    %s  PlaySt: %s  Rep: %s\n"
        "TG Reg RN:   0x%" PRIx32 "  Track: %d/%d",
        peer_name[0] ? peer_name : "-",
        st.a2dp_state == BT_PLAYER_A2DP_CONNECTED ? bda_str : "-",
        a2dp_state_str(st.a2dp_state),
        st.a2dp_hdl,
        st.a2dp_audio_mtu,
        st.media_started ? "STARTED" : "IDLE",
        st.sink_delay_100us / 10.0,
        st.codec_pref == BT_PLAYER_CODEC_PREF_AAC ? "AAC" : "SBC",
        active_codec,
        st.sink_supports_aac ? "Y" : "N",
        st.sink_supports_sbc ? "Y" : "N",
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_samp_freq : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_ch_mode : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_block_len : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_num_subbands : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_alloc_mthd : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_min_bitpool : 0,
        (st.has_codec_caps && st.codec_type == ESP_A2D_MCT_SBC) ? st.sbc_max_bitpool : 0,
        est.negotiated_bitrate_kbps,
        est.actual_bitrate_kbps,
        est.frames_per_pkt,
        est.avg_interval_us / 1000.0,
        est.max_interval_us / 1000.0,
        est.target_interval_us / 1000.0,
        est.tx_pkts_sent,
        est.tx_queue_retries,
        est.tx_queue_overflows,
        st.avrc_connected ? "CONN" : "DISC",
        st.avrc_hdl,
        st.avrc_ct_feat_mask,
        st.avrc_tg_feat_flag,
        st.avrc_peer_rn_cap,
        (st.avrc_peer_rn_cap & (1U << 13)) ? "OK" : "NO",
        st.volume,
        st.avrc_tg_connected ? "CONN" : "DISC",
        tg_play_str(st.tg_play_status),
        repeat_short_str(pinfo.repeat),
        st.tg_rn_registered,
        pinfo.index + 1, pinfo.count);

    /* Refresh Event Log page */
    uint32_t seq = bt_evt_log_seq();
    if (seq != s_last_log_seq) {
        s_last_log_seq = seq;
        rebuild_log_list();
    }
}

static void build_scan_tab(lv_obj_t *tab)
{
    lv_obj_set_flex_flow(tab, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(tab, 12, 0);
    lv_obj_set_style_pad_row(tab, 10, 0);

    lv_obj_t *bar = lv_obj_create(tab);
    lv_obj_set_size(bar, LV_PCT(100), 54);
    lv_obj_set_style_bg_opa(bar, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn = make_btn(bar, "Scan", COL_ACCENT, 92, 46, on_scan_toggle, NULL, &s_scan_btn_label);
    lv_obj_align(btn, LV_ALIGN_LEFT_MID, 0, 0);

    s_codec_btn = make_btn(bar, "Cfg: AAC", COL_GREEN, 146, 46, on_open_codec_modal, NULL, &s_codec_btn_label);
    lv_obj_align(s_codec_btn, LV_ALIGN_LEFT_MID, 102, 0);

    s_scan_status_label = lv_label_create(bar);
    lv_label_set_text(s_scan_status_label, "Idle (0)");
    lv_obj_set_style_text_color(s_scan_status_label, COL_MUTED, 0);
    lv_obj_align(s_scan_status_label, LV_ALIGN_RIGHT_MID, 0, 0);

    s_scan_list = lv_obj_create(tab);
    lv_obj_set_size(s_scan_list, LV_PCT(100), LV_PCT(100));
    lv_obj_set_flex_grow(s_scan_list, 1);
    lv_obj_set_flex_flow(s_scan_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_bg_opa(s_scan_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_scan_list, 0, 0);
    lv_obj_set_style_pad_all(s_scan_list, 0, 0);
    lv_obj_set_style_pad_row(s_scan_list, 8, 0);
}

static void build_bond_tab(lv_obj_t *tab)
{
    lv_obj_set_flex_flow(tab, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(tab, 12, 0);
    lv_obj_set_style_pad_row(tab, 10, 0);

    lv_obj_t *bar = lv_obj_create(tab);
    lv_obj_set_size(bar, LV_PCT(100), 54);
    lv_obj_set_style_bg_opa(bar, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn = make_btn(bar, "Refresh", COL_ACCENT, 110, 46, on_bond_refresh, NULL, NULL);
    lv_obj_align(btn, LV_ALIGN_LEFT_MID, 0, 0);

    s_bond_count_label = lv_label_create(bar);
    lv_label_set_text(s_bond_count_label, "Bonded: 0");
    lv_obj_set_style_text_color(s_bond_count_label, COL_MUTED, 0);
    lv_obj_align(s_bond_count_label, LV_ALIGN_RIGHT_MID, 0, 0);

    s_bond_list = lv_obj_create(tab);
    lv_obj_set_size(s_bond_list, LV_PCT(100), LV_PCT(100));
    lv_obj_set_flex_grow(s_bond_list, 1);
    lv_obj_set_flex_flow(s_bond_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_bg_opa(s_bond_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_bond_list, 0, 0);
    lv_obj_set_style_pad_all(s_bond_list, 0, 0);
    lv_obj_set_style_pad_row(s_bond_list, 8, 0);
}

static void build_player_tab(lv_obj_t *tab)
{
    lv_obj_set_flex_flow(tab, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(tab, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(tab, 14, 0);
    lv_obj_clear_flag(tab, LV_OBJ_FLAG_SCROLLABLE);

    s_play_peer_label = lv_label_create(tab);
    lv_label_set_text(s_play_peer_label, "DISCONNECTED");
    lv_obj_set_style_text_color(s_play_peer_label, COL_MUTED, 0);

    s_play_track_label = lv_label_create(tab);
    lv_label_set_text(s_play_track_label, "[1/3] Loading...");
    lv_obj_set_style_text_font(s_play_track_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_play_track_label, COL_TEXT, 0);

    s_play_state_label = lv_label_create(tab);
    lv_label_set_text(s_play_state_label, "PAUSED / IDLE");
    lv_obj_set_style_text_color(s_play_state_label, COL_ACCENT, 0);

    /* Progress bar + timestamp */
    lv_obj_t *pos_box = lv_obj_create(tab);
    lv_obj_set_size(pos_box, LV_PCT(92), 34);
    lv_obj_set_style_bg_opa(pos_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(pos_box, 0, 0);
    lv_obj_set_style_pad_all(pos_box, 0, 0);
    lv_obj_clear_flag(pos_box, LV_OBJ_FLAG_SCROLLABLE);

    s_play_pos_bar = lv_bar_create(pos_box);
    lv_obj_set_size(s_play_pos_bar, LV_PCT(100), 8);
    lv_obj_align(s_play_pos_bar, LV_ALIGN_TOP_MID, 0, 0);
    lv_bar_set_range(s_play_pos_bar, 0, 100);
    lv_obj_set_style_bg_color(s_play_pos_bar, COL_CARD, 0);
    lv_obj_set_style_bg_color(s_play_pos_bar, COL_ACCENT, LV_PART_INDICATOR);

    s_play_pos_label = lv_label_create(pos_box);
    lv_label_set_text(s_play_pos_label, "00:00 / 00:00");
    lv_obj_set_style_text_color(s_play_pos_label, COL_MUTED, 0);
    lv_obj_align(s_play_pos_label, LV_ALIGN_BOTTOM_MID, 0, 0);

    /* Main playback controls */
    lv_obj_t *ctrl_row = lv_obj_create(tab);
    lv_obj_set_size(ctrl_row, LV_PCT(100), 60);
    lv_obj_set_flex_flow(ctrl_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(ctrl_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(ctrl_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(ctrl_row, 0, 0);
    lv_obj_set_style_pad_all(ctrl_row, 0, 0);
    lv_obj_clear_flag(ctrl_row, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(ctrl_row, "Prev", COL_CARD, 96, 50, on_prev_track, NULL, NULL);
    make_btn(ctrl_row, "Play", COL_ACCENT, 128, 54, on_play_pause, NULL, &s_play_btn_label);
    make_btn(ctrl_row, "Next", COL_CARD, 96, 50, on_next_track, NULL, NULL);

    /* Secondary controls: Repeat + Codec Config */
    lv_obj_t *opt_row = lv_obj_create(tab);
    lv_obj_set_size(opt_row, LV_PCT(100), 46);
    lv_obj_set_flex_flow(opt_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(opt_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(opt_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(opt_row, 0, 0);
    lv_obj_set_style_pad_all(opt_row, 0, 0);
    lv_obj_clear_flag(opt_row, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(opt_row, "Rep: All", COL_CARD, 140, 40, on_repeat_toggle, NULL, &s_rep_btn_label);
    make_btn(opt_row, "Codec Cfg", COL_CARD, 140, 40, on_open_codec_modal, NULL, NULL);

    s_vol_label = lv_label_create(tab);
    lv_label_set_text(s_vol_label, "Volume: 64 / 127");
    lv_obj_set_style_text_color(s_vol_label, COL_TEXT, 0);

    s_vol_slider = lv_slider_create(tab);
    lv_obj_set_width(s_vol_slider, LV_PCT(90));
    lv_slider_set_range(s_vol_slider, 0, 127);
    lv_slider_set_value(s_vol_slider, 64, LV_ANIM_OFF);
    lv_obj_add_event_cb(s_vol_slider, on_vol_event, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(s_vol_slider, on_vol_event, LV_EVENT_RELEASED, NULL);
}

static void build_status_tab(lv_obj_t *tab)
{
    lv_obj_set_style_pad_all(tab, 12, 0);
    lv_obj_set_scroll_dir(tab, LV_DIR_VER);
    s_status_label = lv_label_create(tab);
    lv_obj_set_width(s_status_label, LV_PCT(100));
    lv_obj_set_style_text_font(s_status_label, &lv_font_gb2312_16, 0);
    lv_obj_set_style_text_line_space(s_status_label, 2, 0);
    lv_obj_set_style_text_color(s_status_label, COL_TEXT, 0);
    lv_label_set_text(s_status_label, "Initializing...");
}

static void build_log_tab(lv_obj_t *tab)
{
    lv_obj_set_flex_flow(tab, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(tab, 12, 0);
    lv_obj_set_style_pad_row(tab, 8, 0);

    lv_obj_t *bar = lv_obj_create(tab);
    lv_obj_set_size(bar, LV_PCT(100), 46);
    lv_obj_set_style_bg_opa(bar, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    s_log_count_label = lv_label_create(bar);
    lv_label_set_text(s_log_count_label, "Events: 0/20");
    lv_obj_set_style_text_color(s_log_count_label, COL_MUTED, 0);
    lv_obj_align(s_log_count_label, LV_ALIGN_LEFT_MID, 0, 0);

    lv_obj_t *btn_clr = make_btn(bar, "Clear", COL_RED, 90, 40, on_log_clear, NULL, NULL);
    lv_obj_align(btn_clr, LV_ALIGN_RIGHT_MID, 0, 0);

    s_log_list = lv_obj_create(tab);
    lv_obj_set_size(s_log_list, LV_PCT(100), LV_PCT(100));
    lv_obj_set_flex_grow(s_log_list, 1);
    lv_obj_set_flex_flow(s_log_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_bg_opa(s_log_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_log_list, 0, 0);
    lv_obj_set_style_pad_all(s_log_list, 0, 0);
    lv_obj_set_style_pad_row(s_log_list, 6, 0);
}

static lv_obj_t *make_modal_row(lv_obj_t *box, const char *label_text)
{
    lv_obj_t *lbl = lv_label_create(box);
    lv_label_set_text(lbl, label_text);
    lv_obj_set_style_text_color(lbl, COL_MUTED, 0);

    lv_obj_t *row = lv_obj_create(box);
    lv_obj_set_size(row, LV_PCT(100), 42);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    return row;
}

static void build_codec_modal(lv_obj_t *parent)
{
    s_codec_modal = lv_obj_create(parent);
    lv_obj_set_size(s_codec_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_codec_modal, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_codec_modal, LV_OPA_80, 0);
    lv_obj_set_style_border_width(s_codec_modal, 0, 0);
    lv_obj_add_flag(s_codec_modal, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *box = lv_obj_create(s_codec_modal);
    lv_obj_set_size(box, 420, 410);
    lv_obj_center(box);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_bg_color(box, COL_CARD, 0);
    lv_obj_set_style_border_color(box, COL_ACCENT, 0);
    lv_obj_set_style_border_width(box, 2, 0);
    lv_obj_set_style_radius(box, 14, 0);
    lv_obj_set_style_pad_all(box, 14, 0);
    lv_obj_set_style_pad_row(box, 6, 0);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = lv_label_create(box);
    lv_label_set_text(title, "Codec & Stream Parameters");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, COL_TEXT, 0);

    lv_obj_t *r_codec = make_modal_row(box, "Codec");
    s_cm_codec_btns[0] = make_btn(r_codec, "AAC", COL_BG, 185, 38, on_cm_codec_sel, (void *)(intptr_t)0, NULL);
    s_cm_codec_btns[1] = make_btn(r_codec, "SBC", COL_BG, 185, 38, on_cm_codec_sel, (void *)(intptr_t)1, NULL);

    lv_obj_t *r_sr = make_modal_row(box, "Sample Rate");
    s_cm_sr_btns[0] = make_btn(r_sr, "Auto", COL_BG, 120, 38, on_cm_sr_sel, (void *)(intptr_t)0, NULL);
    s_cm_sr_btns[1] = make_btn(r_sr, "44.1k", COL_BG, 120, 38, on_cm_sr_sel, (void *)(intptr_t)1, NULL);
    s_cm_sr_btns[2] = make_btn(r_sr, "48k", COL_BG, 120, 38, on_cm_sr_sel, (void *)(intptr_t)2, NULL);

    lv_obj_t *r_ch = make_modal_row(box, "Channel Mode");
    s_cm_ch_btns[0] = make_btn(r_ch, "Auto", COL_BG, 86, 38, on_cm_ch_sel, (void *)(intptr_t)0, NULL);
    s_cm_ch_btns[1] = make_btn(r_ch, "J-St", COL_BG, 86, 38, on_cm_ch_sel, (void *)(intptr_t)1, NULL);
    s_cm_ch_btns[2] = make_btn(r_ch, "Stereo", COL_BG, 96, 38, on_cm_ch_sel, (void *)(intptr_t)2, NULL);
    s_cm_ch_btns[3] = make_btn(r_ch, "Mono", COL_BG, 86, 38, on_cm_ch_sel, (void *)(intptr_t)3, NULL);

    lv_obj_t *r_bp = make_modal_row(box, "SBC Bitpool");
    s_cm_bp_btns[0] = make_btn(r_bp, "Auto", COL_BG, 120, 38, on_cm_bp_sel, (void *)(intptr_t)0, NULL);
    s_cm_bp_btns[1] = make_btn(r_bp, "2..35", COL_BG, 120, 38, on_cm_bp_sel, (void *)(intptr_t)1, NULL);
    s_cm_bp_btns[2] = make_btn(r_bp, "2..53", COL_BG, 120, 38, on_cm_bp_sel, (void *)(intptr_t)2, NULL);

    lv_obj_t *r_act = lv_obj_create(box);
    lv_obj_set_size(r_act, LV_PCT(100), 48);
    lv_obj_set_flex_flow(r_act, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(r_act, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_opa(r_act, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(r_act, 0, 0);
    lv_obj_set_style_pad_all(r_act, 0, 0);
    lv_obj_clear_flag(r_act, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(r_act, "Apply / Reconfig", COL_GREEN, 220, 44, on_cm_apply, NULL, NULL);
    make_btn(r_act, "Close", COL_BG, 140, 44, on_cm_close, NULL, NULL);
}

static void build_ssp_modal(lv_obj_t *parent)
{
    s_ssp_modal = lv_obj_create(parent);
    lv_obj_set_size(s_ssp_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_ssp_modal, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_ssp_modal, LV_OPA_80, 0);
    lv_obj_set_style_border_width(s_ssp_modal, 0, 0);
    lv_obj_add_flag(s_ssp_modal, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *box = lv_obj_create(s_ssp_modal);
    lv_obj_set_size(box, 360, 260);
    lv_obj_center(box);
    lv_obj_set_style_bg_color(box, COL_CARD, 0);
    lv_obj_set_style_border_color(box, COL_ACCENT, 0);
    lv_obj_set_style_border_width(box, 2, 0);
    lv_obj_set_style_radius(box, 14, 0);
    lv_obj_set_style_pad_all(box, 18, 0);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    s_ssp_msg_label = lv_label_create(box);
    lv_obj_set_style_text_align(s_ssp_msg_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_ssp_msg_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_ssp_msg_label, COL_TEXT, 0);
    lv_obj_align(s_ssp_msg_label, LV_ALIGN_TOP_MID, 0, 8);

    lv_obj_t *btn_ok = make_btn(box, "Confirm", COL_GREEN, 130, 52, on_ssp_accept, NULL, NULL);
    lv_obj_align(btn_ok, LV_ALIGN_BOTTOM_LEFT, 10, 0);

    lv_obj_t *btn_no = make_btn(box, "Reject", COL_RED, 130, 52, on_ssp_reject, NULL, NULL);
    lv_obj_align(btn_no, LV_ALIGN_BOTTOM_RIGHT, -10, 0);
}

void ui_request_ssp_confirm(const esp_bd_addr_t bda, uint32_t num_val)
{
    if (!bda || !s_ssp_lock) {
        return;
    }
    if (xSemaphoreTake(s_ssp_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        memcpy(s_ssp_pending.bda, bda, sizeof(esp_bd_addr_t));
        s_ssp_pending.num_val = num_val;
        s_ssp_pending.pending = true;
        xSemaphoreGive(s_ssp_lock);
    }
}

void ui_init(void)
{
    s_ssp_lock = xSemaphoreCreateMutex();
    bt_gap_set_ssp_confirm_cb(ui_request_ssp_confirm);

    lv_display_t *disp = bsp_display_start();
    if (!disp) {
        ESP_LOGE(UI_TAG, "bsp_display_start failed");
        return;
    }
    bsp_display_brightness_set(100);

    s_bat_ok = (bsp_battery_init() == ESP_OK);
    if (!s_bat_ok) {
        ESP_LOGW(UI_TAG, "bsp_battery_init failed");
    }

    if (!bsp_display_lock(-1)) {
        ESP_LOGE(UI_TAG, "bsp_display_lock failed");
        return;
    }

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, COL_BG, 0);
    lv_obj_set_style_text_font(scr, &lv_font_gb2312_16, 0);

    /* Top status bar for battery */
    lv_obj_t *top_bar = lv_obj_create(scr);
    lv_obj_set_size(top_bar, 480, 30);
    lv_obj_align(top_bar, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(top_bar, COL_CARD, 0);
    lv_obj_set_style_border_width(top_bar, 0, 0);
    lv_obj_set_style_radius(top_bar, 0, 0);
    lv_obj_set_style_pad_hor(top_bar, 36, 0);
    lv_obj_set_style_pad_ver(top_bar, 0, 0);
    lv_obj_clear_flag(top_bar, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title_lbl = lv_label_create(top_bar);
    lv_label_set_text(title_lbl, "Masaico A2DP");
    lv_obj_set_style_text_color(title_lbl, COL_MUTED, 0);
    lv_obj_align(title_lbl, LV_ALIGN_LEFT_MID, 0, 0);

    s_bat_label = lv_label_create(top_bar);
    lv_label_set_text(s_bat_label, s_bat_ok ? "--%" : "No Bat");
    lv_obj_set_style_text_color(s_bat_label, COL_MUTED, 0);
    lv_obj_align(s_bat_label, LV_ALIGN_RIGHT_MID, 0, 0);

    lv_obj_t *tv = lv_tabview_create(scr);
    lv_obj_set_size(tv, 480, 480 - 30);
    lv_obj_align(tv, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_tabview_set_tab_bar_position(tv, LV_DIR_BOTTOM);
    lv_tabview_set_tab_bar_size(tv, 52);
    lv_obj_set_style_bg_color(tv, COL_BG, 0);

    lv_obj_t *tab_bar = lv_tabview_get_tab_bar(tv);
    lv_obj_set_style_bg_color(tab_bar, COL_CARD, 0);
    lv_obj_set_style_text_color(tab_bar, COL_TEXT, 0);

    build_scan_tab(lv_tabview_add_tab(tv, "Scan"));
    build_bond_tab(lv_tabview_add_tab(tv, "Bonds"));
    build_player_tab(lv_tabview_add_tab(tv, "Play"));
    build_status_tab(lv_tabview_add_tab(tv, "Status"));
    build_log_tab(lv_tabview_add_tab(tv, "Log"));

    build_codec_modal(scr);
    build_ssp_modal(scr);
    lv_timer_create(ui_refresh_cb, 250, NULL);

    bsp_display_unlock();
    ESP_LOGI(UI_TAG, "UI initialized");
}
