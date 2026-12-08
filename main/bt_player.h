/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt_defs.h"

typedef enum {
    BT_PLAYER_A2DP_DISCONNECTED = 0,
    BT_PLAYER_A2DP_CONNECTING,
    BT_PLAYER_A2DP_CONNECTED,
    BT_PLAYER_A2DP_DISCONNECTING,
} bt_player_conn_state_t;

typedef enum {
    BT_PLAYER_CODEC_PREF_AAC = 0,
    BT_PLAYER_CODEC_PREF_SBC,
} bt_player_codec_pref_t;

typedef enum {
    BT_PLAYER_SR_AUTO = 0,
    BT_PLAYER_SR_44K,
    BT_PLAYER_SR_48K,
} bt_player_sr_pref_t;

typedef enum {
    BT_PLAYER_CH_AUTO = 0,
    BT_PLAYER_CH_JOINT_STEREO,
    BT_PLAYER_CH_STEREO,
    BT_PLAYER_CH_MONO,
} bt_player_ch_pref_t;

typedef enum {
    BT_PLAYER_BP_AUTO = 0,
    BT_PLAYER_BP_2_35,
    BT_PLAYER_BP_2_53,
} bt_player_bp_pref_t;

typedef struct {
    bt_player_codec_pref_t codec_pref;
    bt_player_sr_pref_t sample_rate;
    bt_player_ch_pref_t ch_mode;
    bt_player_bp_pref_t sbc_bp;
} bt_player_codec_cfg_t;

typedef struct {
    bt_player_conn_state_t a2dp_state;
    esp_a2d_conn_hdl_t a2dp_hdl;
    esp_avrc_conn_hdl_t avrc_hdl;
    esp_bd_addr_t peer_bda;
    bool media_started;
    bool avrc_connected;
    bool avrc_tg_connected;
    uint32_t avrc_peer_rn_cap;
    uint32_t avrc_ct_feat_mask;
    uint16_t avrc_tg_feat_flag;
    uint32_t tg_rn_registered;
    uint8_t tg_play_status;
    uint8_t tg_repeat_mode;
    uint16_t a2dp_audio_mtu;
    uint16_t sink_delay_100us;
    bt_player_codec_pref_t codec_pref;
    bt_player_codec_cfg_t codec_cfg;
    bool sink_supports_aac;
    bool sink_supports_sbc;
    bool has_codec_caps;
    uint8_t codec_type;
    uint8_t sbc_samp_freq;
    uint8_t sbc_ch_mode;
    uint8_t sbc_block_len;
    uint8_t sbc_num_subbands;
    uint8_t sbc_alloc_mthd;
    uint8_t sbc_min_bitpool;
    uint8_t sbc_max_bitpool;
    uint8_t volume;
} bt_player_status_t;

void bt_player_init(void);
bool bt_player_connect(const esp_bd_addr_t bda);
bool bt_player_disconnect(void);
bool bt_player_media_start(void);
bool bt_player_media_suspend(void);
bool bt_player_set_abs_volume(uint8_t volume);
void bt_player_set_codec_pref(bt_player_codec_pref_t pref);
bt_player_codec_pref_t bt_player_get_codec_pref(void);
bool bt_player_apply_codec_cfg(const bt_player_codec_cfg_t *cfg, bool reconfig_now);
void bt_player_get_codec_cfg(bt_player_codec_cfg_t *out);
void bt_player_get_status(bt_player_status_t *out);
void bt_player_print_status(void);
