/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_log.h"

#include "bt_app_core.h"
#include "bt_gap.h"
#include "bt_player.h"
#include "encode_task.h"
#include "player.h"

#define BT_PLAYER_TAG "BT_PLAYER"
#define BT_A2D_TAG    "BT_A2DP"
#define BT_RC_CT_TAG  "BT_RC_CT"
#define BT_RC_TG_TAG  "BT_RC_TG"

enum {
    BT_EVT_STACK_UP = 0,
    BT_EVT_CONNECT_REQ,
    BT_EVT_DISCONNECT_REQ,
    BT_EVT_MEDIA_START_REQ,
    BT_EVT_MEDIA_SUSPEND_REQ,
    BT_EVT_SET_ABS_VOL_REQ,
};

static bt_player_conn_state_t s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTED;
static esp_a2d_conn_hdl_t s_a2dp_hdl = ESP_A2D_INVALID_CONN_HDL;
static esp_avrc_conn_hdl_t s_avrc_hdl = ESP_AVRC_INVALID_CONN_HDL;
static esp_bd_addr_t s_peer_bda;
static esp_bd_addr_t s_pending_bda;
static bool s_pending_connect;
static bool s_media_started;
static bool s_avrc_connected;
static bool s_avrc_tg_connected;
static esp_avrc_rn_evt_cap_mask_t s_avrc_peer_rn_cap;
static esp_avrc_rn_evt_cap_mask_t s_tg_rn_registered;
static uint32_t s_avrc_ct_feat_mask;
static uint16_t s_avrc_tg_feat_flag;
static uint16_t s_a2dp_audio_mtu;
static uint16_t s_sink_delay_100us;
static bt_player_codec_pref_t s_codec_pref = BT_PLAYER_CODEC_PREF_AAC;
static bool s_sink_supports_aac;
static bool s_sink_supports_sbc;
static esp_a2d_mcc_t s_sink_aac_caps;
static esp_a2d_mcc_t s_sink_sbc_caps;
static bool s_pending_start_after_reconfig;
static bool s_has_codec_caps;
static uint8_t s_codec_type;
static uint8_t s_sbc_samp_freq;
static uint8_t s_sbc_ch_mode;
static uint8_t s_sbc_block_len;
static uint8_t s_sbc_num_subbands;
static uint8_t s_sbc_alloc_mthd;
static uint8_t s_sbc_min_bitpool;
static uint8_t s_sbc_max_bitpool;
static esp_avrc_playback_stat_t s_tg_play_status = ESP_AVRC_PLAYBACK_STOPPED;
static uint8_t s_ct_tl;
static uint8_t s_volume = 64;

static void bt_player_hdl_evt(uint16_t event, void *p_param);

static uint8_t next_tl(void)
{
    uint8_t tl = s_ct_tl;
    s_ct_tl = (uint8_t)((s_ct_tl + 1) % (ESP_USER_AVRC_TRANS_LABEL_MAX + 1));
    return tl;
}

static void tg_notify(esp_avrc_rn_event_ids_t event_id, esp_avrc_rn_rsp_t rsp)
{
    if (!s_avrc_connected || s_avrc_hdl == ESP_AVRC_INVALID_CONN_HDL) {
        return;
    }

    esp_avrc_rn_param_t rn_param;
    memset(&rn_param, 0, sizeof(rn_param));

    switch (event_id) {
    case ESP_AVRC_RN_PLAY_STATUS_CHANGE:
        rn_param.playback = s_tg_play_status;
        break;
    case ESP_AVRC_RN_TRACK_CHANGE: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        rn_param.elm_id[0] = (uint8_t)(pinfo.index + 1);
        break;
    }
    default:
        return;
    }

    if (rsp == ESP_AVRC_RN_RSP_CHANGED) {
        if (!esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_tg_rn_registered, event_id)) {
            return;
        }
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_CLEAR, &s_tg_rn_registered, event_id);
    } else {
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &s_tg_rn_registered, event_id);
    }

    esp_avrc_tg_send_rn_rsp_by_handle(s_avrc_hdl, event_id, rsp, &rn_param);
}

static void tg_set_play_status(esp_avrc_playback_stat_t status)
{
    if (s_tg_play_status == status) {
        return;
    }
    s_tg_play_status = status;
    tg_notify(ESP_AVRC_RN_PLAY_STATUS_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
}

static void register_a2dp_src_seps(void)
{
    esp_a2d_mcc_t mcc_aac = {0};
    mcc_aac.type = ESP_A2D_MCT_M24;
    mcc_aac.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
    mcc_aac.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC |
                                    ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC;
    mcc_aac.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K | ESP_A2D_M24_CIE_SF1_32K | ESP_A2D_M24_CIE_SF1_16K;
    mcc_aac.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
    mcc_aac.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_1 | ESP_A2D_M24_CIE_CH_2;
    mcc_aac.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
    mcc_aac.cie.m24_info.br1 = 0x02 & ESP_A2D_M24_CIE_BR1_MSK;
    mcc_aac.cie.m24_info.br2 = 0x71 & ESP_A2D_M24_CIE_BR2_MSK;
    mcc_aac.cie.m24_info.br3 = 0x00 & ESP_A2D_M24_CIE_BR3_MSK;
    ESP_ERROR_CHECK(esp_a2d_source_register_stream_endpoint(0, &mcc_aac));

    esp_a2d_mcc_t mcc_sbc = {0};
    mcc_sbc.type = ESP_A2D_MCT_SBC;
    mcc_sbc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_16K | ESP_A2D_SBC_CIE_SF_32K |
                                     ESP_A2D_SBC_CIE_SF_44K | ESP_A2D_SBC_CIE_SF_48K;
    mcc_sbc.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO |
                                   ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
                                   ESP_A2D_SBC_CIE_CH_MODE_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
    mcc_sbc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_4 | ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_12 | ESP_A2D_SBC_CIE_BLOCK_LEN_16;
    mcc_sbc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_4 | ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
    mcc_sbc.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR | ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
    mcc_sbc.cie.sbc_info.min_bitpool = 2;
    mcc_sbc.cie.sbc_info.max_bitpool = 250;
    ESP_ERROR_CHECK(esp_a2d_source_register_stream_endpoint(1, &mcc_sbc));
}

static void apply_pref_mcc(esp_a2d_conn_hdl_t conn_hdl, bt_player_codec_pref_t pref_mode)
{
    esp_a2d_mcc_t pref = {0};

    if (pref_mode == BT_PLAYER_CODEC_PREF_AAC) {
        pref.type = ESP_A2D_MCT_M24;
        pref.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
        pref.cie.m24_info.obj_type = ESP_A2D_MCT_M24 ? ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC : 0;
        pref.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
        pref.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_2;
        pref.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
        pref.cie.m24_info.br1 = 0x02 & ESP_A2D_M24_CIE_BR1_MSK;
        pref.cie.m24_info.br2 = 0x71 & ESP_A2D_M24_CIE_BR2_MSK;
        pref.cie.m24_info.br3 = 0x00 & ESP_A2D_M24_CIE_BR3_MSK;
        if (s_sink_supports_aac) {
            const esp_a2d_cie_m24_t *caps = &s_sink_aac_caps.cie.m24_info;
            if (caps->obj_type & ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC) {
                pref.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC;
            } else if (caps->obj_type & ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC) {
                pref.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC;
            }
            if (caps->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) {
                pref.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
                pref.cie.m24_info.samp_freq2 = 0;
            } else if (caps->samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) {
                pref.cie.m24_info.samp_freq1 = 0;
                pref.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
            }
            pref.cie.m24_info.ch = (caps->ch & ESP_A2D_M24_CIE_CH_2) ? ESP_A2D_M24_CIE_CH_2 : ESP_A2D_M24_CIE_CH_1;
        }
        esp_err_t ret = esp_a2d_source_set_pref_mcc(conn_hdl, &pref);
        ESP_LOGI(BT_A2D_TAG, "Set pref AAC result: %s", esp_err_to_name(ret));
        if (ret != ESP_OK && s_pending_start_after_reconfig) {
            s_pending_start_after_reconfig = false;
            esp_a2d_media_ctrl_by_handle(conn_hdl, ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        }
    } else {
        pref.type = ESP_A2D_MCT_SBC;
        pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_44K;
        pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
        pref.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_16;
        pref.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
        pref.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
        pref.cie.sbc_info.min_bitpool = 2;
        pref.cie.sbc_info.max_bitpool = 35;
        if (s_sink_supports_sbc) {
            const esp_a2d_cie_sbc_t *caps = &s_sink_sbc_caps.cie.sbc_info;
            if (caps->samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
                pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_44K;
            } else if (caps->samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
                pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K;
            }
            if (caps->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO) {
                pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
            } else if (caps->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_STEREO) {
                pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_STEREO;
            } else {
                pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO;
            }
            pref.cie.sbc_info.min_bitpool = caps->min_bitpool >= 2 ? caps->min_bitpool : 2;
            pref.cie.sbc_info.max_bitpool = caps->max_bitpool <= 53 ? caps->max_bitpool : 53;
        }
        esp_err_t ret = esp_a2d_source_set_pref_mcc(conn_hdl, &pref);
        ESP_LOGI(BT_A2D_TAG, "Set pref SBC result: %s", esp_err_to_name(ret));
        if (ret != ESP_OK && s_pending_start_after_reconfig) {
            s_pending_start_after_reconfig = false;
            esp_a2d_media_ctrl_by_handle(conn_hdl, ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        }
    }
}

static void a2dp_hdl_evt(uint16_t event, void *p_param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)p_param;
    char bda_str[18];

    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        bt_gap_addr_to_str(a2d->conn_stat.remote_bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_CONNECTION_STATE_EVT: state=%d disc_rsn=%d hdl=%u bda=%s",
                 a2d->conn_stat.state, a2d->conn_stat.disc_rsn, a2d->conn_stat.conn_hdl, bda_str);
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            s_a2dp_state = BT_PLAYER_A2DP_CONNECTED;
            s_a2dp_hdl = a2d->conn_stat.conn_hdl;
            s_a2dp_audio_mtu = a2d->conn_stat.audio_mtu;
            memcpy(s_peer_bda, a2d->conn_stat.remote_bda, sizeof(esp_bd_addr_t));
            char peer_name[BT_GAP_NAME_LEN];
            if (bt_gap_lookup_name(s_peer_bda, peer_name, sizeof(peer_name))) {
                bt_gap_save_name(s_peer_bda, peer_name);
            }
            s_media_started = false;
            if (s_codec_pref == BT_PLAYER_CODEC_PREF_SBC && s_codec_type != ESP_A2D_MCT_SBC) {
                s_pending_start_after_reconfig = true;
                apply_pref_mcc(s_a2dp_hdl, BT_PLAYER_CODEC_PREF_SBC);
            } else if (s_codec_pref == BT_PLAYER_CODEC_PREF_AAC && s_codec_type != ESP_A2D_MCT_M24) {
                s_pending_start_after_reconfig = true;
                apply_pref_mcc(s_a2dp_hdl, BT_PLAYER_CODEC_PREF_AAC);
            } else {
                s_pending_start_after_reconfig = false;
                esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            encode_task_stop();
            encode_task_set_stream_config(NULL);
            s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTED;
            s_a2dp_hdl = ESP_A2D_INVALID_CONN_HDL;
            s_a2dp_audio_mtu = 0;
            s_media_started = false;
            s_has_codec_caps = false;
            s_sink_supports_aac = false;
            s_sink_supports_sbc = false;
            s_pending_start_after_reconfig = false;
            s_sink_delay_100us = 0;
            memset(s_peer_bda, 0, sizeof(s_peer_bda));
            player_stop();
            tg_set_play_status(ESP_AVRC_PLAYBACK_STOPPED);
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
            s_a2dp_state = BT_PLAYER_A2DP_CONNECTING;
            s_sink_supports_aac = false;
            s_sink_supports_sbc = false;
            s_has_codec_caps = false;
            s_pending_start_after_reconfig = false;
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) {
            s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTING;
        }
        break;

    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_AUDIO_STATE_EVT: state=%d hdl=%u",
                 a2d->audio_stat.state, a2d->audio_stat.conn_hdl);
        break;

    case ESP_A2D_AUDIO_CFG_EVT: {
        esp_a2d_mcc_t *mcc = &a2d->audio_cfg.mcc;
        s_has_codec_caps = true;
        s_codec_type = mcc->type;
        if (mcc->type == ESP_A2D_MCT_SBC) {
            s_sbc_samp_freq = mcc->cie.sbc_info.samp_freq;
            s_sbc_ch_mode = mcc->cie.sbc_info.ch_mode;
            s_sbc_block_len = mcc->cie.sbc_info.block_len;
            s_sbc_num_subbands = mcc->cie.sbc_info.num_subbands;
            s_sbc_alloc_mthd = mcc->cie.sbc_info.alloc_mthd;
            s_sbc_min_bitpool = mcc->cie.sbc_info.min_bitpool;
            s_sbc_max_bitpool = mcc->cie.sbc_info.max_bitpool;
        }
        encode_task_set_stream_config(mcc);
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_AUDIO_CFG_EVT: negotiated codec=%s (%d)",
                 mcc->type == ESP_A2D_MCT_M24 ? "AAC" : (mcc->type == ESP_A2D_MCT_SBC ? "SBC" : "OTHER"),
                 mcc->type);
        break;
    }

    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_MEDIA_CTRL_ACK_EVT: cmd=%d status=%d hdl=%u",
                 a2d->media_ctrl_stat.cmd, a2d->media_ctrl_stat.status, a2d->media_ctrl_stat.conn_hdl);
        if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
            a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_START);
        } else if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_START &&
                   a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            s_media_started = true;
            player_play();
            encode_task_set_a2dp_link(s_a2dp_hdl, s_a2dp_audio_mtu);
            if (encode_task_launch() != ESP_OK) {
                ESP_LOGE(BT_A2D_TAG, "encode_task_launch failed");
            }
            tg_set_play_status(ESP_AVRC_PLAYBACK_PLAYING);
        } else if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND &&
                   a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            s_media_started = false;
            encode_task_stop();
            player_pause();
            tg_set_play_status(ESP_AVRC_PLAYBACK_PAUSED);
        }
        break;

    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        s_sink_delay_100us = a2d->a2d_report_delay_value_stat.delay_value;
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT: delay=%u * 0.1 ms",
                 s_sink_delay_100us);
        break;

    case ESP_A2D_REPORT_SNK_CODEC_CAPS_EVT: {
        esp_a2d_mcc_t *mcc = &a2d->a2d_report_snk_codec_caps_stat.mcc;
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_REPORT_SNK_CODEC_CAPS_EVT: hdl=%u type=%d",
                 a2d->a2d_report_snk_codec_caps_stat.conn_hdl, mcc->type);
        if (mcc->type == ESP_A2D_MCT_M24) {
            s_sink_supports_aac = true;
            s_sink_aac_caps = *mcc;
            ESP_LOGI(BT_A2D_TAG, "  Sink supports AAC (M24)");
        } else if (mcc->type == ESP_A2D_MCT_SBC) {
            s_sink_supports_sbc = true;
            s_sink_sbc_caps = *mcc;
            ESP_LOGI(BT_A2D_TAG, "  Sink supports SBC: bp=%d..%d",
                     mcc->cie.sbc_info.min_bitpool, mcc->cie.sbc_info.max_bitpool);
        }
        break;
    }

    case ESP_A2D_SRC_SET_PREF_MCC_EVT:
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_SRC_SET_PREF_MCC_EVT: hdl=%u status=%d",
                 a2d->a2d_set_pref_mcc_stat.conn_hdl, a2d->a2d_set_pref_mcc_stat.set_status);
        if (s_pending_start_after_reconfig && s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
            s_pending_start_after_reconfig = false;
            esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        }
        break;

    case ESP_A2D_PROF_STATE_EVT:
        ESP_LOGI(BT_A2D_TAG, "ESP_A2D_PROF_STATE_EVT: state=%d", a2d->a2d_prof_stat.init_state);
        if (a2d->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
            register_a2dp_src_seps();
        }
        break;

    default:
        ESP_LOGI(BT_A2D_TAG, "A2DP event: %d", event);
        break;
    }
}

static void a2dp_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    bt_app_work_dispatch(a2dp_hdl_evt, event, param, sizeof(esp_a2d_cb_param_t), NULL, NULL);
}

static void rc_ct_hdl_evt(uint16_t event, void *p_param)
{
    esp_avrc_ct_cb_param_t *rc = (esp_avrc_ct_cb_param_t *)p_param;
    char bda_str[18];

    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        bt_gap_addr_to_str(rc->conn_stat.remote_bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_CONNECTION_STATE_EVT: connected=%d hdl=%u bda=%s",
                 rc->conn_stat.connected, rc->conn_stat.conn_hdl, bda_str);
        s_avrc_connected = rc->conn_stat.connected;
        s_avrc_hdl = rc->conn_stat.connected ? rc->conn_stat.conn_hdl : ESP_AVRC_INVALID_CONN_HDL;
        if (rc->conn_stat.connected) {
            esp_avrc_ct_send_get_rn_capabilities_cmd_by_handle(s_avrc_hdl, next_tl());
        } else {
            s_avrc_peer_rn_cap.bits = 0;
            s_avrc_ct_feat_mask = 0;
            s_avrc_tg_feat_flag = 0;
        }
        break;

    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_PASSTHROUGH_RSP_EVT: key=0x%x state=%d rsp=%d",
                 rc->psth_rsp.key_code, rc->psth_rsp.key_state, rc->psth_rsp.rsp_code);
        break;

    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_CHANGE_NOTIFY_EVT: event_id=%d", rc->change_ntf.event_id);
        if (rc->change_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            s_volume = rc->change_ntf.event_parameter.volume;
            player_set_volume(s_volume);
            ESP_LOGI(BT_RC_CT_TAG, "  Peer volume=%u", s_volume);
            if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_avrc_peer_rn_cap,
                                                   ESP_AVRC_RN_VOLUME_CHANGE)) {
                esp_avrc_ct_send_register_notification_cmd_by_handle(s_avrc_hdl, next_tl(),
                                                                     ESP_AVRC_RN_VOLUME_CHANGE, 0);
            }
        }
        break;

    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
        s_avrc_ct_feat_mask = rc->rmt_feats.feat_mask;
        s_avrc_tg_feat_flag = rc->rmt_feats.tg_feat_flag;
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_REMOTE_FEATURES_EVT: feat=0x%" PRIx32 " tg_feat=0x%x",
                 rc->rmt_feats.feat_mask, rc->rmt_feats.tg_feat_flag);
        break;

    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT: count=%d bits=0x%x",
                 rc->get_rn_caps_rsp.cap_count, rc->get_rn_caps_rsp.evt_set.bits);
        s_avrc_peer_rn_cap.bits = rc->get_rn_caps_rsp.evt_set.bits;
        if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_avrc_peer_rn_cap,
                                               ESP_AVRC_RN_VOLUME_CHANGE)) {
            esp_avrc_ct_send_register_notification_cmd_by_handle(s_avrc_hdl, next_tl(),
                                                                 ESP_AVRC_RN_VOLUME_CHANGE, 0);
        }
        break;

    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        s_volume = rc->set_volume_rsp.volume;
        player_set_volume(s_volume);
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT: volume=%u", s_volume);
        break;

    case ESP_AVRC_CT_PROF_STATE_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "ESP_AVRC_CT_PROF_STATE_EVT: state=%d", rc->avrc_ct_init_stat.state);
        break;

    default:
        ESP_LOGI(BT_RC_CT_TAG, "AVRCP CT event: %d", event);
        break;
    }
}

static void rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    bt_app_work_dispatch(rc_ct_hdl_evt, event, param, sizeof(esp_avrc_ct_cb_param_t), NULL, NULL);
}

static void rc_tg_hdl_evt(uint16_t event, void *p_param)
{
    esp_avrc_tg_cb_param_t *rc = (esp_avrc_tg_cb_param_t *)p_param;
    char bda_str[18];

    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        bt_gap_addr_to_str(rc->conn_stat.remote_bda, bda_str, sizeof(bda_str));
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_CONNECTION_STATE_EVT: connected=%d hdl=%u bda=%s",
                 rc->conn_stat.connected, rc->conn_stat.conn_hdl, bda_str);
        s_avrc_tg_connected = rc->conn_stat.connected;
        if (!rc->conn_stat.connected) {
            s_tg_rn_registered.bits = 0;
        }
        break;

    case ESP_AVRC_TG_REMOTE_FEATURES_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_REMOTE_FEATURES_EVT: feat=0x%" PRIx32 " ct_feat=0x%x",
                 rc->rmt_feats.feat_mask, rc->rmt_feats.ct_feat_flag);
        break;

    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_PASSTHROUGH_CMD_EVT: key=0x%x state=%d",
                 rc->psth_cmd.key_code, rc->psth_cmd.key_state);
        if (rc->psth_cmd.key_state == ESP_AVRC_PT_CMD_STATE_PRESSED) {
            if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_PLAY) {
                bt_player_media_start();
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_PAUSE ||
                       rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_STOP) {
                bt_player_media_suspend();
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_FORWARD) {
                player_next();
                tg_notify(ESP_AVRC_RN_TRACK_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_BACKWARD) {
                player_prev();
                tg_notify(ESP_AVRC_RN_TRACK_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
            }
        }
        break;

    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT: event_id=%d param=0x%" PRIx32,
                 rc->reg_ntf.event_id, rc->reg_ntf.event_parameter);
        tg_notify(rc->reg_ntf.event_id, ESP_AVRC_RN_RSP_INTERIM);
        break;

    case ESP_AVRC_TG_GET_PLAY_STATUS_EVT: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        esp_avrc_tg_send_play_status_rsp(rc->get_play_status.conn_hdl, rc->get_play_status.trans_id,
                                         0, pinfo.position_ms, s_tg_play_status);
        break;
    }

    case ESP_AVRC_TG_GET_ELEM_ATTR_EVT: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        const char *title = (pinfo.track && pinfo.track->title) ? pinfo.track->title : "Test Tone";
        const char *artist = (pinfo.track && pinfo.track->artist) ? pinfo.track->artist : "Masaico";
        const char *album = (pinfo.track && pinfo.track->album) ? pinfo.track->album : "A2DP Test";
        const char *vals[3] = {title, artist, album};
        esp_avrc_tg_elem_attr_t attrs[ESP_AVRC_MD_ATTR_MAX_NUM];
        uint8_t num = 0;
        uint8_t total = (rc->get_elem_attr.num_attr == 0) ? 3 : rc->get_elem_attr.num_attr;
        for (uint8_t i = 0; i < total && num < ESP_AVRC_MD_ATTR_MAX_NUM; i++) {
            uint32_t attr_id = (rc->get_elem_attr.num_attr == 0) ? (uint32_t)(i + 1) : rc->get_elem_attr.attr_ids[i];
            if (attr_id < 1 || attr_id > 3) {
                continue;
            }
            attrs[num].attr_id = attr_id;
            attrs[num].charset = ESP_AVRC_CHARSET_UTF8;
            attrs[num].len = (uint16_t)strlen(vals[attr_id - 1]);
            attrs[num].p_value = (const uint8_t *)vals[attr_id - 1];
            num++;
        }
        esp_avrc_tg_send_elem_attr_rsp(rc->get_elem_attr.conn_hdl, rc->get_elem_attr.trans_id, num, attrs);
        break;
    }

    case ESP_AVRC_TG_SEND_META_RSP_EVT:
        break;

    case ESP_AVRC_TG_PROF_STATE_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_PROF_STATE_EVT: state=%d", rc->avrc_tg_init_stat.state);
        if (rc->avrc_tg_init_stat.state == ESP_AVRC_INIT_SUCCESS) {
            esp_avrc_psth_bit_mask_t cmd_set = {0};
            esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &cmd_set, ESP_AVRC_PT_CMD_PLAY);
            esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &cmd_set, ESP_AVRC_PT_CMD_PAUSE);
            esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &cmd_set, ESP_AVRC_PT_CMD_STOP);
            esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &cmd_set, ESP_AVRC_PT_CMD_FORWARD);
            esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &cmd_set, ESP_AVRC_PT_CMD_BACKWARD);
            esp_err_t err = esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &cmd_set);
            ESP_LOGI(BT_RC_TG_TAG, "Set AVRCP TG passthrough filter: %s", esp_err_to_name(err));
        }
        break;

    default:
        ESP_LOGI(BT_RC_TG_TAG, "AVRCP TG event: %d", event);
        break;
    }
}

static void rc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    bt_app_work_dispatch(rc_tg_hdl_evt, event, param, sizeof(esp_avrc_tg_cb_param_t), NULL, NULL);
}

static void on_inquiry_stopped(void)
{
    if (!s_pending_connect) {
        return;
    }
    s_pending_connect = false;
    esp_bd_addr_t target;
    memcpy(target, s_pending_bda, sizeof(esp_bd_addr_t));
    bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_CONNECT_REQ, target, sizeof(target), NULL, NULL);
}

static void on_player_evt(player_evt_t evt)
{
    if (evt == PLAYER_EVT_TRACK) {
        tg_notify(ESP_AVRC_RN_TRACK_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
    }
}

static void bt_player_hdl_evt(uint16_t event, void *p_param)
{
    switch (event) {
    case BT_EVT_STACK_UP: {
        bt_gap_on_stack_up();
        bt_gap_set_inquiry_stopped_cb(on_inquiry_stopped);
        player_set_event_cb(on_player_evt);

        esp_avrc_ct_init();
        esp_avrc_ct_register_callback(rc_ct_cb);

        esp_avrc_tg_cfg_t tg_cfg = ESP_AVRC_TG_CFG_DEFAULT();
        esp_avrc_tg_init_with_cfg(&tg_cfg);
        esp_avrc_tg_register_callback(rc_tg_cb);

        esp_avrc_rn_evt_cap_mask_t evt_set = {0};
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_PLAY_STATUS_CHANGE);
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_TRACK_CHANGE);
        esp_avrc_tg_set_rn_evt_cap(&evt_set);

        esp_a2d_source_init();
        esp_a2d_register_callback(a2dp_cb);

        ESP_LOGI(BT_PLAYER_TAG, "BT stack up; ready for scan/connect");
        break;
    }
    case BT_EVT_CONNECT_REQ: {
        const uint8_t *bda = (const uint8_t *)p_param;
        char bda_str[18];
        bt_gap_addr_to_str(bda, bda_str, sizeof(bda_str));
        if (bt_gap_is_discovering()) {
            memcpy(s_pending_bda, bda, sizeof(esp_bd_addr_t));
            s_pending_connect = true;
            bt_gap_scan_cancel();
            ESP_LOGI(BT_PLAYER_TAG, "Cancelling scan before connecting to %s", bda_str);
            break;
        }
        s_a2dp_state = BT_PLAYER_A2DP_CONNECTING;
        ESP_LOGI(BT_PLAYER_TAG, "Connecting A2DP source to %s...", bda_str);
        esp_err_t err = esp_a2d_source_connect((uint8_t *)bda);
        if (err != ESP_OK) {
            s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTED;
            ESP_LOGE(BT_PLAYER_TAG, "esp_a2d_source_connect failed: %s", esp_err_to_name(err));
        }
        break;
    }
    case BT_EVT_DISCONNECT_REQ:
        if (s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
            s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTING;
            esp_a2d_source_disconnect_by_handle(s_a2dp_hdl);
        }
        break;
    case BT_EVT_MEDIA_START_REQ:
        if (s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
            esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_START);
        }
        break;
    case BT_EVT_MEDIA_SUSPEND_REQ:
        if (s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
            encode_task_stop();
            esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_SUSPEND);
        }
        break;
    case BT_EVT_SET_ABS_VOL_REQ: {
        uint8_t vol = *(const uint8_t *)p_param;
        if (vol > 127) {
            vol = 127;
        }
        if (s_avrc_connected && s_avrc_hdl != ESP_AVRC_INVALID_CONN_HDL) {
            esp_avrc_ct_send_set_absolute_volume_cmd_by_handle(s_avrc_hdl, next_tl(), vol);
        } else {
            ESP_LOGW(BT_PLAYER_TAG, "AVRCP CT not connected");
        }
        break;
    }
    default:
        break;
    }
}

void bt_player_init(void)
{
    bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_STACK_UP, NULL, 0, NULL, NULL);
}

bool bt_player_connect(const esp_bd_addr_t bda)
{
    if (!bda) {
        return false;
    }
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_CONNECT_REQ,
                                (void *)bda, sizeof(esp_bd_addr_t), NULL, NULL);
}

bool bt_player_disconnect(void)
{
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_DISCONNECT_REQ, NULL, 0, NULL, NULL);
}

bool bt_player_media_start(void)
{
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_MEDIA_START_REQ, NULL, 0, NULL, NULL);
}

bool bt_player_media_suspend(void)
{
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_MEDIA_SUSPEND_REQ, NULL, 0, NULL, NULL);
}

bool bt_player_set_abs_volume(uint8_t volume)
{
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_SET_ABS_VOL_REQ,
                                &volume, sizeof(volume), NULL, NULL);
}

void bt_player_set_codec_pref(bt_player_codec_pref_t pref)
{
    s_codec_pref = pref;
    ESP_LOGI(BT_PLAYER_TAG, "Codec preference set to %s",
             pref == BT_PLAYER_CODEC_PREF_AAC ? "AAC (fallback SBC)" : "SBC");
}

bt_player_codec_pref_t bt_player_get_codec_pref(void)
{
    return s_codec_pref;
}

void bt_player_get_status(bt_player_status_t *out)
{
    if (!out) {
        return;
    }
    out->a2dp_state = s_a2dp_state;
    out->a2dp_hdl = s_a2dp_hdl;
    out->avrc_hdl = s_avrc_hdl;
    memcpy(out->peer_bda, s_peer_bda, sizeof(esp_bd_addr_t));
    out->media_started = s_media_started;
    out->avrc_connected = s_avrc_connected;
    out->avrc_tg_connected = s_avrc_tg_connected;
    out->avrc_peer_rn_cap = s_avrc_peer_rn_cap.bits;
    out->avrc_ct_feat_mask = s_avrc_ct_feat_mask;
    out->avrc_tg_feat_flag = s_avrc_tg_feat_flag;
    out->tg_rn_registered = s_tg_rn_registered.bits;
    out->tg_play_status = (uint8_t)s_tg_play_status;
    out->sink_delay_100us = s_sink_delay_100us;
    out->codec_pref = s_codec_pref;
    out->sink_supports_aac = s_sink_supports_aac;
    out->sink_supports_sbc = s_sink_supports_sbc;
    out->has_codec_caps = s_has_codec_caps;
    out->codec_type = s_codec_type;
    out->sbc_samp_freq = s_sbc_samp_freq;
    out->sbc_ch_mode = s_sbc_ch_mode;
    out->sbc_block_len = s_sbc_block_len;
    out->sbc_num_subbands = s_sbc_num_subbands;
    out->sbc_alloc_mthd = s_sbc_alloc_mthd;
    out->sbc_min_bitpool = s_sbc_min_bitpool;
    out->sbc_max_bitpool = s_sbc_max_bitpool;
    out->volume = s_volume;
}

void bt_player_print_status(void)
{
    char bda_str[18];
    bt_gap_addr_to_str(s_peer_bda, bda_str, sizeof(bda_str));
    printf("A2DP: state=%d hdl=%u media=%s peer=%s\n",
           s_a2dp_state, s_a2dp_hdl, s_media_started ? "STARTED" : "IDLE", bda_str);
    printf("AVRCP: connected=%d hdl=%u peer_rn_cap=0x%x vol=%u\n",
           s_avrc_connected ? 1 : 0, s_avrc_hdl, s_avrc_peer_rn_cap.bits, s_volume);
}
