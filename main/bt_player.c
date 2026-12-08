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
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

#include "bt_app_core.h"
#include "bt_evt_log.h"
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
    BT_EVT_APPLY_CODEC_CFG_REQ,
    BT_EVT_TG_POS_DUE,
    BT_EVT_PLAYER_NOTIFY,
};

typedef struct {
    bt_player_codec_cfg_t cfg;
    bool reconfig_now;
} codec_cfg_req_t;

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
static bt_player_codec_cfg_t s_codec_cfg = {
    .codec_pref = BT_PLAYER_CODEC_PREF_AAC,
    .sample_rate = BT_PLAYER_SR_AUTO,
    .ch_mode = BT_PLAYER_CH_AUTO,
    .sbc_bp = BT_PLAYER_BP_AUTO,
};
static bool s_sink_supports_aac;
static bool s_sink_supports_sbc;
static esp_a2d_mcc_t s_sink_aac_caps;
static esp_a2d_mcc_t s_sink_sbc_caps;
static bool s_pending_start_after_reconfig;
static bool s_pending_reconfig_after_suspend;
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
static uint8_t s_tg_repeat_mode = ESP_AVRC_PS_REPEAT_GROUP;
static uint32_t s_tg_pos_interval_s = 0xFFFFFFFFU;
static TimerHandle_t s_tg_pos_tmr;
static uint8_t s_ct_tl;
static uint8_t s_volume = 64;

static void bt_player_hdl_evt(uint16_t event, void *p_param);

static uint8_t next_tl(void)
{
    uint8_t tl = s_ct_tl;
    s_ct_tl = (uint8_t)((s_ct_tl + 1) % (ESP_USER_AVRC_TRANS_LABEL_MAX + 1));
    return tl;
}

static uint8_t player_repeat_to_avrc(player_repeat_t rep)
{
    switch (rep) {
    case PLAYER_REPEAT_OFF:
        return ESP_AVRC_PS_REPEAT_OFF;
    case PLAYER_REPEAT_SINGLE:
        return ESP_AVRC_PS_REPEAT_SINGLE;
    case PLAYER_REPEAT_ALL:
    default:
        return ESP_AVRC_PS_REPEAT_GROUP;
    }
}

static bool avrc_repeat_to_player(uint8_t val, player_repeat_t *out)
{
    if (!out) {
        return false;
    }
    switch (val) {
    case ESP_AVRC_PS_REPEAT_OFF:
        *out = PLAYER_REPEAT_OFF;
        return true;
    case ESP_AVRC_PS_REPEAT_SINGLE:
        *out = PLAYER_REPEAT_SINGLE;
        return true;
    case ESP_AVRC_PS_REPEAT_GROUP:
        *out = PLAYER_REPEAT_ALL;
        return true;
    default:
        return false;
    }
}

static uint32_t tg_pos_interval_ms(void)
{
    if (s_tg_pos_interval_s == 0xFFFFFFFFU) {
        return 0;
    }
    if (s_tg_pos_interval_s == 0) {
        return 1000;
    }
    if (s_tg_pos_interval_s > 600) {
        return 600000;
    }
    return s_tg_pos_interval_s * 1000U;
}

static void tg_pos_disarm(void)
{
    if (s_tg_pos_tmr != NULL) {
        xTimerStop(s_tg_pos_tmr, 0);
    }
}

static void tg_pos_timer_cb(TimerHandle_t arg)
{
    (void)arg;
    if (!bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_TG_POS_DUE, NULL, 0, NULL, NULL) && s_tg_pos_tmr != NULL) {
        xTimerStart(s_tg_pos_tmr, 0);
    }
}

static void tg_pos_arm(void)
{
    uint32_t interval_ms = tg_pos_interval_ms();
    if (interval_ms == 0 || s_tg_play_status != ESP_AVRC_PLAYBACK_PLAYING ||
        !esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_tg_rn_registered,
                                            ESP_AVRC_RN_PLAY_POS_CHANGED)) {
        tg_pos_disarm();
        return;
    }
    if (s_tg_pos_tmr == NULL) {
        s_tg_pos_tmr = xTimerCreate("tgPos", pdMS_TO_TICKS(interval_ms), pdFALSE, NULL, tg_pos_timer_cb);
    }
    if (s_tg_pos_tmr != NULL) {
        xTimerChangePeriod(s_tg_pos_tmr, pdMS_TO_TICKS(interval_ms), 0);
    }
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
        rn_param.elm_id[7] = (uint8_t)(pinfo.index + 1);
        break;
    }
    case ESP_AVRC_RN_PLAY_POS_CHANGED: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        rn_param.play_pos = (s_tg_play_status == ESP_AVRC_PLAYBACK_STOPPED) ? 0xFFFFFFFFU : pinfo.position_ms;
        break;
    }
    case ESP_AVRC_RN_APP_SETTING_CHANGE:
        rn_param.app_setting.num_attr = 1;
        rn_param.app_setting.attrs[0].attr_id = ESP_AVRC_PS_REPEAT_MODE;
        rn_param.app_setting.attrs[0].attr_val = s_tg_repeat_mode;
        break;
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
    if (status == ESP_AVRC_PLAYBACK_PLAYING) {
        tg_pos_arm();
    } else {
        tg_pos_disarm();
    }
}

static bool tg_attrs_supported(uint8_t num_attr, const uint8_t *attr_ids)
{
    if (num_attr == 0) {
        return false;
    }
    for (uint8_t i = 0; i < num_attr; i++) {
        if (attr_ids[i] != ESP_AVRC_PS_REPEAT_MODE) {
            return false;
        }
    }
    return true;
}

static void tg_send_value_text(esp_avrc_conn_hdl_t conn_hdl, uint16_t trans_id,
                               uint8_t attr_id, uint8_t num_val, const uint8_t *val_ids)
{
    if (attr_id != ESP_AVRC_PS_REPEAT_MODE || num_val == 0 || num_val > 3) {
        esp_avrc_tg_send_meta_reject(conn_hdl, trans_id, ESP_AVRC_META_STS_BAD_PARAM);
        return;
    }
    static const char txt_off[] = "Off";
    static const char txt_single[] = "Single";
    static const char txt_all[] = "All";

    esp_avrc_app_setting_text_t texts[3];
    for (uint8_t i = 0; i < num_val; i++) {
        texts[i].id = val_ids[i];
        texts[i].charset = ESP_AVRC_CHARSET_UTF8;
        if (val_ids[i] == ESP_AVRC_PS_REPEAT_OFF) {
            texts[i].len = sizeof(txt_off) - 1;
            texts[i].p_text = (const uint8_t *)txt_off;
        } else if (val_ids[i] == ESP_AVRC_PS_REPEAT_SINGLE) {
            texts[i].len = sizeof(txt_single) - 1;
            texts[i].p_text = (const uint8_t *)txt_single;
        } else if (val_ids[i] == ESP_AVRC_PS_REPEAT_GROUP) {
            texts[i].len = sizeof(txt_all) - 1;
            texts[i].p_text = (const uint8_t *)txt_all;
        } else {
            esp_avrc_tg_send_meta_reject(conn_hdl, trans_id, ESP_AVRC_META_STS_BAD_PARAM);
            return;
        }
    }
    esp_avrc_tg_send_app_value_text_rsp(conn_hdl, trans_id, num_val, texts);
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

static bool has_manual_overrides(const bt_player_codec_cfg_t *cfg)
{
    return cfg->sample_rate != BT_PLAYER_SR_AUTO ||
           cfg->ch_mode != BT_PLAYER_CH_AUTO ||
           (cfg->codec_pref == BT_PLAYER_CODEC_PREF_SBC && cfg->sbc_bp != BT_PLAYER_BP_AUTO);
}

static void apply_pref_mcc(esp_a2d_conn_hdl_t conn_hdl, const bt_player_codec_cfg_t *cfg)
{
    esp_a2d_mcc_t pref = {0};

    if (cfg->codec_pref == BT_PLAYER_CODEC_PREF_AAC) {
        pref.type = ESP_A2D_MCT_M24;
        pref.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
        pref.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC;
        pref.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
        pref.cie.m24_info.samp_freq2 = 0;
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
            if (cfg->sample_rate == BT_PLAYER_SR_AUTO) {
                if (caps->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) {
                    pref.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
                    pref.cie.m24_info.samp_freq2 = 0;
                } else if (caps->samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) {
                    pref.cie.m24_info.samp_freq1 = 0;
                    pref.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
                }
            }
            if (cfg->ch_mode == BT_PLAYER_CH_AUTO) {
                pref.cie.m24_info.ch = (caps->ch & ESP_A2D_M24_CIE_CH_2) ? ESP_A2D_M24_CIE_CH_2 : ESP_A2D_M24_CIE_CH_1;
            }
        }

        if (cfg->sample_rate == BT_PLAYER_SR_44K) {
            pref.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
            pref.cie.m24_info.samp_freq2 = 0;
        } else if (cfg->sample_rate == BT_PLAYER_SR_48K) {
            pref.cie.m24_info.samp_freq1 = 0;
            pref.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
        }

        if (cfg->ch_mode == BT_PLAYER_CH_MONO) {
            pref.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_1;
        } else if (cfg->ch_mode == BT_PLAYER_CH_STEREO || cfg->ch_mode == BT_PLAYER_CH_JOINT_STEREO) {
            pref.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_2;
        }

        esp_err_t ret = esp_a2d_source_set_pref_mcc(conn_hdl, &pref);
        ESP_LOGI(BT_A2D_TAG, "Set pref AAC result: %s", esp_err_to_name(ret));
        bt_evt_log_add(BT_EVT_CAT_A2DP, ret == ESP_OK ? BT_EVT_LVL_INFO : BT_EVT_LVL_ERR,
                       "SET_PREF AAC ret=%d", ret);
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
            if (cfg->sample_rate == BT_PLAYER_SR_AUTO) {
                if (caps->samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
                    pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_44K;
                } else if (caps->samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
                    pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K;
                }
            }
            if (cfg->ch_mode == BT_PLAYER_CH_AUTO) {
                if (caps->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO) {
                    pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
                } else if (caps->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_STEREO) {
                    pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_STEREO;
                } else {
                    pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO;
                }
            }
            if (cfg->sbc_bp == BT_PLAYER_BP_AUTO) {
                pref.cie.sbc_info.min_bitpool = caps->min_bitpool >= 2 ? caps->min_bitpool : 2;
                pref.cie.sbc_info.max_bitpool = caps->max_bitpool <= 53 ? caps->max_bitpool : 53;
            }
        }

        if (cfg->sample_rate == BT_PLAYER_SR_44K) {
            pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_44K;
        } else if (cfg->sample_rate == BT_PLAYER_SR_48K) {
            pref.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K;
        }

        if (cfg->ch_mode == BT_PLAYER_CH_JOINT_STEREO) {
            pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
        } else if (cfg->ch_mode == BT_PLAYER_CH_STEREO) {
            pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_STEREO;
        } else if (cfg->ch_mode == BT_PLAYER_CH_MONO) {
            pref.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO;
        }

        if (cfg->sbc_bp == BT_PLAYER_BP_2_35) {
            pref.cie.sbc_info.min_bitpool = 2;
            pref.cie.sbc_info.max_bitpool = 35;
        } else if (cfg->sbc_bp == BT_PLAYER_BP_2_53) {
            pref.cie.sbc_info.min_bitpool = 2;
            pref.cie.sbc_info.max_bitpool = 53;
        }

        esp_err_t ret = esp_a2d_source_set_pref_mcc(conn_hdl, &pref);
        ESP_LOGI(BT_A2D_TAG, "Set pref SBC result: %s (sf=0x%x ch=0x%x bp=%u..%u)",
                 esp_err_to_name(ret), pref.cie.sbc_info.samp_freq, pref.cie.sbc_info.ch_mode,
                 pref.cie.sbc_info.min_bitpool, pref.cie.sbc_info.max_bitpool);
        bt_evt_log_add(BT_EVT_CAT_A2DP, ret == ESP_OK ? BT_EVT_LVL_INFO : BT_EVT_LVL_ERR,
                       "SET_PREF SBC bp=%u..%u r=%d",
                       pref.cie.sbc_info.min_bitpool, pref.cie.sbc_info.max_bitpool, ret);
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
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_INFO, "CONN OK mtu=%u", s_a2dp_audio_mtu);
            char peer_name[BT_GAP_NAME_LEN];
            if (bt_gap_lookup_name(s_peer_bda, peer_name, sizeof(peer_name))) {
                bt_gap_save_name(s_peer_bda, peer_name);
            }
            s_media_started = false;
            s_pending_reconfig_after_suspend = false;
            bool need_reconfig = has_manual_overrides(&s_codec_cfg) ||
                                 (s_codec_cfg.codec_pref == BT_PLAYER_CODEC_PREF_SBC && s_codec_type != ESP_A2D_MCT_SBC) ||
                                 (s_codec_cfg.codec_pref == BT_PLAYER_CODEC_PREF_AAC && s_codec_type != ESP_A2D_MCT_M24);
            if (need_reconfig) {
                s_pending_start_after_reconfig = true;
                apply_pref_mcc(s_a2dp_hdl, &s_codec_cfg);
            } else {
                s_pending_start_after_reconfig = false;
                esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            encode_task_stop();
            encode_task_set_stream_config(NULL);
            bt_evt_log_add(BT_EVT_CAT_A2DP,
                           a2d->conn_stat.disc_rsn == ESP_A2D_DISC_RSN_NORMAL ? BT_EVT_LVL_INFO : BT_EVT_LVL_WARN,
                           "DISC rsn=%d", a2d->conn_stat.disc_rsn);
            s_a2dp_state = BT_PLAYER_A2DP_DISCONNECTED;
            s_a2dp_hdl = ESP_A2D_INVALID_CONN_HDL;
            s_a2dp_audio_mtu = 0;
            s_media_started = false;
            s_has_codec_caps = false;
            s_sink_supports_aac = false;
            s_sink_supports_sbc = false;
            s_pending_start_after_reconfig = false;
            s_pending_reconfig_after_suspend = false;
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
            s_pending_reconfig_after_suspend = false;
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_INFO, "CONNECTING %s", bda_str);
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
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_INFO, "CFG SBC sf=%x ch=%x bp=%u..%u",
                           s_sbc_samp_freq, s_sbc_ch_mode, s_sbc_min_bitpool, s_sbc_max_bitpool);
        } else if (mcc->type == ESP_A2D_MCT_M24) {
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_INFO, "CFG AAC sf=%x/%x ch=%x",
                           mcc->cie.m24_info.samp_freq1, mcc->cie.m24_info.samp_freq2, mcc->cie.m24_info.ch);
        } else {
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_WARN, "CFG OTHER type=%d", mcc->type);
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
        bt_evt_log_add(BT_EVT_CAT_A2DP,
                       a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS ? BT_EVT_LVL_INFO : BT_EVT_LVL_ERR,
                       "MEDIA_ACK cmd=%d st=%d", a2d->media_ctrl_stat.cmd, a2d->media_ctrl_stat.status);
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
                bt_evt_log_add(BT_EVT_CAT_ENC, BT_EVT_LVL_ERR, "ENC launch fail");
            }
            tg_set_play_status(ESP_AVRC_PLAYBACK_PLAYING);
        } else if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND &&
                   a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            s_media_started = false;
            encode_task_stop();
            player_pause();
            tg_set_play_status(ESP_AVRC_PLAYBACK_PAUSED);
            if (s_pending_reconfig_after_suspend && s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
                s_pending_reconfig_after_suspend = false;
                apply_pref_mcc(s_a2dp_hdl, &s_codec_cfg);
            }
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
        bt_evt_log_add(BT_EVT_CAT_A2DP,
                       a2d->a2d_set_pref_mcc_stat.set_status == 0 ? BT_EVT_LVL_INFO : BT_EVT_LVL_ERR,
                       "RECFG st=%d", a2d->a2d_set_pref_mcc_stat.set_status);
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
        bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_INFO, "CT %s", rc->conn_stat.connected ? "CONN" : "DISC");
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
        bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_INFO, "TG %s", rc->conn_stat.connected ? "CONN" : "DISC");
        s_avrc_tg_connected = rc->conn_stat.connected;
        if (!rc->conn_stat.connected) {
            s_tg_rn_registered.bits = 0;
            s_tg_pos_interval_s = 0xFFFFFFFFU;
            tg_pos_disarm();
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
            bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_INFO, "PSTH key=0x%02x", rc->psth_cmd.key_code);
            if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_PLAY) {
                bt_player_media_start();
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_PAUSE ||
                       rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_STOP) {
                bt_player_media_suspend();
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_FORWARD) {
                player_next();
            } else if (rc->psth_cmd.key_code == ESP_AVRC_PT_CMD_BACKWARD) {
                player_prev();
            }
        }
        break;

    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT: event_id=%d param=0x%" PRIx32,
                 rc->reg_ntf.event_id, rc->reg_ntf.event_parameter);
        bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_INFO, "RN_REG id=%d p=%" PRIu32,
                       rc->reg_ntf.event_id, rc->reg_ntf.event_parameter);
        if (rc->reg_ntf.event_id == ESP_AVRC_RN_PLAY_POS_CHANGED) {
            s_tg_pos_interval_s = rc->reg_ntf.event_parameter;
        }
        tg_notify(rc->reg_ntf.event_id, ESP_AVRC_RN_RSP_INTERIM);
        if (rc->reg_ntf.event_id == ESP_AVRC_RN_PLAY_POS_CHANGED) {
            tg_pos_arm();
        }
        break;

    case ESP_AVRC_TG_SET_PLAYER_APP_VALUE_EVT: {
        bool valid = (rc->set_app_value.num_val > 0);
        uint8_t new_repeat = s_tg_repeat_mode;
        player_repeat_t rep = PLAYER_REPEAT_ALL;

        for (int i = 0; i < rc->set_app_value.num_val; i++) {
            const esp_avrc_set_app_value_param_t *val = &rc->set_app_value.vals[i];
            ESP_LOGI(BT_RC_TG_TAG, "ESP_AVRC_TG_SET_PLAYER_APP_VALUE_EVT: attr=%d val=%d",
                     val->attr_id, val->attr_val);
            if (val->attr_id != ESP_AVRC_PS_REPEAT_MODE || !avrc_repeat_to_player(val->attr_val, &rep)) {
                valid = false;
                break;
            }
            new_repeat = val->attr_val;
        }
        if (!valid) {
            bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_WARN, "APP_SET bad param");
            esp_avrc_tg_send_meta_reject(rc->set_app_value.conn_hdl, rc->set_app_value.trans_id,
                                         ESP_AVRC_META_STS_BAD_PARAM);
            break;
        }
        esp_avrc_tg_send_set_app_value_rsp(rc->set_app_value.conn_hdl, rc->set_app_value.trans_id);
        bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_INFO, "APP_SET rep=%u", new_repeat);
        if (new_repeat != s_tg_repeat_mode) {
            s_tg_repeat_mode = new_repeat;
            player_set_repeat(rep);
            tg_notify(ESP_AVRC_RN_APP_SETTING_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
        }
        break;
    }

    case ESP_AVRC_TG_LIST_PLAYER_APP_ATTR_EVT: {
        uint8_t attr_ids[] = {ESP_AVRC_PS_REPEAT_MODE};
        esp_avrc_tg_send_list_app_attr_rsp(rc->list_app_attr.conn_hdl, rc->list_app_attr.trans_id,
                                           sizeof(attr_ids), attr_ids);
        break;
    }

    case ESP_AVRC_TG_LIST_PLAYER_APP_VALUES_EVT: {
        if (rc->list_app_values.attr_id != ESP_AVRC_PS_REPEAT_MODE) {
            esp_avrc_tg_send_meta_reject(rc->list_app_values.conn_hdl, rc->list_app_values.trans_id,
                                         ESP_AVRC_META_STS_BAD_PARAM);
            break;
        }
        uint8_t val_ids[] = {
            ESP_AVRC_PS_REPEAT_OFF,
            ESP_AVRC_PS_REPEAT_SINGLE,
            ESP_AVRC_PS_REPEAT_GROUP,
        };
        esp_avrc_tg_send_list_app_values_rsp(rc->list_app_values.conn_hdl, rc->list_app_values.trans_id,
                                             sizeof(val_ids), val_ids);
        break;
    }

    case ESP_AVRC_TG_GET_CUR_PLAYER_APP_VALUE_EVT: {
        if (!tg_attrs_supported(rc->get_cur_app_value.num_attr, rc->get_cur_app_value.attr_ids)) {
            esp_avrc_tg_send_meta_reject(rc->get_cur_app_value.conn_hdl, rc->get_cur_app_value.trans_id,
                                         ESP_AVRC_META_STS_BAD_PARAM);
            break;
        }
        esp_avrc_set_app_value_param_t val = {
            .attr_id = ESP_AVRC_PS_REPEAT_MODE,
            .attr_val = s_tg_repeat_mode,
        };
        esp_avrc_tg_send_cur_app_value_rsp(rc->get_cur_app_value.conn_hdl, rc->get_cur_app_value.trans_id, 1, &val);
        break;
    }

    case ESP_AVRC_TG_GET_PLAYER_APP_ATTR_TEXT_EVT: {
        if (!tg_attrs_supported(rc->get_app_attr_text.num_attr, rc->get_app_attr_text.attr_ids)) {
            esp_avrc_tg_send_meta_reject(rc->get_app_attr_text.conn_hdl, rc->get_app_attr_text.trans_id,
                                         ESP_AVRC_META_STS_BAD_PARAM);
            break;
        }
        static const char repeat_text[] = "Repeat";
        esp_avrc_app_setting_text_t text = {
            .id = ESP_AVRC_PS_REPEAT_MODE,
            .charset = ESP_AVRC_CHARSET_UTF8,
            .len = sizeof(repeat_text) - 1,
            .p_text = (const uint8_t *)repeat_text,
        };
        esp_avrc_tg_send_app_attr_text_rsp(rc->get_app_attr_text.conn_hdl, rc->get_app_attr_text.trans_id, 1, &text);
        break;
    }

    case ESP_AVRC_TG_GET_PLAYER_APP_VALUE_TEXT_EVT:
        tg_send_value_text(rc->get_app_value_text.conn_hdl, rc->get_app_value_text.trans_id,
                           rc->get_app_value_text.attr_id, rc->get_app_value_text.num_val,
                           rc->get_app_value_text.val_ids);
        break;

    case ESP_AVRC_TG_INFORM_DISPLAY_CHARSET_EVT:
        ESP_LOGI(BT_RC_TG_TAG, "AVRCP CT supports %d charsets", rc->inform_charset.num_charset);
        break;

    case ESP_AVRC_TG_GET_PLAY_STATUS_EVT: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        esp_avrc_tg_send_play_status_rsp(rc->get_play_status.conn_hdl, rc->get_play_status.trans_id,
                                         pinfo.duration_ms, pinfo.position_ms, s_tg_play_status);
        break;
    }

    case ESP_AVRC_TG_GET_ELEM_ATTR_EVT: {
        player_info_t pinfo;
        player_get_info(&pinfo);
        const char *title = (pinfo.track && pinfo.track->title) ? pinfo.track->title : "Masaico Audio";
        const char *artist = (pinfo.track && pinfo.track->artist) ? pinfo.track->artist : "Masaico";
        const char *album = (pinfo.track && pinfo.track->album) ? pinfo.track->album : "A2DP Test";
        const char *genre = (pinfo.track && pinfo.track->genre) ? pinfo.track->genre : "Music";
        char track_num_str[12];
        char num_tracks_str[12];
        char dur_str[16];
        snprintf(track_num_str, sizeof(track_num_str), "%d", pinfo.index + 1);
        snprintf(num_tracks_str, sizeof(num_tracks_str), "%d", pinfo.count);
        snprintf(dur_str, sizeof(dur_str), "%" PRIu32, pinfo.duration_ms);

        const char *vals[7] = {
            title,
            artist,
            album,
            track_num_str,
            num_tracks_str,
            genre,
            dur_str,
        };
        esp_avrc_tg_elem_attr_t attrs[ESP_AVRC_MD_ATTR_MAX_NUM];
        uint8_t num = 0;
        uint8_t total = (rc->get_elem_attr.num_attr == 0) ? 7 : rc->get_elem_attr.num_attr;
        for (uint8_t i = 0; i < total && num < ESP_AVRC_MD_ATTR_MAX_NUM; i++) {
            uint32_t attr_id = (rc->get_elem_attr.num_attr == 0) ? (uint32_t)(i + 1) : rc->get_elem_attr.attr_ids[i];
            if (attr_id < 1 || attr_id > 7) {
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
        if (rc->meta_rsp_stat.status != ESP_AVRC_TG_RSP_ACCEPTED) {
            ESP_LOGW(BT_RC_TG_TAG, "meta rsp status=%d cmd_evt=%d",
                     rc->meta_rsp_stat.status, rc->meta_rsp_stat.cmd_evt);
            bt_evt_log_add(BT_EVT_CAT_AVRC, BT_EVT_LVL_WARN, "META_RSP st=%d cmd=%d",
                           rc->meta_rsp_stat.status, rc->meta_rsp_stat.cmd_evt);
        }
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
    /* Marshal onto BT app task so AVRCP notifications are always serialized */
    bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_PLAYER_NOTIFY, &evt, sizeof(evt), NULL, NULL);
}

static void bt_player_hdl_evt(uint16_t event, void *p_param)
{
    switch (event) {
    case BT_EVT_STACK_UP: {
        bt_gap_on_stack_up();
        bt_gap_set_inquiry_stopped_cb(on_inquiry_stopped);
        player_set_event_cb(on_player_evt);

        player_info_t pinfo;
        player_get_info(&pinfo);
        s_tg_repeat_mode = player_repeat_to_avrc(pinfo.repeat);

        esp_avrc_ct_init();
        esp_avrc_ct_register_callback(rc_ct_cb);

        esp_avrc_tg_cfg_t tg_cfg = ESP_AVRC_TG_CFG_DEFAULT();
        tg_cfg.app_settings = true;
        esp_avrc_tg_init_with_cfg(&tg_cfg);
        esp_avrc_tg_register_callback(rc_tg_cb);

        esp_avrc_rn_evt_cap_mask_t evt_set = {0};
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_PLAY_STATUS_CHANGE);
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_TRACK_CHANGE);
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_PLAY_POS_CHANGED);
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_APP_SETTING_CHANGE);
        esp_avrc_tg_set_rn_evt_cap(&evt_set);

        esp_a2d_source_init();
        esp_a2d_register_callback(a2dp_cb);

        ESP_LOGI(BT_PLAYER_TAG, "BT stack up; ready for scan/connect");
        bt_evt_log_add(BT_EVT_CAT_SYS, BT_EVT_LVL_INFO, "BT stack ready");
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
            bt_evt_log_add(BT_EVT_CAT_A2DP, BT_EVT_LVL_ERR, "CONN FAIL err=%d", err);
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
    case BT_EVT_APPLY_CODEC_CFG_REQ: {
        const codec_cfg_req_t *req = (const codec_cfg_req_t *)p_param;
        s_codec_cfg = req->cfg;
        ESP_LOGI(BT_PLAYER_TAG, "Codec cfg updated: codec=%d sr=%d ch=%d bp=%d reconfig=%d",
                 s_codec_cfg.codec_pref, s_codec_cfg.sample_rate, s_codec_cfg.ch_mode,
                 s_codec_cfg.sbc_bp, req->reconfig_now ? 1 : 0);
        if (req->reconfig_now && s_a2dp_state == BT_PLAYER_A2DP_CONNECTED &&
            s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
            if (s_media_started) {
                s_pending_reconfig_after_suspend = true;
                s_pending_start_after_reconfig = true;
                encode_task_stop();
                esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_SUSPEND);
            } else {
                s_pending_start_after_reconfig = false;
                apply_pref_mcc(s_a2dp_hdl, &s_codec_cfg);
            }
        }
        break;
    }
    case BT_EVT_TG_POS_DUE:
        if (s_tg_play_status == ESP_AVRC_PLAYBACK_PLAYING &&
            esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_tg_rn_registered,
                                               ESP_AVRC_RN_PLAY_POS_CHANGED)) {
            tg_notify(ESP_AVRC_RN_PLAY_POS_CHANGED, ESP_AVRC_RN_RSP_CHANGED);
        }
        break;
    case BT_EVT_PLAYER_NOTIFY: {
        player_evt_t pevt = *(const player_evt_t *)p_param;
        if (pevt == PLAYER_EVT_TRACK) {
            tg_notify(ESP_AVRC_RN_TRACK_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
            tg_notify(ESP_AVRC_RN_PLAY_POS_CHANGED, ESP_AVRC_RN_RSP_CHANGED);
        } else if (pevt == PLAYER_EVT_POS_WRAP) {
            tg_notify(ESP_AVRC_RN_PLAY_POS_CHANGED, ESP_AVRC_RN_RSP_CHANGED);
        } else if (pevt == PLAYER_EVT_REPEAT) {
            player_info_t pinfo;
            player_get_info(&pinfo);
            uint8_t avrc_rep = player_repeat_to_avrc(pinfo.repeat);
            if (avrc_rep != s_tg_repeat_mode) {
                s_tg_repeat_mode = avrc_rep;
                tg_notify(ESP_AVRC_RN_APP_SETTING_CHANGE, ESP_AVRC_RN_RSP_CHANGED);
            }
        } else if (pevt == PLAYER_EVT_STOPPED) {
            if (s_media_started && s_a2dp_hdl != ESP_A2D_INVALID_CONN_HDL) {
                encode_task_stop();
                esp_a2d_media_ctrl_by_handle(s_a2dp_hdl, ESP_A2D_MEDIA_CTRL_SUSPEND);
            }
            tg_set_play_status(ESP_AVRC_PLAYBACK_STOPPED);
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
    bt_player_codec_cfg_t cfg = s_codec_cfg;
    cfg.codec_pref = pref;
    bt_player_apply_codec_cfg(&cfg, false);
}

bt_player_codec_pref_t bt_player_get_codec_pref(void)
{
    return s_codec_cfg.codec_pref;
}

bool bt_player_apply_codec_cfg(const bt_player_codec_cfg_t *cfg, bool reconfig_now)
{
    if (!cfg) {
        return false;
    }
    codec_cfg_req_t req = {
        .cfg = *cfg,
        .reconfig_now = reconfig_now,
    };
    return bt_app_work_dispatch(bt_player_hdl_evt, BT_EVT_APPLY_CODEC_CFG_REQ,
                                &req, sizeof(req), NULL, NULL);
}

void bt_player_get_codec_cfg(bt_player_codec_cfg_t *out)
{
    if (out) {
        *out = s_codec_cfg;
    }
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
    out->tg_repeat_mode = s_tg_repeat_mode;
    out->a2dp_audio_mtu = s_a2dp_audio_mtu;
    out->sink_delay_100us = s_sink_delay_100us;
    out->codec_pref = s_codec_cfg.codec_pref;
    out->codec_cfg = s_codec_cfg;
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
    encode_stats_t est;
    encode_task_get_stats(&est);
    bt_gap_addr_to_str(s_peer_bda, bda_str, sizeof(bda_str));
    printf("A2DP: state=%d hdl=%u media=%s mtu=%u peer=%s\n",
           s_a2dp_state, s_a2dp_hdl, s_media_started ? "STARTED" : "IDLE", s_a2dp_audio_mtu, bda_str);
    printf("Link: br=%" PRIu32 "/%" PRIu32 "kbps fpp=%u intv=%.1f/%.1f/%.1fms sent=%" PRIu32 " retry=%" PRIu32 " ovf=%" PRIu32 "\n",
           est.negotiated_bitrate_kbps, est.actual_bitrate_kbps, est.frames_per_pkt,
           est.avg_interval_us / 1000.0, est.max_interval_us / 1000.0, est.target_interval_us / 1000.0,
           est.tx_pkts_sent, est.tx_queue_retries, est.tx_queue_overflows);
    printf("AVRCP: connected=%d hdl=%u peer_rn_cap=0x%x vol=%u rep=%u\n",
           s_avrc_connected ? 1 : 0, s_avrc_hdl, s_avrc_peer_rn_cap.bits, s_volume, s_tg_repeat_mode);
}
