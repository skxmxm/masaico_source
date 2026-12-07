/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "esp_a2dp_api.h"
#include "esp_aac_enc.h"
#include "esp_audio_enc.h"
#include "esp_log.h"
#include "esp_sbc_enc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "encode_task.h"
#include "player.h"

#define ENCODE_TAG "BT_ENC_TASK"

#define SEND_RETRY_DELAY_MS    2U
#define SEND_RETRY_MAX         10U
#define MTU_OVERHEAD_BYTES     20U
#define STREAM_TASK_STACK      (6 * 1024)
#define STREAM_TASK_PRIO       10
#define STREAM_STOP_WAIT_MS    3000U

typedef struct {
    esp_audio_enc_handle_t enc_hdl;
    esp_a2d_mct_t codec_type;
    uint8_t *pcm;
    uint8_t *out;
    int inbuf_sz;
    int outbuf_sz;
    int sample_rate_hz;
    int channel_count;
    uint32_t samples_per_frame;
    uint64_t frame_us;
    uint64_t next_frame_us;
    uint32_t rtp_ts;
} stream_ctx_t;

static esp_a2d_conn_hdl_t s_conn_hdl = ESP_A2D_INVALID_CONN_HDL;
static uint16_t s_audio_mtu;
static esp_a2d_mcc_t s_stream_mcc;
static bool s_stream_mcc_valid;
static volatile bool s_stream_run;
static TaskHandle_t s_stream_task;
static bool s_enc_registered;

static bool m24_sample_rate_hz(const esp_a2d_cie_m24_t *m24, int *out_hz)
{
    if (m24->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) {
        *out_hz = 44100;
        return true;
    }
    if (m24->samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) {
        *out_hz = 48000;
        return true;
    }
    if (m24->samp_freq1 & ESP_A2D_M24_CIE_SF1_32K) {
        *out_hz = 32000;
        return true;
    }
    if (m24->samp_freq1 & ESP_A2D_M24_CIE_SF1_16K) {
        *out_hz = 16000;
        return true;
    }
    return false;
}

static bool m24_channel(const esp_a2d_cie_m24_t *m24, int *out_ch)
{
    if (m24->ch & ESP_A2D_M24_CIE_CH_2) {
        *out_ch = ESP_AUDIO_DUAL;
        return true;
    }
    if (m24->ch & ESP_A2D_M24_CIE_CH_1) {
        *out_ch = ESP_AUDIO_MONO;
        return true;
    }
    return false;
}

static uint32_t m24_bitrate_bps(const esp_a2d_cie_m24_t *m24)
{
    return (((uint32_t)(m24->br1 & ESP_A2D_M24_CIE_BR1_MSK)) << 16) |
           (((uint32_t)(m24->br2 & ESP_A2D_M24_CIE_BR2_MSK)) << 8) |
           (uint32_t)(m24->br3 & ESP_A2D_M24_CIE_BR3_MSK);
}

static void build_aac_config(esp_aac_enc_config_t *aac_cfg)
{
    *aac_cfg = (esp_aac_enc_config_t){
        .sample_rate = 44100,
        .channel = ESP_AUDIO_DUAL,
        .bits_per_sample = ESP_AUDIO_BIT16,
        .bitrate = 128000,
        .adts_used = false,
    };

    if (!s_stream_mcc_valid || s_stream_mcc.type != ESP_A2D_MCT_M24) {
        return;
    }

    const esp_a2d_cie_m24_t *m24 = &s_stream_mcc.cie.m24_info;
    int sr = 0, ch = 0;
    if (m24_sample_rate_hz(m24, &sr)) {
        aac_cfg->sample_rate = sr;
    }
    if (m24_channel(m24, &ch)) {
        aac_cfg->channel = ch;
    }
    uint32_t br = m24_bitrate_bps(m24);
    bool vbr = (m24->vbr & ESP_A2D_M24_CIE_VBR_SUPPORT) != 0;
    if (br > 0) {
        aac_cfg->bitrate = (int)br;
    } else if (vbr) {
        aac_cfg->bitrate = 0;
    }
}

static void build_sbc_config(esp_sbc_enc_config_t *sbc_cfg)
{
    *sbc_cfg = (esp_sbc_enc_config_t)ESP_SBC_STD_ENC_CONFIG_DEFAULT();
    sbc_cfg->sample_rate = 44100;
    sbc_cfg->ch_mode = ESP_SBC_CH_MODE_JOINT_STEREO;
    sbc_cfg->allocation_method = ESP_SBC_ALLOC_LOUDNESS;
    sbc_cfg->bitpool = 35;
    sbc_cfg->block_length = 16;
    sbc_cfg->sub_bands_num = 8;

    if (!s_stream_mcc_valid || s_stream_mcc.type != ESP_A2D_MCT_SBC) {
        return;
    }

    const esp_a2d_cie_sbc_t *sbc = &s_stream_mcc.cie.sbc_info;
    if (sbc->samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
        sbc_cfg->sample_rate = 44100;
    } else if (sbc->samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
        sbc_cfg->sample_rate = 48000;
    } else if (sbc->samp_freq & ESP_A2D_SBC_CIE_SF_32K) {
        sbc_cfg->sample_rate = 32000;
    } else if (sbc->samp_freq & ESP_A2D_SBC_CIE_SF_16K) {
        sbc_cfg->sample_rate = 16000;
    }

    if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO) {
        sbc_cfg->ch_mode = ESP_SBC_CH_MODE_JOINT_STEREO;
    } else if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_STEREO) {
        sbc_cfg->ch_mode = ESP_SBC_CH_MODE_STEREO;
    } else if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL) {
        sbc_cfg->ch_mode = ESP_SBC_CH_MODE_DUAL;
    } else if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) {
        sbc_cfg->ch_mode = ESP_SBC_CH_MODE_MONO;
    }

    if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_16) {
        sbc_cfg->block_length = 16;
    } else if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_12) {
        sbc_cfg->block_length = 12;
    } else if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_8) {
        sbc_cfg->block_length = 8;
    } else if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_4) {
        sbc_cfg->block_length = 4;
    }

    sbc_cfg->sub_bands_num = (sbc->num_subbands & ESP_A2D_SBC_CIE_NUM_SUBBANDS_8) ? 8 : 4;
    sbc_cfg->allocation_method = (sbc->alloc_mthd & ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS)
                                     ? ESP_SBC_ALLOC_LOUDNESS
                                     : ESP_SBC_ALLOC_SNR;
    if (sbc->max_bitpool >= sbc->min_bitpool && sbc->max_bitpool >= 2) {
        uint16_t bp = sbc->max_bitpool;
        if (bp > 53) {
            bp = 53;
        }
        sbc_cfg->bitpool = bp;
    }
}

static bool register_encoders(void)
{
    if (s_enc_registered) {
        return true;
    }
    if (esp_aac_enc_register() != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(ENCODE_TAG, "esp_aac_enc_register failed");
        return false;
    }
    if (esp_sbc_enc_register() != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(ENCODE_TAG, "esp_sbc_enc_register failed");
        return false;
    }
    s_enc_registered = true;
    return true;
}

static bool open_encoder(stream_ctx_t *ctx)
{
    static esp_aac_enc_config_t aac_cfg;
    static esp_sbc_enc_config_t sbc_cfg;
    esp_audio_enc_config_t enc_cfg = {0};
    esp_audio_enc_handle_t enc_hdl = NULL;
    esp_audio_enc_info_t enc_info = {0};

    if (!register_encoders()) {
        return false;
    }

    ctx->codec_type = s_stream_mcc_valid ? s_stream_mcc.type : ESP_A2D_MCT_SBC;
    if (ctx->codec_type == ESP_A2D_MCT_M24) {
        build_aac_config(&aac_cfg);
        enc_cfg.type = ESP_AUDIO_TYPE_AAC;
        enc_cfg.cfg = &aac_cfg;
        enc_cfg.cfg_sz = sizeof(aac_cfg);
    } else {
        build_sbc_config(&sbc_cfg);
        enc_cfg.type = ESP_AUDIO_TYPE_SBC;
        enc_cfg.cfg = &sbc_cfg;
        enc_cfg.cfg_sz = sizeof(sbc_cfg);
    }

    if (esp_audio_enc_open(&enc_cfg, &enc_hdl) != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(ENCODE_TAG, "esp_audio_enc_open failed (type=%d)", ctx->codec_type);
        return false;
    }

    esp_audio_enc_get_frame_size(enc_hdl, &ctx->inbuf_sz, &ctx->outbuf_sz);
    esp_audio_enc_get_info(enc_hdl, &enc_info);

    ctx->enc_hdl = enc_hdl;
    ctx->channel_count = (int)enc_info.channel > 0 ? (int)enc_info.channel : 2;
    ctx->sample_rate_hz = (int)enc_info.sample_rate > 0 ? (int)enc_info.sample_rate : 44100;
    ctx->samples_per_frame = (uint32_t)(ctx->inbuf_sz / ((int)sizeof(int16_t) * ctx->channel_count));
    if (ctx->samples_per_frame == 0) {
        ctx->samples_per_frame = (ctx->codec_type == ESP_A2D_MCT_M24) ? 1024 : 128;
    }

    player_set_format(ctx->sample_rate_hz, ctx->channel_count);
    ESP_LOGI(ENCODE_TAG, "Opened %s encoder: sr=%d ch=%d in=%d out=%d",
             ctx->codec_type == ESP_A2D_MCT_M24 ? "AAC" : "SBC",
             ctx->sample_rate_hz, ctx->channel_count, ctx->inbuf_sz, ctx->outbuf_sz);
    return true;
}

static void pace_frame(stream_ctx_t *ctx)
{
    uint64_t now_us = esp_timer_get_time();
    if (ctx->next_frame_us == 0) {
        ctx->next_frame_us = now_us + ctx->frame_us;
        return;
    }
    if (now_us < ctx->next_frame_us) {
        uint32_t wait_ms = (uint32_t)((ctx->next_frame_us - now_us + 999) / 1000);
        if (wait_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(wait_ms));
        }
    } else if ((uint64_t)(now_us - ctx->next_frame_us) > ctx->frame_us * 4) {
        ctx->next_frame_us = esp_timer_get_time();
    }
    ctx->next_frame_us += ctx->frame_us;
}

static esp_err_t send_audio_frame(esp_a2d_conn_hdl_t conn_hdl, esp_a2d_audio_buff_t *audio_buff)
{
    for (unsigned retry = 0; retry < SEND_RETRY_MAX && s_stream_run; retry++) {
        esp_err_t err = esp_a2d_source_audio_data_send(conn_hdl, audio_buff);
        if (err == ESP_OK) {
            return ESP_OK;
        }
        if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_INVALID_SIZE || err == ESP_ERR_INVALID_STATE) {
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(SEND_RETRY_DELAY_MS));
    }
    return ESP_FAIL;
}

static void stream_task_fn(void *arg)
{
    stream_ctx_t ctx = {0};
    (void)arg;

    if (!open_encoder(&ctx)) {
        s_stream_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    uint16_t max_payload = s_audio_mtu > MTU_OVERHEAD_BYTES ? (uint16_t)(s_audio_mtu - MTU_OVERHEAD_BYTES) : 512;
    uint16_t frames_per_pkt = 1;
    if (ctx.codec_type == ESP_A2D_MCT_SBC && ctx.outbuf_sz > 0) {
        uint16_t fit = max_payload / (uint16_t)ctx.outbuf_sz;
        if (fit > 7) {
            fit = 7;
        }
        if (fit >= 1) {
            frames_per_pkt = fit;
        }
    }

    ctx.frame_us = ((uint64_t)ctx.samples_per_frame * frames_per_pkt * 1000000ULL) / (uint64_t)ctx.sample_rate_hz;
    if (ctx.frame_us == 0) {
        ctx.frame_us = 20000;
    }
    ctx.pcm = malloc((size_t)ctx.inbuf_sz);
    ctx.out = malloc((size_t)ctx.outbuf_sz * frames_per_pkt);
    if (!ctx.pcm || !ctx.out) {
        ESP_LOGE(ENCODE_TAG, "Buffer alloc failed");
        goto cleanup;
    }

    ESP_LOGI(ENCODE_TAG, "Stream pacing: %" PRIu64 " us/pkt, %u frames/pkt, max_payload=%u",
             ctx.frame_us, frames_per_pkt, max_payload);

    while (s_stream_run) {
        pace_frame(&ctx);
        if (!s_stream_run) {
            break;
        }

        uint16_t total_bytes = 0;
        uint16_t actual_frames = 0;
        for (uint16_t f = 0; f < frames_per_pkt && s_stream_run; f++) {
            player_fill_pcm(ctx.pcm, ctx.inbuf_sz);

            esp_audio_enc_in_frame_t in_frame = {
                .buffer = ctx.pcm,
                .len = (uint32_t)ctx.inbuf_sz,
            };
            esp_audio_enc_out_frame_t out_frame = {
                .buffer = ctx.out + total_bytes,
                .len = (uint32_t)ctx.outbuf_sz,
            };

            esp_audio_err_t enc_ret = esp_audio_enc_process(ctx.enc_hdl, &in_frame, &out_frame);
            if (enc_ret != ESP_AUDIO_ERR_OK || out_frame.encoded_bytes == 0) {
                break;
            }
            if ((uint32_t)total_bytes + out_frame.encoded_bytes > max_payload) {
                break;
            }
            total_bytes += (uint16_t)out_frame.encoded_bytes;
            actual_frames++;
        }

        if (actual_frames == 0 || total_bytes == 0) {
            continue;
        }

        esp_a2d_audio_buff_t *audio_buff = esp_a2d_audio_buff_alloc(total_bytes);
        if (!audio_buff) {
            continue;
        }
        audio_buff->data_len = total_bytes;
        audio_buff->number_frame = actual_frames;
        audio_buff->timestamp = ctx.rtp_ts;
        memcpy(audio_buff->data, ctx.out, total_bytes);

        esp_err_t err = send_audio_frame(s_conn_hdl, audio_buff);
        if (err != ESP_OK) {
            esp_a2d_audio_buff_free(audio_buff);
            if (err == ESP_ERR_INVALID_STATE) {
                break;
            }
        } else {
            ctx.rtp_ts += ctx.samples_per_frame * actual_frames;
        }
    }

cleanup:
    if (ctx.enc_hdl) {
        esp_audio_enc_close(ctx.enc_hdl);
    }
    free(ctx.pcm);
    free(ctx.out);
    s_stream_task = NULL;
    vTaskDelete(NULL);
}

void encode_task_set_a2dp_link(esp_a2d_conn_hdl_t conn_hdl, uint16_t audio_mtu)
{
    s_conn_hdl = conn_hdl;
    s_audio_mtu = audio_mtu;
}

void encode_task_set_stream_config(const esp_a2d_mcc_t *mcc)
{
    if (mcc && (mcc->type == ESP_A2D_MCT_M24 || mcc->type == ESP_A2D_MCT_SBC)) {
        s_stream_mcc = *mcc;
        s_stream_mcc_valid = true;
    } else {
        memset(&s_stream_mcc, 0, sizeof(s_stream_mcc));
        s_stream_mcc_valid = false;
    }
}

bool encode_task_has_stream_config(void)
{
    return s_stream_mcc_valid;
}

esp_err_t encode_task_launch(void)
{
    if (s_stream_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_stream_mcc_valid || s_conn_hdl == ESP_A2D_INVALID_CONN_HDL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_stream_run = true;
    if (xTaskCreate(stream_task_fn, "a2dp_enc", STREAM_TASK_STACK, NULL, STREAM_TASK_PRIO, &s_stream_task) != pdPASS) {
        s_stream_run = false;
        s_stream_task = NULL;
        return ESP_FAIL;
    }
    return ESP_OK;
}

void encode_task_stop(void)
{
    s_stream_run = false;
    for (int i = 0; i < (STREAM_STOP_WAIT_MS / 10) && s_stream_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

bool encode_task_is_running(void)
{
    return s_stream_task != NULL;
}
