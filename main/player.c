/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_audio_dec.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mp3_dec.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "bt_evt_log.h"
#include "player.h"

#define PLAYER_TAG          "PLAYER"
#define AUDIO_PART_SUBTYPE  0x80
#define AUDIO_PACK_MAGIC    "MASA"
#define AUDIO_PACK_VERSION  1U
#define MAX_PACK_TRACKS     16

#define AUDIO_CODEC_PCM       0U
#define AUDIO_CODEC_MP3       1U
#define AUDIO_CODEC_IMA_ADPCM 2U

#define MP3_PCM_BUF_BYTES     (1152 * 2 * 2) /* 1 MPEG1-L3 stereo frame = 4608 B */

typedef struct __attribute__((packed)) {
    char magic[4];
    uint32_t version;
    uint32_t track_count;
    uint32_t reserved;
} audio_pack_hdr_t;

typedef struct __attribute__((packed)) {
    char title[48];
    char artist[32];
    char album[32];
    char genre[32];
    uint32_t sample_rate;
    uint32_t channels;
    uint32_t data_offset;
    uint32_t data_len;
    uint32_t duration_ms;
    uint32_t codec;
    uint32_t reserved[2];
} audio_pack_entry_t;

typedef struct {
    char title[48];
    char artist[32];
    char album[32];
    char genre[32];
    player_track_t meta;
    uint32_t sample_rate;
    uint32_t channels;
    uint32_t data_offset;
    uint32_t data_len;
    uint32_t codec;
} track_slot_t;

static const int8_t s_ima_idx_tbl[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8,
};

static const int16_t s_ima_step_tbl[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
    34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143,
    157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658,
    724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024,
    3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
};

static const player_track_t s_empty_track = {
    .title = "No Audio Partition",
    .artist = "Mosaico Source",
    .album = "Flash audio_pack.bin",
    .genre = "None",
    .duration_ms = 0,
};

static const esp_partition_t *s_audio_part;
static track_slot_t s_tracks[MAX_PACK_TRACKS];
static int s_track_count;
static player_info_t s_info;
static void (*s_evt_cb)(player_evt_t evt);
static SemaphoreHandle_t s_lock;

/* Decoded PCM buffer in PSRAM (for PCM / IMA-ADPCM tracks) */
static int16_t *s_pcm_buf;
static uint32_t s_pcm_frames;
static uint32_t s_pcm_sr = 44100;
static uint32_t s_pcm_ch = 2;

/* Streaming MP3 decoder state (for MP3 tracks) */
static uint8_t *s_mp3_buf;
static uint32_t s_mp3_len;
static uint32_t s_mp3_off;
static void *s_mp3_dec;
static int16_t s_mp3_pcm[MP3_PCM_BUF_BYTES / sizeof(int16_t)];
static uint32_t s_mp3_pcm_frames;
static uint64_t s_mp3_total_frames;

static uint32_t s_active_codec = AUDIO_CODEC_PCM;
static int s_loaded_index = -1;

/* 32.32 fixed-point source frame cursor for linear resampling */
static uint64_t s_src_pos_fp;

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

static void free_active_buffers_locked(void)
{
    if (s_pcm_buf) {
        heap_caps_free(s_pcm_buf);
        s_pcm_buf = NULL;
    }
    if (s_mp3_buf) {
        heap_caps_free(s_mp3_buf);
        s_mp3_buf = NULL;
    }
    if (s_mp3_dec) {
        esp_mp3_dec_close(s_mp3_dec);
        s_mp3_dec = NULL;
    }
    s_pcm_frames = 0;
    s_mp3_len = 0;
    s_mp3_off = 0;
    s_mp3_pcm_frames = 0;
    s_mp3_total_frames = 0;
    s_loaded_index = -1;
}

static uint32_t skip_id3v2_header(const uint8_t *buf, uint32_t len)
{
    if (len >= 10 && buf[0] == 'I' && buf[1] == 'D' && buf[2] == '3') {
        uint32_t sz = ((uint32_t)(buf[6] & 0x7F) << 21) |
                      ((uint32_t)(buf[7] & 0x7F) << 14) |
                      ((uint32_t)(buf[8] & 0x7F) << 7) |
                      ((uint32_t)(buf[9] & 0x7F));
        uint32_t off = 10 + sz;
        return (off < len) ? off : 0;
    }
    return 0;
}

static inline int16_t ima_decode_nibble(uint8_t nibble, int32_t *pred, int *idx)
{
    int step = s_ima_step_tbl[*idx];
    int diff = step >> 3;
    if (nibble & 4) diff += step;
    if (nibble & 2) diff += step >> 1;
    if (nibble & 1) diff += step >> 2;
    *pred = (nibble & 8) ? (*pred - diff) : (*pred + diff);
    if (*pred > 32767) *pred = 32767;
    else if (*pred < -32768) *pred = -32768;
    *idx += s_ima_idx_tbl[nibble & 0x0F];
    if (*idx < 0) *idx = 0;
    else if (*idx > 88) *idx = 88;
    return (int16_t)(*pred);
}

static bool load_track_locked(int index)
{
    if (!s_audio_part || index < 0 || index >= s_track_count) {
        return false;
    }
    if (s_loaded_index == index) {
        if (s_active_codec == AUDIO_CODEC_MP3 && s_mp3_buf && s_mp3_dec) {
            s_mp3_off = skip_id3v2_header(s_mp3_buf, s_mp3_len);
            s_mp3_pcm_frames = 0;
            s_mp3_total_frames = 0;
            esp_mp3_dec_reset(s_mp3_dec);
            return true;
        }
        if (s_pcm_buf) {
            return true;
        }
    }

    const track_slot_t *tr = &s_tracks[index];
    if (tr->data_len == 0 || tr->channels == 0 || tr->sample_rate == 0) {
        return false;
    }

    free_active_buffers_locked();
    s_active_codec = tr->codec;
    s_pcm_sr = tr->sample_rate;
    s_pcm_ch = tr->channels;

    if (tr->codec == AUDIO_CODEC_MP3) {
        uint8_t *mp3 = (uint8_t *)heap_caps_malloc(tr->data_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!mp3) {
            mp3 = (uint8_t *)malloc(tr->data_len);
        }
        if (!mp3) {
            ESP_LOGE(PLAYER_TAG, "Failed to alloc %" PRIu32 " B for MP3 track %d", tr->data_len, index);
            return false;
        }
        if (esp_partition_read(s_audio_part, tr->data_offset, mp3, tr->data_len) != ESP_OK) {
            heap_caps_free(mp3);
            return false;
        }
        if (esp_mp3_dec_open(NULL, 0, &s_mp3_dec) != ESP_AUDIO_ERR_OK) {
            ESP_LOGE(PLAYER_TAG, "esp_mp3_dec_open failed");
            bt_evt_log_add(BT_EVT_CAT_SYS, BT_EVT_LVL_ERR, "MP3 dec open fail");
            heap_caps_free(mp3);
            return false;
        }
        s_mp3_buf = mp3;
        s_mp3_len = tr->data_len;
        s_mp3_off = skip_id3v2_header(s_mp3_buf, s_mp3_len);
        s_mp3_pcm_frames = 0;
        s_mp3_total_frames = 0;
        s_loaded_index = index;
        ESP_LOGI(PLAYER_TAG, "Loaded MP3 track %d '%s' (%" PRIu32 " KB)", index, tr->title, tr->data_len / 1024);
        return true;
    }

    if (tr->codec == AUDIO_CODEC_IMA_ADPCM) {
        uint8_t *adpcm = (uint8_t *)heap_caps_malloc(tr->data_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!adpcm) {
            return false;
        }
        if (esp_partition_read(s_audio_part, tr->data_offset, adpcm, tr->data_len) != ESP_OK) {
            heap_caps_free(adpcm);
            return false;
        }
        size_t pcm_bytes = (size_t)tr->data_len * 4U;
        int16_t *pcm = (int16_t *)heap_caps_malloc(pcm_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!pcm) {
            heap_caps_free(adpcm);
            return false;
        }
        int32_t pred_l = 0, pred_r = 0;
        int idx_l = 0, idx_r = 0;
        for (uint32_t i = 0; i < tr->data_len; i++) {
            uint8_t b = adpcm[i];
            pcm[i * 2] = ima_decode_nibble(b & 0x0F, &pred_l, &idx_l);
            pcm[i * 2 + 1] = ima_decode_nibble((b >> 4) & 0x0F, &pred_r, &idx_r);
        }
        heap_caps_free(adpcm);
        s_pcm_buf = pcm;
        s_pcm_frames = tr->data_len;
        s_pcm_ch = 2;
        s_loaded_index = index;
        ESP_LOGI(PLAYER_TAG, "Decoded IMA-ADPCM track %d '%s' (%" PRIu32 " KB -> %" PRIu32 " frames)",
                 index, tr->title, tr->data_len / 1024, s_pcm_frames);
        return true;
    }

    /* Raw PCM_S16LE */
    int16_t *buf = (int16_t *)heap_caps_malloc(tr->data_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        buf = (int16_t *)malloc(tr->data_len);
    }
    if (!buf) {
        return false;
    }
    if (esp_partition_read(s_audio_part, tr->data_offset, buf, tr->data_len) != ESP_OK) {
        heap_caps_free(buf);
        return false;
    }
    s_pcm_buf = buf;
    s_pcm_frames = tr->data_len / (sizeof(int16_t) * tr->channels);
    s_loaded_index = index;
    return true;
}

static bool mp3_decode_next_frame_locked(void)
{
    if (!s_mp3_dec || !s_mp3_buf || s_mp3_off >= s_mp3_len) {
        return false;
    }
    while (s_mp3_off < s_mp3_len) {
        esp_audio_dec_in_raw_t raw = {
            .buffer = s_mp3_buf + s_mp3_off,
            .len = s_mp3_len - s_mp3_off,
        };
        esp_audio_dec_out_frame_t frame = {
            .buffer = (uint8_t *)s_mp3_pcm,
            .len = sizeof(s_mp3_pcm),
        };
        esp_audio_dec_info_t info = {0};

        esp_audio_err_t ret = esp_mp3_dec_decode(s_mp3_dec, &raw, &frame, &info);
        if (raw.consumed > 0) {
            s_mp3_off += raw.consumed;
        } else if (ret != ESP_AUDIO_ERR_OK) {
            s_mp3_off++;
        }
        if (ret == ESP_AUDIO_ERR_OK && frame.decoded_size > 0) {
            if (info.sample_rate > 0) {
                s_pcm_sr = info.sample_rate;
            }
            if (info.channel == 1 || info.channel == 2) {
                s_pcm_ch = info.channel;
            }
            s_mp3_pcm_frames = frame.decoded_size / (sizeof(int16_t) * s_pcm_ch);
            s_mp3_total_frames += s_mp3_pcm_frames;
            return s_mp3_pcm_frames > 0;
        }
        if (ret != ESP_AUDIO_ERR_OK && raw.consumed == 0) {
            break;
        }
    }
    return false;
}

static bool scan_audio_partition(void)
{
    s_audio_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, AUDIO_PART_SUBTYPE, "audio");
    if (!s_audio_part) {
        ESP_LOGW(PLAYER_TAG, "Audio partition 'audio' (subtype 0x%02x) not found", AUDIO_PART_SUBTYPE);
        bt_evt_log_add(BT_EVT_CAT_SYS, BT_EVT_LVL_WARN, "No 'audio' partition");
        return false;
    }

    audio_pack_hdr_t hdr;
    if (esp_partition_read(s_audio_part, 0, &hdr, sizeof(hdr)) != ESP_OK) {
        return false;
    }
    if (memcmp(hdr.magic, AUDIO_PACK_MAGIC, 4) != 0 || hdr.version != AUDIO_PACK_VERSION || hdr.track_count == 0) {
        ESP_LOGW(PLAYER_TAG, "Audio partition empty or invalid magic");
        bt_evt_log_add(BT_EVT_CAT_SYS, BT_EVT_LVL_WARN, "Audio pack empty/bad");
        return false;
    }

    uint32_t count = hdr.track_count > MAX_PACK_TRACKS ? MAX_PACK_TRACKS : hdr.track_count;
    s_track_count = 0;
    for (uint32_t i = 0; i < count; i++) {
        audio_pack_entry_t ent;
        size_t ent_off = sizeof(audio_pack_hdr_t) + i * sizeof(audio_pack_entry_t);
        if (esp_partition_read(s_audio_part, ent_off, &ent, sizeof(ent)) != ESP_OK) {
            break;
        }
        if (ent.data_offset + ent.data_len > s_audio_part->size || ent.data_len == 0) {
            continue;
        }
        track_slot_t *slot = &s_tracks[s_track_count];
        memset(slot, 0, sizeof(*slot));
        memcpy(slot->title, ent.title, sizeof(slot->title) - 1);
        memcpy(slot->artist, ent.artist, sizeof(slot->artist) - 1);
        memcpy(slot->album, ent.album, sizeof(slot->album) - 1);
        memcpy(slot->genre, ent.genre, sizeof(slot->genre) - 1);
        slot->sample_rate = ent.sample_rate ? ent.sample_rate : 44100;
        slot->channels = (ent.channels == 1 || ent.channels == 2) ? ent.channels : 2;
        slot->data_offset = ent.data_offset;
        slot->data_len = ent.data_len;
        slot->codec = ent.codec;

        slot->meta.title = slot->title;
        slot->meta.artist = slot->artist;
        slot->meta.album = slot->album;
        slot->meta.genre = slot->genre;
        slot->meta.duration_ms = ent.duration_ms;
        s_track_count++;
    }

    ESP_LOGI(PLAYER_TAG, "Found %d audio tracks in Flash partition 'audio'", s_track_count);
    return s_track_count > 0;
}

void player_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }

    lock_take();
    memset(&s_info, 0, sizeof(s_info));
    s_info.state = PLAYER_STOPPED;
    s_info.repeat = PLAYER_REPEAT_ALL;
    s_info.volume = 64;
    s_info.sample_rate = 44100;
    s_info.channels = 2;
    s_src_pos_fp = 0;

    s_info.audio_pack_ok = scan_audio_partition();
    if (s_info.audio_pack_ok && s_track_count > 0) {
        s_info.index = 0;
        s_info.count = s_track_count;
        s_info.track = &s_tracks[0].meta;
        s_info.duration_ms = s_tracks[0].meta.duration_ms;
        load_track_locked(0);
    } else {
        s_info.index = 0;
        s_info.count = 1;
        s_info.track = &s_empty_track;
        s_info.duration_ms = 0;
    }
    lock_give();
}

void player_set_event_cb(void (*cb)(player_evt_t evt))
{
    s_evt_cb = cb;
}

void player_set_format(int sample_rate, int channels)
{
    lock_take();
    if (sample_rate > 0) {
        s_info.sample_rate = sample_rate;
    }
    if (channels == 1 || channels == 2) {
        s_info.channels = channels;
    }
    lock_give();
}

void player_play(void)
{
    lock_take();
    s_info.state = PLAYER_PLAYING;
    lock_give();
}

void player_pause(void)
{
    lock_take();
    if (s_info.state == PLAYER_PLAYING) {
        s_info.state = PLAYER_PAUSED;
    }
    lock_give();
}

void player_stop(void)
{
    lock_take();
    s_info.state = PLAYER_STOPPED;
    s_info.position_ms = 0;
    s_src_pos_fp = 0;
    if (s_active_codec == AUDIO_CODEC_MP3 && s_mp3_buf && s_mp3_dec) {
        s_mp3_off = skip_id3v2_header(s_mp3_buf, s_mp3_len);
        s_mp3_pcm_frames = 0;
        s_mp3_total_frames = 0;
        esp_mp3_dec_reset(s_mp3_dec);
    }
    lock_give();

    if (s_evt_cb) {
        s_evt_cb(PLAYER_EVT_STOPPED);
    }
}

static bool select_locked(int index)
{
    if (s_track_count <= 0 || index < 0 || index >= s_track_count) {
        return false;
    }
    s_info.index = index;
    s_info.track = &s_tracks[index].meta;
    s_info.duration_ms = s_tracks[index].meta.duration_ms;
    s_info.position_ms = 0;
    s_src_pos_fp = 0;
    load_track_locked(index);
    return true;
}

bool player_next(void)
{
    lock_take();
    int count = s_track_count > 0 ? s_track_count : 1;
    bool ok = select_locked((s_info.index + 1) % count);
    lock_give();
    if (ok && s_evt_cb) {
        s_evt_cb(PLAYER_EVT_TRACK);
    }
    return ok;
}

bool player_prev(void)
{
    lock_take();
    int count = s_track_count > 0 ? s_track_count : 1;
    int prev = (s_info.index - 1 + count) % count;
    bool ok = select_locked(prev);
    lock_give();
    if (ok && s_evt_cb) {
        s_evt_cb(PLAYER_EVT_TRACK);
    }
    return ok;
}

bool player_select(int index)
{
    lock_take();
    bool ok = select_locked(index);
    lock_give();
    if (ok && s_evt_cb) {
        s_evt_cb(PLAYER_EVT_TRACK);
    }
    return ok;
}

void player_set_repeat(player_repeat_t mode)
{
    bool changed = false;
    lock_take();
    if (s_info.repeat != mode) {
        s_info.repeat = mode;
        changed = true;
    }
    lock_give();
    if (changed && s_evt_cb) {
        s_evt_cb(PLAYER_EVT_REPEAT);
    }
}

void player_set_volume(uint8_t volume)
{
    lock_take();
    s_info.volume = volume > 127 ? 127 : volume;
    lock_give();
}

void player_get_info(player_info_t *out)
{
    if (!out) {
        return;
    }
    lock_take();
    *out = s_info;
    lock_give();
}

int player_track_count(void)
{
    lock_take();
    int c = s_info.count;
    lock_give();
    return c;
}

const player_track_t *player_track(int index)
{
    if (s_track_count <= 0) {
        return index == 0 ? &s_empty_track : NULL;
    }
    if (index < 0 || index >= s_track_count) {
        return NULL;
    }
    return &s_tracks[index].meta;
}

static bool handle_track_end_locked(player_evt_t *out_evt)
{
    if (s_info.repeat == PLAYER_REPEAT_SINGLE) {
        s_src_pos_fp = 0;
        if (s_active_codec == AUDIO_CODEC_MP3 && s_mp3_buf && s_mp3_dec) {
            s_mp3_off = skip_id3v2_header(s_mp3_buf, s_mp3_len);
            s_mp3_pcm_frames = 0;
            s_mp3_total_frames = 0;
            esp_mp3_dec_reset(s_mp3_dec);
        }
        *out_evt = PLAYER_EVT_POS_WRAP;
        return true;
    }
    if (s_info.repeat == PLAYER_REPEAT_ALL) {
        select_locked((s_info.index + 1) % s_track_count);
        *out_evt = PLAYER_EVT_TRACK;
        return true;
    }
    if (s_info.index + 1 < s_track_count) {
        select_locked(s_info.index + 1);
        *out_evt = PLAYER_EVT_TRACK;
        return true;
    }
    s_info.state = PLAYER_STOPPED;
    s_info.position_ms = s_info.duration_ms;
    *out_evt = PLAYER_EVT_STOPPED;
    return false;
}

int32_t player_fill_pcm(uint8_t *data, int32_t len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }

    player_evt_t pending_evt = PLAYER_EVT_NONE;

    lock_take();
    if (s_info.state != PLAYER_PLAYING) {
        lock_give();
        memset(data, 0, (size_t)len);
        return len;
    }

    int16_t *out = (int16_t *)data;
    int out_ch = (s_info.channels == 1) ? 1 : 2;
    int out_sr = s_info.sample_rate > 0 ? s_info.sample_rate : 44100;
    int frame_count = len / (int)(sizeof(int16_t) * out_ch);

    for (int f = 0; f < frame_count; f++) {
        const int16_t *src = NULL;
        uint32_t src_frames = 0;

        if (s_active_codec == AUDIO_CODEC_MP3) {
            uint32_t idx = (uint32_t)(s_src_pos_fp >> 32);
            while (idx >= s_mp3_pcm_frames) {
                s_src_pos_fp -= ((uint64_t)s_mp3_pcm_frames) << 32;
                if (!mp3_decode_next_frame_locked()) {
                    if (!handle_track_end_locked(&pending_evt)) {
                        memset(out + f * out_ch, 0, (size_t)(frame_count - f) * sizeof(int16_t) * out_ch);
                        goto done;
                    }
                    if (s_active_codec != AUDIO_CODEC_MP3) {
                        break;
                    }
                }
                idx = (uint32_t)(s_src_pos_fp >> 32);
            }
            if (s_active_codec == AUDIO_CODEC_MP3) {
                src = s_mp3_pcm;
                src_frames = s_mp3_pcm_frames;
            }
        }

        if (s_active_codec != AUDIO_CODEC_MP3) {
            if (!s_pcm_buf || s_pcm_frames < 2) {
                memset(out + f * out_ch, 0, (size_t)(frame_count - f) * sizeof(int16_t) * out_ch);
                goto done;
            }
            uint32_t idx = (uint32_t)(s_src_pos_fp >> 32);
            if (idx >= s_pcm_frames) {
                if (!handle_track_end_locked(&pending_evt)) {
                    memset(out + f * out_ch, 0, (size_t)(frame_count - f) * sizeof(int16_t) * out_ch);
                    goto done;
                }
                f--;
                continue;
            }
            src = s_pcm_buf;
            src_frames = s_pcm_frames;
        }

        uint32_t idx = (uint32_t)(s_src_pos_fp >> 32);
        uint32_t next_frame = (idx + 1 < src_frames) ? (idx + 1) : idx;
        uint32_t frac = (uint32_t)((s_src_pos_fp >> 16) & 0xFFFFU);

        int32_t l0, r0, l1, r1;
        if (s_pcm_ch == 2) {
            l0 = src[idx * 2];
            r0 = src[idx * 2 + 1];
            l1 = src[next_frame * 2];
            r1 = src[next_frame * 2 + 1];
        } else {
            l0 = r0 = src[idx];
            l1 = r1 = src[next_frame];
        }

        int32_t l = l0 + (((l1 - l0) * (int32_t)frac) >> 16);
        int32_t r = r0 + (((r1 - r0) * (int32_t)frac) >> 16);

        if (out_ch == 2) {
            out[f * 2] = (int16_t)l;
            out[f * 2 + 1] = (int16_t)r;
        } else {
            out[f] = (int16_t)((l + r) / 2);
        }

        uint64_t step_fp = (((uint64_t)s_pcm_sr) << 32) / (uint64_t)out_sr;
        s_src_pos_fp += step_fp;
    }

done:
    {
        int rem = len - frame_count * (int)(sizeof(int16_t) * out_ch);
        if (rem > 0) {
            memset(data + frame_count * (int)(sizeof(int16_t) * out_ch), 0, (size_t)rem);
        }
        if (s_pcm_sr > 0 && s_info.state == PLAYER_PLAYING) {
            uint64_t cur_frame = (s_active_codec == AUDIO_CODEC_MP3)
                                     ? (s_mp3_total_frames - s_mp3_pcm_frames + (s_src_pos_fp >> 32))
                                     : (s_src_pos_fp >> 32);
            s_info.position_ms = (uint32_t)((cur_frame * 1000ULL) / (uint64_t)s_pcm_sr);
        }
    }
    lock_give();

    if (pending_evt != PLAYER_EVT_NONE && s_evt_cb) {
        s_evt_cb(pending_evt);
    }

    return len;
}
