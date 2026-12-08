/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PLAYER_STOPPED = 0,
    PLAYER_PLAYING,
    PLAYER_PAUSED,
} player_state_t;

typedef enum {
    PLAYER_REPEAT_OFF = 0,
    PLAYER_REPEAT_SINGLE,
    PLAYER_REPEAT_ALL,
} player_repeat_t;

typedef enum {
    PLAYER_EVT_NONE = 0,
    PLAYER_EVT_TRACK,
    PLAYER_EVT_STOPPED,
    PLAYER_EVT_REPEAT,
    PLAYER_EVT_POS_WRAP,
} player_evt_t;

typedef struct {
    const char *title;
    const char *artist;
    const char *album;
    const char *genre;
    uint32_t duration_ms;
} player_track_t;

typedef struct {
    int index;
    int count;
    player_state_t state;
    player_repeat_t repeat;
    uint8_t volume;
    uint32_t position_ms;
    uint32_t duration_ms;
    int sample_rate;
    int channels;
    bool audio_pack_ok;
    const player_track_t *track;
} player_info_t;

void player_init(void);
void player_set_event_cb(void (*cb)(player_evt_t evt));
void player_set_format(int sample_rate, int channels);

void player_play(void);
void player_pause(void);
void player_stop(void);
bool player_next(void);
bool player_prev(void);
bool player_select(int index);
void player_set_repeat(player_repeat_t mode);
void player_set_volume(uint8_t volume);

void player_get_info(player_info_t *out);
int player_track_count(void);
const player_track_t *player_track(int index);

int32_t player_fill_pcm(uint8_t *data, int32_t len);
