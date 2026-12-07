/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "player.h"

#define SINE_LUT_BITS  8
#define SINE_LUT_SIZE  (1 << SINE_LUT_BITS)
#define TEST_AMPLITUDE 12000

typedef enum {
    WAVE_SINE = 0,
    WAVE_DUAL,
    WAVE_SWEEP,
} wave_mode_t;

typedef struct {
    player_track_t meta;
    wave_mode_t mode;
    uint32_t freq1_hz;
    uint32_t freq2_hz;
} track_def_t;

static const track_def_t s_track_defs[] = {
    {
        .meta = {"1 kHz Sine Tone", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_SINE,
        .freq1_hz = 1000,
    },
    {
        .meta = {"440 Hz Sine (A4)", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_SINE,
        .freq1_hz = 440,
    },
    {
        .meta = {"250 Hz Bass Tone", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_SINE,
        .freq1_hz = 250,
    },
    {
        .meta = {"4 kHz High Tone", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_SINE,
        .freq1_hz = 4000,
    },
    {
        .meta = {"Dual 440+880 Hz", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_DUAL,
        .freq1_hz = 440,
        .freq2_hz = 880,
    },
    {
        .meta = {"Sweep 200-2k Hz", "Masaico Source", "A2DP Test", "Test", 0},
        .mode = WAVE_SWEEP,
        .freq1_hz = 200,
        .freq2_hz = 2000,
    },
};

static int16_t s_sine_lut[SINE_LUT_SIZE];
static player_info_t s_info;
static void (*s_evt_cb)(player_evt_t evt);
static uint32_t s_phase1;
static uint32_t s_phase2;
static uint32_t s_step1;
static uint32_t s_step2;
static uint32_t s_sweep_hz;
static int32_t s_sweep_dir;
static uint64_t s_samples_played;

static uint32_t hz_to_step(uint32_t freq_hz)
{
    int sr = s_info.sample_rate > 0 ? s_info.sample_rate : 44100;
    return (uint32_t)(((uint64_t)freq_hz << 32) / (uint32_t)sr);
}

static void update_phase_step(void)
{
    const track_def_t *def = &s_track_defs[s_info.index];
    s_step1 = hz_to_step(def->freq1_hz);
    s_step2 = hz_to_step(def->freq2_hz);
    s_sweep_hz = def->freq1_hz;
    s_sweep_dir = 1;
}

void player_init(void)
{
    for (int i = 0; i < SINE_LUT_SIZE; i++) {
        double angle = (2.0 * 3.14159265358979323846 * i) / SINE_LUT_SIZE;
        s_sine_lut[i] = (int16_t)(sin(angle) * TEST_AMPLITUDE);
    }

    memset(&s_info, 0, sizeof(s_info));
    s_info.index = 0;
    s_info.count = (int)(sizeof(s_track_defs) / sizeof(s_track_defs[0]));
    s_info.state = PLAYER_STOPPED;
    s_info.repeat = PLAYER_REPEAT_OFF;
    s_info.volume = 64;
    s_info.sample_rate = 44100;
    s_info.channels = 2;
    s_info.track = &s_track_defs[0].meta;
    s_phase1 = 0;
    s_phase2 = 0;
    s_samples_played = 0;
    update_phase_step();
}

void player_set_event_cb(void (*cb)(player_evt_t evt))
{
    s_evt_cb = cb;
}

void player_set_format(int sample_rate, int channels)
{
    if (sample_rate > 0) {
        s_info.sample_rate = sample_rate;
    }
    if (channels == 1 || channels == 2) {
        s_info.channels = channels;
    }
    update_phase_step();
}

void player_play(void)
{
    s_info.state = PLAYER_PLAYING;
}

void player_pause(void)
{
    if (s_info.state == PLAYER_PLAYING) {
        s_info.state = PLAYER_PAUSED;
    }
}

void player_stop(void)
{
    s_info.state = PLAYER_STOPPED;
    s_info.position_ms = 0;
    s_samples_played = 0;
    s_phase1 = 0;
    s_phase2 = 0;
    if (s_evt_cb) {
        s_evt_cb(PLAYER_EVT_STOPPED);
    }
}

bool player_next(void)
{
    return player_select((s_info.index + 1) % s_info.count);
}

bool player_prev(void)
{
    int prev = (s_info.index - 1 + s_info.count) % s_info.count;
    return player_select(prev);
}

bool player_select(int index)
{
    if (index < 0 || index >= s_info.count) {
        return false;
    }
    s_info.index = index;
    s_info.track = &s_track_defs[index].meta;
    s_info.position_ms = 0;
    s_samples_played = 0;
    s_phase1 = 0;
    s_phase2 = 0;
    update_phase_step();
    if (s_evt_cb) {
        s_evt_cb(PLAYER_EVT_TRACK);
    }
    return true;
}

void player_set_repeat(player_repeat_t mode)
{
    s_info.repeat = mode;
}

void player_set_volume(uint8_t volume)
{
    s_info.volume = volume > 127 ? 127 : volume;
}

void player_get_info(player_info_t *out)
{
    if (out) {
        *out = s_info;
    }
}

int player_track_count(void)
{
    return s_info.count;
}

const player_track_t *player_track(int index)
{
    if (index < 0 || index >= s_info.count) {
        return NULL;
    }
    return &s_track_defs[index].meta;
}

int32_t player_fill_pcm(uint8_t *data, int32_t len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }

    if (s_info.state != PLAYER_PLAYING) {
        memset(data, 0, (size_t)len);
        return len;
    }

    const track_def_t *def = &s_track_defs[s_info.index];
    int16_t *samples = (int16_t *)data;
    int channels = s_info.channels > 0 ? s_info.channels : 2;
    int frame_count = len / (int)(sizeof(int16_t) * channels);

    if (def->mode == WAVE_SWEEP) {
        if (s_sweep_dir > 0) {
            s_sweep_hz += 12;
            if (s_sweep_hz >= def->freq2_hz) {
                s_sweep_hz = def->freq2_hz;
                s_sweep_dir = -1;
            }
        } else {
            if (s_sweep_hz > def->freq1_hz + 12) {
                s_sweep_hz -= 12;
            } else {
                s_sweep_hz = def->freq1_hz;
                s_sweep_dir = 1;
            }
        }
        s_step1 = hz_to_step(s_sweep_hz);
    }

    for (int f = 0; f < frame_count; f++) {
        int32_t val = s_sine_lut[s_phase1 >> (32 - SINE_LUT_BITS)];
        s_phase1 += s_step1;
        if (def->mode == WAVE_DUAL) {
            val = (val + s_sine_lut[s_phase2 >> (32 - SINE_LUT_BITS)]) / 2;
            s_phase2 += s_step2;
        }
        int16_t sample = (int16_t)val;
        for (int c = 0; c < channels; c++) {
            samples[f * channels + c] = sample;
        }
    }

    int rem = len - frame_count * (int)(sizeof(int16_t) * channels);
    if (rem > 0) {
        memset(data + frame_count * (int)(sizeof(int16_t) * channels), 0, (size_t)rem);
    }

    s_samples_played += (uint64_t)frame_count;
    if (s_info.sample_rate > 0) {
        s_info.position_ms = (uint32_t)((s_samples_played * 1000ULL) / (uint64_t)s_info.sample_rate);
    }

    return len;
}
