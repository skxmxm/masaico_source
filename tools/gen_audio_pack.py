#!/usr/bin/env python3
"""
Generate the 'audio' Flash partition image (audio_pack.bin) for Mosaico A2DP Source.

Binary format (all little-endian):
  Header (16 bytes):
    char     magic[4]      = "MASA"
    uint32_t version       = 1
    uint32_t track_count
    uint32_t reserved      = 0

  Track Entry (176 bytes each, track_count entries):
    char     title[48]
    char     artist[32]
    char     album[32]
    char     genre[32]
    uint32_t sample_rate   (e.g. 44100)
    uint32_t channels      (2 = stereo)
    uint32_t data_offset   (byte offset from start of image, 4-byte aligned)
    uint32_t data_len      (encoded or PCM byte length)
    uint32_t duration_ms
    uint32_t codec         (0 = PCM_S16LE, 1 = MP3, 2 = IMA_ADPCM)
    uint32_t reserved[2]

Usage:
  # Generate default 3x 15s compressed test clips (MP3 if ffmpeg/lame present, else 4:1 IMA-ADPCM):
  python3 tools/gen_audio_pack.py -o build/audio_pack.bin

  # Pack real MP3 files directly (no ffmpeg required, decoded on-chip by esp_mp3_dec):
  python3 tools/gen_audio_pack.py -o build/audio_pack.bin --input song1.mp3 song2.mp3
"""

import argparse
import array
import math
import os
import shutil
import struct
import subprocess
import sys
import wave

MAGIC = b"MASA"
VERSION = 1
TARGET_SR = 44100
TARGET_CH = 2
MAX_PART_BYTES = 8 * 1024 * 1024  # 8 MB audio partition

CODEC_PCM = 0
CODEC_MP3 = 1
CODEC_IMA_ADPCM = 2

HEADER_FMT = "<4sIII"
TRACK_FMT = "<48s32s32s32sIIIIIIII"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
TRACK_SIZE = struct.calcsize(TRACK_FMT)

IMA_INDEX_TABLE = (-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8)
IMA_STEP_TABLE = (
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
    34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143,
    157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658,
    724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024,
    3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
)


def encode_fixed_str(text: str, length: int) -> bytes:
    raw = text.encode("utf-8", errors="ignore")[: length - 1]
    return raw.ljust(length, b"\x00")


def encode_ima_adpcm_stereo(pcm_bytes: bytes) -> bytes:
    """4:1 stereo IMA-ADPCM encoder: 1 byte per stereo sample pair (low nibble=L, high nibble=R)."""
    samples = array.array("h")
    samples.frombytes(pcm_bytes[: len(pcm_bytes) - (len(pcm_bytes) % 4)])
    if sys.byteorder != "little":
        samples.byteswap()

    n_frames = len(samples) // 2
    out = bytearray(n_frames)
    pred_l = pred_r = 0
    idx_l = idx_r = 0
    step_table = IMA_STEP_TABLE
    index_table = IMA_INDEX_TABLE

    for i in range(n_frames):
        # Left channel
        s = samples[i * 2]
        step = step_table[idx_l]
        diff = s - pred_l
        code = 0
        if diff < 0:
            code = 8
            diff = -diff
        vpdiff = step >> 3
        if diff >= step:
            code |= 4
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 2
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 1
            vpdiff += step
        pred_l = pred_l - vpdiff if (code & 8) else pred_l + vpdiff
        if pred_l > 32767:
            pred_l = 32767
        elif pred_l < -32768:
            pred_l = -32768
        idx_l += index_table[code]
        if idx_l < 0:
            idx_l = 0
        elif idx_l > 88:
            idx_l = 88
        nibble_l = code

        # Right channel
        s = samples[i * 2 + 1]
        step = step_table[idx_r]
        diff = s - pred_r
        code = 0
        if diff < 0:
            code = 8
            diff = -diff
        vpdiff = step >> 3
        if diff >= step:
            code |= 4
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 2
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 1
            vpdiff += step
        pred_r = pred_r - vpdiff if (code & 8) else pred_r + vpdiff
        if pred_r > 32767:
            pred_r = 32767
        elif pred_r < -32768:
            pred_r = -32768
        idx_r += index_table[code]
        if idx_r < 0:
            idx_r = 0
        elif idx_r > 88:
            idx_r = 88
        out[i] = nibble_l | (code << 4)

    return bytes(out)


def try_encode_mp3(pcm_bytes: bytes) -> bytes | None:
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        cmd = [
            ffmpeg, "-y", "-f", "s16le", "-ar", str(TARGET_SR), "-ac", str(TARGET_CH),
            "-i", "pipe:0", "-c:a", "libmp3lame", "-b:a", "128k", "-f", "mp3", "pipe:1",
        ]
        res = subprocess.run(cmd, input=pcm_bytes, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
        if res.returncode == 0 and len(res.stdout) > 1024:
            return res.stdout

    lame = shutil.which("lame")
    if lame:
        cmd = [lame, "-r", "-s", "44.1", "--bitwidth", "16", "-b", "128", "-m", "j", "-", "-"]
        res = subprocess.run(cmd, input=pcm_bytes, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
        if res.returncode == 0 and len(res.stdout) > 1024:
            return res.stdout
    return None


def parse_mp3_info(data: bytes):
    """Extract (sample_rate, channels, duration_ms, id3_meta) from raw MP3 bytes."""
    meta = {}
    pos = 0
    if len(data) >= 10 and data[:3] == b"ID3":
        sz = ((data[6] & 0x7F) << 21) | ((data[7] & 0x7F) << 14) | ((data[8] & 0x7F) << 7) | (data[9] & 0x7F)
        pos = 10 + sz

    # Optional ID3v1 tag at tail
    if len(data) >= 128 and data[-128:-125] == b"TAG":
        t = data[-125:-95].rstrip(b"\x00 ").decode("utf-8", errors="ignore")
        a = data[-95:-65].rstrip(b"\x00 ").decode("utf-8", errors="ignore")
        al = data[-65:-35].rstrip(b"\x00 ").decode("utf-8", errors="ignore")
        if t:
            meta["title"] = t
        if a:
            meta["artist"] = a
        if al:
            meta["album"] = al

    sr_table = {
        3: (44100, 48000, 32000),  # MPEG1
        2: (22050, 24000, 16000),  # MPEG2
        0: (11025, 12000, 8000),   # MPEG2.5
    }
    br_v1_l3 = (0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0)
    br_v2_l3 = (0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0)

    sr = 44100
    ch = 2
    bitrate_kbps = 128
    end = min(len(data) - 4, pos + 8192)
    while pos < end:
        if data[pos] == 0xFF and (data[pos + 1] & 0xE0) == 0xE0:
            ver = (data[pos + 1] >> 3) & 0x03
            br_idx = (data[pos + 2] >> 4) & 0x0F
            sr_idx = (data[pos + 2] >> 2) & 0x03
            ch_mode = (data[pos + 3] >> 6) & 0x03
            if ver in sr_table and sr_idx < 3 and 0 < br_idx < 15:
                sr = sr_table[ver][sr_idx]
                ch = 1 if ch_mode == 3 else 2
                bitrate_kbps = br_v1_l3[br_idx] if ver == 3 else br_v2_l3[br_idx]
                break
        pos += 1

    audio_bytes = max(0, len(data) - pos)
    duration_ms = int((audio_bytes * 8) / bitrate_kbps) if bitrate_kbps > 0 else 0
    return sr, ch, duration_ms, meta


def _synth_with_numpy(clip_id: int, duration_s: float) -> bytes:
    import numpy as np

    n = int(TARGET_SR * duration_s)
    t = np.arange(n, dtype=np.float64) / TARGET_SR
    two_pi = 2.0 * np.pi

    if clip_id == 0:
        chords = [
            (261.63, 329.63, 392.00, 130.81),
            (220.00, 261.63, 329.63, 110.00),
            (174.61, 220.00, 261.63, 87.31),
            (196.00, 246.94, 293.66, 98.00),
        ]
        chord_idx = ((t / 2.0).astype(np.int32)) % len(chords)
        beat_phase = np.mod(t, 0.5)
        eighth_phase = np.mod(t, 0.25)

        left = np.zeros(n, dtype=np.float64)
        right = np.zeros(n, dtype=np.float64)
        for ci, (f1, f2, f3, fb) in enumerate(chords):
            mask = chord_idx == ci
            tm = t[mask]
            env = np.exp(-3.0 * np.mod(tm, 0.5)) * 0.65 + 0.35
            pad = (
                0.28 * np.sin(two_pi * f1 * tm)
                + 0.24 * np.sin(two_pi * f2 * tm)
                + 0.22 * np.sin(two_pi * f3 * tm)
                + 0.08 * np.sin(two_pi * 2.0 * f1 * tm)
                + 0.05 * np.sin(two_pi * 3.0 * f2 * tm)
            ) * env
            bass = (
                0.34 * np.sin(two_pi * fb * tm) + 0.12 * np.sin(two_pi * 2.0 * fb * tm)
            ) * np.exp(-2.2 * np.mod(tm, 0.5))
            left[mask] = pad * 0.92 + bass + 0.12 * np.sin(two_pi * f3 * 2.0 * tm) * np.exp(-6.0 * np.mod(tm, 0.25))
            right[mask] = pad * 0.92 + bass + 0.12 * np.sin(two_pi * f2 * 2.0 * tm) * np.exp(-6.0 * np.mod(tm, 0.25))

        kick_env = np.exp(-26.0 * beat_phase)
        kick = 0.42 * np.sin(two_pi * (48.0 * beat_phase + (82.0 / 26.0) * (1.0 - kick_env))) * kick_env
        rng = np.random.default_rng(42)
        hp_noise = np.diff(rng.standard_normal(n), prepend=0.0)
        hat = 0.14 * hp_noise * np.exp(-65.0 * eighth_phase)
        left += kick + hat * 0.85
        right += kick + hat * 1.15

    elif clip_id == 1:
        melody_notes = [
            261.63, 293.66, 329.63, 392.00, 440.00, 392.00, 329.63, 293.66,
            329.63, 349.23, 392.00, 523.25, 493.88, 440.00, 392.00, 329.63,
            293.66, 329.63, 349.23, 440.00, 392.00, 349.23, 329.63, 261.63,
        ]
        vowels = [
            (730.0, 1090.0, 2440.0),
            (530.0, 1840.0, 2480.0),
            (270.0, 2290.0, 3010.0),
            (570.0, 840.0, 2410.0),
            (300.0, 870.0, 2240.0),
        ]
        note_dur = duration_s / len(melody_notes)
        note_idx = np.clip((t / note_dur).astype(np.int32), 0, len(melody_notes) - 1)
        note_local = t - note_idx * note_dur

        f0 = np.array(melody_notes)[note_idx]
        vib = 1.0 + 0.012 * np.sin(two_pi * 5.5 * t)
        phase = np.cumsum(two_pi * f0 * vib / TARGET_SR)

        vocal = np.zeros(n, dtype=np.float64)
        for vi, (vf1, vf2, vf3) in enumerate(vowels):
            mask = (note_idx % len(vowels)) == vi
            pm = phase[mask]
            f0m = f0[mask]
            sig = np.zeros(np.count_nonzero(mask), dtype=np.float64)
            for h in range(1, 13):
                fh = f0m * h
                g1 = np.exp(-0.5 * ((fh - vf1) / 140.0) ** 2)
                g2 = 0.75 * np.exp(-0.5 * ((fh - vf2) / 220.0) ** 2)
                g3 = 0.45 * np.exp(-0.5 * ((fh - vf3) / 320.0) ** 2)
                gain = (g1 + g2 + g3 + 0.06 / h) / (1.0 + 0.15 * h)
                sig += gain * np.sin(h * pm)
            vocal[mask] = sig

        attack = np.minimum(1.0, note_local / 0.045)
        release = np.minimum(1.0, np.maximum(0.0, (note_dur - note_local) / 0.06))
        vocal *= attack * release * 0.55

        rng = np.random.default_rng(7)
        s_noise = np.diff(rng.standard_normal(n), n=2, prepend=(0.0, 0.0))
        sib = 0.04 * s_noise * np.exp(-50.0 * note_local)
        accomp_l = 0.20 * np.sin(two_pi * 130.81 * t) + 0.14 * np.sin(two_pi * 196.00 * t)
        accomp_r = 0.20 * np.sin(two_pi * 130.81 * t) + 0.14 * np.sin(two_pi * 261.63 * t)
        left = vocal + sib + accomp_l
        right = vocal * 0.96 + sib + accomp_r

    else:
        scale = [261.63, 311.13, 349.23, 369.99, 392.00, 466.16, 523.25, 466.16]
        step_dur = 0.375
        step_idx = (t / step_dur).astype(np.int32)
        step_local = t - step_idx * step_dur
        f_lead = np.array([scale[i % len(scale)] for i in range(int(duration_s / step_dur) + 2)])[step_idx]
        phase = np.cumsum(two_pi * f_lead / TARGET_SR)

        dyn = 0.35 + 0.65 * (0.5 - 0.5 * np.cos(two_pi * t / 5.0))
        lead = (
            0.40 * np.sin(phase)
            + 0.22 * np.sin(2.0 * phase)
            + 0.18 * np.sin(3.0 * phase)
            + 0.10 * np.sin(5.0 * phase)
            + 0.06 * np.sin(7.0 * phase)
        ) * np.exp(-3.8 * step_local) * dyn

        pan = 0.5 + 0.45 * np.sin(two_pi * 0.35 * t)
        bass_notes = [130.81, 155.56, 174.61, 196.00, 174.61, 155.56]
        b_idx = (t / 0.5).astype(np.int32)
        f_bass = np.array([bass_notes[i % len(bass_notes)] for i in range(int(duration_s / 0.5) + 2)])[b_idx]
        b_phase = np.cumsum(two_pi * f_bass / TARGET_SR)
        bass = (0.36 * np.sin(b_phase) + 0.14 * np.sin(2.0 * b_phase)) * np.exp(-3.0 * np.mod(t, 0.5))

        left = lead * (1.0 - pan * 0.85) + bass
        right = lead * (0.15 + pan * 0.85) + bass

    fade = int(0.05 * TARGET_SR)
    ramp = np.linspace(0.0, 1.0, fade)
    left[:fade] *= ramp
    right[:fade] *= ramp
    left[-fade:] *= ramp[::-1]
    right[-fade:] *= ramp[::-1]

    peak = max(float(np.max(np.abs(left))), float(np.max(np.abs(right))), 1e-6)
    scale_val = 27500.0 / peak
    pcm = np.empty(n * 2, dtype="<i2")
    pcm[0::2] = np.clip(np.round(left * scale_val), -32767, 32767).astype("<i2")
    pcm[1::2] = np.clip(np.round(right * scale_val), -32767, 32767).astype("<i2")
    return pcm.tobytes()


def _synth_pure_python(clip_id: int, duration_s: float) -> bytes:
    n = int(TARGET_SR * duration_s)
    pcm = array.array("h", [0] * (n * 2))
    two_pi = 2.0 * math.pi
    chords = [
        (261.63, 329.63, 392.00, 130.81),
        (220.00, 261.63, 329.63, 110.00),
        (174.61, 220.00, 261.63, 87.31),
        (196.00, 246.94, 293.66, 98.00),
    ]
    shift = 1.0 + 0.15 * clip_id
    for i in range(n):
        t = i / TARGET_SR
        f1, f2, f3, fb = chords[int(t / 2.0) % len(chords)]
        env = math.exp(-3.0 * (t % 0.5)) * 0.6 + 0.4
        val = (
            0.30 * math.sin(two_pi * f1 * shift * t)
            + 0.25 * math.sin(two_pi * f2 * shift * t)
            + 0.20 * math.sin(two_pi * f3 * shift * t)
            + 0.25 * math.sin(two_pi * fb * t)
        ) * env
        pan = 0.5 + 0.35 * math.sin(two_pi * (0.25 + 0.15 * clip_id) * t)
        l = max(-32767, min(32767, int(val * (1.0 - 0.5 * pan) * 26000)))
        r = max(-32767, min(32767, int(val * (0.5 + 0.5 * pan) * 26000)))
        pcm[i * 2] = l
        pcm[i * 2 + 1] = r
    if sys.byteorder != "little":
        pcm.byteswap()
    return pcm.tobytes()


def synthesize_clip(clip_id: int, duration_s: float) -> bytes:
    try:
        return _synth_with_numpy(clip_id, duration_s)
    except ImportError:
        return _synth_pure_python(clip_id, duration_s)


def load_input_track(path: str, max_sec: float) -> dict:
    ext = os.path.splitext(path)[1].lower()
    base = os.path.splitext(os.path.basename(path))[0]

    # Native MP3 pass-through (decoded on-chip by esp_mp3_dec)
    if ext == ".mp3":
        with open(path, "rb") as f:
            raw = f.read()
        sr, ch, dur_ms, meta = parse_mp3_info(raw)
        return {
            "title": meta.get("title", base),
            "artist": meta.get("artist", "MP3 Track"),
            "album": meta.get("album", "Mosaico Audio Pack"),
            "genre": "Music",
            "sample_rate": sr,
            "channels": ch,
            "duration_ms": dur_ms,
            "codec": CODEC_MP3,
            "data": raw,
        }

    # WAV or other format: compress to MP3 if ffmpeg available, else IMA-ADPCM
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        cmd = [
            ffmpeg, "-y", "-i", path, "-t", f"{max_sec:.3f}",
            "-ar", str(TARGET_SR), "-ac", str(TARGET_CH),
            "-c:a", "libmp3lame", "-b:a", "128k", "-f", "mp3", "pipe:1",
        ]
        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
        if res.returncode == 0 and len(res.stdout) > 1024:
            sr, ch, dur_ms, _ = parse_mp3_info(res.stdout)
            return {
                "title": base,
                "artist": "Custom Track",
                "album": "Mosaico Audio Pack",
                "genre": "Music",
                "sample_rate": sr,
                "channels": ch,
                "duration_ms": dur_ms,
                "codec": CODEC_MP3,
                "data": res.stdout,
            }

    with wave.open(path, "rb") as wf:
        if wf.getsampwidth() != 2 or wf.getframerate() != TARGET_SR or wf.getnchannels() != TARGET_CH:
            raise RuntimeError(f"{path}: pass .mp3 directly or install ffmpeg for non-44.1kHz stereo WAV")
        pcm = wf.readframes(int(max_sec * TARGET_SR))
        dur_ms = int((len(pcm) // 4) * 1000 // TARGET_SR)
        return {
            "title": base,
            "artist": "Custom Track",
            "album": "Mosaico Audio Pack",
            "genre": "Music",
            "sample_rate": TARGET_SR,
            "channels": TARGET_CH,
            "duration_ms": dur_ms,
            "codec": CODEC_IMA_ADPCM,
            "data": encode_ima_adpcm_stereo(pcm),
        }


def build_pack(tracks, output_path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    header_total = HEADER_SIZE + len(tracks) * TRACK_SIZE
    offset = (header_total + 3) & ~3

    entries = []
    blobs = []
    for tr in tracks:
        blob = tr["data"]
        entries.append(
            struct.pack(
                TRACK_FMT,
                encode_fixed_str(tr["title"], 48),
                encode_fixed_str(tr["artist"], 32),
                encode_fixed_str(tr["album"], 32),
                encode_fixed_str(tr["genre"], 32),
                tr["sample_rate"],
                tr["channels"],
                offset,
                len(blob),
                tr["duration_ms"],
                tr["codec"],
                0,
                0,
            )
        )
        blobs.append(blob)
        offset += (len(blob) + 3) & ~3

    if offset > MAX_PART_BYTES:
        raise RuntimeError(
            f"Audio pack size {offset} bytes exceeds 8 MB audio partition ({MAX_PART_BYTES} bytes)"
        )

    with open(output_path, "wb") as f:
        f.write(struct.pack(HEADER_FMT, MAGIC, VERSION, len(tracks), 0))
        for ent in entries:
            f.write(ent)
        pad = ((header_total + 3) & ~3) - header_total
        if pad:
            f.write(b"\x00" * pad)
        for blob in blobs:
            f.write(blob)
            bpad = ((len(blob) + 3) & ~3) - len(blob)
            if bpad:
                f.write(b"\x00" * bpad)

    codec_names = {CODEC_PCM: "PCM", CODEC_MP3: "MP3", CODEC_IMA_ADPCM: "IMA-ADPCM"}
    kinds = ",".join(sorted({codec_names.get(t["codec"], "?") for t in tracks}))
    print(f"Generated {output_path}: {len(tracks)} tracks ({kinds}), {offset / (1024 * 1024):.2f} MB")


def main() -> int:
    parser = argparse.ArgumentParser(description="Build Mosaico Flash audio_pack.bin")
    parser.add_argument("-o", "--output", required=True, help="Output binary path")
    parser.add_argument("--input", nargs="*", help="Custom audio files (.mp3 packed natively; WAV/FLAC/etc.)")
    parser.add_argument("--duration", type=float, default=15.0, help="Duration (s) for synthesized clips")
    parser.add_argument("--max-sec", type=float, default=20.0, help="Max duration (s) per imported WAV")
    args = parser.parse_args()

    tracks = []
    if args.input:
        for path in args.input:
            tracks.append(load_input_track(path, args.max_sec))
    else:
        defaults = [
            ("Acoustic Pop Loop", "Mosaico Lab", "A2DP Reference", "Pop"),
            ("Vocal Formant Test", "Mosaico Lab", "A2DP Reference", "Vocal"),
            ("Dynamic Jazz Riff", "Mosaico Lab", "A2DP Reference", "Jazz"),
        ]
        for idx, (title, artist, album, genre) in enumerate(defaults):
            pcm = synthesize_clip(idx, args.duration)
            dur_ms = int((len(pcm) // 4) * 1000 // TARGET_SR)
            mp3_bytes = try_encode_mp3(pcm)
            if mp3_bytes is not None:
                codec = CODEC_MP3
                data = mp3_bytes
            else:
                codec = CODEC_IMA_ADPCM
                data = encode_ima_adpcm_stereo(pcm)
            tracks.append(
                {
                    "title": title,
                    "artist": artist,
                    "album": album,
                    "genre": genre,
                    "sample_rate": TARGET_SR,
                    "channels": TARGET_CH,
                    "duration_ms": dur_ms,
                    "codec": codec,
                    "data": data,
                }
            )

    build_pack(tracks, args.output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
