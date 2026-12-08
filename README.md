# Mosaico A2DP Source Bluetooth Test Terminal

A Classic Bluetooth host-side (A2DP Source + AVRCP CT/TG) test and diagnostic terminal built for **ESP-Mosaico (ESP32-S31)** on top of `~/masaico-esp-idf`, featuring a 480×480 AMOLED LVGL touchscreen UI, a Flash-resident audio library, and a USB-OTG CDC serial console.

---

## Features

- **Bluetooth Scanning & Pairing**
  - GAP device discovery parsing device names, MAC addresses, RSSI, and Class of Device (COD), highlighting audio rendering sinks (`[AUDIO]` / `ESP_BT_COD_SRVC_RENDERING`). Up to 16 devices are cached.
  - `DisplayYesNo` IO Capability with an on-screen modal dialog to confirm or reject 6-digit SSP numeric comparison passkeys (toggleable via `CONFIG_MASAICO_SSP_ENABLED`).
  - Persistent bonding stored in Bluedroid NVS (erased only on NVS version mismatch / no free pages), with one-tap reconnect and unbond support.
- **A2DP Source Dual Codec with Real Audio Playback**
  - Uses Bluedroid's external codec path with `esp_audio_codec`, registering both **AAC (M24)** and **SBC** Stream End Points (SEPs).
  - Codec is selectable at runtime (`AAC` preferred, automatic fallback to SBC when the sink has no AAC capability), together with sample rate, channel mode, and SBC bitpool preferences.
  - Encoder configuration is derived from the negotiated SBC / M24 configuration, so the bitpool, block length, subbands and allocation method always match what the sink accepted.
  - Audio is read from a dedicated **`audio` Flash partition** (`audio_pack.bin`) instead of a SD card. Tracks can be raw PCM, MP3 (decoded on-chip by `esp_mp3_dec`, streamed frame-by-frame from PSRAM) or 4:1 IMA-ADPCM, and a pack may mix all three.
  - Playback supports per-track metadata (title / artist / album / genre) reported to the peer over AVRCP TG, position/duration reporting, and `Off / Single / All` repeat modes.
- **AVRCP Control & Bidirectional Sync**
  - Supports AVRCP Absolute Volume (`esp_avrc_ct_send_set_absolute_volume_cmd_by_handle`) with bidirectional volume notifications.
  - Enables AVRCP Target passthrough command filtering and metadata/status responses, allowing connected headphones/speakers to control Play, Pause, Stop, Next, and Previous track, while reporting playback status and track changes back to the peer.
- **Live Link Diagnostics**
  - Tracks A2DP TX statistics: negotiated vs. actual bitrate, frames per packet, target/average/max packet interval, packets sent, queue retries, and queue overflows.
  - Builds an in-memory event log (last 20 entries, categorised as GAP / A2DP / AVRCP / ENC / SYS with INFO/WARN/ERR levels) that is shown in the UI and dumpable from the console.
- **5-Page LVGL Touchscreen UI (with CJK Font Support)**
  - **Scan**: `Scan/Stop` control, `Cfg: AAC/SBC` codec button (opens the codec modal), and a scrollable device list (tap to connect).
  - **Bonds**: Bonded device list highlighting the active connected device with `Disc` (Disconnect) / `Conn` (Reconnect) / `Del` (Unbond) actions.
  - **Play**: Connected peer info, `[index/count] title`, playback & negotiated codec state, progress bar with `mm:ss / mm:ss`, `Prev / Play-Pause / Next` buttons, `Rep: Off/Single/All` toggle, codec-config entry point, and a `0–127` absolute volume slider.
  - **Status**: Single-page overview of peer info, A2DP state/handle/MTU/media delay, codec preference & negotiated SBC capabilities, live link quality, and AVRCP CT/TG capabilities.
  - **Log**: Rolling event log with per-entry timestamp, category and severity colouring, plus a `Clear` button.
  - A top status bar shows the battery state of charge and voltage (green / amber / red thresholds).

---

## Audio Pack (Flash `audio` Partition)

Partition layout (`partitions.csv`):

| Name | Type | SubType | Offset | Size |
| :--- | :--- | :--- | :--- | :--- |
| `nvs` | data | nvs | `0x9000` | 24 KB |
| `phy_init` | data | phy | `0xf000` | 4 KB |
| `factory` | app | factory | `0x10000` | 4 MB |
| `audio` | data | `0x80` | `0x410000` | 8 MB |

`idf.py build` automatically runs `tools/gen_audio_pack.py` and produces `build/audio_pack.bin`, which `idf.py flash` writes to the `audio` partition.

Pack format (little-endian, magic `MASA`, version 1):

- 16-byte header: `magic[4]`, `version`, `track_count`, `reserved`
- 176-byte track entry per track: `title[48]`, `artist[32]`, `album[32]`, `genre[32]`, `sample_rate`, `channels`, `data_offset`, `data_len`, `duration_ms`, `codec`, `reserved[2]`
- `codec`: `0` = PCM_S16LE, `1` = MP3, `2` = IMA-ADPCM

### Generating / replacing the pack

```bash
# Default: three 15 s synthesized test clips
# (MP3 via ffmpeg/lame when available, otherwise 4:1 IMA-ADPCM)
python3 tools/gen_audio_pack.py -o build/audio_pack.bin

# Pack your own files (MP3 is packed natively; other formats need ffmpeg)
python3 tools/gen_audio_pack.py -o build/audio_pack.bin --input song1.mp3 song2.mp3

# Then flash only the audio partition
python -m esptool --chip esp32s31 -p /dev/ttyACM0 -b 460800 \
    write-flash 0x410000 build/audio_pack.bin
```

The default pack ships three demo tracks: `Acoustic Pop Loop`, `Vocal Formant Test`, and `Dynamic Jazz Riff`. If the `audio` partition is missing or malformed, the player falls back to a `No Audio Partition` placeholder track and logs a warning instead of failing to boot.

---

## Hardware & Build Requirements

- **Target**: `esp32s31` (ESP-Mosaico, 16 MB Flash + 16 MB PSRAM)
- **ESP-IDF**: `~/masaico-esp-idf` (`feat/a2dp_source_issues` branch, IDF 6.3)

```bash
source ~/masaico-esp-idf/export.sh
idf.py set-target esp32s31
idf.py build
```

> **Note on `espressif/bmi270_sensor`**: version `0.4.1` only ships prebuilt IMU libraries up to IDF 6.2. The root `CMakeLists.txt` falls back to the `6.2/${IDF_TARGET}` archive when the current IDF's `libbmi270_sensor.a` is absent, so the project builds on IDF 6.3. Remove that fallback once the component publishes IDF 6.3 binaries.

---

## Flashing & Serial Monitor Notes

> **Important**: ESP-Mosaico's primary USB Type-C port is wired to the **USB-OTG** peripheral and the board has an internal battery.

1. **Enter Download Mode**:
   After plugging in the USB Type-C cable, **press and hold both the `BOOT` button and the Power button for a few seconds, then release** so the chip enters ROM Download Mode and enumerates `/dev/ttyACM0`.
2. **Run `flash` and `monitor` Separately**:
   Do **not** run `idf.py flash monitor` in a single command. After flashing resets the chip into application firmware, TinyUSB CDC takes 1–2 seconds to re-enumerate `/dev/ttyACM0`; running `flash monitor` directly will fail to find the port before re-enumeration completes.
   Run them as two separate commands instead:
   ```bash
   # Step 1: Flash the firmware (also writes the audio partition)
   idf.py -p /dev/ttyACM0 flash

   # Step 2: Wait 1-2s for /dev/ttyACM0 to re-enumerate, then start monitor
   idf.py -p /dev/ttyACM0 monitor
   ```

---

## Usage

### 1. Touchscreen UI
1. On the **Scan** tab, tap `Cfg: AAC` to open the codec modal: pick `AAC` or `SBC`, then sample rate (`Auto / 44.1k / 48k`), channel mode (`Auto / J-St / Stereo / Mono`) and, in SBC mode, bitpool (`Auto / 2..35 / 2..53`). Tap `Apply / Reconfig` to apply it to the running stream.
2. Tap `Scan` to discover nearby headphones or speakers, then tap a device in the list to connect. For first-time pairing, verify the 6-digit passkey in the on-screen popup and tap `Confirm`.
3. Use the **Play** tab to play/pause, switch tracks, cycle `Rep: Off/Single/All`, and adjust absolute volume — or control playback directly from your headset buttons.
4. Manage bonded devices and disconnect on the **Bonds** tab, inspect protocol/codec/link details on the **Status** tab, and watch protocol events on the **Log** tab.

### 2. Serial Console (`mosaico> `)
Once `idf.py -p /dev/ttyACM0 monitor` is connected, press Enter to use the interactive CLI:

| Command | Description |
| :--- | :--- |
| `scan` / `stop` | Start / stop Bluetooth inquiry scan |
| `list` | Print discovered devices |
| `connect <idx\|mac> [bond]` | Connect by scan index, bond index (`bond`), or MAC address |
| `disconnect` | Disconnect active A2DP link |
| `bonds` | List bonded devices from NVS |
| `unbond <idx\|mac>` | Remove a bonded device |
| `play` / `pause` | Start / suspend A2DP media stream |
| `next` / `prev` | Switch track |
| `repeat [off\|single\|all]` | Show or set the repeat mode |
| `codec <aac\|sbc> [auto\|44k\|48k] [auto\|js\|stereo\|mono] [auto\|35\|53]` | Show or apply codec / sample rate / channel mode / SBC bitpool (applies live) |
| `vol <0-127>` | Set AVRCP absolute volume |
| `log [clear]` | Dump the event log newest-first, or clear it |
| `status` | Print A2DP link stats, AVRCP state, and player position |
| `help` | Show all available commands |

---

## Configuration

Set via `idf.py menuconfig` → **Mosaico A2DP Source**:

| Option | Default | Description |
| :--- | :--- | :--- |
| `CONFIG_MASAICO_SSP_ENABLED` | `y` | Enable Secure Simple Pairing (Numeric Comparison). Disable to use legacy PIN pairing only. |
| `CONFIG_MASAICO_DEVICE_NAME` | `"MOSAICO_SRC"` | Name advertised to speakers and headphones. |
