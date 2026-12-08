# Mosaico A2DP Source Bluetooth Test Terminal

A Classic Bluetooth host-side (A2DP Source + AVRCP CT/TG) test and diagnostic terminal built for **ESP-Mosaico (ESP32-S31)** on top of `~/masaico-esp-idf` (`feat/a2dp_source_issues` branch), featuring a 480×480 AMOLED LVGL touchscreen UI and a USB-OTG CDC serial console.

---

## Features

- **Bluetooth Scanning & Pairing**
  - GAP device discovery parsing device names, MAC addresses, RSSI, and Class of Device (COD), highlighting audio rendering sinks (`[AUDIO]` / `ESP_BT_COD_SRVC_RENDERING`).
  - `DisplayYesNo` IO Capability with an on-screen modal dialog to confirm or reject 6-digit SSP numeric comparison passkeys.
  - Persistent bonding stored in Bluedroid NVS (erased only on NVS version mismatch / no free pages), with one-tap reconnect and unbond support.
- **A2DP Source Dual Codec & Synthesized Test Audio**
  - Uses Bluedroid's external codec path with `esp_audio_codec`, registering both **AAC (M24)** and **SBC** Stream End Points (SEPs).
  - UI toggle between `Codec: AAC` and `Codec: SBC`: in AAC mode, AAC-LC is preferred and automatically falls back to SBC if the peer sink does not support AAC.
  - 6 built-in real-time synthesized PCM test tones (no SD card or local audio files required):
    1. `1 kHz Sine Tone`
    2. `440 Hz Sine (A4)`
    3. `250 Hz Bass Tone`
    4. `4 kHz High Tone`
    5. `Dual 440+880 Hz`
    6. `Sweep 200-2k Hz`
- **AVRCP Control & Bidirectional Sync**
  - Supports AVRCP Absolute Volume (`esp_avrc_ct_send_set_absolute_volume_cmd_by_handle`) with bidirectional volume notifications.
  - Enables AVRCP Target passthrough command filtering and metadata/status responses, allowing connected headphones/speakers to control Play, Pause, Stop, Next, and Previous track, while reporting playback status and track changes back to the peer.
- **4-Page LVGL Touchscreen UI (with CJK Font Support)**
  - **Scan**: `Scan/Stop` control, `Codec: AAC/SBC` preference toggle, and scrollable device list (tap to connect).
  - **Bonds**: Bonded device list highlighting the active connected device with `Disc` (Disconnect) / `Conn` (Reconnect) / `Del` (Unbond) actions.
  - **Play**: Connected peer info, track index/title, playback & negotiated codec state (`AAC` / `SBC`), `Prev / Play-Pause / Next` buttons, and `0–127` absolute volume slider.
  - **Status**: Single-page overview of peer info, A2DP state/handle/media/delay, codec preference & negotiated parameters, and AVRCP CT/TG capabilities.

---

## Hardware & Build Requirements

- **Target**: `esp32s31` (ESP-Mosaico, 16MB Flash + 16MB PSRAM)
- **ESP-IDF**: `~/masaico-esp-idf` (`feat/a2dp_source_issues` branch)

```bash
source ~/masaico-esp-idf/export.sh
idf.py set-target esp32s31
idf.py build
```

---

## Flashing & Serial Monitor Notes

> **Important**: ESP-Mosaico's primary USB Type-C port is wired to the **USB-OTG** peripheral and the board has an internal battery.

1. **Enter Download Mode**:
   After plugging in the USB Type-C cable, **press and hold both the `BOOT` button and the Power button for a few seconds, then release** so the chip enters ROM Download Mode and enumerates `/dev/ttyACM0`.
2. **Run `flash` and `monitor` Separately**:
   Do **not** run `idf.py flash monitor` in a single command. After flashing resets the chip into application firmware, TinyUSB CDC takes 1–2 seconds to re-enumerate `/dev/ttyACM0`; running `flash monitor` directly will fail to find the port before re-enumeration completes.
   Run them as two separate commands instead:
   ```bash
   # Step 1: Flash the firmware
   idf.py -p /dev/ttyACM0 flash

   # Step 2: Wait 1-2s for /dev/ttyACM0 to re-enumerate, then start monitor
   idf.py -p /dev/ttyACM0 monitor
   ```

---

## Usage

### 1. Touchscreen UI
1. On the **Scan** tab, tap `Codec: AAC` / `Codec: SBC` to choose your preferred codec, then tap `Scan` to discover nearby headphones or speakers.
2. Tap a device in the list to connect. For first-time pairing, verify the 6-digit passkey in the on-screen popup and tap `Confirm`.
3. Use the **Play** tab to play/pause, switch test tones, and adjust absolute volume, or control playback directly from your headset buttons.
4. Manage bonded devices and disconnect on the **Bonds** tab, and inspect protocol/codec details on the **Status** tab.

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
| `next` / `prev` | Switch test tone |
| `vol <0-127>` | Set AVRCP absolute volume |
| `status` | Print A2DP / AVRCP / Player status |
| `help` | Show all available commands |
