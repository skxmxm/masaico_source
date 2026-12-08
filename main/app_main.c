/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_console.h"
#include "esp_err.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_console.h"
#include "tinyusb_default_config.h"

#include "bt_app_core.h"
#include "bt_evt_log.h"
#include "bt_gap.h"
#include "bt_player.h"
#include "player.h"
#include "ui.h"

#define APP_TAG "MASAICO_APP"

static int cmd_scan(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!bt_gap_scan_start()) {
        printf("Failed to start scan.\n");
        return 1;
    }
    printf("Scanning...\n");
    return 0;
}

static int cmd_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_gap_scan_cancel();
    printf("Scan cancelled.\n");
    return 0;
}

static int cmd_list(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_gap_print_devices();
    return 0;
}

static int cmd_connect(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: connect <index|aa:bb:cc:dd:ee:ff> [bond]\n");
        return 1;
    }
    bool use_bond = (argc >= 3 && strcmp(argv[2], "bond") == 0);
    esp_bd_addr_t bda;
    if (!bt_gap_resolve(argv[1], use_bond, bda)) {
        printf("Invalid target '%s'. Use 'list' or 'bonds'.\n", argv[1]);
        return 1;
    }
    if (!bt_player_connect(bda)) {
        printf("Failed to dispatch connect.\n");
        return 1;
    }
    return 0;
}

static int cmd_disconnect(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_player_disconnect();
    return 0;
}

static int cmd_bonds(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_gap_print_bonds();
    return 0;
}

static int cmd_unbond(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: unbond <index|aa:bb:cc:dd:ee:ff>\n");
        return 1;
    }
    esp_bd_addr_t bda;
    if (!bt_gap_resolve(argv[1], true, bda)) {
        printf("Invalid bond target '%s'.\n", argv[1]);
        return 1;
    }
    if (!bt_gap_unbond(bda)) {
        printf("Failed to unbond.\n");
        return 1;
    }
    printf("Unbonded.\n");
    return 0;
}

static int cmd_play(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_player_media_start();
    return 0;
}

static int cmd_pause(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_player_media_suspend();
    return 0;
}

static int cmd_next(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    player_next();
    player_info_t info;
    player_get_info(&info);
    printf("Track: %s\n", info.track ? info.track->title : "<none>");
    return 0;
}

static int cmd_prev(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    player_prev();
    player_info_t info;
    player_get_info(&info);
    printf("Track: %s\n", info.track ? info.track->title : "<none>");
    return 0;
}

static int cmd_vol(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: vol <0-127>\n");
        return 1;
    }
    int vol = atoi(argv[1]);
    if (vol < 0) {
        vol = 0;
    } else if (vol > 127) {
        vol = 127;
    }
    bt_player_set_abs_volume((uint8_t)vol);
    return 0;
}

static int cmd_codec(int argc, char **argv)
{
    bt_player_codec_cfg_t cfg;
    bt_player_get_codec_cfg(&cfg);
    if (argc < 2) {
        printf("Codec cfg: codec=%s sr=%s ch=%s bp=%s\n",
               cfg.codec_pref == BT_PLAYER_CODEC_PREF_AAC ? "aac" : "sbc",
               cfg.sample_rate == BT_PLAYER_SR_44K ? "44.1k" : (cfg.sample_rate == BT_PLAYER_SR_48K ? "48k" : "auto"),
               cfg.ch_mode == BT_PLAYER_CH_JOINT_STEREO ? "js" : (cfg.ch_mode == BT_PLAYER_CH_STEREO ? "stereo" : (cfg.ch_mode == BT_PLAYER_CH_MONO ? "mono" : "auto")),
               cfg.sbc_bp == BT_PLAYER_BP_2_35 ? "2..35" : (cfg.sbc_bp == BT_PLAYER_BP_2_53 ? "2..53" : "auto"));
        printf("Usage: codec <aac|sbc> [auto|44k|48k] [auto|js|stereo|mono] [auto|35|53]\n");
        return 0;
    }
    if (strcmp(argv[1], "aac") == 0) {
        cfg.codec_pref = BT_PLAYER_CODEC_PREF_AAC;
    } else if (strcmp(argv[1], "sbc") == 0) {
        cfg.codec_pref = BT_PLAYER_CODEC_PREF_SBC;
    } else {
        printf("Invalid codec '%s' (use aac|sbc)\n", argv[1]);
        return 1;
    }
    if (argc >= 3) {
        if (strcmp(argv[2], "44k") == 0) cfg.sample_rate = BT_PLAYER_SR_44K;
        else if (strcmp(argv[2], "48k") == 0) cfg.sample_rate = BT_PLAYER_SR_48K;
        else cfg.sample_rate = BT_PLAYER_SR_AUTO;
    }
    if (argc >= 4) {
        if (strcmp(argv[3], "js") == 0) cfg.ch_mode = BT_PLAYER_CH_JOINT_STEREO;
        else if (strcmp(argv[3], "stereo") == 0) cfg.ch_mode = BT_PLAYER_CH_STEREO;
        else if (strcmp(argv[3], "mono") == 0) cfg.ch_mode = BT_PLAYER_CH_MONO;
        else cfg.ch_mode = BT_PLAYER_CH_AUTO;
    }
    if (argc >= 5) {
        if (strcmp(argv[4], "35") == 0) cfg.sbc_bp = BT_PLAYER_BP_2_35;
        else if (strcmp(argv[4], "53") == 0) cfg.sbc_bp = BT_PLAYER_BP_2_53;
        else cfg.sbc_bp = BT_PLAYER_BP_AUTO;
    }
    bt_player_apply_codec_cfg(&cfg, true);
    printf("Applied codec config.\n");
    return 0;
}

static int cmd_repeat(int argc, char **argv)
{
    if (argc < 2) {
        player_info_t info;
        player_get_info(&info);
        const char *mode_str = info.repeat == PLAYER_REPEAT_OFF ? "off"
                               : (info.repeat == PLAYER_REPEAT_SINGLE ? "single" : "all");
        printf("Repeat: %s\nUsage: repeat <off|single|all>\n", mode_str);
        return 0;
    }
    if (strcmp(argv[1], "off") == 0) {
        player_set_repeat(PLAYER_REPEAT_OFF);
    } else if (strcmp(argv[1], "single") == 0) {
        player_set_repeat(PLAYER_REPEAT_SINGLE);
    } else if (strcmp(argv[1], "all") == 0) {
        player_set_repeat(PLAYER_REPEAT_ALL);
    } else {
        printf("Invalid repeat mode '%s' (use off|single|all)\n", argv[1]);
        return 1;
    }
    printf("Repeat set to %s.\n", argv[1]);
    return 0;
}

static int cmd_log(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "clear") == 0) {
        bt_evt_log_clear();
        printf("Event log cleared.\n");
        return 0;
    }
    bt_evt_log_entry_t entries[BT_EVT_LOG_MAX];
    int n = bt_evt_log_snapshot(entries, BT_EVT_LOG_MAX);
    printf("Event log (%d/%d, newest first):\n", n, BT_EVT_LOG_MAX);
    for (int i = 0; i < n; i++) {
        const bt_evt_log_entry_t *e = &entries[i];
        const char *lvl = e->lvl == BT_EVT_LVL_ERR ? "E" : (e->lvl == BT_EVT_LVL_WARN ? "W" : "I");
        printf("  %4" PRIu32 ".%" PRIu32 "s [%s/%s] %s\n",
               e->ts_ms / 1000U, (e->ts_ms % 1000U) / 100U,
               bt_evt_cat_str(e->cat), lvl, e->msg);
    }
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_player_print_status();
    player_info_t info;
    player_get_info(&info);
    printf("Player: state=%d track=%s pos=%" PRIu32 "/%" PRIu32 "ms rep=%d\n",
           info.state, info.track ? info.track->title : "<none>",
           info.position_ms, info.duration_ms, info.repeat);
    return 0;
}

static void register_console_commands(void)
{
    const esp_console_cmd_t cmds[] = {
        {.command = "scan", .help = "Start Bluetooth inquiry scan", .func = cmd_scan},
        {.command = "stop", .help = "Stop Bluetooth inquiry scan", .func = cmd_stop},
        {.command = "list", .help = "List scanned devices", .func = cmd_list},
        {.command = "connect", .help = "Connect: connect <idx|mac> [bond]", .func = cmd_connect},
        {.command = "disconnect", .help = "Disconnect A2DP", .func = cmd_disconnect},
        {.command = "bonds", .help = "List bonded devices", .func = cmd_bonds},
        {.command = "unbond", .help = "Remove bond: unbond <idx|mac>", .func = cmd_unbond},
        {.command = "play", .help = "Start A2DP media stream", .func = cmd_play},
        {.command = "pause", .help = "Suspend A2DP media stream", .func = cmd_pause},
        {.command = "next", .help = "Switch to next track", .func = cmd_next},
        {.command = "prev", .help = "Switch to previous track", .func = cmd_prev},
        {.command = "vol", .help = "Set AVRCP absolute volume <0-127>", .func = cmd_vol},
        {.command = "repeat", .help = "Set repeat mode: repeat [off|single|all]", .func = cmd_repeat},
        {.command = "codec", .help = "Configure codec: codec <aac|sbc> [auto|44k|48k] [auto|js|stereo|mono] [auto|35|53]", .func = cmd_codec},
        {.command = "log", .help = "Show or clear event log: log [clear]", .func = cmd_log},
        {.command = "status", .help = "Show A2DP/AVRCP/Link/Player status", .func = cmd_status},
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
}

static void console_task(void *arg)
{
    char line[128];
    size_t pos = 0;

    (void)arg;
    setvbuf(stdin, NULL, _IONBF, 0);
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\nMasaico A2DP Source ready. Type 'help' for commands.\n");
    printf("masaico> ");

    for (;;) {
        int ch = fgetc(stdin);
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            clearerr(stdin);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            putchar('\n');
            line[pos] = '\0';
            if (pos > 0) {
                int ret = 0;
                esp_err_t err = esp_console_run(line, &ret);
                if (err == ESP_ERR_NOT_FOUND) {
                    printf("Unknown command: %s\n", line);
                } else if (err == ESP_ERR_INVALID_ARG) {
                    /* empty */
                } else if (err != ESP_OK) {
                    printf("Command error: %s\n", esp_err_to_name(err));
                } else if (ret != 0) {
                    printf("Command returned %d\n", ret);
                }
                pos = 0;
            }
            printf("masaico> ");
        } else if (ch == '\b' || ch == 0x7f) {
            if (pos > 0) {
                pos--;
                printf("\b \b");
            }
        } else if (ch >= 0x20 && ch < 0x7f) {
            if (pos + 1 < sizeof(line)) {
                line[pos++] = (char)ch;
                putchar(ch);
            }
        }
    }
}

static void start_console(void)
{
    const tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

    tinyusb_config_cdcacm_t acm_cfg = {0};
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&acm_cfg));
    ESP_ERROR_CHECK(tinyusb_console_init(TINYUSB_CDC_ACM_0));

    esp_console_config_t console_cfg = ESP_CONSOLE_CONFIG_DEFAULT();
    console_cfg.max_cmdline_length = 128;
    ESP_ERROR_CHECK(esp_console_init(&console_cfg));
    esp_console_register_help_command();
    register_console_commands();

    xTaskCreate(console_task, "console", 4096, NULL, 2, NULL);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if ((ret = esp_bt_controller_init(&bt_cfg)) != ESP_OK) {
        ESP_LOGE(APP_TAG, "bt_controller_init failed: %s", esp_err_to_name(ret));
        return;
    }
    if ((ret = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) != ESP_OK) {
        ESP_LOGE(APP_TAG, "bt_controller_enable failed: %s", esp_err_to_name(ret));
        return;
    }

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
#if !CONFIG_MASAICO_SSP_ENABLED
    bluedroid_cfg.ssp_en = false;
#endif
    if ((ret = esp_bluedroid_init_with_cfg(&bluedroid_cfg)) != ESP_OK) {
        ESP_LOGE(APP_TAG, "bluedroid_init failed: %s", esp_err_to_name(ret));
        return;
    }
    if ((ret = esp_bluedroid_enable()) != ESP_OK) {
        ESP_LOGE(APP_TAG, "bluedroid_enable failed: %s", esp_err_to_name(ret));
        return;
    }

#if CONFIG_MASAICO_SSP_ENABLED
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
    esp_bt_gap_set_pin(pin_type, 4, pin_code);

    bt_evt_log_init();
    player_init();
    bt_gap_init();
    bt_app_task_start_up();
    bt_player_init();

    ui_init();
    start_console();
}
