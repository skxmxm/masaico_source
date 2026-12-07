/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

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

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    bt_player_print_status();
    player_info_t info;
    player_get_info(&info);
    printf("Player: state=%d track=%s\n",
           info.state, info.track ? info.track->title : "<none>");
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
        {.command = "next", .help = "Switch to next test tone", .func = cmd_next},
        {.command = "prev", .help = "Switch to previous test tone", .func = cmd_prev},
        {.command = "vol", .help = "Set AVRCP absolute volume <0-127>", .func = cmd_vol},
        {.command = "status", .help = "Show A2DP/AVRCP/Player status", .func = cmd_status},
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

    player_init();
    bt_gap_init();
    bt_app_task_start_up();
    bt_player_init();

    ui_init();
    start_console();
}
