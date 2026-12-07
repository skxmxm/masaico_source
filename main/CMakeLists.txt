idf_component_register(SRCS "app_main.c" "bt_app_core.c" "bt_gap.c" "bt_player.c" "encode_task.c" "lv_font_gb2312_16.c" "player.c" "ui.c"
                       PRIV_REQUIRES bt nvs_flash console
                       INCLUDE_DIRS ".")
