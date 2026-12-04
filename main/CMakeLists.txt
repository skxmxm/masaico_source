idf_component_register(SRCS "app_main.c" "bt_app_core.c" "bt_gap.c" "bt_player.c" "player.c"
                       PRIV_REQUIRES bt nvs_flash console
                       INCLUDE_DIRS ".")
