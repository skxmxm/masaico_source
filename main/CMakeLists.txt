idf_component_register(SRCS "app_main.c" "bt_app_core.c" "bt_evt_log.c" "bt_gap.c" "bt_player.c" "encode_task.c" "lv_font_gb2312_16.c" "player.c" "ui.c"
                       PRIV_REQUIRES bt nvs_flash console esp_partition
                       INCLUDE_DIRS ".")

set(AUDIO_PACK_BIN "${CMAKE_BINARY_DIR}/audio_pack.bin")
set(AUDIO_PACK_SCRIPT "${CMAKE_SOURCE_DIR}/tools/gen_audio_pack.py")

add_custom_command(
    OUTPUT "${AUDIO_PACK_BIN}"
    COMMAND "${PYTHON}" "${AUDIO_PACK_SCRIPT}" -o "${AUDIO_PACK_BIN}"
    DEPENDS "${AUDIO_PACK_SCRIPT}"
    COMMENT "Generating audio_pack.bin for 'audio' Flash partition"
    VERBATIM
)

add_custom_target(audio_pack_bin ALL DEPENDS "${AUDIO_PACK_BIN}")
add_dependencies(${COMPONENT_LIB} audio_pack_bin)
esptool_py_flash_to_partition(flash "audio" "${AUDIO_PACK_BIN}")
