idf_component_register(
    SRCS "app_main.c" "board.c" "board_rgb.c" "mission.c" "line_follow.c" "gray_model.c" "ai_track.c" "track_record.c" "course.c" "settings.c" "setup_web.c" "test_log.c" "cloud_control.c" "servo_probe.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_mcpwm esp_driver_pcnt esp_driver_rmt esp_driver_uart
                  esp_event esp_hal_gpio esp_http_client esp_http_server lwip mbedtls esp_hw_support esp_netif esp_system esp_timer esp_wifi nvs_flash
    EMBED_TXTFILES "setup.html"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

# The hardware atomic operations in board.c only access its internal DRAM
# guard words. The PSRAM workaround remains enabled for all other sources.
if(CONFIG_STDATOMIC_S32C1I_SPIRAM_WORKAROUND AND CONFIG_IDF_TOOLCHAIN_GCC)
    set_source_files_properties(board.c PROPERTIES COMPILE_OPTIONS "-mno-disable-hardware-atomics")
endif()
