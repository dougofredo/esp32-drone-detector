set(ESP_SDR_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../third_party/esp-sdr")

if(NOT IDF_TARGET STREQUAL "esp32")
    message(FATAL_ERROR "apps/ocusync_sdr Phase 2 currently targets classic esp32 (ESP-WROOM-32D).")
endif()

idf_component_register(
    SRCS
        "main.c"
        "sdr_capture.c"
        "${ESP_SDR_ROOT}/main/common/rx_recalibration.c"
        "${ESP_SDR_ROOT}/main/common/rx_calibration_state.c"
    INCLUDE_DIRS
        "."
    PRIV_INCLUDE_DIRS
        "${ESP_SDR_ROOT}/main/common"
    REQUIRES
        ocusync_dsp
        esp_driver_gpio
        esp_driver_uart
        esp_hw_support
        esp_phy
        esp_wifi
        esp_event
        esp_timer
        nvs_flash
)

# Enforce ESP-SDR SRAM aperture guard (0x3ffe8000..0x3fff8000) and RX DC calibration hook
target_link_options(${COMPONENT_LIB} INTERFACE
    "-T${ESP_SDR_ROOT}/main/targets/esp32/sram_guard.ld"
    "-Wl,--wrap=chip_v7_set_chan_ana"
)
