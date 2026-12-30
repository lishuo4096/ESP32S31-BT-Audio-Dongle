idf_component_register(
    SRCS
        "app_main.c"
        "uac2_descriptors.c"
        "uac2_device.c"
        "uac2_usb_intr.c"
        "uac2_iso_probe.c"
        "uac2_diag.c"
        "uac2_led.c"
        "audio_ring.c"
        "s31_asrc.c"
        "audio_backend_a2dp_rx.c"
        "audio_decoder_pipeline.c"
        "audio_dsp.c"
        "bt_a2dp_sink_app.c"
        "bt_le_audio_rx.c"
        "rx_console.c"
        "cpu_prof.c"
        "cpu_oc.c"
        "panic_capture.c"
    INCLUDE_DIRS "."
    REQUIRES
        s31_iap_shared
        app_update
        esp_partition
        spi_flash
        esp_psram
        nvs_flash
        esp_driver_gpio
        esp_driver_rmt
        esp_driver_tsens
        esp_hw_support
        esp_phy
        esp_timer
        led_strip
        bt
        bt_ldac_rx_ext
        codec_ldacdec
        codec_fdk_aac_dec
        codec_sbc
        codec_lhdcv5_dec
        codec_openaptx
        codec_liblc3
)

# Expose main/tusb_config.h to espressif/tinyusb component
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
set_source_files_properties("audio_dsp.c" "audio_backend_a2dp_rx.c" "s31_asrc.c" PROPERTIES COMPILE_OPTIONS "-O3")

target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=esp_panic_handler"
    "-Wl,--wrap=panic_print_char"
    "-Wl,--wrap=panic_print_str"
    "-Wl,--wrap=panic_print_hex"
    "-Wl,--wrap=panic_print_dec"
)

if(CONFIG_UAC2_USB_INTR_LEVEL2)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_intr_alloc")
endif()
