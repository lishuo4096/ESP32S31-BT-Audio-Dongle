idf_component_register(
    SRCS
        "app_main.c"
        "uac2_descriptors.c"
        "uac2_device.c"
        "uac2_usb_intr.c"
        "uac2_iso_probe.c"
        "uac2_console.c"
        "uac2_diag.c"
        "uac2_led.c"
        "audio_ring.c"
        "audio_dsp.c"
        "audio_backend_bt.c"
        "audio_encoder_pipeline.c"
        "bt_a2dp_mgr.c"
        "bt_le_audio_tx.c"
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
        bt_ldac_ext
        codec_ldac
        codec_fdk_aac
        codec_sbc
        codec_lhdcv5_enc
        codec_openaptx
        codec_liblc3
)

# Compile real-time floating-point DSP & Two-Stage Resampler at -O3 for ESP32-S31 RISC-V FPU
set_source_files_properties("audio_dsp.c" "audio_encoder_pipeline.c" PROPERTIES COMPILE_FLAGS "-O3 -fno-math-errno -fno-trapping-math")

# Expose main/tusb_config.h to espressif/tinyusb component
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PRIVATE "${CMAKE_CURRENT_LIST_DIR}")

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
