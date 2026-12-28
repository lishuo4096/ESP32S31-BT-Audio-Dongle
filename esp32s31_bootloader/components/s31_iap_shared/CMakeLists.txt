if(BOOTLOADER_BUILD)
    idf_component_register(
        SRCS "s31_iap_boot.c"
        INCLUDE_DIRS "include"
        REQUIRES bootloader_support spi_flash esp_rom log
    )
else()
    idf_component_register(
        SRCS "s31_iap_boot.c"
        INCLUDE_DIRS "include"
        REQUIRES bootloader_support esp_partition app_update esp_system esp_timer esp_rom log
    )
endif()
