idf_component_register(
    SRCS "storage_test.cc"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_sdmmc fatfs sdmmc esp_timer
)
