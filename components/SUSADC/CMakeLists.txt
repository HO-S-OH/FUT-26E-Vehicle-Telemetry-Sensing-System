idf_component_register(SRCS "SUSADC.c"
                    INCLUDE_DIRS "."
                    REQUIRES  vfs  log   esp_timer esp_adc fatfs sdmmc)
