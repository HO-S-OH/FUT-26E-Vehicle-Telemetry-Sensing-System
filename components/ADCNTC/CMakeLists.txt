idf_component_register(SRCS "ADCNTC.c"
                    INCLUDE_DIRS "."
                    REQUIRES  vfs  log   esp_timer esp_adc fatfs sdmmc)
