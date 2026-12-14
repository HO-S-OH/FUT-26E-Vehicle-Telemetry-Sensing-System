idf_component_register(SRCS "sdspi.c"
                    INCLUDE_DIRS "."
                    REQUIRES   fatfs sdmmc esp_driver_sdspi driver log esp_timer freertos)
