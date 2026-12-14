idf_component_register(SRCS "MPU6050.c"
                    INCLUDE_DIRS "."
                    REQUIRES  log  esp_driver_i2c driver esp_timer freertos )
