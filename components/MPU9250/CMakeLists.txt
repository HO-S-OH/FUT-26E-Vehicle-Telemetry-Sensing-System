idf_component_register(SRCS "MPU9250.c"
                    INCLUDE_DIRS "."
                    REQUIRES  log  esp_driver_i2c driver)
