idf_component_register(SRCS "Serial.c"
                    INCLUDE_DIRS "."
                    REQUIRES  log  esp_driver_i2c driver esp_driver_uart)
