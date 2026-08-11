idf_component_register(SRCS "HX711.c"
                    INCLUDE_DIRS "."
                    REQUIRES   esp_driver_gpio driver log freertos)

