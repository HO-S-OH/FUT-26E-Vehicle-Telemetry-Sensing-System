idf_component_register(SRCS "ble_app.c"
                    INCLUDE_DIRS "."
                    REQUIRES  bt  nvs_flash freertos log esp_timer driver   )
