idf_component_register(SRCS "lv_port.c"
                    INCLUDE_DIRS "."
                    REQUIRES   lvgl esp_lcd log  esp_timer 
                     esp_driver_gpio esp_lvgl_port freertos esp_lcd_st7796)
