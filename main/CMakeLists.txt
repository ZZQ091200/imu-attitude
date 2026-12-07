idf_component_register(SRCS "main.c" "calib.c" "board.c" "imu.c" "ble.c" "ui.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_lcd esp_driver_i2c esp_driver_spi esp_driver_gpio bt nvs_flash esp_timer)
