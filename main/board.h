#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

i2c_master_bus_handle_t board_i2c_init(void);
esp_err_t board_reg_write(uint8_t addr, uint8_t reg, uint8_t val);
esp_err_t board_reg_read(uint8_t addr, uint8_t reg, uint8_t *out, size_t n);

// One-time setup after a cold boot (PMIC config, silence codec/touch/PA).
void board_cold_boot_setup(void);

int  board_battery_percent(void);   // -1 if no battery / unknown
bool board_is_charging(void);

// Display (only used in high-speed mode)
esp_err_t board_display_init(esp_lcd_panel_io_handle_t *io, esp_lcd_panel_handle_t *panel);
void board_display_sleep(esp_lcd_panel_io_handle_t io);
