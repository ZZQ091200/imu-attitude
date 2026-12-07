#pragma once

// ===================== tunables =====================
// Periodic report interval while sleeping.
// DEBUG: 60 s. When everything is verified, change to 3600 (1 hour).
#define REPORT_INTERVAL_S      60

// How long the periodic BLE advertisement burst lasts (ms).
#define ADV_BURST_MS           600

// High-speed mode: go back to deep sleep after this many seconds without
// a BLE client connected (button press resets the timer).
#define HS_IDLE_TIMEOUT_S      180

#define HS_IMU_HZ              100   // IMU sampling + fusion rate
#define HS_NOTIFY_HZ           50    // BLE notify rate
#define HS_UI_MS               40    // UI refresh period

#define DEV_NAME               "IMU-ATT"
#define MFG_COMPANY_ID         0xFFFF  // "test / unassigned" company id
#define PKT_MAGIC0             'I'
#define PKT_MAGIC1             'A'

// The board was measured flat with az = -1 g, i.e. the chip's +Z points
// down when the screen faces up. Rotate 180 deg about X so that
// body +Z = screen normal (up when lying screen-up).
#define IMU_FLIP_180_X         1

// ===================== pins (Waveshare ESP32-S3-Touch-AMOLED-1.8 v2) =====================
#define PIN_I2C_SDA            15
#define PIN_I2C_SCL            14
#define PIN_BOOT_BTN           0
#define PIN_AUDIO_PA           46

#define PIN_LCD_CS             12
#define PIN_LCD_PCLK           11
#define PIN_LCD_D0             4
#define PIN_LCD_D1             5
#define PIN_LCD_D2             6
#define PIN_LCD_D3             7
#define LCD_H_RES              368
#define LCD_V_RES              448
#define LCD_OFFSET_X           16

#define I2C_ADDR_AXP2101       0x34
#define I2C_ADDR_ES8311        0x18
#define I2C_ADDR_CST816        0x15
#define I2C_ADDR_TCA9554       0x20
