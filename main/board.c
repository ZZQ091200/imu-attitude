#include "board.h"
#include "config.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_io_expander_tca9554.h"
#include "esp_lcd_co5300.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board";
static i2c_master_bus_handle_t s_bus;

i2c_master_bus_handle_t board_i2c_init(void)
{
    if (s_bus) return s_bus;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = 1,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &s_bus));
    return s_bus;
}

// Short-lived device handles: fine for the low-rate register pokes done here.
static esp_err_t with_dev(uint8_t addr, i2c_master_dev_handle_t *dev)
{
    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    return i2c_master_bus_add_device(s_bus, &dc, dev);
}

esp_err_t board_reg_write(uint8_t addr, uint8_t reg, uint8_t val)
{
    i2c_master_dev_handle_t d;
    esp_err_t r = with_dev(addr, &d);
    if (r != ESP_OK) return r;
    uint8_t b[2] = {reg, val};
    r = i2c_master_transmit(d, b, 2, 50);
    i2c_master_bus_rm_device(d);
    return r;
}

esp_err_t board_reg_read(uint8_t addr, uint8_t reg, uint8_t *out, size_t n)
{
    i2c_master_dev_handle_t d;
    esp_err_t r = with_dev(addr, &d);
    if (r != ESP_OK) return r;
    r = i2c_master_transmit_receive(d, &reg, 1, out, n, 50);
    i2c_master_bus_rm_device(d);
    return r;
}

static void pmic_setup(void)
{
    const uint8_t a = I2C_ADDR_AXP2101;
    if (i2c_master_probe(s_bus, a, 50) != ESP_OK) {
        ESP_LOGW(TAG, "AXP2101 not found");
        return;
    }
    board_reg_write(a, 0x22, 0b110);  // PWRON > OFFLEVEL as power-off source
    board_reg_write(a, 0x27, 0x10);   // hold PWR 4 s to power off
    board_reg_write(a, 0x80, 0x01);   // only DC1 (3.3 V system rail) on
    board_reg_write(a, 0x82, (3300 - 1500) / 100);
    board_reg_write(a, 0x90, 0x00);   // all LDOs off (ALDO1 = mic, not needed here)
    board_reg_write(a, 0x91, 0x00);
    board_reg_write(a, 0x64, 0x02);   // charge voltage 4.1 V
    board_reg_write(a, 0x61, 0x02);   // precharge 50 mA
    board_reg_write(a, 0x62, 0x08);   // charge current 200 mA
    board_reg_write(a, 0x63, 0x01);   // termination 25 mA
    uint8_t v;
    if (board_reg_read(a, 0x18, &v, 1) == ESP_OK) {
        board_reg_write(a, 0x18, v | 0x08);  // make sure the fuel gauge is on
    }
}

// Put the ES8311 codec into its lowest-power state (sequence from esp-adf es8311 deinit).
static void codec_power_down(void)
{
    const uint8_t a = I2C_ADDR_ES8311;
    if (i2c_master_probe(s_bus, a, 50) != ESP_OK) {
        ESP_LOGW(TAG, "ES8311 not found");
        return;
    }
    const uint8_t seq[][2] = {
        {0x32, 0x00}, {0x17, 0x00}, {0x0E, 0xFF}, {0x12, 0x02}, {0x14, 0x00},
        {0x0D, 0xFA}, {0x15, 0x00}, {0x02, 0x10}, {0x00, 0x00}, {0x00, 0x1F},
        {0x01, 0x30}, {0x01, 0x00}, {0x45, 0x00}, {0x0D, 0xFC}, {0x02, 0x00},
    };
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        board_reg_write(a, seq[i][0], seq[i][1]);
    }
}

// Log every device that answers on the I2C bus (cold boot only).
static void i2c_scan(void)
{
    char buf[200];
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_bus, a, 20) == ESP_OK) n += snprintf(buf + n, sizeof(buf) - n, " 0x%02X", a);
    }
    ESP_LOGI(TAG, "I2C devices:%s", n ? buf : " none");
}

void board_cold_boot_setup(void)
{
    i2c_scan();
    // Audio power amplifier off.
    gpio_config_t pa = {.pin_bit_mask = 1ULL << PIN_AUDIO_PA, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&pa);
    gpio_set_level(PIN_AUDIO_PA, 0);

    pmic_setup();
    codec_power_down();
}

int board_battery_percent(void)
{
    uint8_t st = 0, pct = 0;
    if (board_reg_read(I2C_ADDR_AXP2101, 0x00, &st, 1) != ESP_OK) return -1;
    if (!(st & 0x08)) return -1;  // battery not present
    if (board_reg_read(I2C_ADDR_AXP2101, 0xA4, &pct, 1) != ESP_OK) return -1;
    return pct > 100 ? 100 : pct;
}

bool board_is_charging(void)
{
    uint8_t v = 0;
    if (board_reg_read(I2C_ADDR_AXP2101, 0x01, &v, 1) != ESP_OK) return false;
    return ((v >> 5) & 0x03) == 1;
}

// ---------------- display ----------------
#define LCD_OPCODE_WRITE_CMD 0x02UL

static const co5300_lcd_init_cmd_t lcd_init_cmds[] = {
    {0x11, (uint8_t[]){0x00}, 0, 120},  // sleep out
    {0xFE, (uint8_t[]){0x20}, 1, 0},
    {0x19, (uint8_t[]){0x10}, 1, 0},
    {0x1C, (uint8_t[]){0xA0}, 1, 0},
    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xC0}, 1, 0},  // brightness ~75%
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x00, 0x01, 0xDF}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xDF}, 4, 0},
    {0x36, (uint8_t[]){0x00}, 1, 0},
    {0x29, (uint8_t[]){0x00}, 0, 20},   // display on
};

static void tca9554_reset_pulse(void)
{
    esp_io_expander_handle_t ex = NULL;
    if (esp_io_expander_new_i2c_tca9554(s_bus, I2C_ADDR_TCA9554, &ex) != ESP_OK) {
        ESP_LOGE(TAG, "TCA9554 init failed");
        return;
    }
    const uint32_t pins = IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1 | IO_EXPANDER_PIN_NUM_2;
    esp_io_expander_set_dir(ex, pins, IO_EXPANDER_OUTPUT);
    esp_io_expander_set_dir(ex, IO_EXPANDER_PIN_NUM_4, IO_EXPANDER_INPUT);
    esp_io_expander_set_level(ex, pins, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_io_expander_set_level(ex, pins, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_io_expander_set_level(ex, pins, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
}

esp_err_t board_display_init(esp_lcd_panel_io_handle_t *io_out, esp_lcd_panel_handle_t *panel_out)
{
    tca9554_reset_pulse();

    spi_bus_config_t bus = {
        .sclk_io_num = PIN_LCD_PCLK,
        .data0_io_num = PIN_LCD_D0,
        .data1_io_num = PIN_LCD_D1,
        .data2_io_num = PIN_LCD_D2,
        .data3_io_num = PIN_LCD_D3,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 40 * 2 + 64,
        .flags = SPICOMMON_BUSFLAG_QUAD,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi");

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_LCD_CS,
        .dc_gpio_num = -1,
        .spi_mode = 0,
        .pclk_hz = 40 * 1000 * 1000,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 32,
        .lcd_param_bits = 8,
        .flags.quad_mode = true,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_cfg, io_out), TAG, "io");

    co5300_vendor_config_t vendor = {
        .init_cmds = lcd_init_cmds,
        .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
        .flags.use_qspi_interface = 1,
    };
    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_co5300(*io_out, &pcfg, panel_out), TAG, "panel");
    esp_lcd_panel_reset(*panel_out);
    esp_lcd_panel_init(*panel_out);
    esp_lcd_panel_invert_color(*panel_out, false);
    esp_lcd_panel_disp_on_off(*panel_out, true);
    return ESP_OK;
}

void board_display_sleep(esp_lcd_panel_io_handle_t io)
{
    if (!io) return;
    // Display off (0x28) then sleep in (0x10): AMOLED draws ~uA in sleep-in.
    esp_lcd_panel_io_tx_param(io, (LCD_OPCODE_WRITE_CMD << 24) | (0x28 << 8), NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_lcd_panel_io_tx_param(io, (LCD_OPCODE_WRITE_CMD << 24) | (0x10 << 8), NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));
}
