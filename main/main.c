// IMU attitude node for Waveshare ESP32-S3-Touch-AMOLED-1.8 (v2)
//
// Two modes:
//  * Periodic report (default): deep sleep; every REPORT_INTERVAL_S the RTC timer
//    wakes the chip, the IMU is sampled briefly, roll/pitch + battery are broadcast
//    as a BLE advertisement for ADV_BURST_MS, then back to deep sleep. Screen stays off.
//  * High-speed mode: pressing BOOT (or a cold power-on) wakes the board with the
//    screen on, runs a 100 Hz Mahony filter, shows the attitude and streams it over
//    BLE GATT notifications. Press BOOT again (or idle timeout) -> back to deep sleep.

#include <math.h>
#include <string.h>

#include "board.h"
#include "calib.h"
#include "ble.h"
#include "config.h"
#include "imu.h"
#include "ui.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_lvgl_port.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "main";

#define RTC_MAGIC 0x1A7E5EEDu
RTC_DATA_ATTR static uint32_t s_rtc_magic;
RTC_DATA_ATTR static uint16_t s_seq;
RTC_DATA_ATTR static float s_bias[3];
RTC_DATA_ATTR static bool s_bias_valid;
RTC_DATA_ATTR static int16_t s_hist[2][2];   // [0]=seq-1, [1]=seq-2 : roll, pitch (0.01 deg)

static int16_t clamp16(float v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)lrintf(v);
}

static void put16(uint8_t *p, int16_t v) { p[0] = v & 0xFF; p[1] = (uint16_t)v >> 8; }

static void build_adv(uint8_t out[ADV_PAYLOAD_LEN], uint8_t type, float roll, float pitch,
                      int bat, bool charging, bool still, float temp)
{
    out[0] = PKT_MAGIC0;
    out[1] = PKT_MAGIC1;
    out[2] = 2;
    out[3] = type;
    put16(&out[4], (int16_t)s_seq);
    put16(&out[6], clamp16(roll * 100));
    put16(&out[8], clamp16(pitch * 100));
    out[10] = bat < 0 ? 0xFF : (uint8_t)bat;
    out[11] = (charging ? 1 : 0) | (still ? 2 : 0) | (s_bias_valid ? 4 : 0) |
              (g_cal.ref_valid ? 8 : 0) | (g_cal.acc_valid ? 16 : 0);
    out[12] = (uint8_t)(int8_t)lrintf(temp);
    int im = REPORT_INTERVAL_S / 60;
    out[13] = im < 1 ? 1 : (im > 255 ? 255 : im);
    put16(&out[14], s_hist[0][0]);
    put16(&out[16], s_hist[0][1]);
    put16(&out[18], s_hist[1][0]);
    put16(&out[20], s_hist[1][1]);
}

// ---------------------------------------------------------------- sleep
static void enter_deep_sleep(uint64_t sleep_us)
{
    imu_power_down();

    // wait for BOOT to be released, otherwise we would wake immediately
    gpio_set_direction(PIN_BOOT_BTN, GPIO_MODE_INPUT);
    gpio_pullup_en(PIN_BOOT_BTN);
    while (gpio_get_level(PIN_BOOT_BTN) == 0) vTaskDelay(pdMS_TO_TICKS(20));
    vTaskDelay(pdMS_TO_TICKS(30));

    rtc_gpio_pullup_en(PIN_BOOT_BTN);
    rtc_gpio_pulldown_dis(PIN_BOOT_BTN);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_BOOT_BTN, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_sleep_enable_timer_wakeup(sleep_us);
    ESP_LOGI(TAG, "deep sleep for %.1f s", sleep_us / 1e6);
    esp_deep_sleep_start();
}

// ---------------------------------------------------------------- periodic report
static void periodic_report(int64_t t_boot_us)
{
    node_report_begin();  // BLE host comes up while we sample the IMU

    imu_enable(117);
    vTaskDelay(pdMS_TO_TICKS(180));  // measured: data ready ~105 ms, gyro settled ~165 ms
    imu_sample_t m;
    bool still = imu_average(16, 8, &m);
    imu_power_down();

    if (still) {
        s_bias[0] = m.gx; s_bias[1] = m.gy; s_bias[2] = m.gz;
        s_bias_valid = true;
    }
    imu_sample_t c;
    calib_apply(&m, s_bias, &c);
    float roll, pitch;
    accel_to_roll_pitch(c.ax, c.ay, c.az, &roll, &pitch);
    int bat = board_battery_percent();
    bool chg = board_is_charging();
    s_seq++;

    uint8_t adv[ADV_PAYLOAD_LEN];
    build_adv(adv, 0, roll, pitch, bat, chg, still, m.temp_c);
    bool ok = node_report_send(adv, ADV_BURST_MS);
    // shift history for the next report's back-fill fields
    s_hist[1][0] = s_hist[0][0]; s_hist[1][1] = s_hist[0][1];
    s_hist[0][0] = clamp16(roll * 100); s_hist[0][1] = clamp16(pitch * 100);
    node_ble_stop();

    ESP_LOGI(TAG, "report #%u roll=%.2f pitch=%.2f bat=%d chg=%d still=%d sent=%d",
             s_seq, roll, pitch, bat, chg, still, ok);

    int64_t awake_us = esp_timer_get_time() - t_boot_us;
    int64_t sleep_us = (int64_t)REPORT_INTERVAL_S * 1000000 - awake_us;
    if (sleep_us < 1000000) sleep_us = 1000000;
    enter_deep_sleep(sleep_us);
}

// ---------------------------------------------------------------- high-speed mode
static volatile bool s_req_sleep, s_req_zero_yaw, s_req_ref, s_req_clear_ref, s_req_calib, s_req_cancel;
static volatile int64_t s_last_activity_us;

// CO5300 needs flush windows that start on an even pixel and end on an odd one
static void lcd_rounder(lv_area_t *a)
{
    a->x1 &= ~1; a->y1 &= ~1;
    a->x2 |= 1;  a->y2 |= 1;
}

static void on_ble_cmd(uint8_t cmd)
{
    s_last_activity_us = esp_timer_get_time();
    switch (cmd) {
    case 0x01: s_req_zero_yaw = true; break;
    case 0x03: s_req_ref = true; break;
    case 0x04: s_req_calib = true; break;
    case 0x05: s_req_clear_ref = true; break;
    case 0x06: s_req_cancel = true; break;
    default: break;
    }
}

// BOOT button: the action is chosen by how long it is held, executed on release.
#define HOLD_ZERO_US   1000000
#define HOLD_REF_US    3000000
#define HOLD_CALIB_US  6000000
static const char *HINT_IDLE = "BOOT: sleep  hold 1s yaw0  3s level  6s calib";

typedef enum { ST_RUN, ST_REF, ST_CALIB } hs_state_t;

static bool s_have_display;
static void msg(const char *m)
{
    if (s_have_display && lvgl_port_lock(20)) {
        ui_message(m);
        lvgl_port_unlock();
    }
}

static void calib_msg(int faces)
{
    static const char *names[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
    char b[96];
    int n = snprintf(b, sizeof(b), "CALIB: hold still on each face. todo:");
    for (int i = 0; i < 6; i++) if (!(faces & (1 << i))) n += snprintf(b + n, sizeof(b) - n, " %s", names[i]);
    msg(b);
}

static void high_speed_mode(void)
{
    ESP_LOGI(TAG, "high-speed mode");

    // --- display + LVGL
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_handle_t panel = NULL;
    bool have_display = board_display_init(&io, &panel) == ESP_OK;
    if (have_display) {
        lvgl_port_cfg_t pc = ESP_LVGL_PORT_INIT_CONFIG();
        pc.task_priority = 2;
        pc.task_affinity = 1;
        lvgl_port_init(&pc);
        lvgl_port_display_cfg_t dc = {
            .io_handle = io,
            .panel_handle = panel,
            .buffer_size = LCD_H_RES * 40,
            .double_buffer = true,
            .hres = LCD_H_RES,
            .vres = LCD_V_RES,
            .monochrome = false,
            .rounder_cb = lcd_rounder,
            .color_format = LV_COLOR_FORMAT_RGB565,
            .flags = {.buff_dma = 1, .swap_bytes = 1},
        };
        lv_display_t *disp = lvgl_port_add_disp(&dc);
        if (disp) {
            lv_display_set_offset(disp, LCD_OFFSET_X, 0);
            lvgl_port_lock(0);
            ui_init();
            ui_message("calibrating... keep still");
            lvgl_port_unlock();
        } else {
            have_display = false;
        }
    }
    s_have_display = have_display;

    // --- IMU + initial gyro bias (0.5 s)
    imu_enable(117);
    vTaskDelay(pdMS_TO_TICKS(180));
    imu_sample_t m;
    bool still = imu_average(50, 10, &m);
    float bias[3] = {0, 0, 0};
    if (still) {
        bias[0] = m.gx; bias[1] = m.gy; bias[2] = m.gz;
        memcpy(s_bias, bias, sizeof(bias));
        s_bias_valid = true;
    } else if (s_bias_valid) {
        memcpy(bias, s_bias, sizeof(bias));
    }
    imu_sample_t c;
    calib_apply(&m, bias, &c);
    ESP_LOGI(TAG, "gyro bias %.2f %.2f %.2f (still=%d valid=%d) acc %.4f %.4f %.4f -> %.4f %.4f %.4f",
             bias[0], bias[1], bias[2], still, s_bias_valid, m.ax, m.ay, m.az, c.ax, c.ay, c.az);
    att_reset_from_accel(c.ax, c.ay, c.az);

    // --- BLE
    int bat = board_battery_percent();
    bool chg = board_is_charging();
    float r0, p0;
    accel_to_roll_pitch(c.ax, c.ay, c.az, &r0, &p0);
    uint8_t adv[ADV_PAYLOAD_LEN];
    build_adv(adv, 1, r0, p0, bat, chg, still, m.temp_c);
    node_hs_start(adv, on_ble_cmd);
    msg(HINT_IDLE);

    // --- main loop
    const TickType_t period = pdMS_TO_TICKS(1000 / HS_IMU_HZ);
    const float dt = 1.0f / HS_IMU_HZ;
    const int notify_div = HS_IMU_HZ / HS_NOTIFY_HZ;
    const float zero[3] = {0, 0, 0};
    TickType_t wake = xTaskGetTickCount();
    uint32_t n = 0;
    int64_t t_ui = 0, t_bat = 0;
    s_last_activity_us = esp_timer_get_time();

    // button state; the press that woke us may still be held
    bool btn_armed = gpio_get_level(PIN_BOOT_BTN) != 0;
    int64_t btn_down_us = 0;
    int hint_level = -1;

    // online gyro-bias refinement while stationary (raw frame)
    float wsum[3] = {0}, wmin[3], wmax[3];
    int wn = 0;
    bool wacc_ok = true;

    hs_state_t st = ST_RUN;
    int64_t st_t0 = 0;
    float rsum[3], rmin[3], rmax[3];
    int rn = 0;
    int calib_faces = 0;

    for (;;) {
        vTaskDelayUntil(&wake, period);
        imu_sample_t s;
        if (imu_read(&s) != ESP_OK) continue;
        int64_t now = esp_timer_get_time();
        imu_sample_t sc;
        calib_apply(&s, bias, &sc);
        att_update(&sc, zero, dt);

        // bias refinement over 1 s windows
        float g[3] = {s.gx, s.gy, s.gz};
        if (wn == 0) for (int k = 0; k < 3; k++) { wmin[k] = wmax[k] = g[k]; wsum[k] = 0; }
        for (int k = 0; k < 3; k++) {
            wsum[k] += g[k];
            if (g[k] < wmin[k]) wmin[k] = g[k];
            if (g[k] > wmax[k]) wmax[k] = g[k];
        }
        float an = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        if (fabsf(an - 1.0f) > 0.05f) wacc_ok = false;
        if (++wn == HS_IMU_HZ) {
            bool quiet = wacc_ok;
            for (int k = 0; k < 3; k++) if (wmax[k] - wmin[k] > 1.5f) quiet = false;
            if (quiet) {
                for (int k = 0; k < 3; k++) bias[k] += 0.2f * (wsum[k] / wn - bias[k]);
                memcpy(s_bias, bias, sizeof(bias));
                s_bias_valid = true;
            }
            wn = 0;
            wacc_ok = true;
        }

        // ---- requests (BLE or button)
        if (s_req_zero_yaw) { s_req_zero_yaw = false; att_zero_yaw(); }
        if (s_req_clear_ref) {
            s_req_clear_ref = false;
            calib_clear_ref();
            calib_apply(&s, bias, &sc);
            att_reset_from_accel(sc.ax, sc.ay, sc.az);
            ESP_LOGI(TAG, "reference cleared");
            msg("reference cleared");
        }
        if (s_req_ref && st == ST_RUN) {
            s_req_ref = false;
            st = ST_REF; st_t0 = now; rn = 0;
            msg("LEVEL: keep still...");
        }
        if (s_req_calib && st == ST_RUN) {
            s_req_calib = false;
            st = ST_CALIB; st_t0 = now; calib_faces = 0;
            calib6_begin();
            calib_msg(0);
        }
        if (s_req_cancel) {
            s_req_cancel = false;
            if (st != ST_RUN) { st = ST_RUN; msg("cancelled"); }
        }
        s_req_ref = s_req_calib = false;   // ignore requests while busy

        // ---- reference capture: 1 s still window of offset/scale-corrected accel
        if (st == ST_REF) {
            s_last_activity_us = now;
            float a[3] = {s.ax, s.ay, s.az}, ac[3];
            calib_acc_only(a, ac);
            if (rn == 0) for (int k = 0; k < 3; k++) { rsum[k] = 0; rmin[k] = rmax[k] = ac[k]; }
            for (int k = 0; k < 3; k++) {
                rsum[k] += ac[k];
                if (ac[k] < rmin[k]) rmin[k] = ac[k];
                if (ac[k] > rmax[k]) rmax[k] = ac[k];
            }
            if (++rn == HS_IMU_HZ) {
                bool quiet = true;
                for (int k = 0; k < 3; k++) if (rmax[k] - rmin[k] > 0.02f) quiet = false;
                rn = 0;
                if (quiet) {
                    float mean[3] = {rsum[0] / HS_IMU_HZ, rsum[1] / HS_IMU_HZ, rsum[2] / HS_IMU_HZ};
                    calib_set_ref_from_accel(mean);
                    calib_save_ref();
                    calib_apply(&s, bias, &sc);
                    att_reset_from_accel(sc.ax, sc.ay, sc.az);
                    st = ST_RUN;
                    msg("LEVEL saved: this pose = 0/0/0");
                } else if (now - st_t0 > 10000000) {
                    st = ST_RUN;
                    msg("LEVEL failed: not still");
                }
            }
        }

        // ---- 6-face accelerometer calibration
        if (st == ST_CALIB) {
            s_last_activity_us = now;
            int faces;
            bool rejected;
            bool done = calib6_feed(&s, &faces, &rejected);
            if (done) {
                calib_clear_ref();   // the old reference was measured with the old calibration
                calib_apply(&s, bias, &sc);
                att_reset_from_accel(sc.ax, sc.ay, sc.az);
                st = ST_RUN;
                msg("CALIB saved. now set LEVEL (hold 3s)");
            } else if (rejected) {
                msg("CALIB rejected, start again");
                calib_faces = 0;
            } else if (faces != calib_faces) {
                calib_faces = faces;
                calib_msg(faces);
            } else if (now - st_t0 > 180000000) {
                st = ST_RUN;
                msg("CALIB timeout");
            }
        }

        quat_t q = att_get();
        float roll, pitch, yaw;
        quat_to_euler(q, &roll, &pitch, &yaw);

        if (now - t_bat > 5000000) {
            t_bat = now;
            bat = board_battery_percent();
            chg = board_is_charging();
        }

        if ((++n % notify_div) == 0 && node_hs_subscribed()) {
            uint8_t pkt[HS_PKT_LEN];
            uint32_t tms = (uint32_t)(now / 1000);
            memcpy(pkt, &tms, 4);
            put16(&pkt[4], clamp16(q.w * 32767));
            put16(&pkt[6], clamp16(q.x * 32767));
            put16(&pkt[8], clamp16(q.y * 32767));
            put16(&pkt[10], clamp16(q.z * 32767));
            put16(&pkt[12], clamp16(roll * 100));
            put16(&pkt[14], clamp16(pitch * 100));
            put16(&pkt[16], clamp16(yaw * 100));
            pkt[18] = bat < 0 ? 0xFF : (uint8_t)bat;
            pkt[19] = (chg ? 1 : 0) | (s_bias_valid ? 4 : 0) | (g_cal.ref_valid ? 8 : 0) |
                      (g_cal.acc_valid ? 16 : 0) | (st == ST_CALIB ? 32 : 0) | (st == ST_REF ? 64 : 0);
            node_hs_notify(pkt);
        }

        if (have_display && now - t_ui > HS_UI_MS * 1000) {
            t_ui = now;
            if (lvgl_port_lock(5)) {
                ui_update(q, roll, pitch, yaw, bat, chg, node_hs_connected(), node_hs_subscribed());
                lvgl_port_unlock();
            }
        }

        // ---- button: action by hold time, executed on release
        bool down = gpio_get_level(PIN_BOOT_BTN) == 0;
        if (!btn_armed) {
            if (!down) btn_armed = true;
        } else if (down) {
            if (btn_down_us == 0) btn_down_us = now;
            int64_t held = now - btn_down_us;
            int lvl = held >= HOLD_CALIB_US ? 3 : held >= HOLD_REF_US ? 2 : held >= HOLD_ZERO_US ? 1 : 0;
            if (lvl != hint_level) {
                hint_level = lvl;
                static const char *h[4] = {"release: sleep", "release: zero yaw",
                                           "release: set LEVEL (keep still)", "release: 6-face CALIB"};
                msg(st != ST_RUN ? "release: cancel" : h[lvl]);
            }
            s_last_activity_us = now;
        } else if (btn_down_us != 0) {
            int64_t held = now - btn_down_us;
            btn_down_us = 0;
            hint_level = -1;
            if (held < 30000) {
                // bounce, ignore
            } else if (st != ST_RUN) {
                st = ST_RUN;
                msg("cancelled");
            } else if (held >= HOLD_CALIB_US) {
                s_req_calib = true;
            } else if (held >= HOLD_REF_US) {
                s_req_ref = true;
            } else if (held >= HOLD_ZERO_US) {
                att_zero_yaw();
                msg(HINT_IDLE);
            } else {
                s_req_sleep = true;
            }
        }

        if (node_hs_connected()) s_last_activity_us = now;
        if (now - s_last_activity_us > (int64_t)HS_IDLE_TIMEOUT_S * 1000000) {
            ESP_LOGI(TAG, "idle timeout");
            s_req_sleep = true;
        }
        if (s_req_sleep) break;
    }

    // remember the gyro bias across power loss (only write flash when it changed)
    if (s_bias_valid) {
        float d = 0;
        for (int k = 0; k < 3; k++) d = fmaxf(d, fabsf(s_bias[k] - g_cal.gyro_bias[k]));
        if (!g_cal.gyro_valid || d > 0.05f) {
            memcpy(g_cal.gyro_bias, s_bias, sizeof(s_bias));
            calib_save_gyro();
            ESP_LOGI(TAG, "gyro bias saved");
        }
    }

    // --- shutdown
    node_ble_stop();
    if (have_display) {
        if (lvgl_port_lock(100)) {
            ui_message("going to sleep...");
            lvgl_port_unlock();
        }
        vTaskDelay(pdMS_TO_TICKS(400));
        lvgl_port_lock(0);           // keep LVGL from flushing while the panel sleeps
        vTaskDelay(pdMS_TO_TICKS(50));
        board_display_sleep(io);
    }
    enter_deep_sleep((uint64_t)REPORT_INTERVAL_S * 1000000);
}

// ---------------------------------------------------------------- entry
void app_main(void)
{
    int64_t t_boot = esp_timer_get_time();
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    bool cold = (cause == ESP_SLEEP_WAKEUP_UNDEFINED) || s_rtc_magic != RTC_MAGIC;
    ESP_LOGI(TAG, "wake cause=%d cold=%d", cause, cold);

    if (cold) {
        s_rtc_magic = RTC_MAGIC;
        s_seq = 0;
        s_bias_valid = false;
        s_hist[0][0] = s_hist[0][1] = s_hist[1][0] = s_hist[1][1] = ADV_HIST_NONE;
    }

    esp_err_t r = nvs_flash_init();  // BLE PHY calibration data lives here
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    calib_load();
    if (cold && g_cal.gyro_valid) {   // start value after power loss; refined when still
        memcpy(s_bias, g_cal.gyro_bias, sizeof(s_bias));
        s_bias_valid = true;
    }

    // release the RTC hold on the button pin from the previous sleep
    rtc_gpio_deinit(PIN_BOOT_BTN);
    gpio_set_direction(PIN_BOOT_BTN, GPIO_MODE_INPUT);
    gpio_pullup_en(PIN_BOOT_BTN);

    board_i2c_init();
    if (cold) board_cold_boot_setup();
    if (imu_init(cold) != ESP_OK) {
        ESP_LOGE(TAG, "no IMU, sleeping");
        enter_deep_sleep((uint64_t)REPORT_INTERVAL_S * 1000000);
    }

    if (cause == ESP_SLEEP_WAKEUP_TIMER && !cold) {
        periodic_report(t_boot);
    } else {
        high_speed_mode();   // cold boot or BOOT button
    }
}
