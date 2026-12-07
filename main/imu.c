#include "imu.h"
#include "board.h"
#include "config.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "imu";
static i2c_master_dev_handle_t s_dev;

#define REG_WHO_AM_I 0x00
#define REG_CTRL1    0x02
#define REG_CTRL2    0x03
#define REG_CTRL3    0x04
#define REG_CTRL7    0x08
#define REG_TEMP_L   0x33
#define REG_RESET    0x60

#define ACC_LSB_PER_G   8192.0f  // +-4 g
#define GYR_LSB_PER_DPS 64.0f    // +-512 dps

static esp_err_t wr(uint8_t reg, uint8_t v)
{
    uint8_t b[2] = {reg, v};
    return i2c_master_transmit(s_dev, b, 2, 50);
}

static esp_err_t rd(uint8_t reg, uint8_t *o, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, o, n, 50);
}

esp_err_t imu_init(bool cold_boot)
{
    i2c_master_bus_handle_t bus = board_i2c_init();
    const uint8_t addrs[] = {0x6B, 0x6A};
    for (int i = 0; i < 2; i++) {
        if (i2c_master_probe(bus, addrs[i], 50) != ESP_OK) continue;
        i2c_device_config_t dc = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(bus, &dc, &s_dev) != ESP_OK) continue;
        // wake the oscillator first in case it was powered down
        wr(REG_CTRL1, 0x40);
        vTaskDelay(pdMS_TO_TICKS(2));
        uint8_t who = 0;
        rd(REG_WHO_AM_I, &who, 1);
        if (who != 0x05) {
            i2c_master_bus_rm_device(s_dev);
            s_dev = NULL;
            continue;
        }
        if (cold_boot) {
            esp_err_t e = wr(REG_RESET, 0xB0);
            vTaskDelay(pdMS_TO_TICKS(30));
            esp_err_t e2 = wr(REG_CTRL1, 0x40);
            uint8_t w2 = 0;
            esp_err_t e3 = rd(REG_WHO_AM_I, &w2, 1);
            ESP_LOGD(TAG, "soft reset: %s / ctrl1 %s / who %s 0x%02x", esp_err_to_name(e),
                     esp_err_to_name(e2), esp_err_to_name(e3), w2);
        }
        return ESP_OK;
    }
    ESP_LOGE(TAG, "QMI8658 not found");
    return ESP_ERR_NOT_FOUND;
}

esp_err_t imu_enable(int odr_hz)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    // ODR codes (6DOF): 0x04 ~470Hz, 0x05 ~235Hz, 0x06 ~117Hz, 0x07 ~59Hz
    uint8_t odr = odr_hz > 150 ? 0x05 : (odr_hz > 70 ? 0x06 : 0x07);
    wr(REG_CTRL1, 0x40);                  // auto-increment, little endian, osc on
    wr(REG_CTRL2, 0x10 | odr);            // accel +-4 g
    wr(REG_CTRL3, 0x50 | odr);            // gyro +-512 dps
    wr(REG_CTRL7, 0x03);                  // accel + gyro enable
    return ESP_OK;
}

void imu_power_down(void)
{
    if (!s_dev) return;
    wr(REG_CTRL7, 0x00);
    wr(REG_CTRL1, 0x41);  // sensorDisable: internal oscillator off
}

esp_err_t imu_read(imu_sample_t *s)
{
    uint8_t d[14];
    esp_err_t r = rd(REG_TEMP_L, d, sizeof(d));
    if (r != ESP_OK) return r;
    int16_t t  = (int16_t)(d[1] << 8 | d[0]);
    int16_t ax = (int16_t)(d[3] << 8 | d[2]), ay = (int16_t)(d[5] << 8 | d[4]), az = (int16_t)(d[7] << 8 | d[6]);
    int16_t gx = (int16_t)(d[9] << 8 | d[8]), gy = (int16_t)(d[11] << 8 | d[10]), gz = (int16_t)(d[13] << 8 | d[12]);
    s->ax = ax / ACC_LSB_PER_G;  s->ay = ay / ACC_LSB_PER_G;  s->az = az / ACC_LSB_PER_G;
    s->gx = gx / GYR_LSB_PER_DPS; s->gy = gy / GYR_LSB_PER_DPS; s->gz = gz / GYR_LSB_PER_DPS;
    s->temp_c = t / 256.0f;
#if IMU_FLIP_180_X
    s->ay = -s->ay; s->az = -s->az;
    s->gy = -s->gy; s->gz = -s->gz;
#endif
    return ESP_OK;
}

static int cmp_float(const void *a, const void *b)
{
    float d = *(const float *)a - *(const float *)b;
    return (d > 0) - (d < 0);
}

// Robust average. Measured on this board: the gyro occasionally outputs a single
// ~4 dps spike, so stationarity is judged against the per-axis median and
// isolated spikes are discarded instead of failing the whole check.
bool imu_average(int n, int period_ms, imu_sample_t *mean)
{
    enum { MAXN = 64 };
    if (n > MAXN) n = MAXN;
    static imu_sample_t buf[MAXN];
    memset(mean, 0, sizeof(*mean));

    // throw away the first samples (start-up transient)
    for (int i = 0; i < 4; i++) {
        imu_sample_t s;
        imu_read(&s);
        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
    int cnt = 0;
    for (int i = 0; i < n; i++) {
        if (imu_read(&buf[cnt]) == ESP_OK) {
            const imu_sample_t *s = &buf[cnt];
            // all-zero frame = data not ready yet
            if (s->ax != 0 || s->ay != 0 || s->az != 0) cnt++;
        }
        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
    if (cnt == 0) return false;

    float med[3], tmp[MAXN];
    for (int k = 0; k < 3; k++) {
        for (int i = 0; i < cnt; i++) tmp[i] = k == 0 ? buf[i].gx : (k == 1 ? buf[i].gy : buf[i].gz);
        qsort(tmp, cnt, sizeof(float), cmp_float);
        med[k] = tmp[cnt / 2];
    }
    int in = 0, out = 0;
    float amin = 1e9, amax = -1e9;
    for (int i = 0; i < cnt; i++) {
        const imu_sample_t *s = &buf[i];
        if (fabsf(s->gx - med[0]) > 1.5f || fabsf(s->gy - med[1]) > 1.5f || fabsf(s->gz - med[2]) > 1.5f) {
            out++;
            continue;
        }
        mean->ax += s->ax; mean->ay += s->ay; mean->az += s->az;
        mean->gx += s->gx; mean->gy += s->gy; mean->gz += s->gz;
        mean->temp_c += s->temp_c;
        float an = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
        if (an < amin) amin = an;
        if (an > amax) amax = an;
        in++;
    }
    if (in == 0) {  // everything "moving": fall back to the plain mean of accel for roll/pitch
        for (int i = 0; i < cnt; i++) {
            mean->ax += buf[i].ax; mean->ay += buf[i].ay; mean->az += buf[i].az;
            mean->temp_c += buf[i].temp_c;
        }
        mean->ax /= cnt; mean->ay /= cnt; mean->az /= cnt; mean->temp_c /= cnt;
        return false;
    }
    mean->ax /= in; mean->ay /= in; mean->az /= in;
    mean->gx /= in; mean->gy /= in; mean->gz /= in;
    mean->temp_c /= in;
    float an = sqrtf(mean->ax * mean->ax + mean->ay * mean->ay + mean->az * mean->az);
    bool still = fabsf(an - 1.0f) < 0.05f && (amax - amin) < 0.03f && out <= cnt / 8;
    ESP_LOGI(TAG, "avg n=%d spikes=%d |a|=%.3f range=%.3f still=%d", cnt, out, an, amax - amin, still);
    return still;
}

// ---------------- Mahony filter ----------------
#define DEG2RAD 0.017453293f
#define RAD2DEG 57.29578f
#define KP 1.0f
#define KI 0.02f

static quat_t q = {1, 0, 0, 0};
static float ei[3];

void accel_to_roll_pitch(float ax, float ay, float az, float *roll, float *pitch)
{
    *roll = atan2f(ay, az) * RAD2DEG;
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
}

void att_reset_from_accel(float ax, float ay, float az)
{
    float r, p;
    accel_to_roll_pitch(ax, ay, az, &r, &p);
    r *= DEG2RAD * 0.5f; p *= DEG2RAD * 0.5f;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    q.w = cr * cp; q.x = sr * cp; q.y = cr * sp; q.z = -sr * sp;
    ei[0] = ei[1] = ei[2] = 0;
}

void att_update(const imu_sample_t *s, const float bias[3], float dt)
{
    float gx = (s->gx - bias[0]) * DEG2RAD;
    float gy = (s->gy - bias[1]) * DEG2RAD;
    float gz = (s->gz - bias[2]) * DEG2RAD;
    float ax = s->ax, ay = s->ay, az = s->az;
    float an = sqrtf(ax * ax + ay * ay + az * az);

    // Only trust the accelerometer when it is close to 1 g (not shaking).
    if (an > 0.85f && an < 1.15f) {
        ax /= an; ay /= an; az /= an;
        // estimated gravity direction in body frame
        float vx = 2 * (q.x * q.z - q.w * q.y);
        float vy = 2 * (q.w * q.x + q.y * q.z);
        float vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        ei[0] += KI * ex * dt; ei[1] += KI * ey * dt; ei[2] += KI * ez * dt;
        gx += KP * ex + ei[0];
        gy += KP * ey + ei[1];
        gz += KP * ez + ei[2];
    }
    float hw = 0.5f * dt;
    quat_t o = q;
    q.w += (-o.x * gx - o.y * gy - o.z * gz) * hw;
    q.x += ( o.w * gx + o.y * gz - o.z * gy) * hw;
    q.y += ( o.w * gy - o.x * gz + o.z * gx) * hw;
    q.z += ( o.w * gz + o.x * gy - o.y * gx) * hw;
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
}

quat_t att_get(void) { return q; }

void quat_to_euler(quat_t a, float *roll, float *pitch, float *yaw)
{
    *roll = atan2f(2 * (a.w * a.x + a.y * a.z), 1 - 2 * (a.x * a.x + a.y * a.y)) * RAD2DEG;
    float sp = 2 * (a.w * a.y - a.z * a.x);
    if (sp > 1) sp = 1;
    if (sp < -1) sp = -1;
    *pitch = asinf(sp) * RAD2DEG;
    *yaw = atan2f(2 * (a.w * a.z + a.x * a.y), 1 - 2 * (a.y * a.y + a.z * a.z)) * RAD2DEG;
}

void att_zero_yaw(void)
{
    float r, p, y;
    quat_to_euler(q, &r, &p, &y);
    // rotate about world Z by -yaw: q = qz(-yaw) * q
    float h = -y * DEG2RAD * 0.5f;
    quat_t z = {cosf(h), 0, 0, sinf(h)};
    quat_t o = q;
    q.w = z.w * o.w - z.z * o.z;
    q.x = z.w * o.x - z.z * o.y;
    q.y = z.w * o.y + z.z * o.x;
    q.z = z.w * o.z + z.z * o.w;
}
