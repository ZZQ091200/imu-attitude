#include "calib.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "calib";
#define NS "imucal"

calib_t g_cal = {.acc_scale = {1, 1, 1}, .ref = {1, 0, 0, 0}};

static void load_blob(nvs_handle_t h, const char *key, void *dst, size_t n, bool *valid)
{
    size_t len = n;
    *valid = nvs_get_blob(h, key, dst, &len) == ESP_OK && len == n;
}

void calib_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no calibration stored");
        return;
    }
    float acc[6];
    load_blob(h, "acc", acc, sizeof(acc), &g_cal.acc_valid);
    if (g_cal.acc_valid) {
        memcpy(g_cal.acc_off, acc, 3 * sizeof(float));
        memcpy(g_cal.acc_scale, acc + 3, 3 * sizeof(float));
    }
    load_blob(h, "ref", &g_cal.ref, sizeof(g_cal.ref), &g_cal.ref_valid);
    if (!g_cal.ref_valid) g_cal.ref = (quat_t){1, 0, 0, 0};
    load_blob(h, "gyro", g_cal.gyro_bias, sizeof(g_cal.gyro_bias), &g_cal.gyro_valid);
    nvs_close(h);
    ESP_LOGI(TAG, "acc %d off %.4f %.4f %.4f scale %.4f %.4f %.4f | ref %d q %.4f %.4f %.4f %.4f | gyro %d %.3f %.3f %.3f",
             g_cal.acc_valid, g_cal.acc_off[0], g_cal.acc_off[1], g_cal.acc_off[2],
             g_cal.acc_scale[0], g_cal.acc_scale[1], g_cal.acc_scale[2], g_cal.ref_valid,
             g_cal.ref.w, g_cal.ref.x, g_cal.ref.y, g_cal.ref.z, g_cal.gyro_valid,
             g_cal.gyro_bias[0], g_cal.gyro_bias[1], g_cal.gyro_bias[2]);
}

static void store(const char *key, const void *data, size_t n)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (data) nvs_set_blob(h, key, data, n);
    else nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}

void calib_save_acc(void)
{
    float acc[6];
    memcpy(acc, g_cal.acc_off, 3 * sizeof(float));
    memcpy(acc + 3, g_cal.acc_scale, 3 * sizeof(float));
    store("acc", acc, sizeof(acc));
}

void calib_save_ref(void) { store("ref", &g_cal.ref, sizeof(g_cal.ref)); }

void calib_clear_ref(void)
{
    g_cal.ref_valid = false;
    g_cal.ref = (quat_t){1, 0, 0, 0};
    store("ref", NULL, 0);
}

void calib_save_gyro(void)
{
    g_cal.gyro_valid = true;
    store("gyro", g_cal.gyro_bias, sizeof(g_cal.gyro_bias));
}

void calib_acc_only(const float in[3], float out[3])
{
    for (int k = 0; k < 3; k++) {
        out[k] = g_cal.acc_valid ? (in[k] - g_cal.acc_off[k]) * g_cal.acc_scale[k] : in[k];
    }
}

static void rot(quat_t q, const float v[3], float o[3])
{
    float w = q.w, x = q.x, y = q.y, z = q.z;
    o[0] = (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2];
    o[1] = 2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2];
    o[2] = 2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2];
}

void calib_apply(const imu_sample_t *raw, const float gbias[3], imu_sample_t *out)
{
    float a[3] = {raw->ax, raw->ay, raw->az}, ac[3];
    float g[3] = {raw->gx - gbias[0], raw->gy - gbias[1], raw->gz - gbias[2]};
    calib_acc_only(a, ac);
    float ar[3], gr[3];
    rot(g_cal.ref, ac, ar);
    rot(g_cal.ref, g, gr);
    out->ax = ar[0]; out->ay = ar[1]; out->az = ar[2];
    out->gx = gr[0]; out->gy = gr[1]; out->gz = gr[2];
    out->temp_c = raw->temp_c;
}

// Shortest rotation taking the measured gravity direction onto +Z.
void calib_set_ref_from_accel(const float acc[3])
{
    float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    float x = acc[0] / n, y = acc[1] / n, z = acc[2] / n;
    // q = normalize(1 + z, cross(a, Z)) ; cross(a, Z) = (y, -x, 0)
    float w = 1 + z;
    quat_t q = {w, y, -x, 0};
    float qn = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y);
    if (qn < 1e-6f) q = (quat_t){0, 1, 0, 0};   // upside down: 180 deg about X
    else { q.w /= qn; q.x /= qn; q.y /= qn; }
    g_cal.ref = q;
    g_cal.ref_valid = true;
    ESP_LOGI(TAG, "reference from acc %.4f %.4f %.4f -> q %.5f %.5f %.5f %.5f", acc[0], acc[1], acc[2],
             q.w, q.x, q.y, q.z);
}

// ---------------- 6-face calibration ----------------
#define WIN 100   // 1 s at 100 Hz
static float s_face_val[6];  // reading of the dominant axis on each face
static int s_faces;
static int s_wn;
static float s_wsum[3], s_wmin[3], s_wmax[3];

void calib6_begin(void)
{
    s_faces = 0;
    s_wn = 0;
}

bool calib6_feed(const imu_sample_t *raw, int *faces, bool *rejected)
{
    *rejected = false;
    float a[3] = {raw->ax, raw->ay, raw->az};
    if (s_wn == 0) for (int k = 0; k < 3; k++) { s_wsum[k] = 0; s_wmin[k] = s_wmax[k] = a[k]; }
    for (int k = 0; k < 3; k++) {
        s_wsum[k] += a[k];
        if (a[k] < s_wmin[k]) s_wmin[k] = a[k];
        if (a[k] > s_wmax[k]) s_wmax[k] = a[k];
    }
    *faces = s_faces;
    if (++s_wn < WIN) return false;
    s_wn = 0;

    float m[3];
    bool quiet = true;
    for (int k = 0; k < 3; k++) {
        m[k] = s_wsum[k] / WIN;
        if (s_wmax[k] - s_wmin[k] > 0.02f) quiet = false;
    }
    if (!quiet) return false;
    // dominant axis must be close to vertical (others < ~10 deg)
    int ax = 0;
    for (int k = 1; k < 3; k++) if (fabsf(m[k]) > fabsf(m[ax])) ax = k;
    float other = 0;
    for (int k = 0; k < 3; k++) if (k != ax) other += m[k] * m[k];
    if (fabsf(m[ax]) < 0.8f || sqrtf(other) > 0.18f) return false;
    int face = ax * 2 + (m[ax] > 0 ? 0 : 1);
    if (s_faces & (1 << face)) return false;
    s_face_val[face] = m[ax];
    s_faces |= 1 << face;
    *faces = s_faces;
    ESP_LOGI(TAG, "face %c%c captured: %.4f g (others %.3f)", m[ax] > 0 ? '+' : '-', "XYZ"[ax], m[ax], sqrtf(other));
    if (s_faces != 0x3F) return false;

    float off[3], sc[3];
    for (int k = 0; k < 3; k++) {
        float up = s_face_val[k * 2], dn = s_face_val[k * 2 + 1];
        off[k] = (up + dn) / 2;
        sc[k] = 2.0f / (up - dn);
        if (fabsf(off[k]) > 0.15f || sc[k] < 0.9f || sc[k] > 1.1f) {
            ESP_LOGW(TAG, "6-face result rejected: axis %d off %.4f scale %.4f", k, off[k], sc[k]);
            *rejected = true;
            calib6_begin();
            *faces = 0;
            return false;
        }
    }
    memcpy(g_cal.acc_off, off, sizeof(off));
    memcpy(g_cal.acc_scale, sc, sizeof(sc));
    g_cal.acc_valid = true;
    calib_save_acc();
    ESP_LOGI(TAG, "6-face done: off %.4f %.4f %.4f scale %.4f %.4f %.4f", off[0], off[1], off[2], sc[0], sc[1], sc[2]);
    return true;
}
