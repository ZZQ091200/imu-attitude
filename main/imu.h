#pragma once
#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    float ax, ay, az;   // g, body frame
    float gx, gy, gz;   // deg/s, body frame (raw, bias NOT removed)
    float temp_c;
} imu_sample_t;

esp_err_t imu_init(bool cold_boot);         // finds chip, (cold) soft reset
esp_err_t imu_enable(int odr_hz);            // power up accel+gyro
void      imu_power_down(void);              // lowest power (sensors + oscillator off)
esp_err_t imu_read(imu_sample_t *s);

// Average N samples; returns true if the device was stationary
// (small gyro spread, |a| ~ 1 g). Mean values in *mean.
bool imu_average(int n, int period_ms, imu_sample_t *mean);

// ---- Mahony attitude filter ----
typedef struct { float w, x, y, z; } quat_t;

void  att_reset_from_accel(float ax, float ay, float az);
void  att_update(const imu_sample_t *s, const float bias[3], float dt);
quat_t att_get(void);
void  att_zero_yaw(void);
void  quat_to_euler(quat_t q, float *roll, float *pitch, float *yaw); // degrees
void  accel_to_roll_pitch(float ax, float ay, float az, float *roll, float *pitch);
