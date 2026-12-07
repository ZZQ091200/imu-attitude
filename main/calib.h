#pragma once
// Persistent calibration (NVS, survives power loss):
//  * accelerometer offset/scale from a 6-face calibration
//  * reference ("level") pose: a tilt rotation so that the chosen pose reads roll = pitch = 0
//  * last gyro bias (raw sensor frame), used as a start value after a cold boot
#include <stdbool.h>
#include "imu.h"

typedef struct {
    bool  acc_valid;
    float acc_off[3];      // g
    float acc_scale[3];
    bool  ref_valid;
    quat_t ref;            // rotates sensor-frame vectors into the reference frame
    bool  gyro_valid;
    float gyro_bias[3];    // dps, raw sensor frame
} calib_t;

extern calib_t g_cal;

void calib_load(void);
void calib_save_acc(void);
void calib_save_ref(void);
void calib_save_gyro(void);
void calib_clear_ref(void);

// raw sample -> accel corrected; gyro minus bias; both rotated into the reference frame
void calib_apply(const imu_sample_t *raw, const float gbias[3], imu_sample_t *out);
// accel only (offset/scale), no rotation
void calib_acc_only(const float in[3], float out[3]);
// compute the reference rotation from an offset/scale-corrected gravity vector
void calib_set_ref_from_accel(const float acc[3]);

// ---- 6-face calibration ----
// Feed raw samples (100 Hz). Returns true when all six faces were captured and
// a valid result was stored. *faces = bitmask of captured faces (+X,-X,+Y,-Y,+Z,-Z).
void calib6_begin(void);
bool calib6_feed(const imu_sample_t *raw, int *faces, bool *rejected);
