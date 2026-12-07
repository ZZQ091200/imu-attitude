#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Packet layout v2 (after the 2-byte company id in manufacturer data):
//  [0..1] 'I','A'  [2] version=2  [3] type: 0=periodic report, 1=high-speed mode
//  [4..5] seq u16  [6..7] roll i16 (0.01 deg)  [8..9] pitch i16 (0.01 deg)
//  [10] battery % (0xFF unknown)  [11] flags: b0 charging, b1 stationary, b2 gyro-bias valid,
//              b3 level reference set, b4 accel 6-face calibrated, (HS only) b5 calibrating, b6 capturing level
//  [12] temperature i8 (deg C)  [13] report interval (minutes)
//  [14..17] previous report (seq-1) roll,pitch i16  [18..21] seq-2 roll,pitch i16
//  (0x7FFF = not available). Lets the receiver back-fill a missed advertisement.
#define ADV_PAYLOAD_LEN 22
#define ADV_HIST_NONE   0x7FFF

// High-speed notify packet (20 bytes, little endian):
//  u32 t_ms | i16 qw,qx,qy,qz (x32767) | i16 roll,pitch,yaw (0.01 deg) | u8 battery | u8 flags
#define HS_PKT_LEN 20

typedef void (*ble_cmd_cb_t)(uint8_t cmd);  // 0x01 zero yaw, 0x03 set level reference, 0x04 start 6-face calib,
                                            // 0x05 clear reference, 0x06 cancel (mode is decided by the board only)

// Periodic report: begin() starts the stack (non-blocking) so the IMU can be
// sampled in parallel; send() waits for the stack, advertises for duration_ms
// and shuts BLE down again.
void node_report_begin(void);
bool node_report_send(const uint8_t payload[ADV_PAYLOAD_LEN], int duration_ms);

// High-speed mode
void node_hs_start(const uint8_t payload[ADV_PAYLOAD_LEN], ble_cmd_cb_t cb);
bool node_hs_connected(void);
bool node_hs_subscribed(void);
void node_hs_notify(const uint8_t pkt[HS_PKT_LEN]);
void node_ble_stop(void);
