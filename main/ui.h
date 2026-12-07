#pragma once
#include <stdbool.h>
#include "lvgl.h"
#include "imu.h"

void ui_init(void);
// call with the lvgl port lock held
void ui_update(quat_t q, float roll, float pitch, float yaw, int battery, bool charging,
               bool connected, bool streaming);
void ui_message(const char *msg);
