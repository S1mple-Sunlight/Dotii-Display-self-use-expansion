#pragma once

#include "lvgl.h"
#include "board_imu.h"

/* The UI owns one instrument. All calls run on the LVGL task. */
void attitude_dial_create(lv_obj_t *screen);
void attitude_dial_update(const board_imu_attitude_t *angles);
