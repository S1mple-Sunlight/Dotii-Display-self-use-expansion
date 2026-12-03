#pragma once

#include "board_imu.h"

/* Unit world-up vector expressed in the native right-handed sensor axes.
   Zero-initialize on activation, reconnect or a change of calibration. */
typedef struct {
    float up[3];
    float opposed_s;
    float heading_ref[3]; /* Horizontal direction of the starting nose in body axes. */
    bool heading_ref_valid;
    float last_yaw_deg;
    int64_t last_ms;
    bool aligned;
} imu_attitude_filter_t;

/* Capture the latest sampled +Z heading before integrating further motion. */
void imu_attitude_zero_yaw(imu_attitude_filter_t *filter);

/* Takes one calibrated sample. Returns true only for a new usable estimate. */
bool imu_attitude_update(imu_attitude_filter_t *filter, const board_imu_sample_t *sample,
                         board_imu_attitude_t *result);
