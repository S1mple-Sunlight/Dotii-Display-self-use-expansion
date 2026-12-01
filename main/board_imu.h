#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float acceleration_g[3];
    float angular_velocity_dps[3];
    int64_t acquired_ms; /* Monotonic timestamp for this raw hardware sample. */
} board_imu_sample_t;

/* UI task: request samples only while the page is visible. */
void board_imu_set_active(bool active);
bool board_imu_get_sample(board_imu_sample_t *sample);

/* Input task: sole owner of the QMI8658 I2C handle. */
void board_imu_poll(int64_t now_ms);
void board_imu_stop(void);
