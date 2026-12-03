#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float acceleration_g[3];
    float angular_velocity_dps[3];
    int64_t acquired_ms; /* Monotonic timestamp for this raw hardware sample. */
} board_imu_sample_t;

typedef struct {
    float pitch_deg;  /* [-90, 90], positive when the +Z end rises. */
    float roll_deg;   /* [-180, 180], positive when the -X side drops. */
    float yaw_deg;    /* Relative heading, positive from +Z toward -X at level; NaN near vertical. */
    bool roll_valid;  /* Within 1 degree of vertical pitch, roll_deg is NaN. */
    int64_t acquired_ms;
} board_imu_attitude_t;

/* UI task: request samples only while the page is visible. */
void board_imu_set_active(bool active);
bool board_imu_get_sample(board_imu_sample_t *sample);
/* Snapshot while IMU sampling is active; false until aligned or if stale. */
bool board_imu_get_attitude(board_imu_attitude_t *attitude);
void board_imu_zero_yaw(void);

bool board_imu_start(void);
void board_imu_prepare_power_down(void);
