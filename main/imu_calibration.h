#pragma once

#include "board_imu.h"

/* The display task owns calibration capture and persists the active profile. */
typedef enum {
    IMU_CAL_RAW, IMU_CAL_GYRO_ONLY, IMU_CAL_ALL_AXES,
} imu_cal_profile_t;

typedef enum {
    IMU_CAL_POSITION, IMU_CAL_HOLD, IMU_CAL_NEXT, IMU_CAL_READY, IMU_CAL_INVALID, IMU_CAL_OUT_OF_RANGE,
} imu_cal_status_t;

typedef struct {
    imu_cal_status_t status;
    unsigned faces; /* bits 0..5: +X, -X, +Y, -Y, +Z, -Z */
    unsigned count;
    unsigned target;
} imu_cal_progress_t;

void imu_cal_load(void);
imu_cal_profile_t imu_cal_profile(void);
/* Safe from either task. Returns the revision applied to this sample. */
uint32_t imu_cal_apply(board_imu_sample_t *sample);
void imu_cal_begin(bool six_faces);
imu_cal_progress_t imu_cal_collect(const board_imu_sample_t *raw);
void imu_cal_cancel(void);
bool imu_cal_save(void);
bool imu_cal_reset(void);
