#pragma once

#include "board_imu.h"

/* Local pixel coordinates. The margin keeps the stroke inside the dial. */
enum { HORIZON_RADIUS = 72, HORIZON_CENTER = HORIZON_RADIUS + 3,
       HORIZON_SIZE = 2 * HORIZON_CENTER + 1 };

typedef struct {
    int16_t x, y;
} horizon_point_t;

typedef struct {
    horizon_point_t left, middle, sky, right;
} horizon_geometry_t;

bool attitude_horizon_project(const board_imu_attitude_t *angles, horizon_geometry_t *line);
