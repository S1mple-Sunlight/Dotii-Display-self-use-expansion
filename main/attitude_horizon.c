#include "attitude_horizon.h"
#include <math.h>

bool attitude_horizon_project(const board_imu_attitude_t *angles, horizon_geometry_t *line)
{
    if (!angles->roll_valid || !isfinite(angles->pitch_deg) || !isfinite(angles->roll_deg) ||
        fabsf(angles->pitch_deg) > 90.0f) return false;

    /* Screen y grows down. A right bank raises the right end of the horizon.
       Pitch uses a linear scale over the dial, including steep attitudes. */
    float roll = angles->roll_deg * (3.14159265f / 180.0f);
    float s = sinf(roll), c = cosf(roll);
    float offset = HORIZON_RADIUS * (angles->pitch_deg / 90.0f);
    float half = sqrtf(HORIZON_RADIUS * HORIZON_RADIUS - offset * offset);
    float x = HORIZON_CENTER + offset * s;
    float y = HORIZON_CENTER + offset * c;
    float tick = fminf(10.0f, HORIZON_RADIUS + offset);
    line->left   = (horizon_point_t){lroundf(x - half * c), lroundf(y + half * s)};
    line->middle = (horizon_point_t){lroundf(x), lroundf(y)};
    line->sky    = (horizon_point_t){lroundf(x - tick * s), lroundf(y - tick * c)};
    line->right  = (horizon_point_t){lroundf(x + half * c), lroundf(y - half * s)};
    return true;
}
