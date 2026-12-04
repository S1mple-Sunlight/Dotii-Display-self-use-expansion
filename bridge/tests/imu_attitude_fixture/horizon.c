#include <assert.h>
#include <math.h>

#include "attitude_horizon.h"

static void assert_on_rim(horizon_point_t point)
{
    float radius = hypotf(point.x - HORIZON_CENTER, point.y - HORIZON_CENTER);
    assert(fabsf(radius - HORIZON_RADIUS) <= 0.72f); /* Rounded to whole pixels. */
}

static void assert_same_point(horizon_point_t a, horizon_point_t b)
{
    assert(a.x == b.x && a.y == b.y);
}

int main(void)
{
    board_imu_attitude_t angles = {.roll_valid = true};
    horizon_geometry_t g, before;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.left.x == HORIZON_CENTER - HORIZON_RADIUS && g.left.y == HORIZON_CENTER);
    assert(g.right.x == HORIZON_CENTER + HORIZON_RADIUS && g.right.y == HORIZON_CENTER);
    assert(g.sky.y < g.middle.y);

    angles.pitch_deg = 30;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.left.y == HORIZON_CENTER + HORIZON_RADIUS / 3 && g.right.y == g.left.y);
    angles.pitch_deg = -30;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.right.y == g.left.y && g.middle.y < HORIZON_CENTER);

    angles.pitch_deg = 0;
    angles.roll_deg = 30;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.right.y < g.left.y && g.middle.x == HORIZON_CENTER && g.middle.y == HORIZON_CENTER);
    angles.roll_deg = -30;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.right.y > g.left.y);
    angles.roll_deg = 180;
    assert(attitude_horizon_project(&angles, &g));
    assert(g.sky.y > g.middle.y && g.left.y == g.right.y);

    angles.pitch_deg = 30;
    angles.roll_deg = 90;
    assert(attitude_horizon_project(&angles, &before));
    assert(before.left.x == HORIZON_CENTER + HORIZON_RADIUS / 3 && before.left.x == before.right.x);
    angles.yaw_deg = -170;
    assert(attitude_horizon_project(&angles, &g));
    assert_same_point(before.left, g.left);
    assert_same_point(before.middle, g.middle);
    assert_same_point(before.sky, g.sky);
    assert_same_point(before.right, g.right);

    for (int pitch = -89; pitch <= 89; ++pitch) {
        for (int roll = -180; roll <= 180; roll += 5) {
            angles.pitch_deg = pitch;
            angles.roll_deg = roll;
            assert(attitude_horizon_project(&angles, &g));
            assert_on_rim(g.left);
            assert_on_rim(g.right);
            assert(hypotf(g.sky.x - HORIZON_CENTER, g.sky.y - HORIZON_CENTER) <= HORIZON_RADIUS + 0.72f);
        }
    }
    angles.pitch_deg = 90;
    angles.roll_valid = false;
    assert(!attitude_horizon_project(&angles, &g));
    angles.roll_valid = true;
    angles.roll_deg = NAN;
    assert(!attitude_horizon_project(&angles, &g));
    angles.roll_deg = 0;
    angles.pitch_deg = INFINITY;
    assert(!attitude_horizon_project(&angles, &g));
    return 0;
}
