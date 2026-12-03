#include <assert.h>
#include <math.h>
#include "imu_attitude.h"

static const float radians = 0.01745329252f;

/* Stationary specific force for +Z front, +Y top, -X right. */
static board_imu_sample_t resting(float pitch_deg, float roll_deg)
{
    float pitch = pitch_deg * radians, roll = roll_deg * radians;
    return (board_imu_sample_t){
        .acceleration_g = {cosf(pitch) * sinf(roll), cosf(pitch) * cosf(roll), sinf(pitch)},
    };
}

static void check_angles(board_imu_attitude_t a, float pitch, float roll)
{
    assert(a.roll_valid);
    assert(fabsf(a.pitch_deg - pitch) < 0.02f);
    assert(fabsf(remainderf(a.roll_deg - roll, 360.0f)) < 0.02f);
}

static void test_mount_and_vertical(void)
{
    const float poses[][2] = {{0, 0}, {30, 0}, {-30, 0}, {0, 45}, {0, -45},
                              {30, -40}, {-50, 135}, {0, 180}, {88, -70}};
    for (unsigned i = 0; i < sizeof(poses) / sizeof(poses[0]); ++i) {
        board_imu_sample_t sample = resting(poses[i][0], poses[i][1]);
        imu_attitude_filter_t filter = {0};
        board_imu_attitude_t angles;
        assert(imu_attitude_update(&filter, &sample, &angles));
        check_angles(angles, poses[i][0], poses[i][1]);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        board_imu_sample_t sample = {.acceleration_g = {0, 0, sign}};
        imu_attitude_filter_t filter = {0};
        board_imu_attitude_t angles;
        assert(imu_attitude_update(&filter, &sample, &angles));
        assert(fabsf(angles.pitch_deg - sign * 90) < 0.01f);
        assert(!angles.roll_valid && isnan(angles.roll_deg) && isnan(angles.yaw_deg));
    }
}

static void test_gyro_tracking(void)
{
    /* Integrate exactly one second, with irregular intervals. Reject the
       injected 2 g reading so only the three native gyro axes can drive tilt. */
    for (int axis = 0; axis < 3; ++axis) {
        imu_attitude_filter_t filter = {0};
        board_imu_sample_t sample = resting(0, 0);
        board_imu_attitude_t angles;
        assert(imu_attitude_update(&filter, &sample, &angles));
        sample.acceleration_g[1] = 2;
        sample.angular_velocity_dps[axis] = 60;
        for (int i = 0; i < 50; ++i) {
            sample.acquired_ms += i % 2 ? 24 : 16;
            assert(imu_attitude_update(&filter, &sample, &angles));
        }
        check_angles(angles, axis == 0 ? -60 : 0, axis == 2 ? 60 : 0);
        assert(fabsf(angles.yaw_deg - (axis == 1 ? -60 : 0)) < 0.02f);
        assert(angles.acquired_ms == 1000);
    }

    imu_attitude_filter_t filter = {0};
    board_imu_sample_t sample = resting(0, 170);
    board_imu_attitude_t angles;
    assert(imu_attitude_update(&filter, &sample, &angles));
    for (int i = 1; i <= 50; ++i) {
        sample = resting(0, 170 + 0.4f * i);
        sample.angular_velocity_dps[2] = 20;
        sample.acquired_ms = 20 * i;
        assert(imu_attitude_update(&filter, &sample, &angles));
    }
    check_angles(angles, 0, -170);

    /* Raise the nose with 60 degrees of bank. The pitch rotation axis now
       has both native X and Y components. Then yaw about world-up in place. */
    filter = (imu_attitude_filter_t){0};
    sample = resting(0, 60);
    assert(imu_attitude_update(&filter, &sample, &angles));
    for (int i = 1; i <= 50; ++i) {
        sample = resting(0.6f * i, 60);
        sample.angular_velocity_dps[0] = -30 * cosf(60 * radians);
        sample.angular_velocity_dps[1] = 30 * sinf(60 * radians);
        sample.acquired_ms = 20 * i;
        assert(imu_attitude_update(&filter, &sample, &angles));
    }
    check_angles(angles, 30, 60);
    assert(fabsf(angles.yaw_deg) < 0.02f);
    for (int i = 0; i < 3; ++i) sample.angular_velocity_dps[i] = -90 * sample.acceleration_g[i];
    for (int i = 0; i < 50; ++i) {
        sample.acquired_ms += 20;
        assert(imu_attitude_update(&filter, &sample, &angles));
    }
    check_angles(angles, 30, 60);
    assert(fabsf(angles.yaw_deg - 90) < 0.02f);
    /* Rebase at this banked heading. Movement immediately after the press counts. */
    imu_attitude_zero_yaw(&filter);
    for (int i = 0; i < 25; ++i) {
        sample.acquired_ms += 20;
        assert(imu_attitude_update(&filter, &sample, &angles));
        assert(fabsf(angles.yaw_deg - (i + 1) * 1.8f) < 0.02f);
        check_angles(angles, 30, 60);
    }
    imu_attitude_zero_yaw(&filter);
    for (int i = 0; i < 3; ++i) sample.angular_velocity_dps[i] = 0;
    sample.acquired_ms += 20;
    assert(imu_attitude_update(&filter, &sample, &angles));
    assert(fabsf(angles.yaw_deg) < 0.02f);
    check_angles(angles, 30, 60);
}

static void test_recovery(void)
{
    imu_attitude_filter_t filter = {0};
    board_imu_sample_t sample = {.acceleration_g = {0, 0, 0}};
    board_imu_attitude_t angles;
    assert(!imu_attitude_update(&filter, &sample, &angles));
    sample = resting(30, 10);
    sample.acquired_ms = 30;
    assert(imu_attitude_update(&filter, &sample, &angles));
    sample.angular_velocity_dps[0] = 400;
    assert(!imu_attitude_update(&filter, &sample, &angles));
    sample.acquired_ms--;
    assert(!imu_attitude_update(&filter, &sample, &angles));
    check_angles(angles, 30, 10);

    sample = resting(-20, 55);
    sample.acquired_ms = 2000;
    sample.angular_velocity_dps[2] = 400;
    assert(imu_attitude_update(&filter, &sample, &angles));
    check_angles(angles, -20, 55);
    sample = resting(0, 0);
    for (int i = 1; i <= 350; ++i) {
        sample.acquired_ms = 2000 + 20 * i;
        assert(imu_attitude_update(&filter, &sample, &angles));
    }
    check_angles(angles, 0, 0);

    sample.acceleration_g[1] = NAN;
    sample.acquired_ms += 1000;
    assert(!imu_attitude_update(&filter, &sample, &angles));
    sample = resting(0, -30);
    sample.acquired_ms = 11000;
    assert(imu_attitude_update(&filter, &sample, &angles));
    check_angles(angles, 0, -30);

    /* The gyro missed a half-turn. Recover when still even if prediction
       and specific force have no cross product to steer the correction. */
    sample = resting(0, 150);
    for (int i = 1; i <= 30; ++i) {
        sample.acquired_ms = 11000 + 20 * i;
        assert(imu_attitude_update(&filter, &sample, &angles));
    }
    check_angles(angles, 0, 150);
}

static void test_relative_yaw(void)
{
    for (int direction = -1; direction <= 1; direction += 2) {
        imu_attitude_filter_t filter = {0};
        board_imu_attitude_t angles;
        board_imu_sample_t s = resting(0, 0);
        assert(imu_attitude_update(&filter, &s, &angles) && angles.yaw_deg == 0);
        /* Negative native Y rate turns the +Z nose toward the marked right (-X). */
        s.angular_velocity_dps[1] = -125 * direction;
        for (int i = 1; i <= 180; ++i) {
            s.acquired_ms += i % 2 ? 8 : 24;
            assert(imu_attitude_update(&filter, &s, &angles));
            if (i == 90) assert(fabsf(angles.yaw_deg - 180 * direction) < 0.01f);
            if (i == 91) assert(fabsf(angles.yaw_deg + 179 * direction) < 0.01f);
        }
        assert(fabsf(angles.yaw_deg) < 0.01f);
        assert(!imu_attitude_update(&filter, &s, &angles));
        s.acquired_ms += 500;
        assert(imu_attitude_update(&filter, &s, &angles) && angles.yaw_deg == 0);
    }
}

int main(void)
{
    test_mount_and_vertical();
    test_gyro_tracking();
    test_recovery();
    test_relative_yaw();
    return 0;
}
