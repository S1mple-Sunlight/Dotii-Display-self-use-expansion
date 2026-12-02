#include <assert.h>
#include <math.h>
#include <string.h>
#include "imu_calibration.h"
#include "nvs.h"

static unsigned char stored[64], pending[64];
static size_t stored_size, pending_size;
static bool fail_commit;
static int64_t clock_ms;
static const float bias[] = {0.08f, -0.06f, 0.03f};
static const float span[] = {0.94f, 1.07f, 1.02f};
static const float gyro[] = {2.1f, -1.4f, 0.4f};

int nvs_open(const char *ns, int mode, nvs_handle_t *handle)
{
    assert(strcmp(ns, "imu_cal") == 0);
    *handle = mode;
    return ESP_OK;
}

int nvs_get_blob(nvs_handle_t handle, const char *key, void *out, size_t *size)
{
    assert(handle == NVS_READONLY && strcmp(key, "profile_v1") == 0);
    if (!stored_size || stored_size > *size) return -1;
    *size = stored_size;
    memcpy(out, stored, stored_size);
    return ESP_OK;
}

int nvs_set_blob(nvs_handle_t handle, const char *key, const void *data, size_t size)
{
    assert(handle == NVS_READWRITE && strcmp(key, "profile_v1") == 0 && size <= sizeof(pending));
    pending_size = size;
    memcpy(pending, data, size);
    return ESP_OK;
}

int nvs_commit(nvs_handle_t handle)
{
    assert(handle == NVS_READWRITE);
    if (fail_commit) return -1;
    memcpy(stored, pending, pending_size);
    stored_size = pending_size;
    return ESP_OK;
}

void nvs_close(nvs_handle_t handle) { (void)handle; }

static board_imu_sample_t pose(int face)
{
    board_imu_sample_t s = {0};
    memcpy(s.acceleration_g, bias, sizeof(bias));
    memcpy(s.angular_velocity_dps, gyro, sizeof(gyro));
    s.acceleration_g[face / 2] += (face % 2 ? -1 : 1) * span[face / 2];
    return s;
}

static imu_cal_progress_t feed(board_imu_sample_t s, unsigned count)
{
    imu_cal_progress_t p = {0};
    for (unsigned i = 0; i < count; ++i) {
        s.acquired_ms = clock_ms += 200;
        p = imu_cal_collect(&s);
    }
    return p;
}

static void capture_all(void)
{
    const int faces[] = {5, 2, 4, 0, 3, 1};
    imu_cal_begin(true);
    for (int i = 0; i < 6; ++i) {
        board_imu_sample_t s = pose(faces[i]);
        imu_cal_progress_t p = feed(s, 15);
        assert(p.faces & (1U << faces[i]));
        if (i < 5) {
            assert(p.status == IMU_CAL_NEXT && !imu_cal_save());
            assert(feed(s, 20).faces == p.faces);
        } else assert(p.status == IMU_CAL_READY);
    }
}

static void verify_face(int face, float expected_gyro_x)
{
    board_imu_sample_t corrected = pose(face);
    imu_cal_apply(&corrected);
    for (int i = 0; i < 3; ++i) {
        float expected = i == face / 2 ? (face % 2 ? -1 : 1) : 0;
        assert(fabsf(corrected.acceleration_g[i] - expected) < 0.0001f);
        assert(fabsf(corrected.angular_velocity_dps[i] - (i == 0 ? expected_gyro_x : 0)) < 0.0001f);
    }
}

int main(void)
{
    imu_cal_load();
    assert(imu_cal_profile() == IMU_CAL_RAW);
    imu_cal_begin(true);
    board_imu_sample_t s = pose(0);
    assert(feed(s, 8).count == 8);
    s.acquired_ms = clock_ms;
    for (int i = 0; i < 25; ++i) assert(imu_cal_collect(&s).count == 8);
    s.acceleration_g[1] += 0.06f;
    assert(feed(s, 1).count == 1);
    s.angular_velocity_dps[0] += 1.0f;
    assert(feed(s, 2).count == 2);
    assert(imu_cal_collect(NULL).count == 0);
    assert(feed(s, 5).count == 5);
    clock_ms += 1000;
    assert(feed(s, 1).count == 1);
    s = (board_imu_sample_t){.acceleration_g = {0.7f, 0.7f, 0}};
    assert(feed(s, 20).status == IMU_CAL_POSITION);
    s.acceleration_g[0] = NAN;
    assert(feed(s, 20).status == IMU_CAL_OUT_OF_RANGE);
    imu_cal_cancel();
    assert(!imu_cal_save() && stored_size == 0);

    capture_all();
    assert(imu_cal_profile() == IMU_CAL_RAW);
    fail_commit = true;
    assert(!imu_cal_save() && stored_size == 0 && imu_cal_profile() == IMU_CAL_RAW);
    fail_commit = false;
    assert(imu_cal_save());
    imu_cal_load();
    assert(imu_cal_profile() == IMU_CAL_ALL_AXES);
    for (int face = 0; face < 6; ++face) verify_face(face, 0);

    /* Recalibrating the gyro must use raw samples and preserve accel gains. */
    s = pose(1);
    s.angular_velocity_dps[0] += 1.0f;
    imu_cal_begin(false);
    assert(feed(s, 25).status == IMU_CAL_READY);
    assert(imu_cal_save());
    imu_cal_load();
    verify_face(1, -1.0f);
    imu_cal_begin(true);
    imu_cal_progress_t p = {0};
    for (int face = 0; face < 6; ++face) {
        s = pose(face);
        if (face == 4) s.angular_velocity_dps[0] += 4.0f;
        p = feed(s, 15);
    }
    assert(p.status == IMU_CAL_INVALID && !imu_cal_save());
    verify_face(4, -1.0f);
    fail_commit = true;
    assert(!imu_cal_reset());
    verify_face(5, -1.0f);
    fail_commit = false;
    assert(imu_cal_reset());
    imu_cal_load();
    assert(imu_cal_profile() == IMU_CAL_RAW);
    s = pose(5);
    imu_cal_apply(&s);
    assert(s.angular_velocity_dps[0] == gyro[0] && s.acceleration_g[0] == bias[0]);

    imu_cal_begin(false);
    assert(feed(s, 25).status == IMU_CAL_READY && imu_cal_save());
    assert(imu_cal_profile() == IMU_CAL_GYRO_ONLY);
    imu_cal_apply(&s);
    assert(fabsf(s.angular_velocity_dps[0]) < 0.0001f && s.acceleration_g[0] == bias[0]);
    memset(stored, 0xff, stored_size);
    imu_cal_load();
    assert(imu_cal_profile() == IMU_CAL_RAW);
    stored_size = 2;
    imu_cal_load();
    assert(imu_cal_profile() == IMU_CAL_RAW);
    return 0;
}
