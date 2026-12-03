#include "imu_calibration.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "nvs.h"

typedef struct {
    uint32_t mode;
    float gyro_bias[3];     /* degrees/s */
    float accel_bias[3];    /* g */
    float accel_span[3];    /* measured half-span for +/-1 g */
} profile_t;

#define IDENTITY_PROFILE {.accel_span = {1, 1, 1}}
static const profile_t identity = IDENTITY_PROFILE;
static profile_t s_active = IDENTITY_PROFILE;
static portMUX_TYPE s_profile_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_revision;
static profile_t s_candidate;
static struct {
    imu_cal_progress_t progress;
    bool six_faces;
    int face;
    int64_t last_ms;
    board_imu_sample_t first, sum, means[6];
} s_work;

static bool in_range(float value, float low, float high)
{
    return isfinite(value) && value >= low && value <= high;
}

static bool valid_profile(const profile_t *p)
{
    if (p->mode > IMU_CAL_ALL_AXES) return false;
    for (int i = 0; i < 3; ++i) {
        if (!in_range(p->gyro_bias[i], -15, 15) ||
            !in_range(p->accel_bias[i], -0.25f, 0.25f) ||
            !in_range(p->accel_span[i], 0.75f, 1.25f)) return false;
    }
    return true;
}

static void activate(const profile_t *profile)
{
    portENTER_CRITICAL(&s_profile_lock);
    s_active = *profile;
    ++s_revision;
    portEXIT_CRITICAL(&s_profile_lock);
}

void imu_cal_load(void)
{
    nvs_handle_t handle;
    profile_t stored;
    size_t size = sizeof(stored);
    bool valid = false;
    if (nvs_open("imu_cal", NVS_READONLY, &handle) == ESP_OK) {
        valid = nvs_get_blob(handle, "profile_v1", &stored, &size) == ESP_OK &&
                size == sizeof(stored) && valid_profile(&stored);
        nvs_close(handle);
    }
    activate(valid ? &stored : &identity);
}

static bool persist(const profile_t *p)
{
    nvs_handle_t handle;
    if (nvs_open("imu_cal", NVS_READWRITE, &handle) != ESP_OK) return false;
    bool saved = nvs_set_blob(handle, "profile_v1", p, sizeof(*p)) == ESP_OK &&
                 nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    if (saved) activate(p);
    return saved;
}

imu_cal_profile_t imu_cal_profile(void)
{
    return (imu_cal_profile_t)s_active.mode;
}

uint32_t imu_cal_apply(board_imu_sample_t *sample)
{
    portENTER_CRITICAL(&s_profile_lock);
    profile_t profile = s_active;
    uint32_t revision = s_revision;
    portEXIT_CRITICAL(&s_profile_lock);
    if (profile.mode != IMU_CAL_RAW) {
        for (int i = 0; i < 3; ++i) {
            sample->angular_velocity_dps[i] -= profile.gyro_bias[i];
            if (profile.mode == IMU_CAL_ALL_AXES)
                sample->acceleration_g[i] = (sample->acceleration_g[i] - profile.accel_bias[i]) / profile.accel_span[i];
        }
    }
    return revision;
}

void imu_cal_cancel(void)
{
    s_work.progress = (imu_cal_progress_t){0};
}

void imu_cal_begin(bool six_faces)
{
    s_work.six_faces = six_faces;
    s_work.last_ms = -1;
    s_work.progress = (imu_cal_progress_t){.target = six_faces ? 15 : 25};
    s_candidate = s_active;
}

/* Identify the signed vertical axis. A pose with substantial gravity on a
   second axis would bias the inferred gain, even if perfectly still. */
static int vertical_face(const float a[3])
{
    int axis = 0;
    for (int i = 1; i < 3; ++i)
        if (fabsf(a[i]) > fabsf(a[axis])) axis = i;
    if (!in_range(fabsf(a[axis]), 0.65f, 1.35f)) return -1;
    for (int i = 0; i < 3; ++i)
        if (i != axis && fabsf(a[i]) > 0.18f) return -1;
    return 2 * axis + (a[axis] < 0);
}

static bool plausible_rest_sample(const board_imu_sample_t *s)
{
    float norm2 = 0;
    for (int i = 0; i < 3; ++i) {
        if (!in_range(s->angular_velocity_dps[i], -15, 15)) return false;
        norm2 += s->acceleration_g[i] * s->acceleration_g[i];
    }
    return in_range(norm2, 0.60f * 0.60f, 1.40f * 1.40f);
}

static bool same_pose(const board_imu_sample_t *s)
{
    for (int i = 0; i < 3; ++i) {
        if (fabsf(s->acceleration_g[i] - s_work.first.acceleration_g[i]) > 0.025f ||
            fabsf(s->angular_velocity_dps[i] - s_work.first.angular_velocity_dps[i]) > 0.7f) return false;
    }
    return true;
}

static bool finish_six_faces(void)
{
    s_candidate.mode = IMU_CAL_ALL_AXES;
    for (int i = 0; i < 3; ++i) {
        float pos = s_work.means[2 * i].acceleration_g[i];
        float neg = s_work.means[2 * i + 1].acceleration_g[i];
        s_candidate.accel_bias[i] = (pos + neg) * 0.5f;
        s_candidate.accel_span[i] = (pos - neg) * 0.5f;
        float gyro_sum = 0, low = 15, high = -15;
        for (int face = 0; face < 6; ++face) {
            float gyro = s_work.means[face].angular_velocity_dps[i];
            low = fminf(low, gyro);
            high = fmaxf(high, gyro);
            gyro_sum += gyro;
        }
        if (high - low > 2.0f) return false;
        s_candidate.gyro_bias[i] = gyro_sum / 6;
    }
    return valid_profile(&s_candidate);
}

imu_cal_progress_t imu_cal_collect(const board_imu_sample_t *raw)
{
    imu_cal_progress_t *p = &s_work.progress;
    if (!p->target || p->status == IMU_CAL_READY || p->status == IMU_CAL_INVALID) return *p;
    if (raw == NULL || !plausible_rest_sample(raw)) {
        p->count = 0;
        p->status = raw == NULL ? IMU_CAL_POSITION : IMU_CAL_OUT_OF_RANGE;
        return *p;
    }
    if (raw->acquired_ms <= s_work.last_ms) return *p;
    if (raw->acquired_ms - s_work.last_ms > 550) p->count = 0;
    s_work.last_ms = raw->acquired_ms;
    int face = s_work.six_faces ? vertical_face(raw->acceleration_g) : 0;
    if (face < 0 || (p->faces & (1U << face))) {
        p->count = 0;
        p->status = face < 0 ? IMU_CAL_POSITION : IMU_CAL_NEXT;
        return *p;
    }
    if (!p->count || face != s_work.face || !same_pose(raw)) {
        p->count = 0;
        s_work.face = face;
        s_work.first = *raw;
        s_work.sum = (board_imu_sample_t){0};
    }
    for (int i = 0; i < 3; ++i) {
        s_work.sum.acceleration_g[i] += raw->acceleration_g[i];
        s_work.sum.angular_velocity_dps[i] += raw->angular_velocity_dps[i];
    }
    p->status = IMU_CAL_HOLD;
    if (++p->count < p->target) return *p;

    for (int i = 0; i < 3; ++i) {
        s_work.means[face].acceleration_g[i] = s_work.sum.acceleration_g[i] / p->target;
        s_work.means[face].angular_velocity_dps[i] = s_work.sum.angular_velocity_dps[i] / p->target;
    }
    if (!s_work.six_faces) {
        for (int i = 0; i < 3; ++i) s_candidate.gyro_bias[i] = s_work.means[face].angular_velocity_dps[i];
        if (s_candidate.mode == IMU_CAL_RAW) s_candidate.mode = IMU_CAL_GYRO_ONLY;
        p->status = IMU_CAL_READY;
    } else {
        p->faces |= 1U << face;
        p->count = 0;
        p->status = IMU_CAL_NEXT;
        if (p->faces == 0x3f) p->status = finish_six_faces() ? IMU_CAL_READY : IMU_CAL_INVALID;
    }
    return *p;
}

bool imu_cal_save(void)
{
    if (s_work.progress.status != IMU_CAL_READY || !valid_profile(&s_candidate) || !persist(&s_candidate)) return false;
    imu_cal_cancel();
    return true;
}

bool imu_cal_reset(void)
{
    if (!persist(&identity)) return false;
    imu_cal_cancel();
    return true;
}
