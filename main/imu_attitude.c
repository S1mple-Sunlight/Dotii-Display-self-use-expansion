#include "imu_attitude.h"

#include <math.h>

static const float rad_per_deg = 0.01745329252f;
static const float correction_time_s = 0.6f;
static const float min_heading_projection = 0.0174524f; /* sin(1 degree) */
enum { MAX_GAP_MS = 150 };

static float vector_length(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/* A fixed world vector rotates by the inverse body rotation in sensor axes. */
static void rotate_world_vector(float vector[3], const float gyro_dps[3], float speed, float dt)
{
    if (speed < 0.0001f) return;
    float axis_x = gyro_dps[0] / speed, axis_y = gyro_dps[1] / speed, axis_z = gyro_dps[2] / speed;
    float angle = speed * rad_per_deg * dt;
    float c = cosf(angle), s = sinf(angle);
    float x = vector[0], y = vector[1], z = vector[2];
    float parallel = (axis_x * x + axis_y * y + axis_z * z) * (1.0f - c);
    vector[0] = c * x - s * (axis_y * z - axis_z * y) + parallel * axis_x;
    vector[1] = c * y - s * (axis_z * x - axis_x * z) + parallel * axis_y;
    vector[2] = c * z - s * (axis_x * y - axis_y * x) + parallel * axis_z;
}

static float relative_yaw(imu_attitude_filter_t *filter, bool nose_has_heading)
{
    const float *up = filter->up;
    float *ref = filter->heading_ref;
    if (!filter->heading_ref_valid) {
        if (!nose_has_heading) return NAN;
        ref[0] = 0;
        ref[1] = 0;
        ref[2] = 1; /* +Z nose at initial heading. */
        filter->last_yaw_deg = 0;
    }
    /* Keep the integrated reference in the plane perpendicular to corrected up. */
    float dot = ref[0] * up[0] + ref[1] * up[1] + ref[2] * up[2];
    for (int i = 0; i < 3; ++i) ref[i] -= dot * up[i];
    float norm = vector_length(ref);
    if (norm < 0.001f) {
        filter->heading_ref_valid = false;
        return NAN;
    }
    for (int i = 0; i < 3; ++i) ref[i] /= norm;
    filter->heading_ref_valid = true;
    if (!nose_has_heading) return NAN;
    /* Right yaw is clockwise around up: at level the +Z nose turns toward -X.
       Numerator = up dot (nose cross ref); denominator = nose dot ref. */
    float yaw = atan2f(up[1] * ref[0] - up[0] * ref[1], ref[2]) / rad_per_deg;
    /* At an exact half-turn keep the sign of approach despite round-off. */
    if (fabsf(yaw) > 179.9999f && fabsf(filter->last_yaw_deg) > 90.0f)
        yaw = copysignf(180.0f, filter->last_yaw_deg);
    filter->last_yaw_deg = yaw;
    return yaw;
}

void imu_attitude_zero_yaw(imu_attitude_filter_t *filter)
{
    filter->heading_ref_valid = false;
    if (filter->aligned)
        relative_yaw(filter, hypotf(filter->up[0], filter->up[1]) > min_heading_projection);
}

bool imu_attitude_update(imu_attitude_filter_t *filter, const board_imu_sample_t *sample,
                         board_imu_attitude_t *result)
{
    if (sample->acquired_ms < 0 ||
        (filter->aligned && sample->acquired_ms <= filter->last_ms)) return false;

    int64_t elapsed = sample->acquired_ms - filter->last_ms;
    if (elapsed > MAX_GAP_MS) filter->aligned = false;
    const float *accel = sample->acceleration_g;
    float magnitude = vector_length(accel);
    float gyro_speed = vector_length(sample->angular_velocity_dps);
    if (!isfinite(gyro_speed)) {
        filter->aligned = false;
        return false;
    }
    /* Translational acceleration also appears in these readings. Reduce its
       influence above 0.05 g deviation and reject it from 0.15 g onwards. */
    float trust = isfinite(magnitude)
                      ? fminf(1.0f, fmaxf(0.0f, (0.15f - fabsf(magnitude - 1.0f)) / 0.10f))
                      : 0.0f;
    float *up = filter->up;
    if (!filter->aligned) {
        if (trust <= 0.0f) return false;
        filter->opposed_s = 0;
        filter->heading_ref_valid = false;
        for (int i = 0; i < 3; ++i) up[i] = accel[i] / magnitude;
    } else {
        float dt = (float)elapsed * 0.001f;
        rotate_world_vector(up, sample->angular_velocity_dps, gyro_speed, dt);
        if (filter->heading_ref_valid)
            rotate_world_vector(filter->heading_ref, sample->angular_velocity_dps, gyro_speed, dt);
        /* A missed half-turn can leave the vectors exactly opposite, where
           blending cannot rotate them. Re-align after sustained stillness. */
        float alignment = up[0] * accel[0] + up[1] * accel[1] + up[2] * accel[2];
        if (trust > 0.99f && gyro_speed < 3.0f && alignment < -0.98f * magnitude)
            filter->opposed_s += dt;
        else
            filter->opposed_s = 0;
        if (trust > 0.0f) {
            float gain = filter->opposed_s >= 0.5f ? 1.0f : trust * dt / (correction_time_s + dt);
            if (filter->opposed_s >= 0.5f) filter->heading_ref_valid = false;
            for (int i = 0; i < 3; ++i) up[i] += gain * (accel[i] / magnitude - up[i]);
        }
        float norm = vector_length(up);
        for (int i = 0; i < 3; ++i) up[i] /= norm;
    }
    filter->aligned = true;
    filter->last_ms = sample->acquired_ms;

    /* Project world-up onto the installed forward (+Z), right (-X) and top (+Y). */
    float forward = up[2], right = -up[0], top = up[1];
    float transverse = hypotf(right, top);
    result->pitch_deg = atan2f(forward, transverse) / rad_per_deg;
    result->roll_valid = transverse > min_heading_projection;
    result->roll_deg = result->roll_valid ? atan2f(-right, top) / rad_per_deg : NAN;
    result->acquired_ms = sample->acquired_ms;
    result->yaw_deg = relative_yaw(filter, result->roll_valid);
    return true;
}
