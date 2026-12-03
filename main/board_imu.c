#include "board_imu.h"
#include "imu_attitude.h"
#include "imu_calibration.h"

#include "bsp/esp-bsp.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

enum {
    QMI8658_ADDRESS = 0x6B,
    WHO_AM_I = 0x00, CHIP_ID = 0x05,
    CTRL1 = 0x02, CTRL2 = 0x03, CTRL3 = 0x04, CTRL7 = 0x08,
    STATUS0 = 0x2E, AX_L = 0x35,
    ENABLE_ACCEL_GYRO = 0x03, BOTH_READY = 0x03,
    IO_TIMEOUT_MS = 20, POLL_MS = 10, STARTUP_MS = 150, RETRY_MS = 2000,
    RAW_TIMEOUT_MS = 600, ATTITUDE_TIMEOUT_MS = 150,
};

static i2c_master_dev_handle_t s_device;
static bool s_identified;
static TaskHandle_t s_worker;
static StaticSemaphore_t s_stop_storage;
static SemaphoreHandle_t s_stopped;
/* Only the sampler accesses the filter and the I2C handle. */
static imu_attitude_filter_t s_filter;
static uint32_t s_cal_revision;

/* Only requests and finished snapshots cross tasks. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_active;
static bool s_powering_down;
static bool s_zero_yaw_pending;
static uint32_t s_generation;
static board_imu_sample_t s_sample = {.acquired_ms = -1};
static board_imu_attitude_t s_attitude = {.acquired_ms = -1};

void board_imu_set_active(bool active)
{
    portENTER_CRITICAL(&s_lock);
    bool changed = !s_powering_down && active != s_active;
    if (changed) {
        s_active = active;
        ++s_generation;
        s_sample.acquired_ms = -1;
        s_attitude.acquired_ms = -1;
    }
    portEXIT_CRITICAL(&s_lock);
    if (changed) xTaskNotifyGive(s_worker);
}

bool board_imu_get_sample(board_imu_sample_t *sample)
{
    const int64_t now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_lock);
    bool valid = s_sample.acquired_ms >= 0 && now_ms - s_sample.acquired_ms < RAW_TIMEOUT_MS;
    if (valid) *sample = s_sample;
    portEXIT_CRITICAL(&s_lock);
    return valid;
}

bool board_imu_get_attitude(board_imu_attitude_t *attitude)
{
    const int64_t now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_lock);
    bool valid = s_attitude.acquired_ms >= 0 && now_ms - s_attitude.acquired_ms < ATTITUDE_TIMEOUT_MS;
    if (valid) *attitude = s_attitude;
    portEXIT_CRITICAL(&s_lock);
    return valid;
}

void board_imu_zero_yaw(void)
{
    portENTER_CRITICAL(&s_lock);
    s_zero_yaw_pending = true;
    if (s_attitude.roll_valid) s_attitude.yaw_deg = 0.0f;
    portEXIT_CRITICAL(&s_lock);
}

static bool read_registers(uint8_t reg, uint8_t *data, size_t size)
{
    return i2c_master_transmit_receive(s_device, &reg, 1, data, size, IO_TIMEOUT_MS) == ESP_OK;
}

static bool write_register(uint8_t reg, uint8_t value)
{
    const uint8_t data[] = {reg, value};
    return i2c_master_transmit(s_device, data, sizeof(data), IO_TIMEOUT_MS) == ESP_OK;
}

static void stop_sensor(void)
{
    if (s_device != NULL) {
        if (s_identified) write_register(CTRL7, 0);
        i2c_master_bus_rm_device(s_device);
        s_device = NULL;
        s_identified = false;
    }
}

static bool start_sensor(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = QMI8658_ADDRESS,
        .scl_speed_hz = 400000,
    };
    if (bus == NULL || i2c_master_bus_add_device(bus, &config, &s_device) != ESP_OK) return false;

    uint8_t id;
    s_identified = read_registers(WHO_AM_I, &id, 1) && id == CHIP_ID;
    return s_identified && write_register(CTRL7, 0) &&
           write_register(CTRL1, 0x40) &&  /* auto-increment, little endian */
           write_register(CTRL2, 0x17) &&  /* +/-4 g, ODR code 7 */
           write_register(CTRL3, 0x57) &&  /* +/-512 degrees/s, matching ODR */
           write_register(CTRL7, ENABLE_ACCEL_GYRO);
}

static int16_t signed_le16(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

typedef enum { SAMPLE_ERROR, SAMPLE_PENDING, SAMPLE_READY } sample_status_t;

static sample_status_t read_sample(board_imu_sample_t *sample)
{
    uint8_t status, raw[12];
    if (!read_registers(STATUS0, &status, 1)) return SAMPLE_ERROR;
    if ((status & BOTH_READY) != BOTH_READY) return SAMPLE_PENDING;
    if (!read_registers(AX_L, raw, sizeof(raw))) return SAMPLE_ERROR;

    sample->acquired_ms = esp_timer_get_time() / 1000;
    for (size_t axis = 0; axis < 3; ++axis) {
        sample->acceleration_g[axis] = signed_le16(&raw[2 * axis]) / 8192.0f;
        sample->angular_velocity_dps[axis] = signed_le16(&raw[6 + 2 * axis]) / 64.0f;
    }
    return SAMPLE_READY;
}

static void publish_sample(const board_imu_sample_t *raw, uint32_t generation)
{
    board_imu_sample_t corrected = *raw;
    portENTER_CRITICAL(&s_lock);
    bool zero_yaw = s_zero_yaw_pending;
    s_zero_yaw_pending = false;
    portEXIT_CRITICAL(&s_lock);
    if (zero_yaw) imu_attitude_zero_yaw(&s_filter);
    uint32_t revision = imu_cal_apply(&corrected);
    if (revision != s_cal_revision) s_filter.aligned = false;
    s_cal_revision = revision;
    board_imu_attitude_t angles = {.acquired_ms = -1};
    imu_attitude_update(&s_filter, &corrected, &angles);
    portENTER_CRITICAL(&s_lock);
    if (generation == s_generation) {
        if (s_zero_yaw_pending && angles.roll_valid) angles.yaw_deg = 0.0f;
        s_sample = *raw;
        s_attitude = angles;
    }
    portEXIT_CRITICAL(&s_lock);
}

static void sample_task(void *argument)
{
    (void)argument;
    uint32_t last_generation = 0;
    int64_t last_data_ms = 0;
    TickType_t delay = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, delay);
        portENTER_CRITICAL(&s_lock);
        bool active = s_active, shutdown = s_powering_down;
        uint32_t generation = s_generation;
        portEXIT_CRITICAL(&s_lock);
        if (shutdown || !active || last_generation != generation) {
            stop_sensor();
            s_filter.aligned = false;
            last_generation = generation;
            if (shutdown) xSemaphoreGive(s_stopped);
            if (shutdown || !active) {
                delay = portMAX_DELAY;
                continue;
            }
        }

        int64_t now_ms = esp_timer_get_time() / 1000;
        if (s_device == NULL) {
            if (start_sensor()) {
                last_data_ms = now_ms;
                delay = pdMS_TO_TICKS(STARTUP_MS);
                continue;
            }
        } else {
            board_imu_sample_t raw;
            sample_status_t status = read_sample(&raw);
            delay = pdMS_TO_TICKS(POLL_MS);
            if (status == SAMPLE_READY) {
                last_data_ms = raw.acquired_ms;
                publish_sample(&raw, generation);
                continue;
            }
            if (status == SAMPLE_PENDING && now_ms - last_data_ms < RAW_TIMEOUT_MS) continue;
        }
        stop_sensor();
        s_filter.aligned = false;
        portENTER_CRITICAL(&s_lock);
        s_sample.acquired_ms = -1;
        s_attitude.acquired_ms = -1;
        portEXIT_CRITICAL(&s_lock);
        delay = pdMS_TO_TICKS(RETRY_MS);
    }
}

bool board_imu_start(void)
{
    s_stopped = xSemaphoreCreateBinaryStatic(&s_stop_storage);
    return xTaskCreate(sample_task, "imu", 4096, NULL, 5, &s_worker) == pdPASS;
}

void board_imu_prepare_power_down(void)
{
    /* The input/power task is the sole caller, including shutdown retries. */
    portENTER_CRITICAL(&s_lock);
    bool first_request = !s_powering_down;
    s_powering_down = true;
    ++s_generation;
    s_sample.acquired_ms = -1;
    s_attitude.acquired_ms = -1;
    portEXIT_CRITICAL(&s_lock);
    if (first_request) {
        xTaskNotifyGive(s_worker);
        xSemaphoreTake(s_stopped, portMAX_DELAY);
    }
}
