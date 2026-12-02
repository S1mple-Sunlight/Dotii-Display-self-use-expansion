#include "board_imu.h"

#include "bsp/esp-bsp.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

enum {
    QMI8658_ADDRESS = 0x6B,
    WHO_AM_I = 0x00, CHIP_ID = 0x05,
    CTRL1 = 0x02, CTRL2 = 0x03, CTRL3 = 0x04, CTRL7 = 0x08,
    STATUS0 = 0x2E, AX_L = 0x35,
    ENABLE_ACCEL_GYRO = 0x03, BOTH_READY = 0x03,
    IO_TIMEOUT_MS = 20, SAMPLE_MS = 200, RETRY_MS = 2000,
};

static i2c_master_dev_handle_t s_device;
static bool s_identified;
static int64_t s_next_poll_ms;

/* Only the request and the published sample cross tasks. Never hold this
   lock during I2C or LVGL calls. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_active;
static uint32_t s_generation;
static board_imu_sample_t s_sample = {.acquired_ms = -1};

void board_imu_set_active(bool active)
{
    portENTER_CRITICAL(&s_lock);
    if (active != s_active) {
        s_active = active;
        ++s_generation;
        s_sample.acquired_ms = -1;
    }
    portEXIT_CRITICAL(&s_lock);
}

bool board_imu_get_sample(board_imu_sample_t *sample)
{
    const int64_t now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_lock);
    bool valid = s_sample.acquired_ms >= 0 && now_ms - s_sample.acquired_ms < 3 * SAMPLE_MS;
    if (valid) *sample = s_sample;
    portEXIT_CRITICAL(&s_lock);
    return valid;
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

void board_imu_stop(void)
{
    if (s_device != NULL) {
        if (s_identified) write_register(CTRL7, 0);
        i2c_master_bus_rm_device(s_device);
        s_device = NULL;
        s_identified = false;
    }
    s_next_poll_ms = 0;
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
           write_register(CTRL2, 0x18) &&  /* +/-4 g, 31.25 Hz */
           write_register(CTRL3, 0x58) &&  /* +/-512 degrees/s, 31.25 Hz */
           write_register(CTRL7, ENABLE_ACCEL_GYRO);
}

static int16_t signed_le16(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static bool read_axes(board_imu_sample_t *sample)
{
    uint8_t status, raw[12];
    if (!read_registers(STATUS0, &status, 1) || (status & BOTH_READY) != BOTH_READY ||
        !read_registers(AX_L, raw, sizeof(raw))) return false;

    for (size_t axis = 0; axis < 3; ++axis) {
        sample->acceleration_g[axis] = signed_le16(&raw[2 * axis]) / 8192.0f;
        sample->angular_velocity_dps[axis] = signed_le16(&raw[6 + 2 * axis]) / 64.0f;
    }
    return true;
}

void board_imu_poll(int64_t now_ms)
{
    portENTER_CRITICAL(&s_lock);
    bool active = s_active;
    uint32_t generation = s_generation;
    portEXIT_CRITICAL(&s_lock);
    if (!active) {
        board_imu_stop();
        return;
    }
    if (now_ms < s_next_poll_ms) return;

    board_imu_sample_t sample;
    if (s_device == NULL) {
        if (start_sensor()) {
            /* Allow the gyro and filters to settle before the first read. */
            s_next_poll_ms = now_ms + SAMPLE_MS;
            return;
        }
    } else if (read_axes(&sample)) {
        portENTER_CRITICAL(&s_lock);
        if (generation == s_generation) {
            sample.acquired_ms = now_ms;
            s_sample = sample;
        }
        portEXIT_CRITICAL(&s_lock);
        s_next_poll_ms = now_ms + SAMPLE_MS;
        return;
    }

    portENTER_CRITICAL(&s_lock);
    s_sample.acquired_ms = -1;
    portEXIT_CRITICAL(&s_lock);
    board_imu_stop();
    s_next_poll_ms = now_ms + RETRY_MS;
}
