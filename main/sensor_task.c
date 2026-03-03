/**
 * @file sensor_task.c
 * @brief Task A — Deterministic accelerometer sampling at 100 Hz.
 *
 * Design rationale
 * ----------------
 * Real-time guarantee: vTaskDelayUntil() is used instead of vTaskDelay().
 *   - vTaskDelay(10) sleeps for 10 ms *from the point it is called*, so
 *     any execution time before the call shifts the next wake point forward.
 *     Over many iterations, drift accumulates and the effective sample rate
 *     drops below 100 Hz.
 *   - vTaskDelayUntil() advances an absolute wake time by a fixed period,
 *     self-correcting for any short overruns so that the long-run average
 *     rate remains exactly SAMPLE_RATE_HZ.
 *
 * Non-blocking queue send: xQueueSendToBack(..., 0) with a timeout of zero
 *   ensures that a full queue never suspends Task A. Missing one raw sample
 *   is preferable to introducing latency that violates real-time timing.
 *
 * I2C mutual exclusion: A mutex semaphore with a short timeout (5 ms <
 *   SAMPLE_PERIOD_MS) prevents priority inversion if a lower-priority task
 *   also needs the I2C bus in the future. If the mutex cannot be acquired
 *   within the timeout, the sample is skipped and an error is logged.
 *
 * Core pinning: This task is pinned to Core 1 (set in main.c via
 *   xTaskCreatePinnedToCore), isolating it from Wi-Fi ISRs and the lwIP
 *   stack, which run on Core 0.
 */

#include "sensor_task.h"
#include "config.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

static const char *TAG = "sensor_task";

// ---------------------------------------------------------------------------
// Private helpers — MPU-6050 I2C transactions
// ---------------------------------------------------------------------------

/**
 * @brief Write a single byte to an MPU-6050 register.
 */
static esp_err_t mpu6050_write_reg(i2c_port_t port, uint8_t reg, uint8_t value)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(port, cmd, pdMS_TO_TICKS(10));
    i2c_cmd_link_delete(cmd);
    return ret;
}

/**
 * @brief Read a single byte from an MPU-6050 register.
 */
static esp_err_t mpu6050_read_reg(i2c_port_t port, uint8_t reg, uint8_t *out)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);                                         /* repeated start */
    i2c_master_write_byte(cmd, (MPU6050_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, out, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(port, cmd, pdMS_TO_TICKS(10));
    i2c_cmd_link_delete(cmd);
    return ret;
}

/**
 * @brief Burst-read all six accelerometer data registers in one I2C transaction.
 *
 * Reading all registers atomically prevents tearing (e.g., high byte from one
 * conversion and low byte from the next).
 *
 * @param[out] ax  Acceleration in g along X axis.
 * @param[out] ay  Acceleration in g along Y axis.
 * @param[out] az  Acceleration in g along Z axis.
 */
static esp_err_t mpu6050_read_accel(i2c_port_t port,
                                    float *ax, float *ay, float *az)
{
    uint8_t raw[6];

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, MPU6050_REG_ACCEL_XOUT, true);
    i2c_master_start(cmd);                                         /* repeated start */
    i2c_master_write_byte(cmd, (MPU6050_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, raw, sizeof(raw), I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(port, cmd, pdMS_TO_TICKS(10));
    i2c_cmd_link_delete(cmd);

    if (ret == ESP_OK) {
        /* Reconstruct signed 16-bit values (big-endian register layout) */
        int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t ry = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t rz = (int16_t)((raw[4] << 8) | raw[5]);

        *ax = (float)rx / ACCEL_SCALE_FACTOR;
        *ay = (float)ry / ACCEL_SCALE_FACTOR;
        *az = (float)rz / ACCEL_SCALE_FACTOR;
    }

    return ret;
}

// ---------------------------------------------------------------------------
// Public — sensor_init
// ---------------------------------------------------------------------------

esp_err_t sensor_init(const sensor_task_params_t *params)
{
    /* Configure I2C master */
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = I2C_MASTER_SDA_IO,
        .scl_io_num       = I2C_MASTER_SCL_IO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    ESP_ERROR_CHECK(i2c_param_config(params->i2c_port, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(params->i2c_port, I2C_MODE_MASTER,
                                       0, 0, 0));

    /* Verify device identity */
    uint8_t who_am_i = 0;
    ESP_ERROR_CHECK(mpu6050_read_reg(params->i2c_port,
                                     MPU6050_REG_WHO_AM_I, &who_am_i));
    if (who_am_i != MPU6050_WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: expected 0x%02X, got 0x%02X",
                 MPU6050_WHO_AM_I_VAL, who_am_i);
        return ESP_ERR_NOT_FOUND;
    }

    /* Wake the sensor (clear SLEEP bit) and select PLL + X-gyro as clock */
    ESP_ERROR_CHECK(mpu6050_write_reg(params->i2c_port,
                                      MPU6050_REG_PWR_MGMT_1, 0x01));

    /* Digital Low-Pass Filter: ~44 Hz bandwidth to attenuate aliasing */
    ESP_ERROR_CHECK(mpu6050_write_reg(params->i2c_port,
                                      MPU6050_REG_CONFIG, MPU6050_DLPF_BW_44HZ));

    /* Output Data Rate = 1000 / (1 + SMPLRT_DIV) = 100 Hz */
    ESP_ERROR_CHECK(mpu6050_write_reg(params->i2c_port,
                                      MPU6050_REG_SMPLRT_DIV, MPU6050_SMPLRT_DIV));

    /* Accelerometer full-scale: ±8 g */
    ESP_ERROR_CHECK(mpu6050_write_reg(params->i2c_port,
                                      MPU6050_REG_ACCEL_CFG, MPU6050_ACCEL_FS_8G));

    ESP_LOGI(TAG, "MPU-6050 initialised: ±8g, 100 Hz ODR, DLPF 44 Hz");
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Public — sensor_task  (Task A)
// ---------------------------------------------------------------------------

void sensor_task(void *pvParameters)
{
    sensor_task_params_t *params = (sensor_task_params_t *)pvParameters;

    vibration_sample_t sample;
    uint32_t dropped = 0;

    /*
     * xLastWakeTime is the absolute tick counter that vTaskDelayUntil()
     * advances by xPeriod on every call.  Initialise it to the current
     * tick so the first period starts immediately.
     */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);

    ESP_LOGI(TAG, "Task A started on Core %d, priority %d",
             xPortGetCoreID(), uxTaskPriorityGet(NULL));

    while (1) {
        /*
         * Block until the next absolute wake time.
         * This compensates for variable execution time within the loop,
         * maintaining a stable 100 Hz rate over many iterations.
         */
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        /* Capture timestamp before acquiring the mutex to include any wait */
        sample.timestamp_us = esp_timer_get_time();

        /*
         * Acquire I2C mutex with a SHORT timeout (< SAMPLE_PERIOD_MS).
         * A blocking wait here would push xLastWakeTime into the future on
         * the next call to vTaskDelayUntil(), causing a missed period.
         * Skipping one sample is safer than jeopardising the next period.
         */
        if (xSemaphoreTake(params->i2c_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {

            esp_err_t err = mpu6050_read_accel(params->i2c_port,
                                               &sample.accel_x_g,
                                               &sample.accel_y_g,
                                               &sample.accel_z_g);
            xSemaphoreGive(params->i2c_mutex);

            if (err != ESP_OK) {
                ESP_LOGW(TAG, "I2C read error: %s", esp_err_to_name(err));
                continue;
            }
        } else {
            ESP_LOGW(TAG, "I2C mutex timeout — sample skipped");
            continue;
        }

        /*
         * Non-blocking send (timeout = 0).
         * If the queue is full, the sample is dropped rather than blocking
         * Task A, which would delay vTaskDelayUntil() on the next iteration.
         * The double-length queue (2 × FFT_WINDOW_SIZE) makes drops rare
         * under normal operating conditions.
         */
        if (xQueueSendToBack(params->output_queue, &sample, 0) != pdTRUE) {
            dropped++;
            if ((dropped % 100) == 1) {
                ESP_LOGW(TAG, "Queue full — %lu samples dropped so far", dropped);
            }
        }
    }
}
