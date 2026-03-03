/**
 * @file sensor_task.h
 * @brief Public interface for Task A — high-priority accelerometer sampling.
 *
 * Task A runs on Core 1 at the highest application priority and uses
 * vTaskDelayUntil() to guarantee a deterministic 10 ms sampling period,
 * independent of Wi-Fi activity or FFT computation on Core 0.
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/i2c.h"

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

/**
 * @brief One accelerometer sample produced by Task A.
 *
 * All three axes are kept so that Task B can select the most informative
 * axis (typically Z, perpendicular to the motor shaft) or compute the
 * combined vector magnitude.
 */
typedef struct {
    float   accel_x_g;      /**< X-axis acceleration in g              */
    float   accel_y_g;      /**< Y-axis acceleration in g              */
    float   accel_z_g;      /**< Z-axis acceleration in g              */
    int64_t timestamp_us;   /**< esp_timer_get_time() at read time;
                                 useful for jitter analysis             */
} vibration_sample_t;

/**
 * @brief Parameters injected into Task A via pvParameters at creation time.
 *
 * Using a parameter struct (rather than globals) keeps the task reusable
 * and makes data-flow dependencies explicit in main.c.
 */
typedef struct {
    QueueHandle_t     output_queue; /**< Raw samples → Task B (fft_task)     */
    SemaphoreHandle_t i2c_mutex;    /**< Shared I2C bus protection semaphore  */
    i2c_port_t        i2c_port;     /**< I2C peripheral number                */
} sensor_task_params_t;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/**
 * @brief Initialise the I2C master and configure the MPU-6050.
 *
 * Must be called once from app_main() before sensor_task() is created.
 *
 * @param params Pointer to the task parameter struct (only i2c_port used).
 * @return ESP_OK on success, or an esp_err_t code on failure.
 */
esp_err_t sensor_init(const sensor_task_params_t *params);

/**
 * @brief FreeRTOS task function for Task A.
 *
 * @param pvParameters Pointer to a sensor_task_params_t struct.
 *                     Must remain valid for the lifetime of the task.
 */
void sensor_task(void *pvParameters);
