/**
 * @file main.c
 * @brief Application entry point — resource creation and task launch.
 *
 * Dual-core FreeRTOS architecture
 * --------------------------------
 *
 *  ┌─────────────── ESP32 ────────────────────────────────────┐
 *  │                                                          │
 *  │  Core 1 (PRO_CPU)           Core 0 (APP_CPU)            │
 *  │  ─────────────────          ─────────────────────────    │
 *  │  [Task A] sensor_task       [Task B] fft_task           │
 *  │  Priority: MAX-1            Priority: MAX-2              │
 *  │  Period:   10 ms (100 Hz)   Runs after 512 samples       │
 *  │  Timing:   vTaskDelayUntil  Blocks on Queue A            │
 *  │                                                          │
 *  │                             [Task C] mqtt_task           │
 *  │                             Priority: MAX-3              │
 *  │                             Blocks on Queue B            │
 *  │                                                          │
 *  │  ─── Queue A (raw, 1024) ──>  ─── Queue B (1) ──>       │
 *  │  vibration_sample_t           vibration_analysis_t       │
 *  │                                                          │
 *  │  ─── Semaphore (I2C mutex) ───────────────────────────   │
 *  │  ─── EventGroup (Wi-Fi/MQTT bits) ────────────────────   │
 *  └──────────────────────────────────────────────────────────┘
 *
 * Inter-task communication objects
 * ---------------------------------
 * - s_raw_queue     : QueueHandle_t  — Task A → Task B  (vibration_sample_t)
 * - s_analysis_queue: QueueHandle_t  — Task B → Task C  (vibration_analysis_t)
 * - s_i2c_mutex     : SemaphoreHandle_t — protects the shared I2C bus
 * - s_net_events    : EventGroupHandle_t — Wi-Fi / MQTT state flags
 *
 * All four objects are created in app_main() before any task is started,
 * so tasks never race during initialisation.
 */

#include "config.h"
#include "sensor_task.h"
#include "fft_task.h"
#include "mqtt_task.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

static const char *TAG = "main";

/* ---- FreeRTOS primitives (module-scope; valid for application lifetime) ---- */
static QueueHandle_t      s_raw_queue;
static QueueHandle_t      s_analysis_queue;
static SemaphoreHandle_t  s_i2c_mutex;
static EventGroupHandle_t s_net_events;

/* ---- Task parameter structs (static — must outlive the tasks) ---- */
static sensor_task_params_t s_sensor_params;
static fft_task_params_t    s_fft_params;
static mqtt_task_params_t   s_mqtt_params;

// ---------------------------------------------------------------------------
// Helper — abort with diagnostic on allocation failure
// ---------------------------------------------------------------------------

static void check_alloc(const void *ptr, const char *name)
{
    if (ptr == NULL) {
        ESP_LOGE(TAG, "Failed to allocate %s — check heap size", name);
        esp_restart();
    }
}

// ---------------------------------------------------------------------------
// app_main
// ---------------------------------------------------------------------------

void app_main(void)
{
    ESP_LOGI(TAG, "=== Industrial Vibration Monitor — booting ===");

    /* ------------------------------------------------------------------ */
    /* 1. Create inter-task communication objects                          */
    /* ------------------------------------------------------------------ */

    /*
     * Raw sample queue: large enough for two complete FFT windows so that
     * a momentary burst of FFT computation cannot stall Task A.
     */
    s_raw_queue = xQueueCreate(RAW_SAMPLE_QUEUE_LEN, sizeof(vibration_sample_t));
    check_alloc(s_raw_queue, "raw sample queue");

    /*
     * Analysis result queue: length 1 paired with xQueueOverwrite() gives
     * Task C a "latest-value mailbox" — never blocks Task B, no overflow.
     */
    s_analysis_queue = xQueueCreate(ANALYSIS_QUEUE_LEN,
                                    sizeof(vibration_analysis_t));
    check_alloc(s_analysis_queue, "analysis queue");

    /*
     * I2C mutex: a binary semaphore that serialises I2C bus access.
     * Currently only Task A uses I2C, but the mutex allows future
     * expansion (e.g., reading a temperature sensor from a separate task)
     * without bus contention.
     */
    s_i2c_mutex = xSemaphoreCreateMutex();
    check_alloc(s_i2c_mutex, "I2C mutex");

    /* Event group for Wi-Fi / MQTT connection state */
    s_net_events = xEventGroupCreate();
    check_alloc(s_net_events, "network event group");

    /* ------------------------------------------------------------------ */
    /* 2. Assemble task parameter structs                                  */
    /* ------------------------------------------------------------------ */

    s_sensor_params = (sensor_task_params_t){
        .output_queue = s_raw_queue,
        .i2c_mutex    = s_i2c_mutex,
        .i2c_port     = I2C_MASTER_PORT,
    };

    s_fft_params = (fft_task_params_t){
        .input_queue  = s_raw_queue,
        .output_queue = s_analysis_queue,
    };

    s_mqtt_params = (mqtt_task_params_t){
        .input_queue    = s_analysis_queue,
        .network_events = s_net_events,
    };

    /* ------------------------------------------------------------------ */
    /* 3. Hardware & network initialisation                               */
    /* ------------------------------------------------------------------ */

    ESP_LOGI(TAG, "Initialising MPU-6050...");
    ESP_ERROR_CHECK(sensor_init(&s_sensor_params));

    ESP_LOGI(TAG, "Initialising Wi-Fi + MQTT...");
    ESP_ERROR_CHECK(mqtt_init(&s_mqtt_params));

    /* ------------------------------------------------------------------ */
    /* 4. Create FreeRTOS tasks                                            */
    /* ------------------------------------------------------------------ */

    /*
     * Task A: sensor_task — Core 1, highest priority.
     * Pinned to Core 1 to isolate deterministic sampling from the Wi-Fi
     * interrupt service routines and TCP/IP stack running on Core 0.
     */
    xTaskCreatePinnedToCore(
        sensor_task,
        "sensor_task",
        SENSOR_TASK_STACK_SIZE,
        &s_sensor_params,
        SENSOR_TASK_PRIORITY,
        NULL,
        SENSOR_TASK_CORE);

    /*
     * Task B: fft_task — Core 0, medium priority.
     * Spends most of its time blocked on the queue; wakes once per
     * FFT_WINDOW_SIZE samples (every ~5.12 s) for a burst of computation.
     */
    xTaskCreatePinnedToCore(
        fft_task,
        "fft_task",
        FFT_TASK_STACK_SIZE,
        &s_fft_params,
        FFT_TASK_PRIORITY,
        NULL,
        FFT_TASK_CORE);

    /*
     * Task C: mqtt_task — Core 0, lowest application priority.
     * Preempted by Task B when a window is ready; otherwise sleeps waiting
     * for the analysis queue.
     */
    xTaskCreatePinnedToCore(
        mqtt_task,
        "mqtt_task",
        MQTT_TASK_STACK_SIZE,
        &s_mqtt_params,
        MQTT_TASK_PRIORITY,
        NULL,
        MQTT_TASK_CORE);

    ESP_LOGI(TAG, "All tasks created — system running");
    ESP_LOGI(TAG, "  Task A (sensor) : Core %d, priority %d",
             SENSOR_TASK_CORE, SENSOR_TASK_PRIORITY);
    ESP_LOGI(TAG, "  Task B (fft)    : Core %d, priority %d",
             FFT_TASK_CORE, FFT_TASK_PRIORITY);
    ESP_LOGI(TAG, "  Task C (mqtt)   : Core %d, priority %d",
             MQTT_TASK_CORE, MQTT_TASK_PRIORITY);

    /*
     * app_main() returns here; the FreeRTOS scheduler continues running
     * the three application tasks indefinitely.
     */
}
