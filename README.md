# Industrial Vibration Monitor

Real-time motor health monitoring on an **ESP32** using **FreeRTOS**.
The system reads a tri-axis accelerometer at 100 Hz, detects mechanical faults
via FFT analysis, and publishes telemetry to an MQTT broker — all without any
network activity ever delaying sensor acquisition.

---

## Architecture

```
                  ┌──────────────────────────────────────────────────────┐
                  │                     ESP32                            │
                  │                                                      │
                  │   Core 1 (PRO_CPU)        Core 0 (APP_CPU)          │
                  │   ──────────────────       ─────────────────────     │
                  │                                                      │
                  │   ┌─────────────────┐     ┌─────────────────────┐   │
                  │   │  Task A         │     │  Task B             │   │
                  │   │  sensor_task    │     │  fft_task           │   │
                  │   │                 │     │                     │   │
                  │   │  Priority MAX-1 │     │  Priority MAX-2     │   │
                  │   │  Period: 10 ms  │     │  Runs every 512 Smp │   │
                  │   │  vTaskDelayUntil│     │  Blocked on Queue A │   │
                  │   └────────┬────────┘     └──────────┬──────────┘   │
                  │            │                         │              │
                  │            │  Queue A                │  Queue B     │
                  │            │  vibration_sample_t     │  analysis_t  │
                  │            │  (1024 items)           │  (1 item)    │
                  │            └────────────────────────►│              │
                  │                                      ▼              │
                  │                          ┌─────────────────────┐    │
                  │                          │  Task C             │    │
                  │                          │  mqtt_task          │    │
                  │                          │                     │    │
                  │                          │  Priority MAX-3     │    │
                  │                          │  Blocked on Queue B │    │
                  │                          └──────────┬──────────┘    │
                  │                                     │               │
                  │   ── Semaphore (I2C Mutex) ─────────┘               │
                  │   ── EventGroup (WiFi/MQTT bits) ───────────────    │
                  └─────────────────────────────────────────────────────┘
                                              │
                                              ▼ MQTT
                                    ┌─────────────────┐
                                    │   MQTT Broker   │
                                    │  192.168.1.100  │
                                    └─────────────────┘
```

### Data flow

| Stage | Source | Destination | FreeRTOS primitive |
|-------|--------|-------------|-------------------|
| Raw samples | Task A | Task B | `QueueHandle_t` (1024 items) |
| Analysis results | Task B | Task C | `QueueHandle_t` (1 item, `xQueueOverwrite`) |
| I2C bus access | Task A | (future tasks) | `SemaphoreHandle_t` mutex |
| Network state | Event callbacks | Task C | `EventGroupHandle_t` |

---

## Key FreeRTOS Design Decisions

### 1. `vTaskDelayUntil` — deterministic 100 Hz sampling

```c
TickType_t xLastWakeTime = xTaskGetTickCount();
const TickType_t xPeriod = pdMS_TO_TICKS(10);  // 10 ms

while (1) {
    vTaskDelayUntil(&xLastWakeTime, xPeriod);   // ← absolute wake time
    // read sensor ...
}
```

`vTaskDelay(10)` would sleep for 10 ms *from when it is called*, allowing
execution-time jitter to accumulate.  `vTaskDelayUntil` advances an absolute
counter by a fixed period, self-correcting for short overruns.

### 2. Dual-core isolation

Task A is pinned to **Core 1** via `xTaskCreatePinnedToCore`.  The ESP-IDF
Wi-Fi driver and lwIP TCP/IP stack run predominantly on **Core 0**, so sensor
sampling is physically isolated from network interrupts — zero interference,
even during active MQTT bursts or Wi-Fi reassociations.

### 3. Non-blocking queue send in Task A

```c
// timeout = 0 → drop sample rather than block Task A
xQueueSendToBack(params->output_queue, &sample, 0);
```

Blocking on a full queue would push `xLastWakeTime` forward on the next
`vTaskDelayUntil` call, permanently shifting the sampling phase.

### 4. `xQueueOverwrite` for latest-value mailbox (Task B → C)

The analysis queue has length 1.  Task B calls `xQueueOverwrite()`, which
atomically replaces any pending item.  Task C always reads the freshest result;
no queue management code is needed to prevent overflow.

### 5. Mutex with short timeout on I2C bus

```c
if (xSemaphoreTake(params->i2c_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    mpu6050_read_accel(...);
    xSemaphoreGive(params->i2c_mutex);
} else {
    // skip this sample — better than a missed period
}
```

The 5 ms timeout is less than the 10 ms sampling period, ensuring the I2C bus
never holds Task A past its next wake time.

---

## Signal Processing

### FFT parameters

| Parameter | Value | Notes |
|-----------|-------|-------|
| Sample rate | 100 Hz | SMPLRT_DIV = 9, DLPF ~44 Hz |
| Window size | 512 samples | Power of 2, radix-2 FFT |
| Acquisition time | 5.12 s / window | Continuous, overlapping windows |
| Frequency resolution | 0.195 Hz | fs / N |
| Nyquist limit | 50 Hz | Covers most bearing fault harmonics |

### Fault detection (ISO 10816 / ISO 20816)

| Fault type | Frequency | Threshold | Basis |
|------------|-----------|-----------|-------|
| Imbalance | 25 Hz (1× RPM) | 40% of RMS alarm | 1500 RPM motor |
| Bearing BPFO | 87.5 Hz | 30% of RMS alarm | 6205 bearing, 9 elements |
| Broadband alarm | (all bins) | 1.5 g RMS | ISO 10816-3 Zone C/D |

### Hanning window

Applied before the FFT to reduce spectral leakage from the implicit
rectangular window of a finite-length segment:

```
w[n] = 0.5 × (1 − cos(2π n / (N − 1)))
```

Coefficients are pre-computed once at task start and stored in a static array.

---

## Hardware

### Components

| Component | Description |
|-----------|-------------|
| ESP32 DevKit | Dual-core Xtensa LX6, 240 MHz |
| MPU-6050 | 3-axis MEMS accelerometer/gyroscope, I2C |

### Wiring

```
ESP32         MPU-6050
─────         ────────
GPIO 21 ───── SDA
GPIO 22 ───── SCL
3.3 V   ───── VCC
GND     ───── GND
GND     ───── AD0   (sets I2C address to 0x68)
```

> **Note:** External 4.7 kΩ pull-up resistors on SDA and SCL are recommended
> for cable lengths > 20 cm.

### MPU-6050 configuration

| Register | Value | Effect |
|----------|-------|--------|
| PWR_MGMT_1 | 0x01 | Wake, PLL + X-gyro clock |
| CONFIG | 0x03 | DLPF ~44 Hz bandwidth |
| SMPLRT_DIV | 0x09 | Output rate = 1000/(1+9) = 100 Hz |
| ACCEL_CONFIG | 0x10 | ±8 g, 4096 LSB/g |

---

## MQTT Topics

| Topic | QoS | Payload | Published by |
|-------|-----|---------|--------------|
| `factory/motor1/vibration` | 0 | JSON telemetry (every FFT window) | Task C |
| `factory/motor1/alarm` | 1 | JSON fault flags | Task C (on fault only) |

### Telemetry payload example

```json
{
  "ts": 1234567890123,
  "rms_g": 0.4230,
  "peak_hz": 25.00,
  "peak_g": 0.1500,
  "fault": {
    "imbalance": false,
    "bearing": false
  }
}
```

---

## Build & Flash

### Prerequisites

- [ESP-IDF v5.x](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/)
- CMake ≥ 3.16

### Steps

```bash
# 1. Configure credentials
#    Edit main/config.h — set WIFI_SSID, WIFI_PASSWORD, MQTT_BROKER_URI

# 2. Set up ESP-IDF environment
. $IDF_PATH/export.sh

# 3. Build
idf.py build

# 4. Flash & monitor
idf.py -p /dev/ttyUSB0 flash monitor
```

### Expected serial output

```
I (320)  main: === Industrial Vibration Monitor — booting ===
I (340)  sensor_task: MPU-6050 initialised: ±8g, 100 Hz ODR, DLPF 44 Hz
I (360)  mqtt_task: Wi-Fi + MQTT initialised — connecting to "YOUR_SSID"
I (370)  main: All tasks created — system running
I (370)  main:   Task A (sensor) : Core 1, priority 24
I (370)  main:   Task B (fft)    : Core 0, priority 23
I (370)  main:   Task C (mqtt)   : Core 0, priority 22
I (380)  sensor_task: Task A started on Core 1, priority 24
I (380)  fft_task: Task B started on Core 0, priority 23
I (390)  fft_task: FFT: N=512, fs=100 Hz, resolution=0.195 Hz
I (5760) fft_task: [W#1] RMS=0.042g | Peak=1.2Hz (0.031g) | Imbalance=OK | Bearing=OK
I (5760) mqtt_task: Wi-Fi connected — IP: 192.168.1.105
I (5820) mqtt_task: MQTT broker connected
```

---

## File Structure

```
industrial_vibration_monitor/
├── CMakeLists.txt          # ESP-IDF top-level build
├── sdkconfig.defaults      # FreeRTOS + Wi-Fi tuning
├── main/
│   ├── CMakeLists.txt      # Component registration
│   ├── config.h            # All compile-time parameters
│   ├── main.c              # Task creation, queue/semaphore init
│   ├── sensor_task.h/.c    # Task A — 100 Hz I2C sampling (Core 1)
│   ├── fft_task.h/.c       # Task B — FFT analysis (Core 0)
│   └── mqtt_task.h/.c      # Task C — MQTT telemetry (Core 0)
└── README.md
```
