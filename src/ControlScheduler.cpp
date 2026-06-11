/**
 * @file ControlScheduler.cpp
 * @brief Timer Group-driven deterministic control loop orchestrator.
 *
 * TASK TOPOLOGY:
 *   Core 0 — IMU/EKF Task (priority: high)
 *     Free-running I2C sensor read + EKF update loop.
 *     Posts estimated pitch to CascadedController via std::atomic.
 *
 *   Core 0 — Battery Monitor Task (priority: low)
 *     ADC read + IIR filter at 2Hz.
 *     Posts filtered voltage to MotorDriver for PWM compensation.
 *
 *   Core 1 — Control Task (priority: MAX)
 *     Timer ISR → vTaskNotifyGiveFromISR → task unblocks.
 *     Pipeline each tick (200Hz):
 *       1. Read PCNT encoder deltas
 *       2. Pull EKF pitch estimate from atomic
 *       3. Execute inner loop PID → motor effort
 *       4. Update motor PWM with battery compensation
 *       5. Every 4th tick: execute outer loop PID
 *       6. Every 40th tick: read battery ADC
 */

#include "ControlScheduler.h"
#include "EncoderManager.h"
#include "IMUManager.h"
#include "KalmanFilter.h"
#include "MotorDriver.h"
#include "BatteryMonitor.h"
#include "CascadedController.h"
#include "QLearningAgent.h"

#include <esp_log.h>
#include <esp_timer.h>

static const char* TAG = "Scheduler";

// Timer clock: 80MHz APB / 80 = 1MHz → 1 tick = 1µs
static constexpr uint32_t kTimerDivider     = 80;
static constexpr uint64_t kAlarmValue       = 5000;   // 5000µs = 200Hz

// Task stack sizes (words)
static constexpr uint32_t kControlTaskStack  = 4096;
static constexpr uint32_t kImuEkfTaskStack   = 4096;
static constexpr uint32_t kBatteryTaskStack  = 2048;
static constexpr uint32_t kQlearnTaskStack   = 3072;

// Task priorities
static constexpr UBaseType_t kControlTaskPrio  = 24;
static constexpr UBaseType_t kImuEkfTaskPrio   = 10;
static constexpr UBaseType_t kQlearnTaskPrio   = 5;
static constexpr UBaseType_t kBatteryTaskPrio  = 2;

// Core assignments
static constexpr BaseType_t kControlCore  = 1;
static constexpr BaseType_t kImuEkfCore   = 0;
static constexpr BaseType_t kBatteryCore  = 0;

// ============================================================================

ControlScheduler::ControlScheduler()
    : enc_left_(nullptr), enc_right_(nullptr)
    , imu_(nullptr), ekf_(nullptr)
    , motor_(nullptr), battery_(nullptr), pid_(nullptr), qlearn_(nullptr)
    , control_task_handle_(nullptr)
    , imu_ekf_task_handle_(nullptr)
    , battery_task_handle_(nullptr)
    , qlearn_task_handle_(nullptr)
    , running_(false)
    , tick_count_(0)
{
}

ControlScheduler::~ControlScheduler() {
    stop();
}

void ControlScheduler::attach(EncoderManager*     enc_left,
                               EncoderManager*     enc_right,
                               IMUManager*         imu,
                               KalmanFilter*       ekf,
                               MotorDriver*        motor,
                               BatteryMonitor*     battery,
                               CascadedController* pid,
                               QLearningAgent*     qlearn) {
    enc_left_  = enc_left;
    enc_right_ = enc_right;
    imu_       = imu;
    ekf_       = ekf;
    motor_     = motor;
    battery_   = battery;
    pid_       = pid;
    qlearn_    = qlearn;
}

// ============================================================================
// PUBLIC: Start / Stop
// ============================================================================

bool ControlScheduler::start() {
    if (!enc_left_ || !enc_right_ || !imu_ || !ekf_ || !motor_ || !battery_ || !pid_ || !qlearn_) {
        ESP_LOGE(TAG, "Cannot start: not all subsystems attached");
        return false;
    }

    // --- 1. Create Battery Monitor Task (Core 0, low priority) ---
    BaseType_t ret = xTaskCreatePinnedToCore(
        batteryTaskEntry, "Battery", kBatteryTaskStack,
        this, kBatteryTaskPrio, &battery_task_handle_, kBatteryCore);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Battery task");
        return false;
    }
    ESP_LOGI(TAG, "Battery task created — Core %d, priority %d", kBatteryCore, kBatteryTaskPrio);

    // --- 2. Create IMU/EKF Task (Core 0, high priority) ---
    ret = xTaskCreatePinnedToCore(
        imuEkfTaskEntry, "IMU_EKF", kImuEkfTaskStack,
        this, kImuEkfTaskPrio, &imu_ekf_task_handle_, kImuEkfCore);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create IMU/EKF task");
        return false;
    }
    ESP_LOGI(TAG, "IMU/EKF task created — Core %d, priority %d", kImuEkfCore, kImuEkfTaskPrio);

    // --- 3. Create Control Task (Core 1, max priority) ---
    ret = xTaskCreatePinnedToCore(
        controlTaskEntry, "Control", kControlTaskStack,
        this, kControlTaskPrio, &control_task_handle_, kControlCore);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Control task");
        return false;
    }
    ESP_LOGI(TAG, "Control task created — Core %d, priority %d", kControlCore, kControlTaskPrio);

    // --- 3b. Create Q-Learning Task (Core 0, medium priority) ---
    ret = xTaskCreatePinnedToCore(
        qlearnTaskEntry, "QLearn", kQlearnTaskStack,
        this, kQlearnTaskPrio, &qlearn_task_handle_, kImuEkfCore);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Q-learning task");
        return false;
    }
    ESP_LOGI(TAG, "Q-Learning task created — Core %d, priority %d", kImuEkfCore, kQlearnTaskPrio);

    // --- 4. Initialize and start Timer Group ---
    timer_config_t timer_config = {};
    timer_config.divider     = kTimerDivider;            // 80MHz/80 = 1MHz
    timer_config.counter_dir = TIMER_COUNT_UP;
    timer_config.counter_en  = TIMER_PAUSE;              // Start paused
    timer_config.alarm_en    = TIMER_ALARM_EN;
    timer_config.auto_reload = TIMER_AUTORELOAD_EN;
    timer_config.intr_type   = TIMER_INTR_LEVEL;

    esp_err_t err = timer_init(kTimerGroup, kTimerIdx, &timer_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Timer init failed: %s", esp_err_to_name(err));
        return false;
    }

    timer_set_counter_value(kTimerGroup, kTimerIdx, 0);
    timer_set_alarm_value(kTimerGroup, kTimerIdx, kAlarmValue);

    // Register ISR callback
    err = timer_isr_callback_add(kTimerGroup, kTimerIdx, timerISR,
                                  control_task_handle_, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Timer ISR register failed: %s", esp_err_to_name(err));
        return false;
    }

    timer_enable_intr(kTimerGroup, kTimerIdx);
    timer_start(kTimerGroup, kTimerIdx);

    running_ = true;
    ESP_LOGI(TAG, "=== CONTROL LOOP RUNNING @ %dHz ===", CONTROL_FREQ_HZ);
    return true;
}

void ControlScheduler::stop() {
    running_ = false;

    // Stop timer
    timer_pause(kTimerGroup, kTimerIdx);
    timer_disable_intr(kTimerGroup, kTimerIdx);

    // Emergency brake
    if (motor_) {
        motor_->emergencyStop();
    }

    // Delete tasks
    if (control_task_handle_) {
        vTaskDelete(control_task_handle_);
        control_task_handle_ = nullptr;
    }
    if (imu_ekf_task_handle_) {
        vTaskDelete(imu_ekf_task_handle_);
        imu_ekf_task_handle_ = nullptr;
    }
    if (battery_task_handle_) {
        vTaskDelete(battery_task_handle_);
        battery_task_handle_ = nullptr;
    }
    if (qlearn_task_handle_) {
        vTaskDelete(qlearn_task_handle_);
        qlearn_task_handle_ = nullptr;
    }

    ESP_LOGI(TAG, "Control loop stopped");
}

// ============================================================================
// Timer ISR
// ============================================================================

bool ControlScheduler::timerISR(void* arg) {
    TaskHandle_t task = (TaskHandle_t)arg;
    BaseType_t high_task_wakeup = pdFALSE;

    // Direct-to-task notification — minimum latency IPC from ISR to task
    vTaskNotifyGiveFromISR(task, &high_task_wakeup);

    // Return true if a higher-priority task was unblocked (requests yield)
    return (high_task_wakeup == pdTRUE);
}

// ============================================================================
// CONTROL TASK (Core 1, MAX priority) — 200Hz deterministic loop
// ============================================================================

void ControlScheduler::controlTaskEntry(void* arg) {
    ControlScheduler* self = static_cast<ControlScheduler*>(arg);
    self->controlTaskLoop();
}

void ControlScheduler::controlTaskLoop() {
    uint32_t outer_counter   = 0;
    uint32_t battery_counter = 0;

    ESP_LOGI(TAG, "Control task running on Core %d", xPortGetCoreID());

    while (running_) {
        // Block until timer ISR wakes us (binary semaphore behavior)
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        tick_count_++;

        // ================================================================
        // 1. Read encoder deltas (PCNT hardware poll — negligible latency)
        // ================================================================
        enc_left_->updateDelta();
        enc_right_->updateDelta();

        // Aggregate position (average of both wheels)
        int32_t avg_pos = (enc_left_->getPosition() + enc_right_->getPosition()) / 2;
        pid_->setCurrentPosition(avg_pos);

        // ================================================================
        // 2. Inner Loop PID (pitch → motor effort)
        //    EKF estimate was already posted by IMU/EKF task via atomic.
        // ================================================================
        float effort = pid_->executeInnerLoop();

        // ================================================================
        // 3. Apply to motors (battery voltage compensation is inside
        //    MotorDriver, using the voltage posted by the Battery task)
        // ================================================================
        motor_->setMotors(effort, effort);

        // ================================================================
        // 4. Outer Loop (every 4th tick = 50Hz)
        // ================================================================
        outer_counter++;
        if (outer_counter >= OUTER_LOOP_RATIO) {
            outer_counter = 0;
            // Station-keeping: target position = 0
            pid_->executeOuterLoop(0);
        }

        // ================================================================
        // 5. Battery read (every 40th tick = 5Hz)
        // ================================================================
        battery_counter++;
        if (battery_counter >= BATTERY_READ_RATIO) {
            battery_counter = 0;
            float vbat = battery_->update();
            motor_->setBatteryVoltage(vbat);

            if (battery_->isCritical()) {
                ESP_LOGE(TAG, "BATTERY CRITICAL — stopping!");
                motor_->emergencyStop();
                running_ = false;
                break;
            }
        }
    }

    motor_->emergencyStop();
    vTaskDelete(nullptr);
}

// ============================================================================
// IMU/EKF TASK (Core 0, high priority) — I2C sensor reading + EKF fusion
// ============================================================================

void ControlScheduler::imuEkfTaskEntry(void* arg) {
    ControlScheduler* self = static_cast<ControlScheduler*>(arg);
    self->imuEkfTaskLoop();
}

void ControlScheduler::imuEkfTaskLoop() {
    ESP_LOGI(TAG, "IMU/EKF task running on Core %d", xPortGetCoreID());

    int64_t last_update_us = esp_timer_get_time();

    while (running_) {
        // Read MPU6050 raw sensors (14-byte burst over I2C)
        if (!imu_->readSensors()) {
            delayMicroseconds(100);  // Brief backoff on I2C error
            continue;
        }

        // Compute actual dt since last EKF update
        int64_t now_us = esp_timer_get_time();
        float dt = (now_us - last_update_us) / 1000000.0f;
        last_update_us = now_us;

        // Clamp dt to prevent EKF blowup after stalls
        if (dt > 0.020f) dt = 0.020f;
        if (dt < 0.001f) dt = 0.001f;

        // Accelerometer pitch angle (measurement for EKF)
        float accel_pitch = imu_->getAccelPitch();

        // Gyro pitch rate (for EKF prediction)
        float gyro_rate = imu_->getGyroPitchRate();

        // Dynamic R scaling based on dt
        if (dt > 0.008f) {
            ekf_->scaleR(0.5f);   // Trust accel more at lower sample rates
        } else if (dt < 0.004f) {
            ekf_->scaleR(1.5f);   // Trust accel less at very high rates (more vibration)
        } else {
            ekf_->scaleR(1.0f);   // Nominal
        }

        // Run EKF update
        float pitch_estimate = ekf_->update(gyro_rate, accel_pitch, dt);

        // Publish to control task via lock-free atomic
        pid_->setEstimatedPitch(pitch_estimate);

        taskYIELD();  // Allow other Core 0 tasks to run
    }

    vTaskDelete(nullptr);
}

// ============================================================================
// BATTERY MONITOR TASK (Core 0, low priority) — slow ADC sampling
// ============================================================================

void ControlScheduler::batteryTaskEntry(void* arg) {
    ControlScheduler* self = static_cast<ControlScheduler*>(arg);
    self->batteryTaskLoop();
}

void ControlScheduler::batteryTaskLoop() {
    ESP_LOGI(TAG, "Battery task running on Core %d", xPortGetCoreID());

    constexpr TickType_t kSamplePeriod = pdMS_TO_TICKS(500);  // 2Hz

    while (running_) {
        float vbat = battery_->update();
        motor_->setBatteryVoltage(vbat);

        if (battery_->isLow()) {
            ESP_LOGW(TAG, "Battery low: %.0f mV", vbat);
        }

        vTaskDelay(kSamplePeriod);
    }

    vTaskDelete(nullptr);
}

// ============================================================================
// Q-LEARNING TASK (Core 0, medium priority) — 20Hz adaptive PID gain tuning
// ============================================================================

void ControlScheduler::qlearnTaskEntry(void* arg) {
    ControlScheduler* self = static_cast<ControlScheduler*>(arg);
    self->qlearnTaskLoop();
}

void ControlScheduler::qlearnTaskLoop() {
    ESP_LOGI(TAG, "Q-Learning task running on Core %d", xPortGetCoreID());

    TickType_t last_wake = xTaskGetTickCount();
    constexpr TickType_t kQPeriod = pdMS_TO_TICKS(50);  // 20Hz

    while (running_) {
        vTaskDelayUntil(&last_wake, kQPeriod);

        if (!qlearn_->isTrainingEnabled()) continue;

        // --- Gather observations from atomics (lock-free) ---
        float pitch_error = pid_->getLastErrorInner();
        float pitch_rate  = ekf_->getRate();              // unbiased gyro rate
        float effort      = pid_->getLastEffort();

        // Average encoder position for drift computation
        int32_t avg_pos = (enc_left_->getPosition() + enc_right_->getPosition()) / 2;

        // Terminal check: has the robot fallen?
        bool terminal = (fabsf(ekf_->getAngle()) > 12.0f);

        // --- Run Q-learning step ---
        qlearn_->step(pitch_error, pitch_rate, effort, avg_pos, terminal);

        // --- Forward updated gains from Q-learning agent to PID ---
        pid_->setKpIn(qlearn_->getAgentValue(QLearningAgent::kAgentKpIn));
        pid_->setKiIn(qlearn_->getAgentValue(QLearningAgent::kAgentKiIn));
        pid_->setKdIn(qlearn_->getAgentValue(QLearningAgent::kAgentKdIn));

        // If terminal, stop the robot and disable training
        if (terminal) {
            ESP_LOGW(TAG, "Terminal state — disabling Q-learning, restoring defaults");
            pid_->setInnerGains(35.0f, 4.0f, 0.8f, 0.02f);
            qlearn_->enableTraining(false);
            motor_->emergencyStop();
            running_ = false;  // Halt control loop — prevents motor re-engagement after fall
        }
    }

    vTaskDelete(nullptr);
}
