/**
 * @file ControlScheduler.h
 * @brief Hardware timer-driven deterministic control loop orchestrator.
 *
 * Uses the ESP32 Timer Group peripheral (legacy API) for microsecond-precise
 * 200Hz scheduling. The timer ISR wakes the Core 1 control task via
 * vTaskNotifyGiveFromISR — the lowest-latency IPC mechanism available.
 *
 * Architecture (per robot_architecture.md §2.2):
 *
 *   ┌─────────────────────────────────────────────────┐
 *   │ TIMER_GROUP_0, TIMER_0 @ 200Hz (auto-reload)    │
 *   │   │ ISR: vTaskNotifyGiveFromISR(control_task)   │
 *   │   ▼                                              │
 *   │ Core 1 — Control Task (MAX priority)             │
 *   │   ulTaskNotifyTake(pdTRUE, portMAX_DELAY)        │
 *   │   1. Read PCNT encoders (updateDelta)            │
 *   │   2. Pull EKF pitch from atomic                  │
 *   │   3. Execute Inner Loop PID                      │
 *   │   4. Update motor PWM with battery compensation  │
 *   │   5. Every 4th tick: execute outer loop          │
 *   │   6. Every 40th tick: read battery ADC           │
 *   └─────────────────────────────────────────────────┘
 *
 *   Core 0 — IMU/EKF Task (High priority)
 *   │   Free-running: reads MPU6050 → runs EKF →
 *   │   posts pitch to CascadedController via std::atomic.
 *   │
 *   Core 0 — Battery Monitor Task (Low priority)
 *       Reads ADC at 2Hz → IIR filter → posts to MotorDriver.
 */

#ifndef CONTROL_SCHEDULER_H
#define CONTROL_SCHEDULER_H

#include <Arduino.h>
#include <driver/timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "PinDefinitions.h"

// Forward declarations
class EncoderManager;
class IMUManager;
class KalmanFilter;
class MotorDriver;
class BatteryMonitor;
class CascadedController;
class QLearningAgent;

class ControlScheduler {
public:
    ControlScheduler();
    ~ControlScheduler();

    /**
     * @brief Wire up all subsystem references.
     *        Must be called before start().
     */
    void attach(EncoderManager*     enc_left,
                EncoderManager*     enc_right,
                IMUManager*         imu,
                KalmanFilter*       ekf,
                MotorDriver*        motor,
                BatteryMonitor*     battery,
                CascadedController* pid,
                QLearningAgent*     qlearn);

    /**
     * @brief Initialize timer, create FreeRTOS tasks, start control loop.
     * @return true on success.
     */
    bool start();

    /**
     * @brief Stop the control loop and place robot in safe state.
     */
    void stop();

    /**
     * @brief Check if the control loop is running.
     */
    bool isRunning() const { return running_; }

private:
    // Subsystem pointers
    EncoderManager*      enc_left_;
    EncoderManager*      enc_right_;
    IMUManager*          imu_;
    KalmanFilter*        ekf_;
    MotorDriver*         motor_;
    BatteryMonitor*      battery_;
    CascadedController*  pid_;
    QLearningAgent*      qlearn_;

    // Timer Group configuration
    static constexpr timer_group_t kTimerGroup = TIMER_GROUP_0;
    static constexpr timer_idx_t   kTimerIdx   = TIMER_0;

    // FreeRTOS task handles
    TaskHandle_t         control_task_handle_;
    TaskHandle_t         imu_ekf_task_handle_;
    TaskHandle_t         battery_task_handle_;
    TaskHandle_t         qlearn_task_handle_;

    // State
    volatile bool        running_;
    volatile uint32_t    tick_count_;

    // --- Static task entry points ---
    static void controlTaskEntry(void* arg);
    static void imuEkfTaskEntry(void* arg);
    static void batteryTaskEntry(void* arg);
    static void qlearnTaskEntry(void* arg);

    // --- ISR callback ---
    static bool timerISR(void* arg);

    // --- Instance methods called from static trampolines ---
    void controlTaskLoop();
    void imuEkfTaskLoop();
    void batteryTaskLoop();
    void qlearnTaskLoop();
};

#endif // CONTROL_SCHEDULER_H
