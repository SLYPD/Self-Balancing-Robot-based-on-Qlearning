/**
 * @file main.cpp
 * @brief Self-Balancing Robot — System Initialization and Startup
 *
 * Hardware Platform:
 *   - ESP32 Devkit V1 Wroom DA (dual-core Xtensa LX6)
 *   - MPU6050 6-axis IMU (I2C)
 *   - TB6612FNG dual H-Bridge motor driver
 *   - 2× JGA12 N20 DC gear motors with quadrature encoders
 *   - 2S 450mAh LiPo battery (7.4V nominal)
 *
 * Architecture:
 *   - Arduino framework with ESP-IDF peripherals where needed
 *   - Hardware PCNT for zero-overhead quadrature decoding
 *   - GPTimer for microsecond-precise 200Hz control loop
 *   - 1D Extended Kalman Filter for pitch estimation
 *   - Cascaded PID (inner 200Hz attitude + outer 50Hz position)
 *   - Core 1 isolated for deterministic control (Core 0 for I2C/ADC)
 *
 * See robot_architecture.md for the complete design document.
 */

#include <Arduino.h>
#include <esp_log.h>
#include "PinDefinitions.h"
#include "EncoderManager.h"
#include "MotorDriver.h"
#include "IMUManager.h"
#include "KalmanFilter.h"
#include "BatteryMonitor.h"
#include "CascadedController.h"
#include "ControlScheduler.h"
#include "QLearningAgent.h"

static const char* TAG = "Main";

// ============================================================================
// Global subsystem instances
// ============================================================================

EncoderManager     g_enc_left;
EncoderManager     g_enc_right;
MotorDriver        g_motor;
IMUManager         g_imu;
KalmanFilter       g_ekf;
BatteryMonitor     g_battery;
CascadedController g_pid;
QLearningAgent     g_qlearn;
ControlScheduler   g_scheduler;

// ============================================================================
// Setup — runs once at boot
// ============================================================================

void setup() {
    // --- 0. Serial for diagnostics ---
    Serial.begin(115200);
    delay(500);  // Let USB-UART stabilize
    Serial.println();
    Serial.println(F("╔══════════════════════════════════════════════╗"));
    Serial.println(F("║   SELF-BALANCING ROBOT — ESP32 Production    ║"));
    Serial.println(F("║   Architecture: EKF + Cascaded PID           ║"));
    Serial.println(F("╚══════════════════════════════════════════════╝"));
    Serial.println();

    ESP_LOGI(TAG, "=== SYSTEM BOOT ===");
    ESP_LOGI(TAG, "ESP32 SDK: %s", ESP.getSdkVersion());
    ESP_LOGI(TAG, "Free heap: %u bytes", ESP.getFreeHeap());
    ESP_LOGI(TAG, "CPU freq: %u MHz", ESP.getCpuFrequencyMhz());

    // --- 1. Initialize I2C for MPU6050 ---
    ESP_LOGI(TAG, "[1/6] Initializing MPU6050 IMU...");
    if (!g_imu.begin()) {
        ESP_LOGE(TAG, "FATAL: MPU6050 initialization failed!");
        Serial.println(F("FATAL: MPU6050 not found. Check I2C wiring (SDA=21, SCL=22)."));
        while (1) {
            delay(1000);  // Halt with diagnostic message
        }
    }
    // Seed EKF with initial accelerometer angle
    g_imu.readSensors();
    float initial_pitch = g_imu.getAccelPitch();
    g_ekf.begin(initial_pitch);
    ESP_LOGI(TAG, "  Initial pitch estimate: %.2f°", initial_pitch);

    // --- 2. Initialize encoders (hardware PCNT) ---
    ESP_LOGI(TAG, "[2/6] Initializing encoder PCNT units...");
    if (!g_enc_left.begin(ENC_L_A_PIN, ENC_L_B_PIN, PCNT_UNIT_0)) {
        ESP_LOGE(TAG, "FATAL: Left encoder PCNT init failed!");
        while (1) { delay(1000); }
    }
    if (!g_enc_right.begin(ENC_R_A_PIN, ENC_R_B_PIN, PCNT_UNIT_1)) {
        ESP_LOGE(TAG, "FATAL: Right encoder PCNT init failed!");
        while (1) { delay(1000); }
    }

    // --- 3. Initialize motor driver (LEDC PWM) ---
    ESP_LOGI(TAG, "[3/6] Initializing motor driver...");
    if (!g_motor.begin()) {
        ESP_LOGE(TAG, "FATAL: Motor driver init failed!");
        while (1) { delay(1000); }
    }
    g_motor.wake();  // Take STBY HIGH — motors can now move
    ESP_LOGI(TAG, "  TB6612FNG active, 20kHz PWM, Slow Decay mode");

    // --- 4. Initialize battery monitor ---
    ESP_LOGI(TAG, "[4/6] Initializing battery monitor...");
    g_battery.begin();
    float vbat = g_battery.getVoltage();
    ESP_LOGI(TAG, "  Battery: %.0f mV (%.0f%%)",
             vbat, (vbat - VBAT_CRITICAL_MV) / (VBAT_FULL_MV - VBAT_CRITICAL_MV) * 100.0f);
    g_motor.setBatteryVoltage(vbat);

    // --- 5. Initialize cascaded PID ---
    ESP_LOGI(TAG, "[5/7] Initializing cascaded PID...");
    g_pid.begin();

    // --- 5b. Initialize Q-learning agent ---
    ESP_LOGI(TAG, "[5b/7] Initializing Q-learning agent...");
    g_qlearn.begin();
    g_qlearn.setRewardWeights(1.0f, 0.1f, 0.5f, 0.01f, -100.0f);
    ESP_LOGI(TAG, "  Training is DISABLED by default — send 'a' to enable");

    // --- 6. Start control scheduler ---
    ESP_LOGI(TAG, "[6/7] Starting control scheduler...");
    g_scheduler.attach(&g_enc_left, &g_enc_right,
                       &g_imu, &g_ekf,
                       &g_motor, &g_battery,
                       &g_pid, &g_qlearn);

    if (!g_scheduler.start()) {
        ESP_LOGE(TAG, "FATAL: Scheduler failed to start!");
        g_motor.emergencyStop();
        while (1) { delay(1000); }
    }

    ESP_LOGI(TAG, "=== SYSTEM READY — ROBOT IS BALANCING ===");
    Serial.println(F("System ready. Robot is now balancing."));
    Serial.println(F("Commands: s=stop r=restart t=telemetry g=gains"));
    Serial.println(F("  Q-learn: a=toggle training p=status Q=table w=save L=load"));
    Serial.println();
}

// ============================================================================
// Loop — idle (control runs on Core 1 via GPTimer, Core 0 via FreeRTOS tasks)
// ============================================================================

void loop() {
    // The main loop runs on Core 1 at idle priority.
    // All real work happens in FreeRTOS tasks driven by the GPTimer.
    // We use this idle time for serial command processing and telemetry.

    // Process serial commands
    if (Serial.available()) {
        char cmd = Serial.read();
        switch (cmd) {
            case 's':
            case 'S':
                ESP_LOGI(TAG, "STOP command received");
                g_scheduler.stop();
                Serial.println(F("Robot stopped."));
                break;

            case 'r':
            case 'R':
                ESP_LOGI(TAG, "RESTART command received");
                if (!g_scheduler.isRunning()) {
                    g_pid.resetIntegrators();
                    g_enc_left.resetPosition();
                    g_enc_right.resetPosition();
                    g_ekf.begin(g_imu.getAccelPitch());
                    g_scheduler.attach(&g_enc_left, &g_enc_right,
                                       &g_imu, &g_ekf,
                                       &g_motor, &g_battery,
                                       &g_pid, &g_qlearn);
                    g_scheduler.start();
                    Serial.println(F("Robot restarted."));
                }
                break;

            case 't':
            case 'T':
                // Print telemetry snapshot
                Serial.println(F("--- Telemetry ---"));
                Serial.print(F("  Pitch: ")); Serial.print(g_ekf.getAngle(), 2);
                Serial.println(F("°"));
                Serial.print(F("  Bias:  ")); Serial.print(g_ekf.getBias(), 3);
                Serial.println(F(" °/s"));
                Serial.print(F("  Rate:  ")); Serial.print(g_ekf.getRate(), 2);
                Serial.println(F(" °/s"));
                Serial.print(F("  Ref:   ")); Serial.print(g_pid.getReferencePitch(), 2);
                Serial.println(F("°"));
                Serial.print(F("  Error: ")); Serial.print(g_pid.getLastErrorInner(), 2);
                Serial.println(F("°"));
                Serial.print(F("  Effort:")); Serial.print(g_pid.getLastEffort(), 3);
                Serial.println();
                Serial.print(F("  Enc L: ")); Serial.print(g_enc_left.getPosition());
                Serial.print(F("  Enc R: ")); Serial.println(g_enc_right.getPosition());
                Serial.print(F("  VBat:  ")); Serial.print(g_battery.getVoltage(), 0);
                Serial.println(F(" mV"));
                Serial.print(F("  K gain:")); Serial.print(g_ekf.getKalmanGain(), 4);
                Serial.println();
                Serial.print(F("  Heap:  ")); Serial.print(ESP.getFreeHeap());
                Serial.println(F(" bytes"));
                Serial.println(F("-----------------"));
                break;

            // --- Q-Learning Commands ---

            case 'a':
            case 'A': {
                // Toggle Q-learning training
                bool now = !g_qlearn.isTrainingEnabled();
                g_qlearn.enableTraining(now);
                Serial.print(F("Q-learning training: "));
                Serial.println(now ? F("ENABLED") : F("DISABLED (defaults restored)"));
                break;
            }

            case 'g':
            case 'G':
                // Print current PID gains
                Serial.println(F("--- PID Gains ---"));
                Serial.print(F("  Inner: Kp=")); Serial.print(g_pid.getKpIn(), 1);
                Serial.print(F(" Ki=")); Serial.print(g_pid.getKiIn(), 2);
                Serial.print(F(" Kd=")); Serial.print(g_pid.getKdIn(), 2);
                Serial.print(F(" Tf=")); Serial.println(g_pid.getTfIn(), 3);
                Serial.print(F("  Outer: Kp=")); Serial.print(g_pid.getKpOut(), 1);
                Serial.print(F(" Ki=")); Serial.println(g_pid.getKiOut(), 1);
                Serial.println(F("-----------------"));
                break;

            case 'p':
            case 'P':
                // Print Q-learning status + current gains
                g_qlearn.printStatus(Serial);
                Serial.print(F("  PID Inner: Kp="));
                Serial.print(g_pid.getKpIn(), 1);
                Serial.print(F(" Ki="));
                Serial.print(g_pid.getKiIn(), 2);
                Serial.print(F(" Kd="));
                Serial.println(g_pid.getKdIn(), 2);
                break;

            case 'Q':
                // Print full Q-table
                g_qlearn.printQTable(Serial);
                break;

            case 'w':
            case 'W':
                // Save Q-table to NVS
                if (g_qlearn.saveToNVS()) {
                    Serial.println(F("Q-table saved to NVS."));
                } else {
                    Serial.println(F("ERROR: Failed to save Q-table."));
                }
                break;

            case 'L':
                // Load Q-table from NVS
                if (g_qlearn.loadFromNVS()) {
                    g_pid.setKpIn(g_qlearn.getAgentValue(QLearningAgent::kAgentKpIn));
                    g_pid.setKiIn(g_qlearn.getAgentValue(QLearningAgent::kAgentKiIn));
                    g_pid.setKdIn(g_qlearn.getAgentValue(QLearningAgent::kAgentKdIn));
                    Serial.println(F("Q-table loaded from NVS. Gains restored."));
                } else {
                    Serial.println(F("ERROR: No saved Q-table found."));
                }
                break;

            default:
                Serial.print(F("Unknown command: "));
                Serial.println(cmd);
                break;
        }
    }

    // Yield to FreeRTOS scheduler — don't starve background tasks
    delay(10);
}
