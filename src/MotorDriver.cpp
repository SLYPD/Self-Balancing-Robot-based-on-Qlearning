/**
 * @file MotorDriver.cpp
 * @brief TB6612FNG dual H-Bridge motor driver implementation.
 *
 * Slow Decay (Short Brake) strategy:
 *   - IN1/IN2 held at absolute directional states
 *   - PWM pin toggled at 20kHz via LEDC hardware
 *   - During PWM OFF, TB6612FNG shorts motor terminals → linear torque
 *
 * Battery compensation:
 *   duty_compensated = duty_raw * (V_tune / V_battery)
 *   Maintains constant mechanical gain as LiPo discharges.
 */

#include "MotorDriver.h"
#include <esp_log.h>

static const char* TAG = "Motor";

MotorDriver::MotorDriver()
    : battery_voltage_mv_(VBAT_NOMINAL_MV)
    , tune_voltage_mv_(VBAT_NOMINAL_MV)
{
}

bool MotorDriver::begin() {
    // --- Configure LEDC PWM channels at 20kHz, 10-bit resolution ---
    // Channel 0 = Left motor PWM
    ledcSetup(kLedcChanL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(MOTOR_L_PWM_PIN, kLedcChanL);

    // Channel 1 = Right motor PWM
    ledcSetup(kLedcChanR, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(MOTOR_R_PWM_PIN, kLedcChanR);

    // --- Configure direction and standby pins ---
    pinMode(MOTOR_L_IN1_PIN, OUTPUT);
    pinMode(MOTOR_L_IN2_PIN, OUTPUT);
    pinMode(MOTOR_R_IN1_PIN, OUTPUT);
    pinMode(MOTOR_R_IN2_PIN, OUTPUT);
    pinMode(MOTOR_STBY_PIN,  OUTPUT);

    // --- Initial state: short-brake, standby ---
    digitalWrite(MOTOR_STBY_PIN, LOW);
    digitalWrite(MOTOR_L_IN1_PIN, LOW);
    digitalWrite(MOTOR_L_IN2_PIN, LOW);
    digitalWrite(MOTOR_R_IN1_PIN, LOW);
    digitalWrite(MOTOR_R_IN2_PIN, LOW);
    ledcWrite(kLedcChanL, 0);
    ledcWrite(kLedcChanR, 0);

    ESP_LOGI(TAG, "Motor driver initialized — %dHz PWM, Slow Decay mode", PWM_FREQ_HZ);
    return true;
}

void MotorDriver::setMotors(float left_effort, float right_effort) {
    setMotor(left_effort, 0);
    setMotor(right_effort, 1);
}

void MotorDriver::setMotor(float effort, uint8_t channel) {
    // Clamp effort to [-1.0, +1.0]
    if (effort > 1.0f)  effort = 1.0f;
    if (effort < -1.0f) effort = -1.0f;

    // Deadband near zero — use short-brake (zero crossing)
    // A tiny deadband prevents dithering at the equilibrium point
    // while maintaining the linear Slow Decay torque characteristic
    // through the active braking region.
    constexpr float kDeadband = 0.005f;
    bool forward = (effort > kDeadband);
    bool reverse = (effort < -kDeadband);

    uint16_t duty;
    uint8_t pwm_chan;
    uint8_t in1_pin, in2_pin;

    if (channel == 0) {
        pwm_chan = kLedcChanL;
        in1_pin  = MOTOR_L_IN1_PIN;
        in2_pin  = MOTOR_L_IN2_PIN;
    } else {
        pwm_chan = kLedcChanR;
        in1_pin  = MOTOR_R_IN1_PIN;
        in2_pin  = MOTOR_R_IN2_PIN;
    }

    if (forward) {
        // Forward: IN1=HIGH, IN2=LOW, PWM = effort * max
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, LOW);
        duty = compensatedDuty(effort);
    } else if (reverse) {
        // Reverse: IN1=LOW, IN2=HIGH, PWM = |effort| * max
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, HIGH);
        duty = compensatedDuty(-effort);
    } else {
        // Deadband: Short Brake — IN1=HIGH, IN2=HIGH, PWM=don't care
        // This provides maximum holding torque through electromagnetic braking.
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, HIGH);
        duty = 0;
    }

    ledcWrite(pwm_chan, duty);
}

void MotorDriver::emergencyStop() {
    // Short-brake both channels for maximum deceleration
    digitalWrite(MOTOR_L_IN1_PIN, HIGH);
    digitalWrite(MOTOR_L_IN2_PIN, HIGH);
    digitalWrite(MOTOR_R_IN1_PIN, HIGH);
    digitalWrite(MOTOR_R_IN2_PIN, HIGH);
    ledcWrite(kLedcChanL, 0);
    ledcWrite(kLedcChanR, 0);

    ESP_LOGW(TAG, "EMERGENCY STOP — both channels short-braked");
}

void MotorDriver::standby() {
    digitalWrite(MOTOR_STBY_PIN, LOW);
    ESP_LOGI(TAG, "Motor driver → standby");
}

void MotorDriver::wake() {
    digitalWrite(MOTOR_STBY_PIN, HIGH);
    ESP_LOGI(TAG, "Motor driver → awake");
}

void MotorDriver::setBatteryVoltage(float battery_mv) {
    battery_voltage_mv_ = battery_mv;
}

uint16_t MotorDriver::compensatedDuty(float effort) {
    // Raw duty from effort magnitude
    uint16_t raw_duty = static_cast<uint16_t>(effort * PWM_MAX_DUTY);

    // Battery voltage compensation
    // When battery is below tune voltage, PWM is scaled UP to maintain torque.
    // When battery is above tune voltage, PWM is scaled DOWN to prevent overshoot.
    float comp_factor = tune_voltage_mv_ / battery_voltage_mv_;
    // Clamp compensation to reasonable range
    if (comp_factor > 1.3f) comp_factor = 1.3f;  // max +30% boost
    if (comp_factor < 0.7f) comp_factor = 0.7f;  // max -30% cut

    uint16_t compensated = static_cast<uint16_t>(raw_duty * comp_factor);
    if (compensated > PWM_MAX_DUTY) compensated = PWM_MAX_DUTY;

    return compensated;
}

void MotorDriver::setDirection(uint8_t channel, bool forward) {
    uint8_t in1, in2;
    if (channel == 0) {
        in1 = MOTOR_L_IN1_PIN;
        in2 = MOTOR_L_IN2_PIN;
    } else {
        in1 = MOTOR_R_IN1_PIN;
        in2 = MOTOR_R_IN2_PIN;
    }
    digitalWrite(in1, forward ? HIGH : LOW);
    digitalWrite(in2, forward ? LOW  : HIGH);
}
