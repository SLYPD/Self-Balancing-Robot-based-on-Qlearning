/**
 * @file MotorDriver.h
 * @brief TB6612FNG dual H-Bridge motor driver with Slow Decay braking.
 *
 * Drive strategy (per the architecture document):
 *   - IN1/IN2 held in absolute directional state (HIGH/LOW or LOW/HIGH)
 *   - PWM pin modulated at 20kHz via LEDC hardware
 *   - During PWM OFF cycles, the TB6612FNG internally shorts the motor
 *     terminals (Slow Decay / Short Brake), producing linear torque response
 *     from 100% down to 1% duty cycle — critical for micro-corrections at equilibrium.
 *
 * Battery voltage compensation:
 *   - CompensatedDuty = CommandedDuty * (V_tune / V_battery)
 *   - Maintains constant system gain regardless of LiPo discharge state.
 */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>
#include "PinDefinitions.h"

class MotorDriver {
public:
    MotorDriver();

    /**
     * @brief Initialize LEDC PWM channels and GPIO direction pins.
     * @return true on success.
     */
    bool begin();

    /**
     * @brief Set motor effort for both channels independently.
     * @param left_effort   -1.0 (full reverse) to +1.0 (full forward)
     * @param right_effort  -1.0 (full reverse) to +1.0 (full forward)
     */
    void setMotors(float left_effort, float right_effort);

    /**
     * @brief Set individual motor effort.
     * @param effort  -1.0 to +1.0
     * @param channel 0 = left, 1 = right
     */
    void setMotor(float effort, uint8_t channel);

    /**
     * @brief Apply emergency short-brake (IN1=HIGH, IN2=HIGH, PWM=0).
     *        Stops both motors with maximum electromagnetic braking.
     */
    void emergencyStop();

    /**
     * @brief Put driver in low-power standby (STBY=LOW).
     */
    void standby();

    /**
     * @brief Wake driver from standby (STBY=HIGH).
     */
    void wake();

    /**
     * @brief Set battery voltage for PWM compensation.
     *        Call periodically from BatteryMonitor.
     * @param battery_mv  Current battery voltage in millivolts.
     */
    void setBatteryVoltage(float battery_mv);

    /**
     * @brief Set the reference voltage at which PID was tuned.
     * @param tune_mv  Tuning reference voltage (default 7400mV = 2S nominal).
     */
    void setTuneVoltage(float tune_mv) { tune_voltage_mv_ = tune_mv; }

private:
    // LEDC channel assignments
    static constexpr uint8_t kLedcChanL = 0;
    static constexpr uint8_t kLedcChanR = 1;

    float battery_voltage_mv_;
    float tune_voltage_mv_;

    /**
     * @brief Compute voltage-compensated PWM duty.
     * @param effort  Raw effort -1.0..1.0
     * @return Compensated PWM duty 0..PWM_MAX_DUTY
     */
    uint16_t compensatedDuty(float effort);

    /**
     * @brief Set TB6612FNG direction pins for a channel.
     */
    void setDirection(uint8_t channel, bool forward);
};

#endif // MOTOR_DRIVER_H
