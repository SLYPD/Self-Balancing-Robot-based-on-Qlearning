/**
 * @file BatteryMonitor.h
 * @brief 2S LiPo battery voltage monitoring via ADC1 with heavy filtering.
 *
 * Uses Arduino's analogReadMilliVolts() which applies eFuse curve-fitting
 * calibration internally. The voltage divider (10k/3.3k) maps the 2S LiPo
 * range (6.4V–8.4V) into the ESP32's ADC range.
 *
 * Critical architectural directive (per robot_architecture.md §5.2):
 *   The ADC MUST NOT be sampled within the 200Hz inner control loop.
 *   High-current motor transients cause instantaneous voltage sags across
 *   the LiPo ESR. Compensating PWM against these transients creates a
 *   destructive positive-feedback loop → violent mechanical shuddering.
 *
 *   Instead, sample at 2–5Hz with a heavily damped IIR low-pass filter
 *   that tracks the macro-discharge curve while ignoring motor transients.
 */

#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include <Arduino.h>
#include "PinDefinitions.h"

class BatteryMonitor {
public:
    BatteryMonitor();

    /**
     * @brief Initialize ADC pin for battery sensing.
     *        Configures pin as input, sets attenuation.
     * @return true on success.
     */
    bool begin();

    /**
     * @brief Read ADC, apply calibration + divider, update IIR filter.
     *        Call at 2–5Hz (e.g., every 40th control tick at 200Hz = 5Hz).
     * @return Current filtered battery voltage in millivolts.
     */
    float update();

    /**
     * @brief Get the most recent filtered voltage.
     * @return Battery voltage in millivolts.
     */
    float getVoltage() const { return filtered_voltage_mv_; }

    /**
     * @brief Get the PWM compensation factor.
     *        duty_compensated = duty_raw * (V_tune / V_battery)
     * @param tune_mv  Reference voltage at which PID was tuned.
     * @return Compensation multiplier (≥1.0 when battery is below tune voltage).
     */
    float getCompensationFactor(float tune_mv) const;

    /**
     * @brief Check if battery is critically low.
     * @return true if voltage < VBAT_CRITICAL_MV (emergency stop threshold).
     */
    bool isCritical() const { return filtered_voltage_mv_ < VBAT_CRITICAL_MV; }

    /**
     * @brief Check if battery is low (warning threshold).
     * @return true if voltage < VBAT_LOW_MV.
     */
    bool isLow() const { return filtered_voltage_mv_ < VBAT_LOW_MV; }

private:
    float filtered_voltage_mv_;

    static constexpr float kFilterAlpha = 0.05f;  // Heavy damping (95% old, 5% new)
};

#endif // BATTERY_MONITOR_H
