/**
 * @file BatteryMonitor.cpp
 * @brief 2S LiPo voltage monitoring implementation.
 *
 * Uses Arduino's analogReadMilliVolts() which internally applies
 * eFuse curve-fitting calibration — no raw ADC math required.
 *
 * The voltage divider (10kΩ + 3.3kΩ) maps VBAT to ADC pin:
 *   V_ADC = VBAT * 3.3 / (10 + 3.3) = VBAT * 0.248
 *   VBAT  = V_ADC * 4.03
 */

#include "BatteryMonitor.h"
#include <esp_log.h>

static const char* TAG = "Battery";

BatteryMonitor::BatteryMonitor()
    : filtered_voltage_mv_(VBAT_FULL_MV)  // Assume full charge at boot
{
}

bool BatteryMonitor::begin() {
    // Configure ADC pin — input-only GPIO34, no pull-up/down needed
    pinMode(VBAT_ADC_PIN, INPUT);
    // Let the ADC settle
    delay(10);

    // Take an initial reading to seed the filter
    int raw_mv = analogReadMilliVolts(VBAT_ADC_PIN);
    float initial_v = raw_mv * VBAT_DIVIDER_RATIO;
    filtered_voltage_mv_ = initial_v;

    ESP_LOGI(TAG, "Battery monitor initialized — initial reading: %.0f mV", initial_v);
    return true;
}

float BatteryMonitor::update() {
    // Read calibrated millivolt value from ADC pin
    // analogReadMilliVolts() applies eFuse calibration internally on ESP32
    int adc_mv = analogReadMilliVolts(VBAT_ADC_PIN);

    // Apply voltage divider inverse
    float real_mv = adc_mv * VBAT_DIVIDER_RATIO;

    // Heavily damped IIR low-pass filter (95% old, 5% new)
    // This tracks the macro-discharge curve while rejecting
    // instantaneous voltage sags from motor current transients.
    filtered_voltage_mv_ = (filtered_voltage_mv_ * (1.0f - kFilterAlpha))
                         + (real_mv * kFilterAlpha);

    return filtered_voltage_mv_;
}

float BatteryMonitor::getCompensationFactor(float tune_mv) const {
    if (filtered_voltage_mv_ < 100.0f) {
        return 1.0f;  // Safety: avoid division by near-zero
    }
    return tune_mv / filtered_voltage_mv_;
}
