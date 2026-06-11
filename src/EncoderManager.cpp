/**
 * @file EncoderManager.cpp
 * @brief PCNT-based quadrature encoder implementation (legacy API).
 *
 * Uses the legacy ESP-IDF PCNT API which is compatible with the
 * Arduino-ESP32 3.x framework. Each encoder uses one PCNT unit
 * with two channels cross-coupled for 4X quadrature decoding.
 */

#include "EncoderManager.h"
#include <Arduino.h>
#include <esp_log.h>

static const char* TAG = "Encoder";

EncoderManager::EncoderManager()
    : unit_(PCNT_UNIT_0)
    , last_raw_count_(0)
    , accumulated_position_(0)
    , speed_cps_(0.0f)
    , last_update_us_(0)
{
}

EncoderManager::~EncoderManager() {
    pcnt_counter_pause(unit_);
    pcnt_intr_disable(unit_);
    pcnt_filter_disable(unit_);
}

bool EncoderManager::begin(int gpio_a, int gpio_b, pcnt_unit_t unit) {
    unit_ = unit;
    ESP_LOGI(TAG, "Initializing PCNT unit %d on GPIO %d (A) and %d (B)",
             unit, gpio_a, gpio_b);

    esp_err_t err;

    // --- Configure Channel 0: Pulse = GPIO_A, Control = GPIO_B ---
    // This channel counts edges on Phase A, with direction controlled by Phase B level.
    pcnt_config_t ch0_config = {};
    ch0_config.pulse_gpio_num  = gpio_a;
    ch0_config.ctrl_gpio_num   = gpio_b;
    ch0_config.lctrl_mode      = PCNT_MODE_REVERSE;  // Reverse count when B is LOW
    ch0_config.hctrl_mode      = PCNT_MODE_KEEP;     // Keep direction when B is HIGH
    ch0_config.pos_mode        = PCNT_COUNT_DEC;     // Decrement on rising edge of A
    ch0_config.neg_mode        = PCNT_COUNT_INC;     // Increment on falling edge of A
    ch0_config.counter_h_lim   = 32767;
    ch0_config.counter_l_lim   = -32768;
    ch0_config.unit            = unit;
    ch0_config.channel         = PCNT_CHANNEL_0;

    err = pcnt_unit_config(&ch0_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Channel 0 config failed: %s", esp_err_to_name(err));
        return false;
    }

    // --- Configure Channel 1: Pulse = GPIO_B, Control = GPIO_A ---
    // This channel counts edges on Phase B, with direction controlled by Phase A level.
    // By cross-coupling, we get 4X resolution (count on every edge of both phases).
    pcnt_config_t ch1_config = {};
    ch1_config.pulse_gpio_num  = gpio_b;
    ch1_config.ctrl_gpio_num   = gpio_a;
    ch1_config.lctrl_mode      = PCNT_MODE_REVERSE;  // Reverse count when A is LOW
    ch1_config.hctrl_mode      = PCNT_MODE_KEEP;     // Keep direction when A is HIGH
    ch1_config.pos_mode        = PCNT_COUNT_INC;     // Increment on rising edge of B
    ch1_config.neg_mode        = PCNT_COUNT_DEC;     // Decrement on falling edge of B
    ch1_config.counter_h_lim   = 32767;
    ch1_config.counter_l_lim   = -32768;
    ch1_config.unit            = unit;
    ch1_config.channel         = PCNT_CHANNEL_1;

    err = pcnt_unit_config(&ch1_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Channel 1 config failed: %s", esp_err_to_name(err));
        return false;
    }

    // --- Configure Glitch Filter ---
    // APB clock is 80MHz. Filter value of 80 = reject pulses < 1µs.
    // This eliminates motor commutator noise from coupling into encoder lines.
    err = pcnt_set_filter_value(unit, 80);  // 80 APB cycles = 1µs at 80MHz
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Filter value set failed: %s", esp_err_to_name(err));
    }
    pcnt_filter_enable(unit);

    // --- Clear and start ---
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);

    // Seed the initial count
    pcnt_get_counter_value(unit, &last_raw_count_);

    ESP_LOGI(TAG, "Encoder initialized — unit %d, GPIO %d/%d, 4X decoding", unit, gpio_a, gpio_b);
    return true;
}

int16_t EncoderManager::getRawCount() {
    int16_t count = 0;
    pcnt_get_counter_value(unit_, &count);
    return count;
}

int32_t EncoderManager::updateDelta() {
    int16_t current = getRawCount();

    // Signed 16-bit subtraction naturally handles counter wrap.
    // At 200Hz with N20 motors, max delta is ~300 counts — well within
    // the ±32767 range where wrap detection would be ambiguous.
    int16_t delta = current - last_raw_count_;
    last_raw_count_ = current;

    accumulated_position_ += delta;

    // Speed estimation with IIR smoothing
    uint32_t now_us = micros();
    if (last_update_us_ > 0) {
        float dt_sec = (now_us - last_update_us_) / 1000000.0f;
        if (dt_sec > 0.0001f) {
            float instant_speed = delta / dt_sec;
            speed_cps_ = (kSpeedFilterAlpha * instant_speed)
                       + ((1.0f - kSpeedFilterAlpha) * speed_cps_);
        }
    }
    last_update_us_ = now_us;

    return delta;
}

void EncoderManager::resetPosition() {
    accumulated_position_ = 0;
    pcnt_get_counter_value(unit_, &last_raw_count_);
    speed_cps_ = 0.0f;
}
