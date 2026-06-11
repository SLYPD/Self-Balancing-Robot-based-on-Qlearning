/**
 * @file EncoderManager.h
 * @brief Hardware-accelerated quadrature encoder decoding via ESP32 PCNT peripheral.
 *
 * Uses the legacy ESP-IDF PCNT API (compatible with Arduino-ESP32 3.x).
 * Each N20 motor encoder produces two phase-shifted (90°) square waves.
 * The PCNT module counts edges autonomously — zero CPU overhead.
 *
 * Configuration per unit achieves 4X quadrature decoding:
 *   Channel 0: Pulse on GPIO_A, Control from GPIO_B
 *   Channel 1: Pulse on GPIO_B, Control from GPIO_A
 *
 * The 16-bit hardware counter is polled at 200Hz. Delta is accumulated
 * into a 32-bit position value.
 */

#ifndef ENCODER_MANAGER_H
#define ENCODER_MANAGER_H

#include <driver/pcnt.h>
#include "PinDefinitions.h"

class EncoderManager {
public:
    EncoderManager();
    ~EncoderManager();

    /**
     * @brief Initialize PCNT unit for one motor encoder.
     * @param gpio_a  Phase A GPIO pin
     * @param gpio_b  Phase B GPIO pin
     * @param unit    PCNT unit index (PCNT_UNIT_0 through PCNT_UNIT_7)
     */
    bool begin(int gpio_a, int gpio_b, pcnt_unit_t unit);

    /**
     * @brief Read current 16-bit hardware counter value.
     * @return Raw signed 16-bit count from PCNT register.
     */
    int16_t getRawCount();

    /**
     * @brief Compute delta since last call and accumulate into position.
     *        Call this once per control loop iteration at 200Hz.
     * @return Signed delta (counts since previous tick).
     */
    int32_t updateDelta();

    /**
     * @brief Get the accumulated 32-bit position.
     * @return Total encoder position in counts.
     */
    int32_t getPosition() const { return accumulated_position_; }

    /**
     * @brief Reset accumulated position to zero.
     */
    void resetPosition();

    /**
     * @brief Get the speed estimate in counts per second.
     * @return Speed in counts/second.
     */
    float getSpeed() const { return speed_cps_; }

private:
    pcnt_unit_t  unit_;
    int16_t      last_raw_count_;
    int32_t      accumulated_position_;
    float        speed_cps_;
    uint32_t     last_update_us_;

    static constexpr float kSpeedFilterAlpha = 0.3f;
};

#endif // ENCODER_MANAGER_H
