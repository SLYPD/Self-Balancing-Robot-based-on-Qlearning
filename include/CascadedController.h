/**
 * @file CascadedController.h
 * @brief Cascaded PID architecture for self-balancing control.
 *
 * Two-loop structure (per robot_architecture.md §4):
 *
 *   OUTER LOOP (50Hz, position → target pitch):
 *     error_pos = target_position - actual_position
 *     reference_pitch = Kp_out * error_pos + Ki_out * ∫error_pos
 *     → Clamped to ±MAX_SAFE_PITCH_DEG
 *
 *   INNER LOOP (200Hz, pitch → motor effort):
 *     error_pitch = reference_pitch - estimated_pitch
 *     effort = Kp_in * error + Ki_in * ∫error + Kd_in * d(error)/dt
 *     → Anti-windup: freeze integrator when effort saturates
 *     → Derivative: routed through 1st-order low-pass filter
 *     → Output: -1.0 to +1.0 (maps to PWM duty)
 *
 * Lock-free data sharing between loops via std::atomic<float>.
 *
 * Tuning note: The polarity of the outer loop is counter-intuitive.
 * If the robot is pushed backward (positive position error), the controller
 * must command a POSITIVE forward tilt angle — the robot drives "under" its
 * center of gravity to stop the fall.
 */

#ifndef CASCADED_CONTROLLER_H
#define CASCADED_CONTROLLER_H

#include <atomic>
#include "PinDefinitions.h"

class CascadedController {
public:
    CascadedController();

    /**
     * @brief Initialize PID gains and reset state.
     */
    void begin();

    // ========================================================================
    // Lock-free data injection (called from EKF/encoder tasks)
    // ========================================================================

    /** @brief Push latest EKF pitch estimate (called from Core 0 I2C/EKF task). */
    void setEstimatedPitch(float pitch) {
        estimated_pitch_.store(pitch, std::memory_order_relaxed);
    }

    /** @brief Push latest encoder position aggregate (called from encoder task). */
    void setCurrentPosition(int32_t pos) {
        current_position_.store(pos, std::memory_order_relaxed);
    }

    // ========================================================================
    // Outer Loop (50Hz) — position → reference pitch
    // ========================================================================

    /**
     * @brief Execute outer loop PID.
     * @param target_pos  Desired encoder position (or 0 for station-keeping).
     * @return Computed reference pitch angle (degrees), clamped to safe range.
     */
    float executeOuterLoop(int32_t target_pos);

    // ========================================================================
    // Inner Loop (200Hz) — pitch → motor effort
    // ========================================================================

    /**
     * @brief Execute inner loop PID.
     * @return Control effort [-1.0, +1.0] to apply to motors.
     */
    float executeInnerLoop();

    // ========================================================================
    // Tuning
    // ========================================================================

    void setInnerGains(float kp, float ki, float kd, float tf) {
        Kp_in_.store(kp, std::memory_order_relaxed);
        Ki_in_.store(ki, std::memory_order_relaxed);
        Kd_in_.store(kd, std::memory_order_relaxed);
        Tf_in_.store(tf, std::memory_order_relaxed);
    }

    void setOuterGains(float kp, float ki) {
        Kp_out_ = kp; Ki_out_ = ki;
    }

    void resetIntegrators();

    // ========================================================================
    // Debug accessors
    // ========================================================================

    float getReferencePitch() const { return reference_pitch_.load(std::memory_order_relaxed); }
    float getLastErrorInner() const { return last_error_inner_.load(std::memory_order_relaxed); }
    float getLastEffort()    const { return last_effort_.load(std::memory_order_relaxed); }

    // Gain accessors (for Q-learning agent and serial debug)
    float getKpIn() const { return Kp_in_.load(std::memory_order_relaxed); }
    float getKiIn() const { return Ki_in_.load(std::memory_order_relaxed); }
    float getKdIn() const { return Kd_in_.load(std::memory_order_relaxed); }
    float getTfIn() const { return Tf_in_.load(std::memory_order_relaxed); }
    float getKpOut() const { return Kp_out_; }
    float getKiOut() const { return Ki_out_; }

    // Per-gain setters (for Q-learning agent — atomic, lock-free)
    void setKpIn(float kp) { Kp_in_.store(kp, std::memory_order_relaxed); }
    void setKiIn(float ki) { Ki_in_.store(ki, std::memory_order_relaxed); }
    void setKdIn(float kd) { Kd_in_.store(kd, std::memory_order_relaxed); }

private:
    // --- Atomic shared state (written by other tasks) ---
    std::atomic<float>   estimated_pitch_;
    std::atomic<float>   reference_pitch_;
    std::atomic<int32_t> current_position_;

    // --- Inner Loop PID state ---
    float integral_in_;
    float prev_error_in_;
    float derivative_filtered_in_;
    // Atomic: written by inner loop (Core 1), read by Q-learner (Core 0)
    std::atomic<float> last_error_inner_{0.0f};
    std::atomic<float> last_effort_{0.0f};
    // Atomic: written by Q-learner (Core 0), read by inner loop (Core 1)
    std::atomic<float> Kp_in_{35.0f};
    std::atomic<float> Ki_in_{4.0f};
    std::atomic<float> Kd_in_{0.8f};
    std::atomic<float> Tf_in_{0.02f};

    // --- Outer Loop PID state ---
    float integral_out_;
    float prev_error_out_;
    float Kp_out_, Ki_out_;

    // --- Timing ---
    static constexpr float kDtInner = 0.005f;  // 200Hz
    static constexpr float kDtOuter = 0.020f;  // 50Hz
};

#endif // CASCADED_CONTROLLER_H
