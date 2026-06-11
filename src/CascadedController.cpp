/**
 * @file CascadedController.cpp
 * @brief Cascaded PID implementation with anti-windup and derivative filtering.
 *
 * OUTER LOOP (50Hz): Position error → Reference pitch angle
 *   Uses P and I terms only (no D — position changes are slow).
 *   Reference pitch is clamped to ±MAX_SAFE_PITCH_DEG.
 *
 * INNER LOOP (200Hz): Pitch error → Motor effort [-1.0, +1.0]
 *   Full PID with:
 *   - Derivative routed through 1st-order LPF (rejects EKF innovation noise)
 *   - Anti-windup: integrator is frozen/reversed when effort saturates
 */

#include "CascadedController.h"
#include <esp_log.h>

static const char* TAG = "PID";

CascadedController::CascadedController()
    : estimated_pitch_(0.0f)
    , reference_pitch_(0.0f)
    , current_position_(0)
    // Inner loop state (non-atomic only — atomics initialized in-class)
    , integral_in_(0.0f)
    , prev_error_in_(0.0f)
    , derivative_filtered_in_(0.0f)
    // Outer loop state
    , integral_out_(0.0f)
    , prev_error_out_(0.0f)
    // Outer gains (plain float, not tuned by Q-learning)
    , Kp_out_(2.5f)
    , Ki_out_(2.0f)
{
}

void CascadedController::begin() {
    resetIntegrators();
    ESP_LOGI(TAG, "Cascaded PID initialized:");
    ESP_LOGI(TAG, "  Inner: Kp=%.2f Ki=%.2f Kd=%.2f Tf=%.3f",
             Kp_in_.load(), Ki_in_.load(), Kd_in_.load(), Tf_in_.load());
    ESP_LOGI(TAG, "  Outer: Kp=%.2f Ki=%.2f", Kp_out_, Ki_out_);
}

// ============================================================================
// OUTER LOOP — Position → Reference Pitch (executed at 50Hz)
// ============================================================================

float CascadedController::executeOuterLoop(int32_t target_pos) {
    int32_t actual_pos = current_position_.load(std::memory_order_relaxed);

    // Position error
    // Positive error = robot is behind target (needs to lean forward to catch up)
    float error = static_cast<float>(target_pos - actual_pos);

    // P term
    float p_out = Kp_out_ * error;

    // I term with anti-windup
    integral_out_ += error * kDtOuter;
    float i_out = Ki_out_ * integral_out_;

    // Compute reference pitch
    float ref = p_out + i_out;

    // Clamp to safe tilt range
    if (ref > MAX_SAFE_PITCH_DEG) {
        ref = MAX_SAFE_PITCH_DEG;
        // Freeze integrator at limit
        integral_out_ -= error * kDtOuter;
    } else if (ref < -MAX_SAFE_PITCH_DEG) {
        ref = -MAX_SAFE_PITCH_DEG;
        integral_out_ -= error * kDtOuter;
    }

    // Publish reference pitch for inner loop to consume
    reference_pitch_.store(ref, std::memory_order_relaxed);

    prev_error_out_ = error;
    return ref;
}

// ============================================================================
// INNER LOOP — Pitch → Motor Effort (executed at 200Hz)
// ============================================================================

float CascadedController::executeInnerLoop() {
    float ref    = reference_pitch_.load(std::memory_order_relaxed);
    float actual = estimated_pitch_.load(std::memory_order_relaxed);

    // Pitch error
    // Positive error = leaning too far back (need to tilt forward to correct)
    float error = ref - actual;
    last_error_inner_.store(error, std::memory_order_relaxed);

    // --- P Term ---
    float p_in = Kp_in_ * error;

    // --- I Term with Anti-Windup Clamping ---
    integral_in_ += error * kDtInner;
    float i_in = Ki_in_ * integral_in_;

    // --- D Term with Low-Pass Filter ---
    // Prevents violent amplification of EKF innovation noise.
    // Discrete filtered derivative: y_k = α·y_{k-1} + (1-α)·(raw_derivative)
    // where α = Tf / (Tf + dt)
    float raw_derivative = (error - prev_error_in_) / kDtInner;
    float alpha = Tf_in_ / (Tf_in_ + kDtInner);
    derivative_filtered_in_ = alpha * derivative_filtered_in_
                            + (1.0f - alpha) * raw_derivative;
    float d_in = Kd_in_ * derivative_filtered_in_;

    prev_error_in_ = error;

    // --- Sum effort ---
    float effort = p_in + i_in + d_in;

    // --- Anti-Windup: clamp and freeze integrator ---
    if (effort > 1.0f) {
        effort = 1.0f;
        // Reverse the integrator accumulation to prevent windup
        integral_in_ -= error * kDtInner;
    } else if (effort < -1.0f) {
        effort = -1.0f;
        integral_in_ -= error * kDtInner;
    }

    last_effort_.store(effort, std::memory_order_relaxed);
    return effort;
}

void CascadedController::resetIntegrators() {
    integral_in_  = 0.0f;
    integral_out_ = 0.0f;
    prev_error_in_ = 0.0f;
    prev_error_out_ = 0.0f;
    derivative_filtered_in_ = 0.0f;
    reference_pitch_.store(0.0f, std::memory_order_relaxed);

    ESP_LOGI(TAG, "Integrators reset");
}
