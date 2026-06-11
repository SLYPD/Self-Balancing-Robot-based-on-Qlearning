/**
 * @file QLearningAgent.cpp
 * @brief Multi-agent tabular Q-learning implementation — see header for design doc.
 */

#include "QLearningAgent.h"
#include <esp_log.h>
#include <cmath>

static const char* TAG = "QLEARN";

// ============================================================================
// LIFECYCLE
// ============================================================================

QLearningAgent::QLearningAgent()
    : q_table_{}  // zero-initialize entire 540-float array
    , alpha_(0.1f), gamma_(0.9f)
    , epsilon_(1.0f), epsilon_start_(1.0f)
    , epsilon_end_(0.05f), decay_episodes_(500)
    , episode_count_(0), step_counter_(0)
    , episode_reward_(0.0f), training_enabled_(false)
    , last_state_(0), last_pitch_error_(0.0f)
    , last_position_(0), state_initialized_(false)
    , w_pitch_error_(1.0f), w_pitch_rate_(0.1f)
    , w_effort_(0.5f), w_position_drift_(0.01f)
    , terminal_penalty_(-100.0f)
{
    // Per-agent default gains and bounds
    // Agent 0 — Kp_in
    gain_default_[kAgentKpIn] = 35.0f;
    gain_min_[kAgentKpIn]     =  5.0f;
    gain_max_[kAgentKpIn]     = 80.0f;
    gain_step_[kAgentKpIn]    =  2.0f;

    // Agent 1 — Ki_in
    gain_default_[kAgentKiIn] = 4.0f;
    gain_min_[kAgentKiIn]     = 0.5f;
    gain_max_[kAgentKiIn]     = 15.0f;
    gain_step_[kAgentKiIn]    = 0.5f;

    // Agent 2 — Kd_in
    gain_default_[kAgentKdIn] = 0.8f;
    gain_min_[kAgentKdIn]     = 0.1f;
    gain_max_[kAgentKdIn]     = 5.0f;
    gain_step_[kAgentKdIn]    = 0.1f;

    for (uint8_t i = 0; i < kNumAgents; i++) {
        gain_current_[i] = gain_default_[i];
        last_action_[i]  = 1;  // "hold" as safe default
    }
}

void QLearningAgent::begin() {
    resetQTable();
    resetAgentValues(gain_default_[0], gain_default_[1], gain_default_[2]);

    if (loadFromNVS()) {
        ESP_LOGI(TAG, "Q-table loaded from NVS (episode %d, epsilon %.3f)",
                 episode_count_, epsilon_);
    } else {
        ESP_LOGI(TAG, "No saved Q-table — starting fresh");
    }

    ESP_LOGI(TAG, "Initialized: %d states × %d agents × %d actions = %d floats (%.1f KB)",
             kNumStates, kNumAgents, kNumActions,
             kNumAgents * kNumStates * kNumActions,
             sizeof(q_table_) / 1024.0f);
}

void QLearningAgent::resetQTable() {
    memset(q_table_, 0, sizeof(q_table_));
}

// ============================================================================
// TRAINING CONTROL
// ============================================================================

void QLearningAgent::enableTraining(bool en) {
    training_enabled_ = en;
    if (en) {
        resetEpisode();
        // Seed random for epsilon-greedy
        srand(esp_timer_get_time() & 0xFFFFFFFF);
    } else {
        ESP_LOGI(TAG, "Training disabled — restoring default gains");
        resetAgentValues(gain_default_[0], gain_default_[1], gain_default_[2]);
    }
}

void QLearningAgent::resetEpisode() {
    step_counter_       = 0;
    episode_reward_     = 0.0f;
    state_initialized_  = false;
    last_pitch_error_   = 0.0f;
    last_position_      = 0;
}

// ============================================================================
// CORE Q-LEARNING STEP
// ============================================================================

void QLearningAgent::step(float pitch_error, float pitch_rate,
                           float effort, int32_t position,
                           bool terminal) {
    if (!training_enabled_) return;

    // --- Feature extraction ---
    bool oscillation = detectOscillation(pitch_error);
    bool saturated   = detectSaturation(effort);
    uint8_t state = discretizeState(pitch_error, pitch_rate, oscillation, saturated);

    // --- Position drift (delta since last step) ---
    float position_drift = static_cast<float>(position - last_position_);
    last_position_ = position;

    // --- Immediate reward ---
    float reward = 0.0f;
    reward -= w_pitch_error_    * fabsf(pitch_error);
    reward -= w_pitch_rate_     * fabsf(pitch_rate);
    reward -= w_effort_         * fabsf(effort);
    reward -= w_position_drift_ * fabsf(position_drift);

    // Terminal check
    bool episode_done = terminal || isTerminal(pitch_error);
    if (episode_done && !terminal) {
        // Terminal from pitch exceeding safe limit
        reward = terminal_penalty_;
    }

    episode_reward_ += reward;

    // --- Q-table update (skip first step — no previous state-action) ---
    if (state_initialized_ && !terminal) {
        for (uint8_t agent = 0; agent < kNumAgents; agent++) {
            updateQValue(agent, last_state_, last_action_[agent],
                         state, reward, episode_done);
        }
    }

    // --- If episode ended, handle it and skip action selection ---
    if (episode_done) {
        if (state_initialized_ && !terminal) {
            // Update Q-values for terminal transition
            for (uint8_t agent = 0; agent < kNumAgents; agent++) {
                updateQValue(agent, last_state_, last_action_[agent],
                             state, terminal_penalty_, true);
            }
        }
        handleEpisodeEnd();
        state_initialized_ = false;
        // Apply default gains for safety during reset
        for (uint8_t agent = 0; agent < kNumAgents; agent++) {
            gain_current_[agent] = gain_default_[agent];
        }
        return;
    }

    // --- Select actions for each agent ---
    for (uint8_t agent = 0; agent < kNumAgents; agent++) {
        uint8_t action = selectAction(agent, state);
        last_action_[agent] = action;

        // Apply action to gain
        float delta    = actionToDelta(agent, action);
        float new_gain = gain_current_[agent] + delta;
        // Clamp to safety bounds
        if (new_gain < gain_min_[agent]) new_gain = gain_min_[agent];
        if (new_gain > gain_max_[agent]) new_gain = gain_max_[agent];
        gain_current_[agent] = new_gain;
    }

    // --- Store state for next step ---
    last_state_        = state;
    last_pitch_error_  = pitch_error;
    state_initialized_ = true;

    // --- Step accounting ---
    step_counter_++;

    // Check for episode timeout (200 steps = 10 seconds)
    if (step_counter_ >= kStepsPerEpisode) {
        ESP_LOGI(TAG, "Episode %d ended (timeout). Total reward: %.1f  Epsilon: %.3f",
                 episode_count_, episode_reward_, epsilon_);
        handleEpisodeEnd();
        state_initialized_ = false;
        // Keep current gains across episodes (they carry forward)
    }
}

// ============================================================================
// DISCRETIZATION — pitch error (5) × rate (3) × oscillation (2) × saturation (2)
// ============================================================================

uint8_t QLearningAgent::discretizeState(float pitch_error, float pitch_rate,
                                         bool oscillation, bool saturated) const {
    // Pitch error bins: [-∞,-3), [-3,-1), [-1,+1], (+1,+3], (+3,∞]
    uint8_t e_bin;
    if      (pitch_error < -3.0f)  e_bin = 0;
    else if (pitch_error < -1.0f)  e_bin = 1;
    else if (pitch_error <= 1.0f)  e_bin = 2;
    else if (pitch_error <= 3.0f)  e_bin = 3;
    else                           e_bin = 4;

    // Pitch rate bins: (-∞,-50), [-50,+50], (+50,∞)
    uint8_t r_bin;
    if      (pitch_rate < -50.0f)  r_bin = 0;
    else if (pitch_rate <= 50.0f)  r_bin = 1;
    else                           r_bin = 2;

    uint8_t o_bin = oscillation ? 1 : 0;
    uint8_t s_bin = saturated   ? 1 : 0;

    // Flatten: e * 12 + r * 4 + o * 2 + s
    //   e: 0..4, stride = 3*2*2 = 12
    //   r: 0..2, stride = 2*2   =  4
    //   o: 0..1, stride = 2     =  2
    //   s: 0..1, stride = 1     =  1
    return e_bin * 12 + r_bin * 4 + o_bin * 2 + s_bin;
}

// ============================================================================
// ACTION SELECTION — epsilon-greedy, per-agent Q-values
// ============================================================================

uint8_t QLearningAgent::selectAction(uint8_t agent, uint8_t state_idx) const {
    uint16_t offset = qIndex(agent, state_idx, 0);

    // Exploit: find best action
    uint8_t best_action = 0;
    float   best_q      = q_table_[offset];

    for (uint8_t a = 1; a < kNumActions; a++) {
        float val = q_table_[offset + a];
        if (val > best_q) {
            best_q      = val;
            best_action = a;
        }
    }

    // Epsilon-greedy
    uint32_t r = rand();
    float draw = static_cast<float>(r) / static_cast<float>(RAND_MAX);

    if (draw < epsilon_) {
        // Explore: pick a random non-greedy action
        uint8_t explore_action = rand() % kNumActions;
        // With small probability still pick greedy — that's fine, it's random
        return explore_action;
    }

    return best_action;
}

// ============================================================================
// Q-TABLE UPDATE — SARSA-style on-policy TD(0)
// ============================================================================

void QLearningAgent::updateQValue(uint8_t agent, uint8_t prev_state,
                                   uint8_t prev_action, uint8_t next_state,
                                   float reward, bool terminal) {
    uint16_t idx = qIndex(agent, prev_state, prev_action);
    float current_q = q_table_[idx];

    if (terminal) {
        // No future value
        q_table_[idx] = current_q + alpha_ * (reward - current_q);
    } else {
        // max_a' Q(next_state, a')
        uint16_t next_offset = qIndex(agent, next_state, 0);
        float max_next = q_table_[next_offset];
        for (uint8_t a = 1; a < kNumActions; a++) {
            float val = q_table_[next_offset + a];
            if (val > max_next) max_next = val;
        }
        q_table_[idx] = current_q + alpha_ * (reward + gamma_ * max_next - current_q);
    }
}

// ============================================================================
// FEATURE EXTRACTION
// ============================================================================

bool QLearningAgent::detectOscillation(float pitch_error) const {
    if (!state_initialized_) return false;
    // Pitch error crossed zero (or sign flipped) since last Q-step → oscillating
    return (pitch_error * last_pitch_error_ < 0.0f);
}

bool QLearningAgent::detectSaturation(float effort) {
    return fabsf(effort) >= 0.95f;
}

// ============================================================================
// EPISODE MANAGEMENT
// ============================================================================

void QLearningAgent::handleEpisodeEnd() {
    // Linear epsilon decay
    float progress = static_cast<float>(episode_count_) / static_cast<float>(decay_episodes_);
    if (progress >= 1.0f) {
        epsilon_ = epsilon_end_;
    } else {
        epsilon_ = epsilon_start_ + (epsilon_end_ - epsilon_start_) * progress;
    }

    episode_count_++;
    step_counter_ = 0;
    episode_reward_ = 0.0f;

    ESP_LOGI(TAG, "Episode %d complete. Epsilon=%.3f", episode_count_, epsilon_);
}

bool QLearningAgent::isTerminal(float pitch_error) {
    return fabsf(pitch_error) > 12.0f;
}

// ============================================================================
// GAIN TRANSLATION
// ============================================================================

float QLearningAgent::actionToDelta(uint8_t agent, uint8_t action) const {
    // Action 0 = decrease, 1 = hold, 2 = increase
    if (action == 0) return -gain_step_[agent];
    if (action == 1) return 0.0f;
    return gain_step_[agent];
}

// ============================================================================
// GAIN ACCESS
// ============================================================================

void QLearningAgent::setAgentBounds(uint8_t agent, float min_val,
                                     float max_val, float step) {
    if (agent >= kNumAgents) return;
    gain_min_[agent]  = min_val;
    gain_max_[agent]  = max_val;
    gain_step_[agent] = step;
    // Clamp current value into new bounds
    if (gain_current_[agent] < min_val) gain_current_[agent] = min_val;
    if (gain_current_[agent] > max_val) gain_current_[agent] = max_val;
}

float QLearningAgent::getAgentValue(uint8_t agent) const {
    if (agent >= kNumAgents) return 0.0f;
    return gain_current_[agent];
}

void QLearningAgent::resetAgentValues(float kp, float ki, float kd) {
    gain_current_[kAgentKpIn] = kp;
    gain_current_[kAgentKiIn] = ki;
    gain_current_[kAgentKdIn] = kd;
}

// ============================================================================
// HYPERPARAMETER SETTERS
// ============================================================================

void QLearningAgent::setEpsilonDecay(float start, float end, uint16_t decay_episodes) {
    epsilon_start_  = start;
    epsilon_end_    = end;
    epsilon_        = start;
    decay_episodes_ = decay_episodes;
    episode_count_  = 0;
}

void QLearningAgent::setRewardWeights(float w_err, float w_rate, float w_eff,
                                       float w_pos, float terminal_pen) {
    w_pitch_error_    = w_err;
    w_pitch_rate_     = w_rate;
    w_effort_         = w_eff;
    w_position_drift_ = w_pos;
    terminal_penalty_ = terminal_pen;
}

// ============================================================================
// NVS PERSISTENCE — Arduino Preferences
// ============================================================================

bool QLearningAgent::saveToNVS() {
    Preferences prefs;
    if (!prefs.begin("qlearn", false)) {  // RW mode
        ESP_LOGE(TAG, "NVS: failed to open 'qlearn' namespace for writing");
        return false;
    }

    bool ok = true;

    // Store each agent's Q-table row as a separate blob
    constexpr size_t kRowBytes = kNumStates * kNumActions * sizeof(float);  // 720 bytes
    for (uint8_t a = 0; a < kNumAgents; a++) {
        char key[8];
        snprintf(key, sizeof(key), "qtab%d", a);
        size_t written = prefs.putBytes(key,
            &q_table_[static_cast<size_t>(a) * kNumStates * kNumActions],
            kRowBytes);
        if (written != kRowBytes) {
            ESP_LOGE(TAG, "NVS: short write for agent %d (%d of %d bytes)",
                     a, written, kRowBytes);
            ok = false;
        }
    }

    prefs.putUInt("ep_cnt", episode_count_);
    prefs.putFloat("epsilon", epsilon_);

    prefs.end();
    ESP_LOGI(TAG, "Q-table saved to NVS (%s)", ok ? "OK" : "PARTIAL");
    return ok;
}

bool QLearningAgent::loadFromNVS() {
    Preferences prefs;
    if (!prefs.begin("qlearn", true)) {  // RO mode
        return false;
    }

    bool found_any = false;
    constexpr size_t kRowBytes = kNumStates * kNumActions * sizeof(float);

    for (uint8_t a = 0; a < kNumAgents; a++) {
        char key[8];
        snprintf(key, sizeof(key), "qtab%d", a);
        size_t sz = prefs.getBytesLength(key);
        if (sz == kRowBytes) {
            prefs.getBytes(key,
                &q_table_[static_cast<size_t>(a) * kNumStates * kNumActions],
                kRowBytes);
            found_any = true;
        }
    }

    if (found_any) {
        episode_count_ = prefs.getUInt("ep_cnt", 0);
        epsilon_       = prefs.getFloat("epsilon", 1.0f);
    }

    prefs.end();
    return found_any;
}

// ============================================================================
// DEBUG — SERIAL OUTPUT
// ============================================================================

void QLearningAgent::printQTable(Print& out) const {
    out.println(F("\n=== Q-Table (all agents) ==="));
    for (uint8_t a = 0; a < kNumAgents; a++) {
        const char* name = (a == 0) ? "Kp_in" : (a == 1) ? "Ki_in" : "Kd_in";
        out.printf("--- Agent %d: %s ---\n", a, name);

        // Print header row: state bins
        out.print(F("State | -1(decr)    0(hold)   +1(incr)  || best\n"));
        out.print(F("------+-----------------------------------------\n"));

        for (uint8_t s = 0; s < kNumStates; s++) {
            uint16_t base = qIndex(a, s, 0);
            float q0 = q_table_[base + 0];
            float q1 = q_table_[base + 1];
            float q2 = q_table_[base + 2];

            uint8_t best = 0;
            if (q1 > q_table_[base + best]) best = 1;
            if (q2 > q_table_[base + best]) best = 2;

            const char* act_name = (best == 0) ? "DECR" : (best == 1) ? "HOLD" : "INCR";
            out.printf(" %3d  | %+8.3f  %+8.3f  %+8.3f  || %s\n",
                       s, q0, q1, q2, act_name);
        }
        out.println();
    }
}

void QLearningAgent::printStatus(Print& out) const {
    out.println(F("\n=== Q-Learning Status ==="));
    out.printf("  Training: %s\n",    training_enabled_ ? "ON" : "OFF");
    out.printf("  Episode:  %d\n",    episode_count_);
    out.printf("  Step:     %d/%d\n", step_counter_, kStepsPerEpisode);
    out.printf("  Epsilon:  %.4f\n",  epsilon_);
    out.printf("  Alpha:    %.3f\n",  alpha_);
    out.printf("  Gamma:    %.3f\n",  gamma_);
    out.printf("  Reward:   %.2f\n",  episode_reward_);

    out.println(F("  Current gains:"));
    out.printf("    Kp_in: %5.1f  [%.1f .. %.1f]  step=%.1f\n",
               gain_current_[kAgentKpIn], gain_min_[kAgentKpIn],
               gain_max_[kAgentKpIn], gain_step_[kAgentKpIn]);
    out.printf("    Ki_in: %5.2f  [%.2f .. %.2f]  step=%.2f\n",
               gain_current_[kAgentKiIn], gain_min_[kAgentKiIn],
               gain_max_[kAgentKiIn], gain_step_[kAgentKiIn]);
    out.printf("    Kd_in: %5.2f  [%.2f .. %.2f]  step=%.2f\n",
               gain_current_[kAgentKdIn], gain_min_[kAgentKdIn],
               gain_max_[kAgentKdIn], gain_step_[kAgentKdIn]);
    out.println();
}
