/**
 * @file QLearningAgent.h
 * @brief Multi-agent tabular Q-learning for online PID gain tuning.
 *
 * Three independent Q-learning agents — one each for Kp_in, Ki_in, Kd_in —
 * run at 20Hz on Core 0. Each observes a 60-state discretization of robot
 * behavior (pitch error, pitch rate, oscillation, saturation), selects an
 * action (decrease / hold / increase its assigned gain), and updates its
 * Q-table from a composite reward signal.
 *
 * Design decisions:
 *  - Multi-agent (not monolithic 3³=27-action table): decouples state-action
 *    spaces so each gain learns independently. ~2.2KB RAM for 540 floats.
 *  - Tabular (not neural): deterministic inference, no heap, fits ESP32.
 *  - SARSA-style update: on-policy temporal difference with epsilon-greedy.
 *  - Episode-based: 200 Q-steps (10s) per episode, epsilon decays over 500
 *    episodes (83 min). Training disabled by default — enable via serial 'a'.
 */

#ifndef Q_LEARNING_AGENT_H
#define Q_LEARNING_AGENT_H

#include <Arduino.h>
#include <Preferences.h>

class QLearningAgent {
public:
    // ========================================================================
    // PUBLIC CONSTANTS
    // ========================================================================
    static constexpr uint8_t  kNumAgents  = 3;     ///< Kp_in, Ki_in, Kd_in
    static constexpr uint8_t  kNumStates  = 60;    ///< 5 err × 3 rate × 2 osc × 2 sat
    static constexpr uint8_t  kNumActions = 3;     ///< -step, 0, +step
    static constexpr uint16_t kStepsPerEpisode = 200;  ///< 200 Q-steps @20Hz = 10s

    /// Agent index constants for getAgentValue() / setAgentBounds()
    static constexpr uint8_t kAgentKpIn = 0;
    static constexpr uint8_t kAgentKiIn = 1;
    static constexpr uint8_t kAgentKdIn = 2;

    // ========================================================================
    // LIFECYCLE
    // ========================================================================
    QLearningAgent();

    /// Load Q-table from NVS if available, otherwise start fresh.
    void begin();

    /// Zero out entire Q-table (loses all learned values).
    void resetQTable();

    // ========================================================================
    // CORE Q-LEARNING STEP — called at 20Hz from Core 0
    // ========================================================================
    /**
     * @brief Run one Q-learning step.
     * @param pitch_error  Instantaneous inner-loop pitch error (degrees).
     * @param pitch_rate   Unbiased gyro pitch rate (deg/s) from EKF.
     * @param effort       Control effort [-1.0, +1.0] from inner PID.
     * @param position     Average encoder position (counts).
     * @param terminal     Force terminal state (e.g. fall detected externally).
     */
    void step(float pitch_error, float pitch_rate,
              float effort, int32_t position,
              bool terminal = false);

    // ========================================================================
    // TRAINING CONTROL
    // ========================================================================
    bool isTrainingEnabled() const { return training_enabled_; }
    void enableTraining(bool en);

    /// Reset episode state (step counter, reward accumulator, state init flag).
    void resetEpisode();

    // ========================================================================
    // HYPERPARAMETER SETTERS
    // ========================================================================
    void setLearningRate(float alpha)     { alpha_ = alpha; }
    void setDiscountFactor(float gamma)   { gamma_ = gamma; }
    void setEpsilon(float eps)            { epsilon_ = eps; }
    void setEpsilonDecay(float start, float end, uint16_t decay_episodes);
    void setRewardWeights(float w_err, float w_rate, float w_eff,
                          float w_pos, float terminal_pen);

    // ========================================================================
    // GAIN ACCESS — per-agent configuration
    // ========================================================================
    void setAgentBounds(uint8_t agent, float min_val, float max_val, float step);
    float getAgentValue(uint8_t agent) const;
    void resetAgentValues(float kp, float ki, float kd);

    // ========================================================================
    // PERSISTENCE — NVS flash via Arduino Preferences
    // ========================================================================
    bool saveToNVS();
    bool loadFromNVS();

    // ========================================================================
    // DEBUG / SERIAL OUTPUT
    // ========================================================================
    void printQTable(Print& out) const;
    void printStatus(Print& out) const;

private:
    // ========================================================================
    // INTERNAL TYPES
    // ========================================================================
    /// Index into flat Q-table: q_table_[agent * 180 + state * 3 + action]
    uint16_t qIndex(uint8_t agent, uint8_t state, uint8_t action) const {
        return static_cast<uint16_t>(agent) * kNumStates * kNumActions
             + static_cast<uint16_t>(state)  * kNumActions
             + static_cast<uint16_t>(action);
    }

    // ========================================================================
    // DISCRETIZATION — maps sensor readings → state index [0, 59]
    // ========================================================================
    uint8_t discretizeState(float pitch_error, float pitch_rate,
                            bool oscillation, bool saturated) const;

    // ========================================================================
    // ACTION SELECTION — epsilon-greedy, per-agent Q-values
    // ========================================================================
    uint8_t selectAction(uint8_t agent, uint8_t state_idx) const;

    // ========================================================================
    // Q-TABLE UPDATE — SARSA (on-policy TD learning)
    // ========================================================================
    void updateQValue(uint8_t agent, uint8_t prev_state, uint8_t prev_action,
                      uint8_t next_state, float reward, bool terminal);

    // ========================================================================
    // FEATURE EXTRACTION
    // ========================================================================
    bool detectOscillation(float pitch_error) const;
    static bool detectSaturation(float effort);

    // ========================================================================
    // EPISODE MANAGEMENT
    // ========================================================================
    void handleEpisodeEnd();
    static bool isTerminal(float pitch_error);

    // ========================================================================
    // GAIN TRANSLATION — action index → delta value
    // ========================================================================
    float actionToDelta(uint8_t agent, uint8_t action) const;

    // ========================================================================
    // CORE DATA — Q-table[3 agents][60 states][3 actions]
    // ========================================================================
    float q_table_[kNumAgents * kNumStates * kNumActions];  ///< 540 floats, ~2.2 KB

    // ========================================================================
    // PER-AGENT CONFIGURATION
    // ========================================================================
    float gain_min_[kNumAgents];       ///< Safety floor
    float gain_max_[kNumAgents];       ///< Safety ceiling
    float gain_step_[kNumAgents];      ///< ±delta per action
    float gain_current_[kNumAgents];   ///< Current live value
    float gain_default_[kNumAgents];   ///< Factory defaults (restored on disable)

    // ========================================================================
    // HYPERPARAMETERS
    // ========================================================================
    float alpha_;             ///< Learning rate (default 0.1)
    float gamma_;             ///< Discount factor (default 0.9)
    float epsilon_;           ///< Current exploration rate
    float epsilon_start_;     ///< Initial epsilon (1.0)
    float epsilon_end_;       ///< Final epsilon (0.05)
    uint16_t decay_episodes_; ///< Episodes over which epsilon decays (500)

    // ========================================================================
    // EPISODE STATE
    // ========================================================================
    uint16_t episode_count_;  ///< Total completed episodes (persisted)
    uint16_t step_counter_;   ///< Steps within current episode [0, kStepsPerEpisode)
    float    episode_reward_; ///< Cumulative reward for current episode
    bool     training_enabled_;

    // ========================================================================
    // PER-STEP STATE — carried between successive step() calls
    // ========================================================================
    uint8_t  last_state_;          ///< State index at previous step
    uint8_t  last_action_[kNumAgents]; ///< Action taken by each agent at previous step
    float    last_pitch_error_;    ///< For oscillation detection (sign-change)
    int32_t  last_position_;       ///< For position drift computation
    bool     state_initialized_;   ///< false at episode start — skip first update

    // ========================================================================
    // REWARD WEIGHTS
    // ========================================================================
    float w_pitch_error_;     ///< Weight on |pitch_error| term (default 1.0)
    float w_pitch_rate_;      ///< Weight on |pitch_rate| term (default 0.1)
    float w_effort_;          ///< Weight on |effort| term (default 0.5)
    float w_position_drift_;  ///< Weight on |drift| term (default 0.01)
    float terminal_penalty_;  ///< Applied on episode failure (default -100)
};

#endif // Q_LEARNING_AGENT_H
