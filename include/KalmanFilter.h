/**
 * @file KalmanFilter.h
 * @brief 1-Dimensional Extended Kalman Filter for pitch angle estimation.
 *
 * State vector:  [pitch_angle, gyro_bias]^T
 *
 * Prediction step (driven by gyro rate):
 *   angle_k|k-1  = angle_k-1 + (gyro_rate - bias_k-1) * dt
 *   bias_k|k-1   = bias_k-1
 *
 * Measurement update (driven by accelerometer angle):
 *   Innovation = accel_angle - angle_k|k-1
 *   Kalman Gain weighs prediction vs measurement based on covariance matrices.
 *
 * Tuning (per architecture document):
 *   Q_angle = 0.001   — gyro process noise (low: gyro is precise at HF)
 *   Q_bias  = 0.003   — bias drift noise (very low: thermal timescale)
 *   R_angle = 0.03    — accel measurement noise (high: rejects vibration)
 *
 * R_angle can be dynamically scaled based on the EKF update interval (dt)
 * to adjust accelerometer trust at varying sample rates.
 */

#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

class KalmanFilter {
public:
    KalmanFilter();

    /**
     * @brief Initialize filter state and covariance.
     * @param initial_angle  Starting pitch estimate (degrees), typically 0.
     */
    void begin(float initial_angle = 0.0f);

    /**
     * @brief Execute one filter iteration.
     * @param gyro_rate     Measured gyroscope rate (°/s, pitch axis).
     * @param accel_angle   Angle derived from accelerometer (degrees).
     * @param dt            Time step in seconds (0.005 for 200Hz).
     * @return Updated pitch angle estimate (degrees).
     */
    float update(float gyro_rate, float accel_angle, float dt);

    // --- Accessors ---
    float getAngle()     const { return angle_;     }
    float getBias()      const { return bias_;      }
    float getRate()      const { return rate_;      }  // unbiased rate (°/s)

    // --- Tuning ---
    void setQAngle(float q)  { Q_angle_ = q; }
    void setQBias(float q)   { Q_bias_  = q; }
    void setRAngle(float r)  { R_angle_ = r; }

    /**
     * @brief Dynamically scale R_angle based on EKF update interval.
     *        Larger scale = trust accelerometer less (used at high sample rates
     *        where vibration corrupts the accel signal).
     * @param scale  Multiplier on base R_angle (1.0 = nominal, >1 = trust accel less).
     */
    void scaleR(float scale);

    // --- Debug ---
    float getKalmanGain() const { return K0_; }

private:
    // State
    float angle_;   // pitch angle (degrees)
    float bias_;    // gyro bias (°/s)
    float rate_;    // unbiased angular rate (°/s)

    // Error covariance matrix P (2x2)
    float P00_, P01_, P10_, P11_;

    // Kalman gain K (2x1)
    float K0_, K1_;

    // Tuning parameters
    float Q_angle_;  // process noise: angle
    float Q_bias_;   // process noise: bias drift
    float R_angle_;  // measurement noise: accelerometer
    float R_base_;   // saved base R for dynamic scaling
};

#endif // KALMAN_FILTER_H
