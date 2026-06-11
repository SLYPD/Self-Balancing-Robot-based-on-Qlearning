/**
 * @file KalmanFilter.cpp
 * @brief 1D Extended Kalman Filter implementation for pitch estimation.
 *
 * State: [angle(°), bias(°/s)]^T
 *
 * Prediction:
 *   angle = angle + (gyro_rate - bias) * dt
 *   bias  = bias  (assumed constant over dt)
 *
 *   P = F·P·F^T + Q    where F = [[1, -dt], [0, 1]]
 *
 * Measurement update (accelerometer angle = z):
 *   y = z - angle          (innovation)
 *   S = H·P·H^T + R       (innovation covariance, H = [1, 0])
 *   K = P·H^T / S         (Kalman gain)
 *   angle += K0 * y
 *   bias  += K1 * y
 *   P = (I - K·H) · P     (Joseph form for numerical stability)
 */

#include "KalmanFilter.h"
#include <math.h>

KalmanFilter::KalmanFilter()
    : angle_(0.0f)
    , bias_(0.0f)
    , rate_(0.0f)
    , P00_(1.0f), P01_(0.0f)
    , P10_(0.0f), P11_(1.0f)
    , K0_(0.0f), K1_(0.0f)
    , Q_angle_(0.001f)
    , Q_bias_(0.003f)
    , R_angle_(0.03f)
    , R_base_(0.03f)
{
}

void KalmanFilter::begin(float initial_angle) {
    angle_ = initial_angle;
    bias_  = 0.0f;
    rate_  = 0.0f;

    // Reset covariance to initial uncertainty
    P00_ = 1.0f;  P01_ = 0.0f;
    P10_ = 0.0f;  P11_ = 1.0f;

    K0_ = 0.0f;
    K1_ = 0.0f;
}

float KalmanFilter::update(float gyro_rate, float accel_angle, float dt) {
    // ========================================================================
    // PREDICTION STEP
    // ========================================================================

    // Unbiased angular rate
    rate_ = gyro_rate - bias_;

    // State prediction: x = F * x
    // angle = angle + rate * dt
    // bias  = bias
    angle_ += rate_ * dt;
    // bias_ unchanged

    // Covariance prediction: P = F * P * F^T + Q
    // F = [[1, -dt],
    //      [0,  1 ]]
    //
    // F*P*F^T:
    //   P00' = P00 - dt*(P10 + P01) + dt*dt*P11
    //   P01' = P01 - dt*P11
    //   P10' = P10 - dt*P11
    //   P11' = P11
    //
    // Then add Q:
    //   Q = [[Q_angle*dt,  0         ],
    //        [0,           Q_bias*dt ]]

    float dt2 = dt * dt;

    float P00_pred = P00_ - dt * (P10_ + P01_) + dt2 * P11_ + Q_angle_ * dt;
    float P01_pred = P01_ - dt * P11_;
    float P10_pred = P10_ - dt * P11_;
    float P11_pred = P11_ + Q_bias_ * dt;

    // ========================================================================
    // MEASUREMENT UPDATE
    // ========================================================================

    // Innovation: y = z - H*x
    // H = [1, 0], so y = accel_angle - angle
    float innovation = accel_angle - angle_;

    // Innovation covariance: S = H*P*H^T + R
    // H*P*H^T = P00 (since H=[1,0])
    float S = P00_pred + R_angle_;

    // Kalman gain: K = P*H^T / S
    // K0 = P00 / S, K1 = P10 / S
    K0_ = P00_pred / S;
    K1_ = P10_pred / S;

    // State update: x = x + K*y
    angle_ += K0_ * innovation;
    bias_  += K1_ * innovation;

    // Covariance update (Joseph form): P = (I - K*H) * P
    // I - K*H = [[1-K0, 0],
    //            [-K1,  1]]
    float P00_new = (1.0f - K0_) * P00_pred;
    float P01_new = (1.0f - K0_) * P01_pred;
    float P10_new = P10_pred - K1_ * P00_pred;
    float P11_new = P11_pred - K1_ * P01_pred;

    P00_ = P00_new;
    P01_ = P01_new;
    P10_ = P10_new;
    P11_ = P11_new;

    return angle_;
}

void KalmanFilter::scaleR(float scale) {
    R_angle_ = R_base_ * scale;
    if (R_angle_ < 0.001f) R_angle_ = 0.001f;   // floor to prevent div-by-zero
    if (R_angle_ > 10.0f)  R_angle_ = 10.0f;     // cap to prevent total blindness
}
