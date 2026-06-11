/**
 * @file IMUManager.h
 * @brief MPU6050 6-axis IMU interface for raw sensor data acquisition.
 *
 * Operates in raw register mode (NOT DMP) to feed the discrete EKF.
 * Reads ACCEL_X/Y/Z and GYRO_X/Y/Z registers (14 bytes total) via I2C.
 *
 * Sensor configuration:
 *   - Accelerometer: ±4g range  (max bit-resolution for gravity vector)
 *   - Gyroscope:     ±500°/s   (to capture sudden tilt transients)
 *   - DLPF:          42Hz BW   (reject N20 motor harmonics, minimal phase lag)
 *   - Sample rate:   200Hz     (matched to control loop)
 *
 * Architecture rationale: Raw register reads (14 bytes) have ~70% lower I2C
 * latency than DMP FIFO reads (42 bytes), allowing more time for the EKF math
 * within each 5ms control cycle.
 */

#ifndef IMU_MANAGER_H
#define IMU_MANAGER_H

#include <Arduino.h>
#include <Wire.h>
#include "PinDefinitions.h"

// MPU6050 I2C address (AD0 pin LOW)
#define MPU6050_I2C_ADDR    0x68

// MPU6050 register map (relevant subset)
#define MPU6050_REG_ACCEL_XOUT_H  0x3B
#define MPU6050_REG_GYRO_XOUT_H   0x43
#define MPU6050_REG_PWR_MGMT_1    0x6B
#define MPU6050_REG_CONFIG        0x1A
#define MPU6050_REG_GYRO_CONFIG   0x1B
#define MPU6050_REG_ACCEL_CONFIG  0x1C
#define MPU6050_REG_SMPLRT_DIV    0x19
#define MPU6050_REG_WHO_AM_I      0x75

class IMUManager {
public:
    IMUManager();

    /**
     * @brief Initialize MPU6050 over I2C with production settings.
     *        - Wakes device from sleep
     *        - Configures DLPF to 42Hz bandwidth
     *        - Sets gyro range to ±500°/s, accel range to ±4g
     *        - Sets sample rate divider for 200Hz output
     * @return true if MPU6050 responds with correct WHO_AM_I (0x68).
     */
    bool begin();

    /**
     * @brief Read all 6-axis raw data in a single I2C burst (14 bytes).
     *        Populates internal buffers. Call once per control cycle.
     * @return true if I2C transaction succeeded.
     */
    bool readSensors();

    // --- Accessors for last-read values ---

    float getAccelX()   const { return accel_x_; }    // m/s²
    float getAccelY()   const { return accel_y_; }    // m/s²
    float getAccelZ()   const { return accel_z_; }    // m/s²
    float getGyroX()    const { return gyro_x_;  }    // °/s
    float getGyroY()    const { return gyro_y_;  }    // °/s
    float getGyroZ()    const { return gyro_z_;  }    // °/s

    /**
     * @brief Compute pitch angle from accelerometer (gravity vector).
     *        θ = atan2(-accel_x, accel_z) in degrees.
     *        Used as the EKF measurement update.
     * @return Pitch angle in degrees. Positive = tilting forward.
     */
    float getAccelPitch() const;

    /**
     * @brief Get the gyroscope rate around the Y-axis (pitch rate).
     *        Positive = rotating forward.
     * @return Pitch rate in °/s.
     */
    float getGyroPitchRate() const { return gyro_y_; }

private:
    float accel_x_, accel_y_, accel_z_;   // m/s²
    float gyro_x_,  gyro_y_,  gyro_z_;    // °/s

    // Raw-to-physical conversion factors
    float accel_scale_;   // LSB → m/s²
    float gyro_scale_;    // LSB → °/s

    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t reg, uint8_t* buffer, uint8_t len);
};

#endif // IMU_MANAGER_H
