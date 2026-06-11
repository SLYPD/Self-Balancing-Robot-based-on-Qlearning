/**
 * @file IMUManager.cpp
 * @brief MPU6050 raw sensor reading via I2C (Arduino Wire library).
 *
 * Reads 14 bytes in a single I2C burst: ACCEL_X/Y/Z + TEMP + GYRO_X/Y/Z.
 * This is ~70% faster than the 42-byte DMP FIFO read, leaving more time
 * for the EKF math within each 5ms control cycle.
 *
 * Configuration:
 *   - Accelerometer: ±4g  (8192 LSB/g)
 *   - Gyroscope:     ±500°/s (65.5 LSB/°/s)
 *   - DLPF:          42Hz bandwidth
 *   - Sample rate:   200Hz (SMPLRT_DIV = 4 at 1kHz internal)
 */

#include "IMUManager.h"
#include <esp_log.h>

static const char* TAG = "IMU";

IMUManager::IMUManager()
    : accel_x_(0), accel_y_(0), accel_z_(0)
    , gyro_x_(0),  gyro_y_(0),  gyro_z_(0)
    , accel_scale_(1.0f)
    , gyro_scale_(1.0f)
{
}

bool IMUManager::begin() {
    // --- Initialize I2C ---
    // Use 100kHz: ESP32 internal pull-ups (~50kΩ) are too weak for 400kHz
    // on breadboard wiring. 100kHz still supports ~1.3ms burst reads — well
    // within the 5ms control period. For 400kHz, add external 2.2–4.7kΩ
    // pull-up resistors on SDA/SCL to 3.3V.
    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    Wire.setClock(100000);  // 100kHz Standard Mode
    delay(100);             // Allow MPU6050 oscillator to stabilize

    // --- Verify MPU6050 presence ---
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    uint8_t error = Wire.endTransmission();
    if (error != 0) {
        ESP_LOGE(TAG, "MPU6050 not found at address 0x%02X (I2C error %d)",
                 MPU6050_I2C_ADDR, error);
        return false;
    }

    // Read WHO_AM_I register
    uint8_t whoami = 0;
    if (!readRegisters(MPU6050_REG_WHO_AM_I, &whoami, 1)) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I register");
        return false;
    }
    ESP_LOGI(TAG, "MPU6050 WHO_AM_I: 0x%02X (expected 0x68)", whoami);
    if (whoami != 0x68) {
        ESP_LOGE(TAG, "Unexpected WHO_AM_I value — check wiring");
        return false;
    }

    // --- Wake device from sleep (clear SLEEP bit in PWR_MGMT_1) ---
    if (!writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00)) {
        ESP_LOGE(TAG, "Failed to wake MPU6050");
        return false;
    }
    delay(50);  // Wait for oscillator stabilization

    // --- Configure Digital Low-Pass Filter: 42Hz bandwidth ---
    // DLPF_CFG = 3 → 42Hz BW (accel) / 42Hz BW (gyro), 1kHz internal sample rate
    // See MPU6050 datasheet §4.8, register 0x1A
    if (!writeRegister(MPU6050_REG_CONFIG, 0x03)) {
        ESP_LOGE(TAG, "Failed to configure DLPF");
        return false;
    }

    // --- Configure Gyroscope Range: ±500°/s ---
    // FS_SEL = 1 → 65.5 LSB/°/s
    if (!writeRegister(MPU6050_REG_GYRO_CONFIG, 0x08)) {
        ESP_LOGE(TAG, "Failed to configure gyro range");
        return false;
    }
    gyro_scale_ = 500.0f / 32768.0f;  // °/s per LSB

    // --- Configure Accelerometer Range: ±4g ---
    // AFS_SEL = 1 → 8192 LSB/g
    if (!writeRegister(MPU6050_REG_ACCEL_CONFIG, 0x08)) {
        ESP_LOGE(TAG, "Failed to configure accel range");
        return false;
    }
    accel_scale_ = 4.0f * 9.80665f / 32768.0f;  // m/s² per LSB

    // --- Configure Sample Rate Divider for 200Hz output ---
    // Sample Rate = Internal_Sample_Rate / (1 + SMPLRT_DIV)
    // Internal = 1kHz (with DLPF on), so SMPLRT_DIV = 4 → 200Hz
    if (!writeRegister(MPU6050_REG_SMPLRT_DIV, 0x04)) {
        ESP_LOGE(TAG, "Failed to configure sample rate");
        return false;
    }

    ESP_LOGI(TAG, "MPU6050 initialized — ±4g, ±500°/s, DLPF 42Hz, 200Hz output");
    return true;
}

bool IMUManager::readSensors() {
    // Burst-read 14 bytes starting from ACCEL_XOUT_H (0x3B)
    // Registers: ACCEL_X(2) + ACCEL_Y(2) + ACCEL_Z(2) + TEMP(2) +
    //            GYRO_X(2) + GYRO_Y(2) + GYRO_Z(2) = 14 bytes
    uint8_t buffer[14];
    if (!readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 14)) {
        return false;
    }

    // Parse big-endian 16-bit signed values
    int16_t ax_raw = (int16_t)((buffer[0]  << 8) | buffer[1]);
    int16_t ay_raw = (int16_t)((buffer[2]  << 8) | buffer[3]);
    int16_t az_raw = (int16_t)((buffer[4]  << 8) | buffer[5]);
    // Skip temperature: buffer[6..7]
    int16_t gx_raw = (int16_t)((buffer[8]  << 8) | buffer[9]);
    int16_t gy_raw = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t gz_raw = (int16_t)((buffer[12] << 8) | buffer[13]);

    // Convert to physical units
    // Note: MPU6050 coordinate system —
    //   X = forward (roll axis for pitch robot)
    //   Y = lateral  (pitch axis for a balancing robot)
    //   Z = vertical (yaw axis)
    //
    // For a self-balancing robot, the pitch axis is Y.
    // Accelerometer pitch: atan2(-accel_x, accel_z)
    // Gyroscope pitch rate: gyro_y
    accel_x_ = ax_raw * accel_scale_;   // m/s²
    accel_y_ = ay_raw * accel_scale_;   // m/s²
    accel_z_ = az_raw * accel_scale_;   // m/s²
    gyro_x_  = gx_raw * gyro_scale_;    // °/s
    gyro_y_  = gy_raw * gyro_scale_;    // °/s
    gyro_z_  = gz_raw * gyro_scale_;    // °/s

    return true;
}

float IMUManager::getAccelPitch() const {
    // Pitch from gravity vector: θ = atan2(-accel_x, accel_z)
    // Negative accel_x because when the robot tilts forward,
    // the gravity vector projects onto the +X axis in the sensor frame.
    // Result in degrees.
    return atan2f(-accel_x_, accel_z_) * (180.0f / M_PI);
}

bool IMUManager::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

bool IMUManager::readRegisters(uint8_t reg, uint8_t* buffer, uint8_t len) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {  // false = send restart
        return false;
    }

    uint8_t received = Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)len);
    if (received != len) {
        ESP_LOGW(TAG, "I2C short read: requested %d, got %d", len, received);
        return false;
    }

    for (uint8_t i = 0; i < len; i++) {
        buffer[i] = Wire.read();
    }
    return true;
}
