/**
 * @file PinDefinitions.h
 * @brief Optimized pin mapping for ESP32 Devkit V1 Self-Balancing Robot
 *
 * DESIGN PRINCIPLES:
 *   1. No strapping pins used (GPIO 0, 2, 5, 12, 15 avoided)
 *   2. Battery voltage on ADC1 (not shared with Wi-Fi's ADC2)
 *   3. Hardware PCNT quadrature decoding on adjacent GPIO pairs
 *   4. I2C on default pins (GPIO 21/22) for maximum library compatibility
 *   5. LEDC PWM at 20kHz on any GPIO (silent, low-ripple drive)
 *
 * ESP32 DEVKIT V1 PIN LAYOUT (relevant pins only):
 *   ┌────────────────────────────┐
 *   │ EN   3V3   GND   GPIO23   │  GPIO23: (free)
 *   │ VP   3V3   GPIO22 GPIO21  │  VP=GPIO36, 22=SCL, 21=SDA
 *   │ VN   EN    GPIO19 GPIO18  │  VN=GPIO39, 19=ENC_R_B, 18=ENC_R_A
 *   │ GPIO34 GPIO35 GPIO32 GPIO33│  34=VBAT, 35=MPU_INT, 32=PWM_R, 33=IN_R1
 *   │ GPIO27 GPIO14 GPIO12 GND  │  27=IN_L2, 14=IN_R2, 12=STRAPPING(avoid)
 *   │ GPIO26 GPIO25 GPIO17 GPIO16│  26=IN_L1, 25=PWM_L, 17=ENC_L_B, 16=ENC_L_A
 *   │ GPIO13 GND   GPIO9  GPIO10│  13=STBY, 9/10=NC(flash)
 *   │ GPIO15 GPIO2  GPIO4  GPIO0│  15/2/0=STRAPPING(avoid)
 *   └────────────────────────────┘
 */

#ifndef PIN_DEFINITIONS_H
#define PIN_DEFINITIONS_H

//=============================================================================
// MPU6050 IMU — I2C0 (default bus)
//=============================================================================
#define IMU_SDA_PIN         21      // I2C0 SDA (standard ESP32 default)
#define IMU_SCL_PIN         22      // I2C0 SCL (standard ESP32 default)
#define IMU_INT_PIN         35      // DMP interrupt (input-only, ADC1_CH7)
                                    // GPIO35 is input-only — safe for interrupt

//=============================================================================
// LEFT MOTOR ENCODER — PCNT Unit 0 (Hardware Quadrature Decoding)
//=============================================================================
#define ENC_L_A_PIN         16      // Phase A — edge-triggered on PCNT Unit 0
#define ENC_L_B_PIN         17      // Phase B — level-triggered on PCNT Unit 0

//=============================================================================
// RIGHT MOTOR ENCODER — PCNT Unit 1 (Hardware Quadrature Decoding)
//=============================================================================
#define ENC_R_A_PIN         18      // Phase A — edge-triggered on PCNT Unit 1
#define ENC_R_B_PIN         19      // Phase B — level-triggered on PCNT Unit 1

//=============================================================================
// TB6612FNG DUAL H-BRIDGE MOTOR DRIVER
//   Drive strategy: IN1/IN2 held in absolute directional state;
//   PWM pin modulated at 20kHz. This forces Slow Decay (short braking)
//   during PWM OFF cycles for linear low-speed torque response.
//=============================================================================
// --- Left Motor (Channel A) ---
#define MOTOR_L_PWM_PIN     25      // PWMA — LEDC Channel 0, 20kHz
#define MOTOR_L_IN1_PIN     26      // AIN1 — HIGH = forward
#define MOTOR_L_IN2_PIN     27      // AIN2 — LOW  = forward

// --- Right Motor (Channel B) ---
#define MOTOR_R_PWM_PIN     32      // PWMB — LEDC Channel 1, 20kHz
#define MOTOR_R_IN1_PIN     33      // BIN1 — HIGH = forward
#define MOTOR_R_IN2_PIN     14      // BIN2 — LOW  = forward

// --- Standby (both channels) ---
#define MOTOR_STBY_PIN      13      // STBY — HIGH = enabled, LOW = sleep

//=============================================================================
// BATTERY VOLTAGE MONITORING — ADC1 (not shared with Wi-Fi's ADC2)
//   Voltage divider: R1=10kΩ (to VBAT+), R2=3.3kΩ (to GND)
//   Vout = VBAT * 3.3/(10+3.3) = VBAT * 0.248
//   VBAT = Vout * 4.03  (reciprocal of divider ratio)
//   Max measurable: 3.3V * 4.03 ≈ 13.3V (safe for 2S LiPo: 6.4V–8.4V)
//=============================================================================
#define VBAT_ADC_PIN        34      // ADC1_CH6 — input-only, no pull-up/down
#define VBAT_DIVIDER_RATIO  4.03f   // (R1+R2)/R2 = (10k+3.3k)/3.3k

//=============================================================================
// CONTROL LOOP TIMING CONSTANTS
//=============================================================================
#define CONTROL_FREQ_HZ     200     // Inner loop: 200Hz = 5ms period
#define CONTROL_PERIOD_US   5000    // 5000 microseconds
#define OUTER_LOOP_RATIO    4       // Outer loop runs every Nth inner tick (50Hz)
#define BATTERY_READ_RATIO  40      // Battery ADC every Nth inner tick (5Hz)

//=============================================================================
// MOTOR & PHYSICAL CONSTANTS
//=============================================================================
#define PWM_FREQ_HZ         20000   // 20kHz — above audible range
#define PWM_RESOLUTION_BITS 10      // 0–1023 duty range
#define PWM_MAX_DUTY        1023    // 2^10 - 1
#define MAX_SAFE_PITCH_DEG  12.0f   // Maximum commanded tilt angle

//=============================================================================
// BATTERY VOLTAGE THRESHOLDS (2S LiPo: 6.4V–8.4V)
//=============================================================================
#define VBAT_FULL_MV        8400    // 8.4V = fully charged
#define VBAT_NOMINAL_MV     7400    // 7.4V = nominal (tuning reference)
#define VBAT_LOW_MV         6800    // 6.8V = warning threshold
#define VBAT_CRITICAL_MV    6400    // 6.4V = emergency stop

#endif // PIN_DEFINITIONS_H
