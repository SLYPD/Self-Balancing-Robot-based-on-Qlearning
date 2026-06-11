# Self-Balancing Robot based on Q-learning

A production-grade, two-wheeled self-balancing robot firmware for the ESP32. Features an Extended Kalman Filter for pitch estimation, cascaded PID control, and online Q-learning for autonomous PID gain tuning — all running on a deterministic dual-core FreeRTOS architecture.

## Hardware Requirements

| Component | Specification |
|-----------|---------------|
| MCU | ESP32 Devkit V1 (Wroom DA) |
| IMU | MPU6050 6-axis (accelerometer + gyroscope) |
| Motor Driver | TB6612FNG dual H-Bridge |
| Motors | 2× JGA12 N20 DC gear motors with quadrature encoders |
| Battery | 2S 450mAh LiPo (7.4V nominal, 8.4V full) |

## Architecture

- **Dual-core FreeRTOS**: 200Hz attitude control loop on Core 1, sensor fusion and Q-learning on Core 0
- **Extended Kalman Filter**: 1D pitch estimation (angle + gyro bias) with dynamic R scaling
- **Cascaded PID**: Inner loop 200Hz (attitude) + outer loop 50Hz (position), anti-windup, derivative LPF
- **3-Agent Tabular Q-learning**: Online SARSA tuning of Kp, Ki, Kd at 20Hz with NVS persistence
- **Hardware PCNT**: Zero-overhead quadrature encoder decoding via ESP32 Pulse Counter
- **Battery Compensation**: eFuse-calibrated ADC reads with IIR filtering, automatic PWM scaling

## Pin Mapping

```
┌────────────────────────────┐
│ EN   3V3   GND   GPIO23   │  GPIO23: (free)
│ VP   3V3   GPIO22 GPIO21  │  VP=GPIO36, 22=SCL, 21=SDA
│ VN   EN    GPIO19 GPIO18  │  VN=GPIO39, 19=ENC_R_B, 18=ENC_R_A
│ GPIO34 GPIO35 GPIO32 GPIO33│  34=VBAT, 35=MPU_INT, 32=PWM_R, 33=IN_R1
│ GPIO27 GPIO14 GPIO12 GND  │  27=IN_L2, 14=IN_R2, 12=STRAPPING(avoid)
│ GPIO26 GPIO25 GPIO17 GPIO16│  26=IN_L1, 25=PWM_L, 17=ENC_L_B, 16=ENC_L_A
│ GPIO13 GND   GPIO9  GPIO10│  13=STBY, 9/10=NC(flash)
│ GPIO15 GPIO2  GPIO4  GPIO0│  15/2/0=STRAPPING(avoid)
└────────────────────────────┘
```

| Function | Pins |
|----------|------|
| I2C (IMU) | SDA=21, SCL=22 |
| MPU6050 Interrupt | GPIO35 |
| Left Encoder | A=16, B=17 (PCNT Unit 0) |
| Right Encoder | A=18, B=19 (PCNT Unit 1) |
| Left Motor | PWM=25, IN1=26, IN2=27 |
| Right Motor | PWM=32, IN1=33, IN2=14 |
| Motor Standby | GPIO13 |
| Battery ADC | GPIO34 (ADC1_CH6, 10k/3.3k divider) |

## Building and Flashing

Uses [PlatformIO](https://platformio.org/) with the Arduino-ESP32 framework.

```bash
# Build
pio run

# Flash to ESP32
pio run -t upload

# Serial monitor (115200 baud)
pio device monitor
```

## Serial Commands

| Key | Command |
|-----|---------|
| `t` | Telemetry snapshot (pitch, effort, encoders, battery) |
| `s` | Stop robot (emergency) |
| `r` | Restart / reset robot |
| `g` | Print current PID gains |
| `a` | Toggle Q-learning training on/off |
| `p` | Q-learning status (state, reward, exploration rate) |
| `Q` | Print full Q-table |
| `w` | Save Q-table to NVS (persistent) |
| `L` | Load Q-table from NVS |

## Q-Learning Overview

Three independent tabular SARSA agents tune the inner-loop PID gains (Kp, Ki, Kd) online. The state space is discretized into 60 bins across pitch error, pitch rate, and motor effort. Epsilon-greedy exploration balances exploration vs. exploitation. Training is **disabled by default** — enable with `a` after verifying baseline PID stability.

Gains can be persisted to NVS flash (`w`) and restored on boot (`L`).

## Project Structure

```
├── include/
│   ├── PinDefinitions.h      # Hardware pin mapping
│   ├── IMUManager.h           # MPU6050 I2C interface
│   ├── EncoderManager.h       # PCNT quadrature decoder
│   ├── MotorDriver.h          # TB6612FNG PWM driver
│   ├── KalmanFilter.h         # 1D EKF pitch estimator
│   ├── BatteryMonitor.h       # ADC voltage monitor
│   ├── CascadedController.h   # Cascaded PID controller
│   ├── QLearningAgent.h       # Tabular SARSA agent
│   └── ControlScheduler.h     # FreeRTOS task scheduler
├── src/                       # Implementation files (.cpp)
├── robot_architecture.md      # Full architecture design document
├── platformio.ini             # PlatformIO project config
└── README.md
```

## License

This project is licensed under the GNU General Public License v3.0 — see [LICENSE](LICENSE) for details.

## Acknowledgments

Built with the Arduino-ESP32 framework and ESP-IDF peripherals (PCNT, GPTimer, ADC calibration).
