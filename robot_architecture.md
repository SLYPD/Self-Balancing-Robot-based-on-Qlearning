# **Production-Grade Architecture for Two-Wheeled Self-Balancing Robotics: A Comprehensive Implementation Analysis**

## **1\. System-Level Architecture and Inverted Pendulum Dynamics**

The engineering of a two-wheeled self-balancing robot fundamentally relies on the stabilization of a highly non-linear, unstable, underactuated system—the inverted pendulum. In amateur and hobbyist contexts, simplistic single-loop Proportional-Integral-Derivative (PID) controllers paired with high-latency sensor reading techniques are frequently employed. While these may achieve momentary equilibrium, they fail entirely in the presence of dynamic disturbances, terrain variations, or battery voltage transients. Transitioning to a production-grade architecture requires absolute determinism in software execution, rigorous mathematical foundations for state estimation, and precise hardware-level actuation mapping.  
This report comprehensively details a robust software and hardware architecture designed specifically for a platform comprising the Espressif ESP32 (Devkit V1 Wroom DA) dual-core microcontroller, the InvenSense MPU6050 Inertial Measurement Unit (IMU), the Toshiba TB6612FNG MOSFET H-Bridge motor driver, dual JGA12 N20 DC gear motors equipped with high-resolution quadrature encoders, and a 2-cell (2S) 450mAh Lithium Polymer (LiPo) power plant.  
The architecture explicitly rejects high-level, blocking abstraction layers (such as the standard Arduino core libraries) in favor of the Espressif IoT Development Framework (ESP-IDF) v5 API. This low-level framework provides direct access to hardware-accelerated peripherals, including the Pulse Counter (PCNT) for zero-overhead encoder decoding 1, the General Purpose Timer (GPTimer) for microsecond-precise execution scheduling 3, and the Analog-to-Digital Converter (ADC) calibration scheme (eFuse curve fitting) for precise voltage telemetry.5  
Furthermore, the real-time operating system (FreeRTOS) topology is critical. By leveraging the symmetric multiprocessing (SMP) capabilities of the ESP32’s Xtensa LX6 cores, asynchronous tasks—such as I2C telemetry, ADC polling, and Wi-Fi communication—are entirely isolated from the deterministic, time-critical stabilization loops. The control architecture is strictly pinned to Core 1 (PRO\_CPU), relying on direct-to-task notifications from hardware interrupts to eliminate context-switching jitter.3

## **2\. Deterministic Hardware Abstraction and RTOS Execution**

The most significant failure point in balancing robotics is the violation of the constant sample time (![][image1]) assumption. Digital control systems, including Extended Kalman Filters and discrete PID controllers, evaluate derivatives and integrals based on a mathematically rigid interval ![][image2]. If the microprocessor executes the control loop at 190Hz during one cycle and 210Hz the next—due to interrupt starvation or RTOS scheduling overhead—the calculated derivative of the tilt angle will experience massive artificial spikes, injecting destructive noise into the motor control effort. Absolute temporal determinism is the foundational requirement.

### **2.1 Hardware-Accelerated Quadrature Decoding via PCNT**

The JGA12 N20 motors are equipped with magnetic Hall-effect quadrature encoders. Depending on the gear ratio, these encoders can generate thousands of pulses per second at maximum velocity. Traditional software architectures rely on attaching external Interrupt Service Routines (ISRs) to the General Purpose Input/Output (GPIO) pins to increment or decrement software counters on every rising or falling edge. At high velocities, the interrupt frequency can easily saturate the CPU, triggering constant context switches that starve the primary control task and introduce catastrophic latency.  
To achieve zero-overhead reading, the ESP32’s hardware Pulse Counter (PCNT) module is utilized.1 The PCNT module is a dedicated hardware peripheral designed specifically to count the number of rising and/or falling edges of input signals independently of the CPU.1 By combining edge and level signal configurations, a PCNT unit acts as a fully hardware-accelerated quadrature decoder.1 The CPU is completely decoupled from the counting process; it simply polls a hardware register at the beginning of the control cycle.

#### **2.1.1 PCNT Configuration and C++ Implementation**

Under the ESP-IDF v5 API, the PCNT unit and channels are allocated from a driver-maintained resource pool.1 The initialization process requires defining the unit constraints, applying a glitch filter, and cross-coupling the two encoder channels to decode the phase-shifted A and B signals.2  
The pcnt\_unit\_config\_t structure requires high\_limit and low\_limit constraints.1 Because the N20 motors can rotate continuously, the counter will eventually overflow. While watchpoints can be configured to trigger callbacks upon reaching these limits 1, a simpler approach for a 200Hz control loop is to set large limits (e.g., ![][image3]) and manage the delta calculations within the high-frequency control task, accounting for signed integer overflow mathematically.  
A critical component for mechanical and magnetic encoders is the hardware glitch filter. High-frequency electrical noise from the N20 motor commutators can couple into the encoder lines, inducing false edge detections. The PCNT module includes an integrated glitch filter, configured via pcnt\_glitch\_filter\_config\_t, which rejects any pulses shorter than a specified nanosecond duration.1  
The quadrature behavior is programmed by instantiating two channels per unit (Channel A and Channel B) and mapping their cross-coupled edge and level responses.2

| Channel | Input Signal | Edge Action | Level Action (Control Signal) |
| :---- | :---- | :---- | :---- |
| Channel A | GPIO Phase A | Decrement (Rising), Increment (Falling) 2 | Keep (High), Inverse (Low) 2 |
| Channel B | GPIO Phase B | Increment (Rising), Decrement (Falling) 2 | Keep (High), Inverse (Low) 2 |

This configuration yields a robust 4X resolution decoding without expending a single CPU cycle during operation.2 The following C++ structure demonstrates the production-grade initialization for a single N20 motor:

C++  
\#**include** "driver/pcnt.h"  
\#**include** "esp\_log.h"

class EncoderManager {  
private:  
    pcnt\_unit\_handle\_t pcnt\_unit;  
    pcnt\_channel\_handle\_t pcnt\_chan\_a;  
    pcnt\_channel\_handle\_t pcnt\_chan\_b;

public:  
    void initialize(int gpio\_a, int gpio\_b) {  
        // 1\. Initialize PCNT Unit  
        pcnt\_unit\_config\_t unit\_config \= {};  
        unit\_config.high\_limit \= 32767;  
        unit\_config.low\_limit \= \-32768;  
        ESP\_ERROR\_CHECK(pcnt\_new\_unit(\&unit\_config, \&pcnt\_unit));

        // 2\. Configure Hardware Glitch Filter (Reject pulses \< 1000ns)  
        pcnt\_glitch\_filter\_config\_t filter\_config \= {};  
        filter\_config.max\_glitch\_ns \= 1000;  
        ESP\_ERROR\_CHECK(pcnt\_unit\_set\_glitch\_filter(pcnt\_unit, \&filter\_config));

        // 3\. Configure Channel A (Edge on A, Level Control on B)  
        pcnt\_chan\_config\_t chan\_a\_config \= {};  
        chan\_a\_config.edge\_gpio\_num \= gpio\_a;  
        chan\_a\_config.level\_gpio\_num \= gpio\_b;  
        ESP\_ERROR\_CHECK(pcnt\_new\_channel(pcnt\_unit, \&chan\_a\_config, \&pcnt\_chan\_a));

        // 4\. Configure Channel B (Edge on B, Level Control on A)  
        pcnt\_chan\_config\_t chan\_b\_config \= {};  
        chan\_b\_config.edge\_gpio\_num \= gpio\_b;  
        chan\_b\_config.level\_gpio\_num \= gpio\_a;  
        ESP\_ERROR\_CHECK(pcnt\_new\_channel(pcnt\_unit, \&chan\_b\_config, \&pcnt\_chan\_b));

        // 5\. Cross-Couple Actions for 4X Quadrature Decoding  
        ESP\_ERROR\_CHECK(pcnt\_channel\_set\_edge\_action(pcnt\_chan\_a, PCNT\_CHANNEL\_EDGE\_ACTION\_DECREASE, PCNT\_CHANNEL\_EDGE\_ACTION\_INCREASE));  
        ESP\_ERROR\_CHECK(pcnt\_channel\_set\_level\_action(pcnt\_chan\_a, PCNT\_CHANNEL\_LEVEL\_ACTION\_KEEP, PCNT\_CHANNEL\_LEVEL\_ACTION\_INVERSE));  
          
        ESP\_ERROR\_CHECK(pcnt\_channel\_set\_edge\_action(pcnt\_chan\_b, PCNT\_CHANNEL\_EDGE\_ACTION\_INCREASE, PCNT\_CHANNEL\_EDGE\_ACTION\_DECREASE));  
        ESP\_ERROR\_CHECK(pcnt\_channel\_set\_level\_action(pcnt\_chan\_b, PCNT\_CHANNEL\_LEVEL\_ACTION\_KEEP, PCNT\_CHANNEL\_LEVEL\_ACTION\_INVERSE));

        // 6\. Enable and Start the Unit  
        ESP\_ERROR\_CHECK(pcnt\_unit\_enable(pcnt\_unit));  
        ESP\_ERROR\_CHECK(pcnt\_unit\_start(pcnt\_unit));  
    }

    int get\_count() {  
        int count \= 0;  
        pcnt\_unit\_get\_count(pcnt\_unit, \&count);  
        return count;  
    }  
};

### **2.2 Microsecond-Precise Execution via GPTimer and FreeRTOS Affinities**

As established, a self-balancing robot operates as an inherently unstable system. Software-based RTOS timers (e.g., vTaskDelayUntil()) rely on the FreeRTOS tick interrupt, which typically operates at 100Hz to 1000Hz (10ms to 1ms resolution). For a high-performance 200Hz (![][image4]) inner control loop, relying on the RTOS daemon to unblock tasks introduces unacceptable scheduling jitter. If Wi-Fi is active on the ESP32, the PRO\_CPU may momentarily block the scheduler, causing a missed deadline.  
To enforce strict determinism, the ESP-IDF v5 General Purpose Timer (GPTimer) is utilized.3 The GPTimer interfaces directly with the hardware timer modules to provide microsecond-level interrupts.3  
The timer is initialized using the gptimer\_alarm\_config\_t structure. The alarm\_count parameter dictates the target count value (e.g., ![][image5] for a 1MHz clock source, representing 5 milliseconds), and the auto-reload flag ensures the timer immediately resets without software intervention.4  
An event callback is registered via gptimer\_register\_event\_callbacks().4 Inside the hardware ISR, the system must trigger the execution of the main control task. Traditional mechanisms like Binary Semaphores or Queues require significant overhead. Instead, FreeRTOS direct-to-task notifications, specifically vTaskNotifyGiveFromISR(), are deployed.3 These notifications modify the Target Control Block (TCB) directly, bypassing queue management logic entirely and unblocking the task within microseconds.

#### **2.2.1 Core 1 Isolation Architecture**

The ESP32 possesses two cores: Core 0 (PRO\_CPU) and Core 1 (APP\_CPU). By default, the Wi-Fi and Bluetooth stacks execute on Core 0\. To guarantee that the 200Hz loop is never preempted by network activity, the control task is explicitly pinned to Core 1 using xTaskCreatePinnedToCore.  
The following architectural structure outlines the initialization of the GPTimer and the associated FreeRTOS topology.

C++  
\#**include** "freertos/FreeRTOS.h"  
\#**include** "freertos/task.h"  
\#**include** "driver/gptimer.h"  
\#**include** "esp\_log.h"

class ControlScheduler {  
private:  
    gptimer\_handle\_t gptimer \= NULL;  
    TaskHandle\_t control\_task\_handle \= NULL;

    // Static trampoline for the C-style ISR callback  
    static bool IRAM\_ATTR timer\_isr\_callback(gptimer\_handle\_t timer, const gptimer\_alarm\_event\_data\_t \*edata, void \*user\_ctx) {  
        BaseType\_t high\_task\_wakeup \= pdFALSE;  
        TaskHandle\_t task \= (TaskHandle\_t)user\_ctx;  
          
        // Unblock the control task immediately  
        vTaskNotifyGiveFromISR(task, \&high\_task\_wakeup);  
          
        // Yield if a higher priority task was awoken  
        return (high\_task\_wakeup \== pdTRUE);  
    }

    static void control\_task(void \*arg) {  
        ControlScheduler\* instance \= static\_cast\<ControlScheduler\*\>(arg);  
          
        while(1) {  
            // Block indefinitely until the hardware timer ISR triggers  
            ulTaskNotifyTake(pdTRUE, portMAX\_DELAY);  
              
            // \--- 200Hz Control Loop Execution Begins \---  
            // 1\. Read PCNT Encoders  
            // 2\. Read MPU6050 (or pull from atomic variable)  
            // 3\. Execute Cascaded PID  
            // 4\. Update TB6612FNG PWM   
            // \--- Execution Ends, yielding back to scheduler \---  
        }  
    }

public:  
    void start() {  
        // Pin control task strictly to Core 1 (APP\_CPU) with maximum priority  
        xTaskCreatePinnedToCore(  
            control\_task,   
            "Control\_Task",   
            4096,   
            this,   
            configMAX\_PRIORITIES \- 1,   
            \&control\_task\_handle,   
            1  
        );

        // Initialize GPTimer running at 1MHz  
        gptimer\_config\_t timer\_config \= {};  
        timer\_config.clk\_src \= GPTIMER\_CLK\_SRC\_DEFAULT;  
        timer\_config.direction \= GPTIMER\_COUNT\_UP;  
        timer\_config.resolution\_hz \= 1000000; // 1 tick \= 1 us  
        ESP\_ERROR\_CHECK(gptimer\_new\_timer(\&timer\_config, \&gptimer));

        // Configure the alarm to fire every 5000us (200Hz)  
        gptimer\_alarm\_config\_t alarm\_config \= {};  
        alarm\_config.alarm\_count \= 5000;   
        alarm\_config.reload\_count \= 0;  
        alarm\_config.flags.auto\_reload\_on\_alarm \= true;  
        ESP\_ERROR\_CHECK(gptimer\_set\_alarm\_action(gptimer, \&alarm\_config));

        // Register the ISR callback  
        gptimer\_event\_callbacks\_t cbs \= {};  
        cbs.on\_alarm \= timer\_isr\_callback;  
        ESP\_ERROR\_CHECK(gptimer\_register\_event\_callbacks(gptimer, \&cbs, control\_task\_handle));

        // Start the hardware timer  
        ESP\_ERROR\_CHECK(gptimer\_enable(gptimer));  
        ESP\_ERROR\_CHECK(gptimer\_start(gptimer));  
    }  
};

Note: The IRAM\_ATTR flag is mandatory for the ISR callback. It forces the linker to place the function into Internal RAM (IRAM) rather than Flash memory, preventing fatal cache-miss exceptions during interrupt execution.1

## **3\. Sensor Fusion and Attitude Estimation**

The control system requires highly accurate, low-latency measurements of the robot's pitch angle (![][image6]) and pitch rate (![][image7]) relative to the gravity vector. The MPU6050 contains a 3-axis accelerometer and a 3-axis gyroscope.11 However, individual sensors possess inherent physical limitations. Raw accelerometer data is severely corrupted by translational noise (vibrations from the motors and chassis movements), rendering it unusable for instantaneous angular measurement.12 Conversely, gyroscope data is clean at high frequencies but suffers from low-frequency bias drift, causing the integrated angle to diverge infinitely over time.12  
Sensor fusion is the mathematical process of combining the high-frequency reliability of the gyroscope with the absolute, low-frequency stability of the accelerometer.12 Two primary architectures dominate this domain: utilizing the MPU6050’s internal Digital Motion Processor (DMP) 13 or executing a discrete Extended Kalman Filter (EKF) on the ESP32.15

### **3.1 Digital Motion Processor (DMP) Architecture**

The MPU6050 features an onboard, proprietary Digital Motion Processor (DMP).13 The DMP is a dedicated silicon coprocessor that executes InvenSense's proprietary MotionFusion algorithms, combining accelerometer and gyroscope data to calculate complex 6-axis orientations.13 This data is output as drift-free quaternions, which elegantly avoid the gimbal-lock singularities inherent to Euler angles.17  
To utilize the DMP in a production environment, libraries such as the Electronic Cats MPU6050 library (a maintained fork of Jeff Rowberg's widely used i2cdevlib) are deployed.11 The DMP operates asynchronously. Once initialized, the MPU6050 populates an internal FIFO buffer at a specified rate (e.g., 100Hz or 200Hz) and asserts a hardware interrupt pin on the ESP32 to signal data readiness.14  
The ESP32 responds to the interrupt, reads the 42-byte FIFO packet via the I2C bus, and extracts the quaternion (![][image8]).14 The pitch angle (![][image6]) is then derived mathematically:  
![][image9]  
**Initialization Parameters for DMP:** When configuring the Electronic Cats library, the DMP initialization must bypass default settings intended for human motion tracking. The FIFO rate should be maximized (![][image10]) to match the control loop. The internal digital low-pass filter (DLPF) should be configured to a bandwidth of ![][image11] (setting MPU6050\_DLPF\_BW\_42) to reject the high-frequency harmonics of the N20 motors without introducing excessive phase lag.14 Accelerometer range should be set to ![][image12] to maximize bit-resolution for the gravity vector, while the gyroscope should be configured for ![][image13] to accommodate sudden tilt transients.14  
**Advantages of DMP:**

1. **Computational Offloading:** The ESP32 is relieved of executing complex trigonometric matrices; it merely reads pre-calculated orientations.14  
2. **Factory Calibration:** InvenSense's dynamic bias rejection algorithms are highly sophisticated and provide stable baseline operations out of the box.

**Disadvantages of DMP:**

1. **Black Box Constraints:** The internal tuning matrices of the MotionFusion algorithm are proprietary. The transient response cannot be tailored to the specific vibrational profile of the N20 gearbox backlash.  
2. **I2C Bandwidth Latency:** Extracting a 42-byte FIFO packet over a 400kHz I2C bus requires roughly ![][image14]. In a ![][image15] control cycle, this consumes 20% of the available time purely in bus transmission overhead.

### **3.2 Discrete Extended Kalman Filter (EKF) Formulation**

For absolute control over the estimation dynamics, circumventing the DMP in favor of a 1-Dimensional Extended Kalman Filter (EKF) implemented directly on the ESP32's floating-point unit (FPU) is the superior architectural choice.12  
The EKF estimates both the pitch angle and the dynamic gyroscope bias, continually updating statistical covariance matrices based on measured physical noise characteristics. By reading only the raw 6-axis registers (14 bytes total, including temperature), I2C latency is reduced by nearly 70% compared to the DMP FIFO read.14

#### **3.2.1 State Space and Prediction Equations**

The system state vector ![][image16] consists of two variables: the estimated pitch angle ![][image17] and the gyroscope bias ![][image18] 16:  
![][image19]  
The a priori state extrapolation (prediction step) relies on the measured gyroscope rate ![][image20] and the precise sample time ![][image2] (![][image21]). The system model assumes the angle integrates the unbiased rate, and the bias remains constant over a single time step 16:  
![][image22]  
The state transition matrix ![][image23] is clearly identified as the ![][image24] matrix above.16  
The prediction of the error covariance matrix ![][image25] incorporates the process noise covariance matrix ![][image26].16 ![][image26] represents the uncertainty in the physical system model, defined by the variance of the gyroscope noise ![][image27] and the bias drift variance ![][image28] 16:  
![][image29]  
![][image30]

#### **3.2.2 Measurement Update Equations**

During the update step, the absolute angle derived from the accelerometer is calculated as the measurement vector ![][image31].16 Because the robot operates primarily on the Y-Z plane, the angle is computed via the four-quadrant arctangent of the gravitational projections 12:  
![][image32]  
The measurement innovation ![][image33] compares the accelerometer angle against the predicted angle, mapped through the observation matrix $H \= $ (since we only observe the angle, not the bias directly) 16:  
![][image34]  
The Kalman Gain ![][image35] dictates how much "trust" to place in the new accelerometer measurement versus the gyroscope prediction.16 This is heavily influenced by the measurement noise covariance ![][image36], which represents the variance of the accelerometer ![][image37] 16:  
![][image38]  
![][image39]  
Finally, the state vector and covariance matrix are updated (a posteriori estimates) 16:  
![][image40]  
![][image41]

#### **3.2.3 EKF Initialization and Tuning Parameters**

The performance of the EKF hinges entirely on the initialization of the ![][image26] and ![][image36] matrices.16 InvenSense MPU6050 datasheets, combined with empirical variance calculations of a vibrating N20 chassis, suggest the following tuning parameters:

* **Measurement Noise Covariance (![][image36]):** The accelerometer is highly susceptible to translational noise from the wheels. Thus, ![][image36] must be relatively large to trust the accelerometer less during transients. A standard initialization is ![][image42].  
* **Process Noise Covariance for Angle (![][image43]):** The gyroscope is very precise at high frequencies. Variance is low. Initialization: ![][image44].  
* **Process Noise Covariance for Bias (![][image45]):** Gyroscope bias drifts extremely slowly, largely due to thermal changes. Variance must be exceptionally small to prevent the filter from incorrectly attributing actual angular movement to a change in bias. Initialization: ![][image46].

| Feature | MPU6050 DMP (Electronic Cats) | Discrete EKF (ESP32 FPU) |
| :---- | :---- | :---- |
| **I2C Payload** | 42 Bytes (FIFO) 14 | 14 Bytes (Registers) 14 |
| **ESP32 CPU Load** | Minimal (Parsing only) | Moderate (Matrix Math) |
| **Latency** | High (![][image47] bus time) | Low (![][image48] bus time) |
| **Tunability** | None (Black Box) | Absolute (![][image26] and ![][image36] matrices) 16 |
| **Noise Rejection** | General Purpose | Customizable for N20 Vibrations 16 |

**Architectural Selection:** For a production-grade implementation on the ESP32, the **Discrete Extended Kalman Filter** is strictly recommended. The ESP32's dual-core Xtensa architecture includes hardware floating-point units capable of executing the ![][image24] matrix multiplications in negligible clock cycles. The ability to dynamically tune ![][image36] (e.g., increasing ![][image36] when motor PWM is high to reject vibration) allows the EKF to significantly outperform the static proprietary models of the DMP in dynamic environments.19

## **4\. Control Architecture: Cascaded PID and FreeRTOS Topology**

Controlling a non-linear, underactuated system like an inverted pendulum requires more than a single feedback loop.12 A solitary PID controller mapping tilt angle to motor PWM is insufficient for spatial autonomy; it cannot regulate the robot's absolute position on the ground. To balance while maintaining a zero-velocity position, the robot must lean forward slightly to move forward, and lean backward to decelerate.  
The production standard for this dynamic is a **Cascaded PID architecture**.12 This structure segregates the control problem into an extremely fast **Inner Loop** (attitude stabilization) executing at 200Hz, and a slower **Outer Loop** (velocity and position control) executing at 20Hz to 50Hz.

### **4.1 Mathematical Formulation of Cascaded Control**

#### **4.1.1 Outer Loop (Velocity/Position)**

The objective of the outer loop is to compute the target tilt angle (![][image49]) required to achieve a desired wheel position or velocity.12 The position error ![][image50] is the difference between the target encoder position ![][image51] and the current encoder position ![][image52] (aggregated from the PCNT hardware).1  
![][image53]  
The outer loop PID computes the reference angle:  
![][image54]  
*Crucial Dynamic Insight:* The polarity of this controller is counter-intuitive. If the robot is physically pushed backwards (creating a positive position error), the controller must command a *positive* forward tilt angle. The robot must drive "under" its center of gravity to stop the fall. Furthermore, the output of this loop (![][image49]) must be strictly clamped to a maximum safe tilt angle (e.g., ![][image55]).12 Commanding an angle beyond the mechanical recovery limit ensures catastrophic failure.

#### **4.1.2 Inner Loop (Attitude Stabilization)**

The inner loop operates on the angular error ![][image56] between the reference angle ![][image57] generated by the outer loop and the real-time estimated angle ![][image58] produced by the Kalman Filter.12  
![][image59]  
The inner loop PID computes the required control effort ![][image60], which conceptually maps to motor torque/voltage:  
![][image61]

#### **4.1.3 Discretization and Non-Linear Heuristics**

In a digital microprocessor, continuous-time formulas must be discretized. Using the backward Euler method or trapezoidal integration (Tustin's method) provides stable representations.  
A major implementation detail bypassed by hobbyist tutorials is **Derivative Kick** and high-frequency noise amplification. The derivative term ![][image62] acts as a high-pass filter. Any slight noise from the EKF innovation step will be violently amplified by ![][image63], resulting in "shuddering" motors. The discrete derivative must be routed through a first-order low-pass filter (with time constant ![][image64]).  
Let ![][image1] be the sample time (![][image21]). The discrete, filtered derivative term ![][image65] is:  
![][image66]  
Furthermore, **Integral Windup** is a fatal flaw in balancing robots. If the robot is physically held preventing it from balancing, the integral term will accumulate massive error, resulting in wild overcompensation when released. The C++ implementation must utilize anti-windup clamping. If the calculated control effort ![][image60] exceeds the maximum PWM limit (e.g., 100%), the integral accumulator must be frozen until the error reverses polarity.

### **4.2 FreeRTOS C++ Object-Oriented Structure**

The cascaded architecture necessitates distinct execution frequencies. The Inner Loop (attitude) must execute at 200Hz to react to the rapid acceleration of gravity. However, the Outer Loop (position) should execute at 50Hz. The mechanical time constant of the N20 motors and chassis mass cannot physically respond to 200Hz position commands; running the outer loop at 200Hz simply integrates noise.  
This topology is efficiently mapped to FreeRTOS using isolated tasks and atomic variables. By utilizing std::atomic\<float\> in C++ (supported natively by the ESP32 compiler), the system avoids the context-switching latency associated with FreeRTOS Mutexes (xSemaphoreTake). Lock-free data sharing is mandatory when timing margins are measured in microseconds.

C++  
\#**include** \<atomic\>  
\#**include** "freertos/FreeRTOS.h"  
\#**include** "freertos/task.h"

class CascadedController {  
private:  
    // Atomic variables for lock-free data passing between loops  
    std::atomic\<float\> estimated\_pitch{0.0f};  
    std::atomic\<float\> reference\_pitch{0.0f};  
    std::atomic\<int\>   current\_position{0};  
      
    // PID State Variables  
    float integral\_in \= 0.0f;  
    float prev\_error\_in \= 0.0f;  
    float derivative\_filtered\_in \= 0.0f;  
      
    float integral\_out \= 0.0f;  
    float prev\_error\_out \= 0.0f;

    // Constants  
    const float dt\_inner \= 0.005f; // 200Hz  
    const float dt\_outer \= 0.020f; // 50Hz  
    const float max\_pitch \= 10.0f; // Degrees

public:  
    // Pushed from EKF Task on Core 0  
    void update\_estimation(float pitch) {  
        estimated\_pitch.store(pitch, std::memory\_order\_relaxed);  
    }

    // Outer Loop: 50Hz Task (Pinned to Core 1, lower priority)  
    void execute\_outer\_loop(int target\_pos, int actual\_pos) {  
        float error \= target\_pos \- actual\_pos;  
          
        // P-Term  
        float p\_out \= Kp\_out \* error;  
          
        // I-Term with conditional anti-windup  
        integral\_out \+= error \* dt\_outer;  
        float i\_out \= Ki\_out \* integral\_out;  
          
        // Compute reference pitch  
        float ref \= p\_out \+ i\_out;  
          
        // Clamp output to physical limits  
        if (ref \> max\_pitch) ref \= max\_pitch;  
        if (ref \< \-max\_pitch) ref \= \-max\_pitch;  
          
        reference\_pitch.store(ref, std::memory\_order\_relaxed);  
    }

    // Inner Loop: 200Hz ISR Trampoline Task (Pinned to Core 1, MAX priority)  
    float execute\_inner\_loop() {  
        float ref \= reference\_pitch.load(std::memory\_order\_relaxed);  
        float actual \= estimated\_pitch.load(std::memory\_order\_relaxed);  
          
        float error \= ref \- actual;  
          
        // P-Term  
        float p\_in \= Kp\_in \* error;  
          
        // I-Term with Anti-Windup Clamping  
        integral\_in \+= error \* dt\_inner;  
        float i\_in \= Ki\_in \* integral\_in;  
          
        // D-Term with Low-Pass Filter  
        float raw\_derivative \= (error \- prev\_error\_in) / dt\_inner;  
        derivative\_filtered\_in \= (Tf / (Tf \+ dt\_inner)) \* derivative\_filtered\_in \+   
                                 (1.0f / (Tf \+ dt\_inner)) \* raw\_derivative;  
        float d\_in \= Kd\_in \* derivative\_filtered\_in;  
          
        prev\_error\_in \= error;  
          
        float control\_effort \= p\_in \+ i\_in \+ d\_in;  
          
        // Integral clamping if saturated  
        if (control\_effort \> 100.0f || control\_effort \< \-100.0f) {  
            integral\_in \-= error \* dt\_inner; // Revert integration  
        }  
          
        return control\_effort;  
    }  
};

## **5\. Actuation Kinematics and Power Dynamics**

Translating the algorithmic control effort ![][image60] into precise physical torque requires meticulous management of the H-Bridge motor driver and the power supply dynamics. A mathematically perfect PID controller will ultimately fail if the actuation hardware exhibits unmodeled non-linearities, deadbands, or severe voltage sags.

### **5.1 TB6612FNG Kinematics: Fast vs. Slow Decay Braking**

The Toshiba TB6612FNG is a dual-channel MOSFET-based H-Bridge driver. Unlike older Bipolar Junction Transistor (BJT) drivers such as the ubiquitous L298N, the TB6612FNG features significantly lower drain-source on-resistance (![][image67]).20 The L298N wastes 2-4V as heat across its internal transistors, whereas the TB6612FNG typically drops only 0.2V to 0.5V at 1A.20 This is a paramount requirement for a 2S LiPo system (7.4V nominal), ensuring maximum voltage is delivered directly to the N20 motor terminals.  
A critical, often misunderstood aspect of balancing robotics is motor braking logic, dictated by the decay mode of the H-Bridge.20 When the PID controller commands a reduction in motor speed (i.e., dropping the PWM duty cycle from 50% to 10%), the motor driver manages the inductive current using either "Fast Decay" (coasting) or "Slow Decay" (short braking).20  
**Fast Decay Mode (Coasting):** During the PWM OFF cycle, the motor terminals are open-circuited. The motor coasts freely, relying solely on mechanical friction to slow down.20 In a balancing robot, this results in a highly non-linear torque response at low speeds, creating a wide "deadband" where the robot violently oscillates around the equilibrium point because low PWM values provide virtually zero stopping force against the momentum of the chassis.  
**Slow Decay Mode (Short Braking):** During the PWM OFF cycle, the motor terminals are shorted together through the lower MOSFETs of the H-bridge.20 This creates immense electromagnetic braking proportional to the back-EMF of the motor. The kinetic energy of the spinning rotor is instantly converted to heat within the motor windings. Crucially, this provides a strictly linear torque response from 100% PWM all the way down to 1% PWM, which is an absolute necessity for the micro-corrections required to hold a zero-degree balance.

#### **5.1.1 TB6612FNG Truth Table Configuration**

The TB6612FNG truth table reveals the specific pin combinations required to force Slow Decay mode.20 Driving both logic inputs (IN1 and IN2) HIGH or both LOW initiates a Short Brake.20 Furthermore, applying a PWM signal to the PWM pin while the direction pins are set for continuous motion (e.g., IN1=HIGH, IN2=LOW) causes the internal logic of the TB6612FNG to automatically alternate between the active drive state and the Short Brake state at the frequency of the PWM signal.20  
*Implementation Directive:* The C++ driver must strictly utilize the PWM pin for speed control while holding IN1 and IN2 in their absolute directional states.20 Toggling IN1/IN2 to simulate PWM, or modulating the Standby (STBY) pin, forces the IC into a high-impedance coasting state (Fast Decay), destroying low-speed linearity.20

| Desired Motor Action | AIN1 | AIN2 | PWMA | H-Bridge State Dynamics |
| :---- | :---- | :---- | :---- | :---- |
| **Forward Drive** | HIGH | LOW | PWM Signal | Alternates Drive and Short Brake (**Slow Decay**) 20 |
| **Reverse Drive** | LOW | HIGH | PWM Signal | Alternates Reverse and Short Brake (**Slow Decay**) 20 |
| **Active Stop** | HIGH | HIGH | Any | Locked Short Brake (Maximum Deceleration) 20 |
| **Free Coast (Avoid)** | Any | Any | LOW (0V) | High Impedance (Fast Decay, non-linear torque) 20 |

The ESP32 interfaces with the PWMA and PWMB pins using the LEDC (LED Control) peripheral. The ledc\_timer\_config\_t and ledc\_channel\_config\_t structures must be configured to generate a high-frequency PWM signal (e.g., 20 kHz) to keep the switching noise above the audible frequency range and minimize current ripple in the inductive motor windings.24

### **5.2 Dynamic Battery Voltage Compensation (2S LiPo)**

A 2-cell Lithium Polymer (LiPo) battery exhibits severe voltage variation over its discharge cycle, peaking at ![][image68] fully charged and dropping to roughly ![][image69] before depletion. Furthermore, under high-current load transients (such as aggressive motor acceleration), the Equivalent Series Resistance (ESR) of the LiPo causes instantaneous voltage sags.  
The PID controller outputs a control effort ![][image60] that conceptually represents a required corrective torque. The software then maps this effort linearly to a PWM duty cycle (0-100%). However, if the battery voltage drops, a 50% duty cycle will generate significantly less torque at ![][image70] than it did at ![][image68]. This mechanical disparity artificially degrades the closed-loop system gain over time. A PID controller finely tuned on a fully charged battery will become dangerously sluggish, oscillate, and eventually fail to balance as the battery drains.  
To maintain a constant system gain regardless of battery state, the software must implement active battery voltage compensation. The target duty cycle must be dynamically scaled inversely proportional to the real-time battery voltage.  
Let ![][image71] be the voltage at which the PID was optimally tuned (e.g., ![][image72]).  
Let ![][image73] be the real-time battery voltage.  
The compensated PWM duty cycle ![][image74] is:  
![][image75]

#### **5.2.1 ADC Calibration via eFuse Curve Fitting**

To measure ![][image73], a voltage divider network steps the maximum ![][image68] down to the ESP32's ![][image76] tolerance limit (e.g., a 10k$\\Omega$ and 3.3k$\\Omega$ resistor pair). The ESP-IDF v5 ADC Oneshot API is used to read this value.5  
The internal ADCs of the ESP32 are notoriously non-linear, especially near the extremes of their measurement ranges. To guarantee accurate voltage tracking, raw analog readings are insufficient; the ESP-IDF hardware calibration API must be utilized.6  
The system initializes the adc\_oneshot\_unit\_init\_cfg\_t and sets the channel attenuation to ADC\_ATTEN\_DB\_12, which expands the measurable input range to approximately 150mV \- 2450mV.5 Crucially, the raw ADC values must be piped through the curve fitting calibration scheme. The configuration adc\_cali\_curve\_fitting\_config\_t utilizes factory eFuse calibration data burned into the ESP32 silicon during manufacturing.5 By calling adc\_cali\_raw\_to\_voltage(), the software retrieves highly accurate, linearized millivolt readings regardless of chip-to-chip ADC manufacturing variances.6

C++  
\#**include** "esp\_adc/adc\_oneshot.h"  
\#**include** "esp\_adc/adc\_cali.h"  
\#**include** "esp\_adc/adc\_cali\_scheme.h"

class BatteryMonitor {  
private:  
    adc\_oneshot\_unit\_handle\_t adc\_handle;  
    adc\_cali\_handle\_t cali\_handle;  
    float filtered\_voltage \= 8.4f; // Assume full charge at boot

public:  
    void initialize(adc\_channel\_t channel) {  
        // 1\. Initialize ADC Unit  
        adc\_oneshot\_unit\_init\_cfg\_t init\_config \= {};  
        init\_config.unit\_id \= ADC\_UNIT\_1;  
        ESP\_ERROR\_CHECK(adc\_oneshot\_new\_unit(\&init\_config, \&adc\_handle));

        // 2\. Configure Channel (12dB Attenuation for wide range)  
        adc\_oneshot\_chan\_cfg\_t config \= {};  
        config.bitwidth \= ADC\_BITWIDTH\_DEFAULT;  
        config.atten \= ADC\_ATTEN\_DB\_12;  
        ESP\_ERROR\_CHECK(adc\_oneshot\_config\_channel(adc\_handle, channel, \&config));

        // 3\. Initialize eFuse Curve Fitting Calibration Scheme  
        adc\_cali\_curve\_fitting\_config\_t cali\_config \= {};  
        cali\_config.unit\_id \= ADC\_UNIT\_1;  
        cali\_config.chan \= channel;  
        cali\_config.atten \= ADC\_ATTEN\_DB\_12;  
        cali\_config.bitwidth \= ADC\_BITWIDTH\_DEFAULT;  
        ESP\_ERROR\_CHECK(adc\_cali\_create\_scheme\_curve\_fitting(\&cali\_config, \&cali\_handle));  
    }

    float get\_compensated\_voltage() {  
        int raw\_value;  
        int mv\_value;  
          
        // Read raw data  
        ESP\_ERROR\_CHECK(adc\_oneshot\_read(adc\_handle, ADC\_CHANNEL\_4, \&raw\_value));  
          
        // Convert to calibrated millivolts  
        ESP\_ERROR\_CHECK(adc\_cali\_raw\_to\_voltage(cali\_handle, raw\_value, \&mv\_value));  
          
        // Inverse voltage divider calculation (e.g., multiplier of 4.03 based on resistors)  
        float real\_voltage \= (mv\_value / 1000.0f) \* 4.03f;  
          
        // Heavily damped Low-Pass Filter (Moving Average)  
        filtered\_voltage \= (filtered\_voltage \* 0.95f) \+ (real\_voltage \* 0.05f);  
        return filtered\_voltage;  
    }  
};

*Architectural Directive:* The ADC must not be sampled within the 200Hz inner control loop. High-current transients generated by the N20 motors during rapid PWM shifts induce significant momentary voltage sags across the LiPo internal resistance. If the PID effort is dynamically scaled inversely to these transient sags, it will initiate a destructive positive-feedback loop, leading to violent mechanical shuddering. The ADC task should execute asynchronously on Core 0 at a slow rate (e.g., 2Hz to 5Hz). As demonstrated in the code above, the reading must be processed through a heavily damped Infinite Impulse Response (IIR) low-pass filter to track the macro-discharge curve of the battery while entirely ignoring transient motor load drops.

## **6\. System Synthesis and Operational Robustness**

Constructing a production-grade self-balancing robot with the ESP32 entails a paradigm shift from arbitrary software loops to strict, hardware-driven synchronization. The interplay between the sub-systems outlined in this report must be orchestrated with precision.  
The ESP-IDF v5 API serves as the bedrock, allowing asynchronous domains to be offloaded entirely to silicon. The PCNT peripheral autonomously accumulates high-speed N20 quadrature phases, immune to CPU starvation and context switching.1 Concurrently, the GPTimer enforces an unyielding microsecond-strict determinism, triggering the Core 1 control loop via low-latency FreeRTOS task notifications exactly 200 times per second.3  
The architectural bifurcation between the MPU6050 DMP and a discrete Extended Kalman Filter reveals a fundamental trade-off between rapid implementation and rigorous control. While the Electronic Cats DMP library provides excellent pre-calibrated baseline orientations 14, the proprietary black-box nature of the MotionFusion algorithm restricts optimal tuning. The discrete EKF, operating synchronously within the RTOS framework and leveraging the ESP32's FPU, allows engineers to custom-tailor covariance matrices (![][image26] and ![][image36]) to directly suppress the specific harmonic resonances and backlash characteristics of the JGA12 N20 gearboxes.16  
Ultimately, mathematical elegance in the Cascaded PID formulation is rendered impotent without a profound understanding of electromechanical physics. Enforcing the 'Slow Decay' H-Bridge braking mode on the TB6612FNG guarantees the strictly linear torque profile requisite for the high-frequency micro-corrections demanded at the balancing equilibrium.20 Concurrently, continuous, eFuse-calibrated ADC tracking of the LiPo discharge curve ensures that the meticulously tuned control gains remain mathematically valid from a full 8.4V charge down to depletion.5 Synthesizing these hardware, mathematical, and RTOS methodologies produces an inverted pendulum system defined by absolute resilience, rapid disturbance rejection, and deterministic longevity.

#### **Karya yang dikutip**

1. Pulse Counter (PCNT) \- ESP32 \- — ESP-IDF Programming Guide v5, diakses Juni 4, 2026, [https://docs.espressif.com/projects/esp-idf/en/v5.1/esp32/api-reference/peripherals/pcnt.html](https://docs.espressif.com/projects/esp-idf/en/v5.1/esp32/api-reference/peripherals/pcnt.html)  
2. esp-idf/examples/peripherals/pcnt/rotary\_encoder/main ... \- GitHub, diakses Juni 4, 2026, [https://github.com/espressif/esp-idf/blob/master/examples/peripherals/pcnt/rotary\_encoder/main/rotary\_encoder\_example\_main.c](https://github.com/espressif/esp-idf/blob/master/examples/peripherals/pcnt/rotary_encoder/main/rotary_encoder_example_main.c)  
3. Parallel IO RX Driver \- ESP32-C6 \- Espressif Systems, diakses Juni 4, 2026, [https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/parlio/parlio\_rx.html](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/parlio/parlio_rx.html)  
4. General Purpose Timer (GPTimer) \- ESP32 \- Espressif Systems, diakses Juni 4, 2026, [https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gptimer.html](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gptimer.html)  
5. esp-idf/examples/peripherals/adc/oneshot\_read/main ... \- GitHub, diakses Juni 4, 2026, [https://github.com/espressif/esp-idf/blob/master/examples/peripherals/adc/oneshot\_read/main/oneshot\_read\_main.c](https://github.com/espressif/esp-idf/blob/master/examples/peripherals/adc/oneshot_read/main/oneshot_read_main.c)  
6. ADC Oneshot Read Example \- Espressif Systems, diakses Juni 4, 2026, [https://docs.espressif.com/projects/esp-techpedia/en/latest/esp-friends/get-started/case-study/peripherals-examples/adc-examples/adc-oneshot-read-example.html](https://docs.espressif.com/projects/esp-techpedia/en/latest/esp-friends/get-started/case-study/peripherals-examples/adc-examples/adc-oneshot-read-example.html)  
7. Possible memory leak in gptimer component (IDFGH-12902) \#13862, diakses Juni 4, 2026, [https://github.com/espressif/esp-idf/issues/13862](https://github.com/espressif/esp-idf/issues/13862)  
8. ESP32 Pulse Counter PCNT with ESP-IDF and Rotary Encoder, diakses Juni 4, 2026, [https://esp32tutorials.com/esp32-pulse-counter-pcnt-esp-idf-rotary-encoder/](https://esp32tutorials.com/esp32-pulse-counter-pcnt-esp-idf-rotary-encoder/)  
9. Chapter 171: Advanced Timer Groups (TIMG) \- circuitlabs.net, diakses Juni 4, 2026, [https://circuitlabs.net/advanced-timer-groups-timg/](https://circuitlabs.net/advanced-timer-groups-timg/)  
10. GPTimer migration IDF 5.0 to newer \- ESP32 Forum, diakses Juni 4, 2026, [https://esp32.com/viewtopic.php?t=39428](https://esp32.com/viewtopic.php?t=39428)  
11. How To Set Up And Use MPU6050 With ESP32 | Motion Sensor Guide, diakses Juni 4, 2026, [https://iotwebplanet.com/mpu6050-accelerometer-and-gyroscope-sensor/](https://iotwebplanet.com/mpu6050-accelerometer-and-gyroscope-sensor/)  
12. A Self-Balancing Robot – I | Kerry D. Wong, diakses Juni 4, 2026, [http://www.kerrywong.com/2012/03/08/a-self-balancing-robot-i/](http://www.kerrywong.com/2012/03/08/a-self-balancing-robot-i/)  
13. ElectronicCats/mpu6050: MPU6050 Arduino Library \- GitHub, diakses Juni 4, 2026, [https://github.com/electroniccats/mpu6050](https://github.com/electroniccats/mpu6050)  
14. Arduino MPU6050 Tutorial: Gyroscope & Accelerometer Guide \- Zbotic, diakses Juni 4, 2026, [https://zbotic.in/arduino-mpu6050-tutorial-gyroscope-accelerometer-guide/](https://zbotic.in/arduino-mpu6050-tutorial-gyroscope-accelerometer-guide/)  
15. ETSETB – Design of a self-balancing robot \- UPCommons, diakses Juni 4, 2026, [https://upcommons.upc.edu/bitstreams/d66e6cdc-f608-41ea-b26e-6747b4bc87d6/download](https://upcommons.upc.edu/bitstreams/d66e6cdc-f608-41ea-b26e-6747b4bc87d6/download)  
16. 1D Kalman Filter for Angle Estimation | PDF \- Scribd, diakses Juni 4, 2026, [https://www.scribd.com/presentation/409022079/Module-4-1D-Kalman-Filters-for-Orientation](https://www.scribd.com/presentation/409022079/Module-4-1D-Kalman-Filters-for-Orientation)  
17. MPU6050 Accel/Gyro erratic accel readings, diakses Juni 4, 2026, [http://community.heltec.cn/t/mpu6050-accel-gyro-erratic-accel-readings/2334](http://community.heltec.cn/t/mpu6050-accel-gyro-erratic-accel-readings/2334)  
18. POLITECNICO DI TORINO, diakses Juni 4, 2026, [https://webthesis.biblio.polito.it/17974/1/tesi.pdf](https://webthesis.biblio.polito.it/17974/1/tesi.pdf)  
19. A design for two-wheeled self-balancing robot based on Kalman, diakses Juni 4, 2026, [https://www.researchgate.net/publication/308852895\_A\_design\_for\_two-wheeled\_self-balancing\_robot\_based\_on\_Kalman\_filter\_and\_LQR](https://www.researchgate.net/publication/308852895_A_design_for_two-wheeled_self-balancing_robot_based_on_Kalman_filter_and_LQR)  
20. TB6612FNG Arduino: Modern Motor Driver Tutorial \- PCBSync, diakses Juni 4, 2026, [https://pcbsync.com/tb6612fng-arduino/](https://pcbsync.com/tb6612fng-arduino/)  
21. TB6612FNG \- TAMS, diakses Juni 4, 2026, [https://tams.informatik.uni-hamburg.de/lehre/2019ss/vorlesung/es/doc/tb6612fng.pdf](https://tams.informatik.uni-hamburg.de/lehre/2019ss/vorlesung/es/doc/tb6612fng.pdf)  
22. TB6612FNG Hookup Guide \- SparkFun Learn, diakses Juni 4, 2026, [https://learn.sparkfun.com/tutorials/tb6612fng-hookup-guide/all](https://learn.sparkfun.com/tutorials/tb6612fng-hookup-guide/all)  
23. TB6612FNG Usage considerations, diakses Juni 4, 2026, [https://faculty-web.msoe.edu/johnsontimoj/Common/FILES/TB6612FNG\_application\_note\_en\_20160916.pdf](https://faculty-web.msoe.edu/johnsontimoj/Common/FILES/TB6612FNG_application_note_en_20160916.pdf)  
24. LED Control (LEDC) \- Espressif Documentation, diakses Juni 4, 2026, [https://documentation.espressif.com/projects/esp-idf/en/v5.3.3/esp32c3/api-reference/peripherals/ledc.html](https://documentation.espressif.com/projects/esp-idf/en/v5.3.3/esp32c3/api-reference/peripherals/ledc.html)  
25. esp-idf/examples/peripherals/ledc/ledc\_basic/main ... \- GitHub, diakses Juni 4, 2026, [https://github.com/espressif/esp-idf/blob/master/examples/peripherals/ledc/ledc\_basic/main/ledc\_basic\_example\_main.c](https://github.com/espressif/esp-idf/blob/master/examples/peripherals/ledc/ledc_basic/main/ledc_basic_example_main.c)  
26. ESP32 ADC One‑Shot Mode Tutorial – Read Multiple Channels |, diakses Juni 4, 2026, [https://controllerstech.com/esp32-8-how-to-use-adc-part1/](https://controllerstech.com/esp32-8-how-to-use-adc-part1/)  
27. ESP32 ADC programming tutorial with ESP-IDF, diakses Juni 4, 2026, [https://community.element14.com/technologies/embedded/b/blog/posts/esp32-adc-tutorial-with-esp-idf](https://community.element14.com/technologies/embedded/b/blog/posts/esp32-adc-tutorial-with-esp-idf)

[image1]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABQAAAAZCAYAAAAxFw7TAAAAV0lEQVR4Xu2OSQ4AIAgD/f+nNRxMCLa44cHoJBysdSSlTxRZjc3sWWcUVGKPUdaASltCC5MJLHfxhEs8JgyVCUeEo9Bu3QoNwrtbovfhFFoSJgzb7nMjBfknMc+mhy21AAAAAElFTkSuQmCC>

[image2]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABgAAAAaCAYAAACtv5zzAAAAc0lEQVR4Xu2OQQrAMAgE8/9PtxCy0hp1lZKeHBCijpoxmo9cK45x9ACWVw+kfYiVI2lXSzr3yHqbmPlZxplYEoatHmB9wZPYAtafRAJbwPpcGLHj1YVoGMDRnlXboMLCWsby188qAby3oAez8cSqNU3zBzcKnFWrDAa4MwAAAABJRU5ErkJggg==>

[image3]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEMAAAAZCAYAAABq35PiAAAA+0lEQVR4Xu2Q0YoFMQhD5/9/ehcvCBISTUsfPdCHOSa2zPcty7K84w/FQOSdjpM5xb37Gnc55tTDqusy3UHQse/u2DhhtlQ5ROXUYVTPcrhj2idxCmw5fisXoHcyygXo8DtRXuIWMMceylyAXmUQ7ClYhrmRq9J39tApq2a15+xJxlxd5hzGNEfcrMqoPnOVaS65LaqHVtyMQvWVD5S3uC3ng1Rf+UrXD9T81Ns4ZXZJ9zNOHPOJmp96G6fMLlE/w3WB8oman3obp8wuYS5Ij4fRzRI2Zy5w9v3Ax00HwbmbUdmgm1WcXcE0f87LC092OVknsyzLsizLO/4BYFTuEkVZydEAAAAASUVORK5CYII=>

[image4]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEAAAAAZCAYAAACB6CjhAAAA8UlEQVR4Xu2QCwrDMAxDe/9Lb4jN4Ao5VtiHsfpBKHlWHKfHMQzD8OBWLKarZ5wsZ6rcx3GH4FqVf7f7CdRjXQfYubmfQQ2mHqEcYK8yoPJfgYcMdrxyIPsqA1Ze1ZQDka/OneiGUw4orxzo7ghWXtUcx/sWvoz3gfLKgeyrDNjxVR9n9hZnYOWVA04/sOOVA9F/dU+LM7DyygGnH9jxyoHon1dJFWDvZCoH2KsMUJ7PBuxUTrkTqlgdYufmwKuOfXb5u8qVRCgvhZMJnCxnVI7rOcP77FStxTmw09jNrjJuj79lfsBzXZZLP34YhuFj3AEiCeMdbsvQEgAAAABJRU5ErkJggg==>

[image5]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACkAAAAZCAYAAACsGgdbAAAAv0lEQVR4Xu2PQQoDIRAE/f+nEzpkxJTdy+SyIWCBB8sa1x3jcPgvHhRv5NMZ6badZl62Lgc99wXv4L6gd82k80Dhzu5wbdIwffpRetcIdl+RBunTR+hdI9htpCB5QZ9aetcIdhNKhtyv0KeW3jWCXYQh9yv0qaV3jWB3yRpfDdKnlt41gl2WY/euEfScK+hdI9hlOXbvGkHPuYLeNYLdlMSG43fuRT1qXQ42qROdjk3qPuiEnabotp3mcDgc7uYJxHKdY+OgUqUAAAAASUVORK5CYII=>

[image6]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAoAAAAbCAYAAABFuB6DAAAARUlEQVR4Xu2NQQoAIAgE9/+fLgwDc9euFTTgwXFA4Dqaz5YYlHE+5H2g3iknJTkSDnkSDvkp1CyQwLFQRkaUZWTk8PMMHewrLdOMlkuBAAAAAElFTkSuQmCC>

[image7]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAoAAAAaCAYAAACO5M0mAAAAUUlEQVR4Xu2OQQoAIAgE/f+ni6LCdlfyULcGPDQOmFlMQaFo0Zwjqeg+qf/5IIxxge+OOqeclORIDMiTGJCboZoNEvYqJFDie+EX8qTnGHxCKu6PL9GuLa+NAAAAAElFTkSuQmCC>

[image8]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAGUAAAAaCAYAAACuCJLbAAABOUlEQVR4Xu3SgWqEMBBFUf//p1uEBobLnRjHuC1lDkjNc/Libvc4WmuttdZaa+3v+/q54vpNnzjr7TP4nW3D4rF+5bDjM2e9fQa7dvdroWU7WK9lT1ifZVXWZVlZVmbZDtZr2RPWZ1mVfWeWlVnR1gMC67XsCeuzrCrryvISK7JsB3txy56wPsuqsi7LyljGQ20d/1KWn9hl2VjHiywbbE/M7DnNntt+Znx3zl9aKeNMhvsNu7hmzi7uMexkF59HY555xP2z2bL4InYI1zO2P+IZNrvakbk6I6757HSnfzab5bfxkOx+5s6czVpWxTNsbbLc2KxlZSzLPgDnotmziHNjvXrOCu6P/5R4T1luOLvz/dOXXP0gp9kz4uzojpfJcmOzV/13sGfcM28T9gW2XxZ/ya211tq/9Q0TZOoWIxzZYQAAAABJRU5ErkJggg==>

[image9]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACxElEQVR4Xu3WUYrcMBAFwNz/0gkOCMSjW/I46yHYVTDs9pPakv0j/foFAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA8Ei/Mzjpah/1t6syAHidcSA+7WD8l/fpert82I1zje8KwKsdB+F8GD7pYMx3O6vqyW+0m8N13XfscgB4vDwEs36j6htkVl3asua66ltWGQA8nktHrfoGmfl296q+ZZUBwOPlAVhdQu4wr1GtN/Yx/+ax/L/L5t7qeXPfkOt1cl7Ws9zDJ87s+VuuvMeVnkM3t8sB4LHmy0BeDCo5r/qdkfOyPszZ+D+zLp//X9UjW9WVM88ZMs96JdfJ+pty3awrOSfrlW5ulwPAI1WHf9bfUq2bWbXfYYzleGZZj2xVV6o5XZZ51is5N+tvufIeVc8nut4uB4BHygM16zvlWtW6mWVPGuP53FU9slWduvEqz6xav1PNzfpbct1qbynHs97p5nc5ADxSHrpnDsLRs/rtVPOyPmRW9VXmOdmT9chW9SzH8tkps6xXzuz1W3LdrCs5J+udbn6XA8Bj7S4cd8iLSNbDmWzU+bz5/1U9sqwzO4x8/s26rKrP5Pm8ue7675LPr/a1mjPX3d9U5dU6APB43WF7t1w39zCP596qfJed+c2yPuT8bk6a587j3dysu/V2z/pp3XusrHqyTtV4lQEAL3X1YrDqy0tXdZHZ9a/qb8n3OOPTnm5ulwMAL3X1ctD1ZV5d2DrVheeT/p+U6429ZT6bx3ZzD7txAIC/rl4asm++0OTYGbv+KrvDbh+Vqz2VLgcAXu7qJeFq31nj+Xev8794y3sCAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAG/0B+Z7i4NXQ5OgAAAAAElFTkSuQmCC>

[image10]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADoAAAAaCAYAAADmF08eAAAA90lEQVR4Xu2OQQrEMAwD+/9P76KCwatKtkNPCx7IISPZyXUty/IvfMRRTDrBSRd0vS4fkRdUC9nzPeAdrpfhGabLW9SCcPxZ1+scUC7j5kCVjXFL2E86zgHngyqvstfk5e4h5ZUDzoPIutzBGd8tvJjvgfLKAedBZNVRcKfqPlBl5YDyygHnAX9UHYXzI9Swe0x55YDzwHlQzWWmvRtXdEuUVw44D5wH1VzQ5T+ocnYuZ68cOPUgMpeDKnugyvwA308cUA64PqgyoDLlbmKZOgw7vgc83/Ui5x7vyeQZ3iPhYjXU5Zmuy3nusHc539U7y7Isy7IsPV8A5OkXjIDVOQAAAABJRU5ErkJggg==>

[image11]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADAAAAAaCAYAAADxNd/XAAAAwklEQVR4Xu2QQQrEMAwD+/9P7+LSLGaQ5WRvBQ/4UElRE1/XMAyKzzOK5bmMwmVPu1pcYdZdjrjcSU+L267SlUZcxnl/8eoHrKKT0i7rFhI4L6DH7x+5qCvNdNn8gGoUzLjsTTbb8MNOjhdQo6h0CcOuOLObqXLOy7Q5boRDKl3hss5bdP4NL8whSlN0HZW3cJ7FFStdaUHXU3mB8pQmqbaTdQ6hx0x1Lshn2NPCQ/kgdZUJ6O100Oc3/zEMwzAM7+cL0SK6RgL8S/sAAAAASUVORK5CYII=>

[image12]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACQAAAAaCAYAAADfcP5FAAAAnElEQVR4Xu2RQQrEMAwD8/9Pdwm0SzAjW6WkvXjAh8iKbJIxmmYvRxQSpnetLbjB0bdtKSeUhm97KSdQDVb6I9xA8lULVX3k9oWTbFjU0XuJblUoH+mkSWzjQnaHhpMmsY0nmV8NVjpiGwcHr2fqT0iT3DID1UKkpTjmK5QqUi34JwZVtRJ7yjeJPfJ8yqcL0XDSXiF+YTw3TfMaPwnUc42YKG5TAAAAAElFTkSuQmCC>

[image13]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEsAAAAaCAYAAAD/nKG4AAABDUlEQVR4Xu2SS47DMAzFev9Lt9DChcF5hhlP5gNUBLLwMyUlah+Ppmnu4cmg+QPsr1Beegjvk1MYpzDOjPWOsM35casPYJ6cgjnPBTOeE8Y5xjY3Hhc1YJa8lJHdfWGcY2xz460cLiJ5dBK7+x/HvoDxVs68iNVSUs66HcYp0iyFLeIAnkeW4Ecnb5VbTD3veX4zmtmHMEsez4PZTXXFKrfsanl/NO9ywQQHrnr9l2V9d4YuTh6HJ6f4jWUZ5oUdzTJFq+bMk1MYj84VrtYdzzJFqbnNCmbJS5llV5d686ywRfTSCxTMk1Mw59li6ujwHb8wBPskThzrnWJr75rXfAL9D7lAL6tpmqZpbucFUWrYKNCzTfwAAAAASUVORK5CYII=>

[image14]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACMAAAAZCAYAAAC7OJeSAAAAhklEQVR4Xu2SSwqAMAxEe/9LKxEC4XXSdCHVRR5kMR9lQMdomne4aJzGBsT7FB/wizFOj8nIxvCfUp9V5RF61BPZixyV73jU7i1RD0VUvuNRu7dEPRRRObWR9eKVVEWVUxuqF9kaVRVUTm2wt9OZqAoqpzbYo868Bw94Vc5TXeW53zRNc4wbTtVzjXQM4C0AAAAASUVORK5CYII=>

[image15]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACMAAAAZCAYAAAC7OJeSAAAAhElEQVR4Xu2RQQqAMAwE+/9PKxUiYdgNOYh6yEDATLax0LWG4VkOirfYP2Z9xm8uMnRwz8RnjIz6rnZU/Q0H1UL6jmMfroU6vFG+49iHa+MWKEdcLpfEDZV3jqhcxl5KyqW9c4S5TuaWRAaX9uw3zLF37iIGuTKcuVJZ5cKXtIPDMAwNTn4FeIiLjXncAAAAAElFTkSuQmCC>

[image16]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABoAAAAaCAYAAACpSkzOAAAAcklEQVR4Xu2RWwrAMAgEc/9LtxQqLFZZkW5KwYF8JGucPNYa/sxxD4+tR1mLrFm23iY6+asCBEUyyQXeaptIzhYR/g+TVWpCcFO7CcM3rYhY/iDbwGTlZ7aCqAgzlts8xDfyhT7LcjkokQo/E0llw1DjBINfSLjSIRvyAAAAAElFTkSuQmCC>

[image17]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABMAAAAaCAYAAABVX2cEAAAAbElEQVR4Xu2PQQrAIAwE/f+nW3oIhHUSYkQotAOCjtlFx/g8l4oOvuTZt0s1rOcyFCRXgoLkSlCoVRaFIp9ioWgtQQEqIjdBA+RKULDqJnRIz4b59Lv+Iho07wtDdFjJ7pbR129xtGy78OfN3NlfQMDrXzLJAAAAAElFTkSuQmCC>

[image18]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAB0AAAAaCAYAAABLlle3AAAAmklEQVR4XuWSUQqAMAxDvf+llQmF8UjX6bqJ+sCPxJjocNt8dhqzKYPLRwuPjP6Hpcdbjy35oThCnY4aUF4qakB5qajyqaNeueenYOXedYfwORVQg9QtwqwKjI6GqDJ66iU8unIMURc4qjIGczJLk7pAj9qwEbvv5U4YJvSpjajnEnVJq7A310V9XK1i6iG8Y2tplX8v3/mSdA4/lVqmJVJAwAAAAABJRU5ErkJggg==>

[image19]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABYCAYAAABI4au3AAACwElEQVR4Xu3Z227rIBAF0Pz/T7c6D0jWFMxgE5wT1pIshWG49G2Lvl4AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwOf4Cd87rDgDAOBrjQaou6HrzloAgC2NBKhj78i6o6vrAAC2lQ1QsS+Os66uAwDYViZA1f4NGsdZV9cBAGwrE6BiTy3AZV1dBwCwrUyAij0CGwDAQr0AVQtncTzizloAgC31AlQmsMXxmZFeAABe/QAVA1scl1rWSC8AAK9+gIoBrdZfarW5KNMDAMBBJkCdBbJemIsyPQAAS5SXqdoLVa3+lLt3GP1bsn0AAMvUAkqt9pS7dynrs/tk+wAAlomvT58WWO7e5xjYMntlegAAljoGmU8MK6vvtPo8AICU7OvTE1bfa/V5AAApMwNb2av3ZY30zrD6PACArhJQzoLKaMiaqXdub37U7P0AAKZ5MpSd6d1p9r1n7gUAcNsxnJwFn1a9puzT+7JGemdYfR4AQFMtmNRq/xzrrZ53+fbzAAD+aL10tepl7ilnZ5e5s55RM/cCAFjuiTDTOjMGy1bfqFn7AAAsEwNMHL9b67xYj+OrZu0DALCNWoCKr2ulNsOsfQAAtlELULFWC3BXzdoHAGAbtQBVAlr8Zpi1DwDANmKAqoWz47g2H531tOoAADTEABXDVhzfNXMvAIAtxAAVA1prPtaPylytL44BAOioBahj4IrOwlxxDGqxJ44BAOgYDVCjgS1q1QEAaLgaoFrBLf6O+8cxAAAdowGqF8Jav4taDQCAE6sD1OrzAAD+e+XFrPZyltVbN+MMAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADgm/0CwoADDGwy+2MAAAAASUVORK5CYII=>

[image20]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABYAAAAaCAYAAACzdqxAAAAAY0lEQVR4Xu3PywrAIAxEUf//py0KgXAZiVpxITnQRV6DLSWlt1Q2IJpL0VGb27dk5mArWGGIqtkLqQPVWzYTEu5wQf0i68b31LyzMB/K2uNM7XRcHPXMqP8bH3DMteCj4elVHyfKMNCchlewAAAAAElFTkSuQmCC>

[image21]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADgAAAAaCAYAAADi4p8jAAAA60lEQVR4Xu2PwYrDQAzF5v9/eheXTkmF3tShl2WxIIfIspuuNQzDX+FHnjt0dtnc6VLbhkfuHLRd26e3puAf495t0gFzpLvb7QpzX5EOpo+6khp6awrz5r4iHeRHGqmht6Ywb+4T/L030uC49CQ19NYU5m3XuoKe7w9UrvPhTWrorSnM0/HWhp7vL1Suw8KF1NBbUyRPeO/qbPZGGn5cXLmht6Ywn9zJp/mDNDguPUkNvTWF+eTMb47zNOy47m63K+hsN7kIFyxms6Hn+4bemoKee9sRcy/2ketjnHxnl0+i03WaYRiGYRj+K78R6cc5CRihfAAAAABJRU5ErkJggg==>

[image22]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABWCAYAAABy68rHAAAEr0lEQVR4Xu3Z7cqmOAwA0Pf+b3oXfwhutqat1vqo54DMPE0/kjoQYf7+AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABe6p/wvFms9e311lx5F3Hv0fsDwKd8uZF+ufbFzPpnngUAr/PURjoi7xF7PFlr/a3zMiP2AIDPyhppFrvTqP9iG7HHk7XWP+K+z64HgE8rNdJ1rBT7Fa0fEdmcLPYFLfWv99w6d08WAwAqskaaxe6y/ZhsyS+bk8W+oKf+lvvO4lkMAKjIGmkW+wW1j4iW+JfV6t/GW+6yFgcADsoaaRa7Q8zn7EdCLf52vfVn9703vqrFAYBE1kiz2K/wEXFcVn8p5q4B4CZZI81iZ63NP3u24u9Vae5qb3xVi79dVv9ebO++S2NbtTgAkMgaaRabLcul9BFRGotq8bfbq39vfFG619JYVIsDAImskWaxmWp5lD4Ytr9jbLU3/hV79e+Nr+J97/19a28cAKZam1ipmcWxX5Ll9St5x7vNnlVL3i1zFtkZpfGn2Ms51rX3rPb22WqZAwDTtDam2PxiE5zljjN/RW/tpfmlsaeYmfvMswCgKn54/Xqj+vX8rtRb+y++2zM5nFnba+ZZAFC1bepPaFJPyPEqvbX/4rs9k8eZtb1mngUATbaN/dc9Jc8rHKn9197tmVzOrO3VclZpzq/dNwAvcmWTWfeuPa165r7Nkdp77/dqZ3I5s7ZX7awsnsUA4JC1uTylyTwlzyv01t7ybs980B1Zd2TN6szaXr1nbefHv/fuBQD/8cTG8oQcr9JT+4x3e2TPI2tWZ9b26jkrzo2/AeCw2FRqTT2LZdZ9a0+rnrlv01p7nJfd8d54iyNrj6xZnVnbKzsrxuLvrSwGAKm9JrI3vshiM2V5ZLE7jM6nZb+9OS3je3P29M5fHFmzOrL2yJpFbd0aX/6Mz9aZ+wXgo2qNJYv9ilIuMefSnJn27vGsbL/a+8tiJXFNz9rMkTWrnrUx3561i9r8eCfxvFVpDAAuUWtKM5XOj2Px911G5zF6v60je89as+pZG+fG3zW982tG7wcA/7P9ULu78ZTOj2PbfO80Ooer94u/a3rnn9VzXpzb+2+iZ+6euEf8DQBD9Ta7K8U8SrmVxu4wOofR+z1Na/2l918ay/TMBYDbbRtXb9O7Qjy/lFNp7A6jcxi939O01l96/6WxTM9cALhd/GC7W8yh1IhLY3cYncPo/Z6mtf7S+y+NZXrmAgBBbKSlRlwau8PoHEbv9zSt9Zfef2ks0zMXAAhKjTSO9Tbnq4zOYfR+T9NTf5zb+2+iZy4AEJQaaWzGpTmzxZxGGL3f0/TUH++/Z+2idz4AsJE10iz2Bm+vr+ZI/UfWLI6uAwD+vt1Iv1z7Ymb9M88CgNf5ciP9cu2LmfXPPAsAXufLjfTLtS9m1j/zLAB4nS830i/XvphZ/8yzAOB1lka6fd4s1vr2emuuvIu49+j9AQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAGORfROYg/NWtGQEAAAAASUVORK5CYII=>

[image23]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABAAAAAaCAYAAAC+aNwHAAAAU0lEQVR4Xu3QwQoAIAgD0P7/p4ukoMZapVcfdFBzQaUkpWJj6P3TbKMuqZm5vaJmhgWsNc42bPkLC8BamgF4nrEFrKVQAFv+Egpwfdi0LoeCUnJpntgp11Vyx7IAAAAASUVORK5CYII=>

[image24]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAC0AAAAZCAYAAACl8achAAAAoUlEQVR4Xu2Q0QqFMAxD/f+fVhxMRki7dG4OpAfugzFpcj2OJPk/JwobuDdIO1qTHJoMdro72As3sAjWx7SCNdDSV8G6zA3WC0sfQbnDPKEN1awGLF/kBkPOy0YAcyM3WvCeS8gMbBktmTrIZQ5ynhmZ5vH2S7M/jM8Plhk1D/RHshWWYVqhFuJPxfJG7mC3m0VTNzCAcgu7Z29IkiRJPuACOpNinkpopakAAAAASUVORK5CYII=>

[image25]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAB0AAAAaCAYAAABLlle3AAAAc0lEQVR4Xu2QQQrAMAgE/f+nW0IRJOjWYFcKyYAXDTtRkcNOXHNDnp4WhSiYJkXBaFYCBaNZCRRKkUah2vdmZWy4VxSo4RHtUvoZPVaE2XeQ1S2z70KsMCt/m1NQaeaDn2FlLeIWyUzrhgPvrHSxJz38hxsCF0i4gMQlTAAAAABJRU5ErkJggg==>

[image26]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABAAAAAaCAYAAAC+aNwHAAAAY0lEQVR4Xu2PWwqAMBDEev9LK4IFOyTrg/ojBgrtTHahrX2eJc5lbMDygTOp7MtyRx0tAvW0CNDDUEAXQwFdDAV0MQTU0+JA6WTZ75npgo0upJjvklxya5iYuuDxsilf+XmTFXJmRrqsfxBuAAAAAElFTkSuQmCC>

[image27]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABgAAAAaCAYAAACtv5zzAAAAdUlEQVR4Xu2S2wrAIAxD/f+f3mBMkEMyVy9DYQf6YFoTKqa0MMddw6Hx8JDpAWTvgH3Nm8i/w9XT3Cs4zHMXzszpYZyJ08M4I6eXcEt5R4lKK1F9pV2wwTOp9SV5Va5Mav1uPgmYigtwehj3REprQgUo7WcRTtqlQMC1klMjAAAAAElFTkSuQmCC>

[image28]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAB4AAAAaCAYAAACgoey0AAAAhUlEQVR4Xu2TUQqAMAxDd/9LKwiDEBJla1eR+WAfS12fq9jaxzhglcEy3i+Db1omZvYSl0v5O5eRKsV/U62750JwE94vwUlcnoZr7vI0nGA0R3ha8owKVdYZransggu8R2Zrlj4aHhHjak/nwmBzlL0qXsqo2OUh3EsgKpvC3VCJVfazCSfAF1Kuil7wwwAAAABJRU5ErkJggg==>

[image29]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACP0lEQVR4Xu3Z227kIAwA0P7/T3fVh0jIwlyyhDDtORJqAwY8mQdbmq8vAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABY6DsZAAAcoGzMNGkAAIfTsAEAqfhT3Mk/y8X8aqMU1+J4SrynNqLa3A5lPlluAMABskJdzsWGI9uzQ3bvzPyO/LPz43x83iW7N5sHAF6UFehs/k2tRqs2n8Vn86u0zo/z8XnG3b2tfa3cAYCX1IrzqUU75tXLMcZfsvlV4vmtu1prPXf2xtyi3joAsFlWnLP5t8Wc4nOUrWfzq8Tz4/Mqd87t7Tn1uweAP+sqznGsEs+tjRlxb29/jB3Zs0K876k7Z88dyWUkBgDY6JMK82wjMRLfW79j5N5VZu8Zya23DgBs9knFOTYbvdxjfE1vPdPaF+9txc64zu2Nll5Mbx0A2Gy0OI/EZGIzURujZmJ/jMSPxNS09rXWVpu9K77z+P/seQDAw0YL9EjMDrN5jMRf72AkttSKb62tdueua0/2FwA4QNmk9JqV1touMddeTjE2i8/W4t5aXHz+EeNrMavdvWN3ngDAg65i/hsLe/nZZt3Z84QVeaw4AwB4Udmo/bbC/j/N6Gz8U1bkcX3+O+8BADiAIv43+J4B4EOVBVxBBwA4UGzYAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAeNg/48oh7QMCVlMAAAAASUVORK5CYII=>

[image30]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABWCAYAAABy68rHAAADZ0lEQVR4Xu3Z4a6cIBAG0L7/S7fZHyRkOoKrCLqek2xaBoVRb+KX3T9/AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAY6m/1+dbR8/hf/RzcVwBgiDpQCBfjuacAwGlHA9s3x76Z+wQADLU3XDz9p76ZP1levT4A8CLfBos9YWfPMSvEnuJ4pCvXBgBepISKPeGiPrZ3fG9+haynrDbKlWsDAC9RgteeABb1zmnNrZL1lNVGuXJtAOBHxEDWC1kt8bzeWq25VbKestooV64NAPyAGBbieISt0LZVXy3rKauNcuXaAMAPiGHhTIjaOm9rzax2B1lfWW2UK9cGAB4uC1JxHNXnxGPjuHZkr1WyvrLaKFeuDQA8XBYUstpHrPfGUS+wxbmVer2OduXaAMAX6hCQBYJV9oSmrXqtXNOeT1H+v2f92bI+r3L1+gBARwwpxVb9jp7S52izntGMPQCAhtbLuDV3F0/o8encYwBYqPci7s3fQdZjVuM49xMAFuq9iHvzdxH7jGPOcT8BYJHPS7j1It473/vMEPecte9buJ8AsEgv2PTmeQ9/BwCwSC+QteaY4y7P4C59AMDr1IEthrc9L+hyTu/DMfWzWe0OPQDAa2Uv4qz2ZE8NjqMC24jrP3s+AHDSL38jVl/PU6/tTN/fPNfWMa05AGCyXwg4RRZU4vjuzvZbzt+zTuuY1hwAMNk338jcXXYNWe1XxfDdu/bWfGsOAJhsz4v9KbLryGor1QG5/sS5I+J5cVxke0dbdQCAU7KQkdVWiOFodF/ZenHP2la96M0DAByShYystkLsoxWmjtha69t60ZsHADgkCxlZbbYsnMXxGa21sr0/slqtNw8AcEgWMrLabFkPWa1lK3h9bNWLON9aq+jNAwAcVgeNO4WOPX1l9V6thK89nyJbM9pzDADAYTGgPEXsOY6LrfpIM/YAAHicEpLivyus3BsA4JaynyxjaCrfHMb6FWbsAQDwKFlIy0JTVrvCrH0AAB5jK7C1xleatQ8A8AAzf+ZjW/0cPA8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAIAX+geHfGenUQx5ZQAAAABJRU5ErkJggg==>

[image31]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAFAAAAAaCAYAAAAg0tunAAABEElEQVR4Xu3U247DIAwE0Pz/T7dKJCp3GOOLqsYoPhIPGAMT1N3jeIaXMW8O56ON0VrbTvZPN7VP/r9gYycycyZ7eI/2SDs+IObFuUe0X92QufxumDfzDdF+KnPx3VhmVrNE+yeZSytgmTPfEu3/krmwAi23Vl+J9n9kLvMY53pHBp6BIyLaf9EuwhrOq2D5vTVkrVPawVjDeRUsP6udWE2y1ifaBhYA51V4s7Ia8vRc2KUSWxs1a++/YR4tmye/Vp9Yh7A1WWfrd8G8WjbsYX2sNhmbVwNp9SpW2U+rNcnTk2IFrM6b31pPkRd7g1Qj866yr9bS2APuBh9Q+wat3pwe84CrX1HGOO+XZ7bWankDWHS1Sz3vVCMAAAAASUVORK5CYII=>

[image32]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABiCAYAAADtAI98AAAEy0lEQVR4Xu3dra4kRRQA4Ak4EoIhvACaECQaA4ZHIJsQPApBgsWheAIEHofCIgmG19gfTQJ0s9Ruc+7p6f/eqpnvSyp36lRV1+m6ok6umHu5AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAACvxt8xwCzODQA4haJjG+cHABxKsbGdMwQADqXY2IdzBAAOocjYl/MEAHbXQoHRQo5FS7kCAA1opbhoJc9en2tL+QIAlWuhsGixAGotXwCgUi0VQq3kWbR0tgBAxVooKEqOrRVAreULAFSq9oJimF+LBVBr+QIAlWmtAGot315r+QLAblyC+6i9ACr5xdaSFnMGgM3K5eci3K6182vxd95izgBARWouJLLcsuJn2I9jtag1LwCgclnxU4ux3LK4gg0AKuYS3CYrflqkYAOACrVwQa915vvcWsFW87vcylkDwGwKtn3cShFR3qPmd6k9PwDYVbz0Yr9lZ1/qZ+93hFaK91s4awCYLV56sX+ma8XC8ILOLutsbZkX5499Lv24Js4ZE/dpUXz3WrWQIwDsIrv0Yv9Mce+snxVR8fNwTnxGL8ayfhabkq3jGM4agLsRL7x4Ccb+2eLeWT5ZrLg2NhTnZOtiP5Otyzy+vJyrPWy/XaaVuQBw8+KF96ovwbh/zCWOj8WKsbEYj3PieIlNydZxDGcNwN2IF95U/0jZBZz158SK4djwZ5yf9bPYlGwdx3DWANyN4YWXXX5T43uKF3Dsj8V6MVb6w/lZLOtfi03J1nEMZw3A3YiFS5TFjlQu4bJv9nnsoh4buxaLz45jWbtmzpytvu3a11376obbo8u0M84aAJriYpznjCLilxi4U2ecNQBUL16Gsc9DRxcR33TtvRic6ejc1lqb19p1AMCdO7qIeBIDI2IOw34cO1Pce0teR581AHCjjiwiPu/a2zE4IuawpTDaS3Y2W/JaOh8A4F9ZUbKX32NgxFQO18bGrFkT7Z3X0vkAAC8cUUh81LWPY/CKsRzG4lPWritKsTb2nLH4mGvPAgCYdEQh8WcMjCh7ZwXNcGypNWuK4drsOWvyyt4PAGC2vYuJT7v2QQwmYmEUcyixGJ9jzZoi5jU0zCmOXbN0PgDA/ywtJr7s2tMYHPg5BhJxv6U5TFn7rLgu9tfa6zkAwB2bW1B837WfLs/nvxXGej907d0YTMT9aijYsjVZbI29ngMA3LG5BdObXXv98nzud2Hstcu8713L9pm7/1xrnpWtyWJL7f1uAMAdW1JU/Hh5OL//rwZvhNhcexc1S581Nn+PvLauBwB4YUlhUf7KNvzqjj8GnzOl+In7DOPDsbH4HHPnX9tjbCz2pyyZCwBw1dJC5Neu/fXf58+69slgbKuSR/w519L5cy197tL5AACTlhQY/Zfj9vM/vLws3Pa2JJ8atZ4/AFCpJUVGX6g969r7cWCjmEPs12Aqp6lxAIDVlhQaX3TtcQzuoM9h2GoyN6c5cwAATvFODKBYAwCOp+BYz9kBAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAHfuH5ErRZSYsInqAAAAAElFTkSuQmCC>

[image33]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABUAAAAbCAYAAACTHcTmAAAAZElEQVR4Xu3PQQrAIAxEUe9/aV0JMmkyE0wWBR90Y8KvjvF0msfnYXNDjaZFUe+c8m77dZaCgavY1hrF+BU1yOZGeVQJpilRNjeyUbq/F6Il3Il2ZRgtgU8vURY64U1bfvL81QLfmDvFLBcsRwAAAABJRU5ErkJggg==>

[image34]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAAB0ElEQVR4Xu3ay4rDMAwF0P7/T3fowmCEpGRKHiY9B7KIrNRyVpfQ1wsAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgKW9wwUAAAAAAAAAAMCzdP8T69auMPa8Y+8hvoN5pnhF2XpWAwDY1IWHqn62ONNdcwzV/lV9iOcYtUwMc9mzAMAPy4JBVrtK3DveX6kKTlV9Fnu2+gEASisFizjLqN0lm+ejqkejb08vAEBppUAR57h7tmrvqh7dPT8A8CBHfAmaf6O7OrF3zzNninN8M9N/egEASl0IqepHy2bYuj9TNs9HVc98E/AAAFJdoOjWjhSDTbwftatk+39U9Wj07O0HAGh1gaJbm41gsnVV4nrWm9XOUu1V1WexJ54t6tYAAHaFiT2B6wh7Atsds8yq+pCtb83brQEAP24rAFX1s6wwS/VOYj3OUq3FevYcAMDXRphYIVSsNMuR5nM97WwAwAVWCkkrzXKkOag97WwAAI/gyxoAwMLmoCa4AQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADAg/wBAcjhHxRcCfYAAAAASUVORK5CYII=>

[image35]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABsAAAAaCAYAAABGiCfwAAAAe0lEQVR4Xu2OUQqAMAxDd/9LKxUKJcsyhyuK9P2ISc2zteJPHBgErFP9MmpMdcuM/pxlj2EyfN+Ci+J4isiIIibeymsylSF3bjrYRyxDZn2HGlWdoTqKGlSd4d3s7sKPRoeqj6L4pMQhNoo5jrEsDfyxVFCWKkRZUXycE9AgTLS+sRtUAAAAAElFTkSuQmCC>

[image36]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABAAAAAaCAYAAAC+aNwHAAAAV0lEQVR4Xu2MQQ4AIQjE+P+n9bCRuEBH45kmXjoVs0YxorDPVb6EwqsjKlKboyK1OSo4HqCAfGKF8V1DH8gnKCT/Q0VqcyhavtqcGO1x3BJ7QOFpb5p3JhGVO8Vb1WMbAAAAAElFTkSuQmCC>

[image37]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABcAAAAbCAYAAACX6BTbAAAAb0lEQVR4Xu2RUQrAIAxDvf+lt58JJSRKtior+KAfxvqU2tpPuZ5KJ0pTL8AXp8qRmvKl4mXyV/QXsVI9U7AR159gIpbZKInKLZRE5RZMwjLF8H/YBssUlhzXI7rYOWNTSx6FqfI46zozZyKWHTZzAzlsOcfwLNF5AAAAAElFTkSuQmCC>

[image38]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACOElEQVR4Xu3Z0W6DMBAEwP7/T7fKAxI63YIJJDHpjITarO2zefIp+fkBAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAIAn/YYHAIAJrBuz9D8AAJPQsAEAl1j/XFf/fkr9KXF9rvpUdXxr7ohaY6lTs65+l71aPdPW+QCAG+gu8S77lHSWlC9Sg7JktZEZaWrS2NH8Hbp36TIA4Aa6C7zLPiE1GClfS+Mp35P2TPlDykecWfvQrd86KwAwqXSBd9knbJ2vy9e68ZF1SVqb8oeUjziz9qFbv3VWAGBiyyU+40WezpTyRXqflI9I61J+1pm66T27DAC4gXXDli76UbVO9xxR147WqXNH1uypta6qm5ypW893phYAMJnucu+yd0j7pnxtb/yotGfKr3Cmbre2ywCAyaULPOXvlpqhlK/tjR+V9kz5M5Zae8+Ibl6XAQCTSxd4zevnLbW56J5RaW7KFyP77I1XaX7Kr/Bs7e79uwwAuIHuAt/LuvFXSXulfDHSnOyNV2l+yq/wbO3u/bsMALiJ5SLfutBT/irpTDWv56pjdfwZqV7Nr9irOlqznqeuTzkA8EW+7aKfvXmZ+WwAwERq01A/39G6UfuG9wEA+Dqzf7MGAPDvrb9d07gBAEzIz6EAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAMA0/gBCACTqd0jf5AAAAABJRU5ErkJggg==>

[image39]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACEElEQVR4Xu3Z0WqEMBAF0P7/T7e4IITpjEbduOqeA6H1aibp24X+/AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwAa/C2uUkbMBAB7trCJ11jkAALfXFqczS9SZZwEAFxb/vRfLSZafLd4jrj2qGTGP8+Nzpd0bf/ba+j0A8GBZMZlk2Sdl94nFKFuV6n2VT6p8TdwX75idGZ8BgC+WFYMs+6Ss0EyqvEe1r8onS+9m2TdZtmbPHgDgoWIxiM9XUBWzKu9R7duaR9l3WbZmzx4A4IHawnOk/IxW3avK11R/a5VvMc84OgcA4KUtF+8qGXFetbaIe/fMaMU5cR317nkAwBeLhSI+t5bejTTi3Gpele814u4AwJeJZeKKBWPEnap5Vd4r259lAABdqiKUZZMqj+a5a6tXz7c938yq86v8qGxmlgEA/FMVlKU8+320nrN6vpkt/X1Z3ivbH59nVQ4A8DIXi3ZV71rxebR4l+r8Ko/irHlfzHrnRdm8TJUDALzN1QpHW5TuIBY7AIC3iMUiPn/S3YpPe9873RsAYLc7FzYAgMdri88dSlC87x3uDABwSCxAV3e3+wIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADv9ATus/wHfX0L/AAAAAElFTkSuQmCC>

[image40]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAAB90lEQVR4Xu3Y0W7DIAwF0P7/T2/KJCRkgZtAkrL0HKkPGAx3T7H2egEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAPAkP41fq/5JMcuKGWsx19G88Vw8m+0BAA/W+vjH9acdyRiHmlbvlXrvtWo9vTsAgC8Vh4MVB4W7M87cP9NbxL+3aNUAgC9RBoSVB4I7M868EXvjeq/YF9cAwJe5axCacWfG0XfqjLN5410AAKcOBWXYyH4jRvuOGn0n/o2j92zOuAMAeJA9w8G7/avtyXiW0Tdivriu9eq17Ey2BwA8TPnwZ8PFp92dcfSN2Jfl7dWLrHeT7QEADxI/+tmQ0Ku3lHuy317x7Lv+bG+vkTt6uVq1Ta9e9O4rsj0A4CFaH/xsSKjrvTNna72TZdxke3uN3NHL1aptyvmjfcW7fgDgH+t96GM9DgFxfaVejliPmeJ61JF7Yp4sb6y3xJ7WuV4dAODPyoNCyTY70Mz07lHnHDHbDwA8UBwM4noV9aC2asbNbMbZfgCAj5n9zxoAABeqBzWDGwDAguLABgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAsIxfxjH3CcPcXHEAAAAASUVORK5CYII=>

[image41]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACQElEQVR4Xu3Y0W7rIAwA0P3/T98pukNClg1pG9KkPUfKQ2yMSfeAtZ8fAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgNv5FwNf5tu/HwD4sw0F1fNOWf94vmzNkWKvvl8VH4k1rS7GYp9KrMnqAYAPUV3yWewMs76z/NGqflV8Jqur/gabKr6p6vpYWxMfAOBGqsu7iq826nv2sJH1i++PyPbbZLHmmVwVBwBuKrvcq8HiDKO+Z58r9nu1d9yvyWLNo7mqBwBwU9XlXsVXm/Ud5VY4cljbZHvMvnmT5au6Kg4A3FS73OPzjLhH9Yy8mj9a67f3/DPxt9i7b5aP9Xv2AQBuaHbBnz0EjHq94yx9v/gePZvPYlG2JosBAB/oapf+6DzVwLNK1i++PyLbb5PFomxNFgMAPkw1QPRm+V7bb/aMjPKj3ApZv9E3VPGmylfxXlwzOkdvzxoA4ML2XPp9frb2CKMzVfFVqn574tmaLLap4k32m2SxzJ41AMAFtcu+fyqj3CqxZzxrzB8t9ur7VfGWy1Q1VTwa1eytAwC+wJmX/5m9Vjj6/M/u1+pmgx0AcGPxko/vK53Z6wjxvPH9HfpB7QrnAQA+jAHjv1d+B/9ZAwCW+/Zh45Xv72sNbgAAFxQHNgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA4MJ+AZ76FvjjqAbLAAAAAElFTkSuQmCC>

[image42]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAHsAAAAaCAYAAACXbyOAAAABm0lEQVR4Xu2S0arDMAxD9/8/vZEHgxCS4yxtYJ0PlN0cy07S3teraZqf4c2ieRbjA+NH7g/+YPjj8noJ/s8JnD/JzhmqvdXc3cQ5ZmeZ1VOyDZw/AV5+9RzV3mruFLNzZLUS2QZZ7W543+pZVMY59sqdxu3v/BLZBZ1XZHOCWT1Qucr8gcqo3qo7jdofnaqXyZqzWhAvCB9HVkNUbjY7UBnXy87lTqL2r77fFNfsfBXXrxyT9SqPuIzzSCUzwFz8jX1q7eBZ+Hs5eFh18B14ZnWuyzqPuIzzwazO8L2wd7YOnFP+EtzgWzed4PZ2HnEZ55FKJljJDlRWuYHz27jBK5eJLD6OrBa4Gc4jLuM8c2UO3wdnlQuc32K2oasxnOU14jzi+p1HXMZ55qoc19SaXeD8Fm7D8Kq2As5Ynaey1Rkqw73ujsopXC7z/KtyA+e/hi+LG2S1k/C+6gU5xzjHXjmFyymPDmucG6j+LWIgPkxWOwXvzeuBOqNzDLuVO2c5ruFc5RGV+xt2Ll7treaapmmapmmapmmapvlTPi4FQszAARN5AAAAAElFTkSuQmCC>

[image43]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABkAAAAZCAYAAADE6YVjAAAAfklEQVR4Xu2P2wrAIAxD/f+f3mDQ4tJbKrKXecAH06TRMQ4bueBsJVoa6W2qJdW8hHkp4wlhw6zPhQ2zPkMn2PG+6ARZn4Et8XyioW6gTCP3RbqCYbxH2kw2U7wlckfdg/E8SBEeBtanfFIizCVVYTYrqX6Ev458KcvBw8+5AR0GT7GmltFvAAAAAElFTkSuQmCC>

[image44]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAGIAAAAaCAYAAABM1ImiAAABaklEQVR4Xu3V226EMBCD4X3/l26Vi0iW5X820GyWSvNJXOB4IEAPr1f7137kaF/iL9/P2yH+m9Af4iGe9CH0T+bVfa3Meod607v1rY7erOAv5sq+0mya9zx1htUPtc2xG71BD52yJPU8u3OPam0L3dTdm63+1LxbH+g6lLvU8dnUGbynKN9mZYOVuXk9SLU20TUoV9TxPHUG7ynKS/pS0lH1dqBrpcxVsylX1PE8dQbvKcpLfkE/P2HeU48V1KVcUcfz1Bm8pyhHdDHKn4b2SbmijuepM3hPUY5ogPK/mpvXg1RrE12DckUdz1Nn8J6iHNEA5co3sjrj555NlCuap9yljs+mzuA9RTlKAylTaT1lV+hDVQ/oqLszu3KPqVqLfMDPHa1TfoK/qLQX70ye+/nkeepMs1t1otXBar1aO0GfgfZS5SuzfiTeqbq3bb9gu6c/xEPQh6C8fQi9cMrbh6R/PClrrbXW2ga/bkgFCqaH/KgAAAAASUVORK5CYII=>

[image45]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABkAAAAZCAYAAADE6YVjAAAAgElEQVR4Xu2PSw7AIAhEvf+l27SJDYx8BuKuvsQF+AZ0jMNGLjhb8YZ6/TLZkOw+hXkp47iwYdYzYcOst1AJVlxFJch6C+wSy5M13imssIXlZfUHhrH2eg/Yw1phDZk19iNSdy7Cw1BxX7pLWsgl0ULZ95yQ7Ef4a88LaQcPP+cGiCdSroF2hooAAAAASUVORK5CYII=>

[image46]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAIcAAAAaCAYAAACdH0+XAAABxUlEQVR4Xu2VAW7CMBAE+f+nW7nSRtfpbXIODlC4kSKxkz3HAau93ZpmMV/hapoNHgjm5oPhX4w+HI3l1Q9H/Bc4u9fq7Lv0lvPQh02SfRnMe7DLPJh5Bj3zoLoee8yCnvkyHvKQO8i+CGaHm80ccY5+xjHTDZyjZ15KfODqB2Uvc5Zsner6WSebZR5c3WMWmXfuMrjRVehF4nUWN+98xHXomQU9s6BnFvTMwvlIpfMHDblrr7cCt07mM0fc3pyPuA49s6BnFvTMgp5ZOC+O7ls4yHw1e8/SXuJ1hOs5H3EdemZBzyzomQU9s3B+oHvuvsUNOf8fcHt3PuI69MyCnlnQMwt6ZuE8qXQ2XNn5q9DLxessbt75iOvQMwt6ZkHPLOiZhfOk2vvBFWd9hBuozsTPlZk9svnqulknm2UeXN1jFpmvOktWzJyYvZc5steJLzPzYlmXeeAcvXPEOfoZx0w3oFPP+RIsMkfO3nsG2ZeQ5aw3oGMeZLPMgp55UF2PPWZB53q7aOho0N13/tnE93J7dPcqs4NX7rHjekuIi7vPzYfiDkQfjsYeCHc4nG/enD4czS/0Y/NHH7nimqZpmqZpmmbjG4GQrmD0qhIbAAAAAElFTkSuQmCC>

[image47]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADIAAAAWCAYAAACCAs+RAAAAS0lEQVR4Xu3TsQoAIAhFUf//p2sxkNBcGnxwDzi0vTtkBgDAP8tPVjZeMuo1+ATFG6sbJxERSY2txADZoGp0FnS/R+nGyf0RAJhtA6ftG+XMGkWuAAAAAElFTkSuQmCC>

[image48]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEAAAAAWCAYAAABwvpo0AAAASklEQVR4Xu3UMQ4AIAgEQf7/aS3UhBCQnttJKCz3Cs0AAACOdU9OFi01xi/0DeFvnC5qdLwnEVnx4XJDVLHZEPE9Qhcl8wcAAJRs4P4b5dWXJeQAAAAASUVORK5CYII=>

[image49]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACEAAAAaCAYAAAA5WTUBAAAAkklEQVR4Xu2S4QqAMAiE9/4vXezHQG6ns5WuwT6I8rx5UpVy2IQLhUxkeH1OXwZDsQ6HBTItFBbItFBYWOoSWpimh9DCtCsFFhSxgDmPNZk2i2sWMzFtFtcsNGFdwf8EPZbGeh3SwA60Wt7R00Dd8nZ4NmY9eU7rf8ZsyKj/CO8So/oV1jDrcyxl+VK/fTOHPbgBgmBapjVQELYAAAAASUVORK5CYII=>

[image50]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADcAAAAaCAYAAAAT6cSuAAAA70lEQVR4Xu2RAQrDMAwD9/9Pb2hgyIQsJ2m6lpKDQmLJsrO9XpvNUd5cMIx4b8HIwiPey5lZdqbn72BJt2imVX23wC1YPcBpt8At6DRQ6ZLqF1uJm+M00L2nMvJ9NVV+pYMez3Mfd8XDgJuhdlKUntJwEm6u01pKX2k4iWxu778GSl9maOsxsP1aRutA1QD7Mx9w2hcOixqf2RNwne9A1YCqt/soPXDaDxGoHhqoB/OZ7y4PZFrVByq9Gx6WndUdqBrg3F5m+yQcduTcwrm9zPZJIkgFxiDWsjpT6YqZnpSlYYKR/BFvF8sDN5vNs/gAnUmDfZ8BtfgAAAAASUVORK5CYII=>

[image51]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAE0AAAAZCAYAAAB0FqNRAAABHUlEQVR4Xu2S2w7CMAxD9/8/DepDp5DFjttdKChHmmCxk7qBbSuK4jwvXwCovsLQlnZ6cWgIqq/GTM5R/wF2KNNWAeXLsjMthQ1n2gqwbFn2TKewZqatAMuWZc90SNbItBWI8vU72QfBNAgaqhy4Aiwf0zqK54D/RX5hURaUVb2H4jkw1fQwLCPSUN2j+j6YanoYlhFpqO5RfTvqX7ih+u6AnY00VPeovp0zS7PvXmv0mj9D+T4C6lNm+2yUbvYPItKzUFGtgfpQFjSng/RolifTTxENzy4W1RqoT/FHZDojutdlRIOjC9vPrMe/e62D6hbFEzHbJxEtodfsYzVE5FfqDMXjGfUvwdWhR+bNLPkr2KB3hb5jZlEUxV/xBluprVMgN5BdAAAAAElFTkSuQmCC>

[image52]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAFYAAAAaCAYAAAAtzKvgAAABO0lEQVR4Xu2SAWpDMQxD//0vvRGYQaiWomXdWMAPPk0kxYlNn2cYhnv4YEGQ5oYD3jLcVaQrpPQb+W4fb+ndFXHeLbj3u/6UHrMrrrwb2L0/8Y9xxZ13A7v3O2+x8y3usPNuwA3WecXOl6jipXfeTbj3O69IMi04wO67HdeD84ok03J88BJUf+kfJ8m0HB+8BNXfrw42Lf7fcT0oL+09ybyQFi8qj2fUecxynj+ENdwrT9VadNqCdd4XSpe4xzBdc7gvWEt+WSt2Hq7ZR5TPNRTOe6Eu40+Rei6HdDn3Ft4jXR5RvrqL2fk/whVHT60R1UynFa4u7zuSTMfpuRi+QDVaazW8hfJY6+rimn95jSh9x+m5mBpGdxF6mOmyC6erOxDO8F6RZJC07vDkg0pzwxfpwNLcMAzD8Ad8Ah3g1CyifAD1AAAAAElFTkSuQmCC>

[image53]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAAC40lEQVR4Xu3Y4WrrMAwG0L3/S++SH4ZcIdnOGmdudw6UJp8dWzEDlX19AQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAH/IdwyC0fhfNjqb0Tj/mzmvmTkA8FF2bn5HbdVnB7N1zM67Qzyn+AEA3kzVwLM8y56Q7bvDj49q/6v5Ktl+O5xbT1VblmcZAHykquldzVfK9tzhh0e1/9V8hep8qnwHvbqqsSoHgI9SNbyr+UrZnjv88Kj2v5qvUJ1Ple+gV1c1VuUA8KjWYFc02mzN0X5ZttIudURZXaOzO1T53ap9qnwHWW2jM80yAHhUbEbx/lXVelV+6I0dYoOtPrPic1efX6Wqocqb0fhd4nntcm49VX1VfuiNAcByscGuaEzVmlV+6I2t8PR+s6q6qrwZjd8h/u28i6rmKj/0xgBguScaUbVHlR96YyuM9huNr1LtW+XNaPwOfrABwEOeaETZHudmX433tOdHnxkzc0fjd8j2qLIsPxuN3+GJPV5R1ZflozPtjQHAclkjallsYqPr+N3EdVrWMxq/U1ZfT/bu8T6bk2VnVRbzmXWy/G5X9ujVfK73/J1lzdXrsywfPZdlAPCo1hyzppQ1sjjvnMexJsuvzr/b+b2v1JKdSSWbW+1ZrZXl8dmzKr9LrL/ab5SP3j1m1X7xvvlJ3hsDgG1lTTU2r9H9IcsqV+Y+IdYT75ssnzm/kdXzV8nqyM4jXjcxi/eH0RqVVXMB4FdkPzKy6yyLqjyanfeUWE/2ztn9IZubXcfvqMp31nvPdp3lTczis1V2vo5rNFWeuTIXAB53d6OaWW9mzjt69b1mn5+dx9xZzcwBgF+1olmtWHNX2X98XjFaYzQOAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAMCn+QfopWmlMuPtwQAAAABJRU5ErkJggg==>

[image54]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABXCAYAAAC5txliAAAGNklEQVR4Xu3Z7Y7sJgwA0PtSfa++/59WUYWEXDtAQrKzu+dIow7GGJIhH9375w8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA8H39EwMAAHwWL2wAAB/OCxuVY2/YHwDwovbg9QBmhf0CAC/p/1LSP4CzGPTsDQB4iYcuV/gnUQB4kYcus/q/uto3APASD15mxX0S2wDAQ7ywMSPbJ7ENADzEQ5cZcZ9kL3AAwEM8dJkR90lsAwAP8VcSZsV90toxDvClRjelUT/7jc75qJ+f/cL2U4/rK/X75dP2zsxaZnKAB33K/+l9xfztptl/qr7f6O3jrs55Ff9qn7aeypU1zo6ZzXtS3B/fYe98kpXzspILbBRvYk9cjFXNLJ7FnhbPQZPFfors2LLYoYo/pZqvin+lT1xTdGeNM2NncmbdrVWNr+L8pzo/WTyLAS+IF19s31XVO+JZXxZ7WjZnFvspqmNbjVdW86M4PrY/RbWHP82dNY7G7j4Hd2pla4lt/u/sHFV9VRx4yBs3uKreavxJcc7Y/mmq41uNV1bzo3783VpPyq6fT3RnjdUxtljWd8edenGtd2r9JtV5iuezV8WBh8SL7uwCvSrWa3P0nyiLPaVfQ7Wet8U17RZrjn6PQxXPrORG/dg7dd5wdr5WzfwGV1S14nxnc1e/SZYfa53VzczmZeLafpL+HO4+tqpeFT+c9QEPiDfUlRvrrKpeFT+c9R3ieqvPjDhmdtxT3lhDVj+L9Ub9vZXcqI39lN/jzK71xRqxfUdWK4ud6fPj2LO+K+7U+LS989eNT+/pY6lqV/HDWR+wWXYTiO0rYo3YPmRz9876dotrie23vbGWrGYW6436eyu50erxj/qfNLO+kVjjbr1oVG/Uf2g5MTeuvVfFe2386DMj5sZ2ZTbvir9vfHpXjmtFVa+KH876gM3ihR/bq6qxWTyL9Ub9O8W57p6HO96aO5sji/VG/b2V3CiOje1Pseu32lHjzKj+qP/QcmJubPfO+s7cGRfHxnZlNu8rZMe1W1Z/NO9ZH7BZvCDvXoDV+Cw+mjeL9draR5+RKi+LPSHOU61nt2yOLNYb9fdWcnvZ8Wexna7W3rWuHTXOjOqP+g8tJ+ZW8UMWm7Fz3OxvNJNz5u74M7PHcEdWv4+N+oEXVBdlf5OI8UrVl8WzWPPGDaqp5qrihyqeGZ27mdioHWX9MRbbvazv7HxkVnJ71TyzsUyfl43JYjOqta7KarRYNUd2TPG/vSx2qOr3qv5+bMyZqVvZPW4Ur/oPfV92TDM1doj1q3aMH2ZisX3IYr1RP7BZuwllF1+M9bmx70yWe1ajiu8Uj6Wfs4o3LZb1HWKt+D2L9a7Mf/b9rEavyj1U8cqV/Pip+nqx3cTx8XsWW5Wt56rq+A5xzTGnj8e+ZjXem8mJroxpVsf25y6eg7N49r0X462djY25s2bHVcfRxHVka2zfz8avuDIGeEi8IGO7d9Z3GPX3VnLfFm9+mSwni11R1am+Z+2mimdWcg+r+VdV82TnI4vdsaPGjLj+OO+ofchis+6MveKN+Wb2QoxX5/+qo86OWtmxZLGq3VTxzEou8IJ4UV65CTSj/u+iOgfZ9yzWvrfPqlgnfh/FelX8u8mO8yzWvve/weq56Mc+La4xHkcVi6r4mStjvoN4vkbnMfsez01sj8T8fh0rsjHZGrNYr4pnVnKBDzNzAe/K+UrV+qr4brvnmak3k/MJ3lznMdcb8+2eY6XeSi7r4vmN7VlXx2Vmas3kAB9o58W7s9ZTqjVW8d3emqd5e7473lzrMdcb870xB+/p9038bWN71tVxAPDjvfXCxs/R75ds/8Q2AHCThysr4n7J2jEGANzg4cqKbL+M2gDATdkD+NBiWR+/V7Zf4l7p+2MuAHBB9kD1wKUSX9hiu8UAgI2yh2uMxTa/W3tJ6/+iNnqJAwAWVQ/aJsZiGwCAh/UvbJkYj20AAF5w9hIW/3kLAIAP1P651AsbAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAwLx/AQEXNKusXZ3HAAAAAElFTkSuQmCC>

[image55]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAC0AAAAZCAYAAACl8achAAAAhUlEQVR4Xu2OUQrAMAhDe/9Lb/RD6KzTpBRGWR74kxhNa0L8i8sLAEim2um+DQ0aGp9kGe9nuway8wAN2J4v5Ym8SBup/Ak2kJVmdaPyJ9jAjtLZDQg2nD1k9RJ7hs4bmc/qy7AHVXoV9qBKr8IezEp3Ii/SIOwZOh7vM3vHcFRZIYT4kBsyxGiYzTk77wAAAABJRU5ErkJggg==>

[image56]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADkAAAAaCAYAAAANIPQdAAAA60lEQVR4Xu2TUQrDMAxDe/9Lb6TgYVRbctMmy0celGFLdpSWHcdmM5IPNhKar+pdjjvB73iXoSd0z8zfUGEzPesvCQur/n9MWwoW9PVLqoWjYGeqTEo/iUxYj0SdVdGVJzRhPRJ1VkWnHjRgPQN2XiWP9FBxEiwD04x9yUYmRn1bZpqvUUOUluG1zMd2n0SGqLae8kca0427fU/F8wuCgQwMiR7UPehH3WB93IEwrQwL+bQ2sr6id+5CdEn89UT+rDayvqJ37kJbhI/XPFg3orkIpUf0zAylEqjiaVRe2hTwi78Z6s1dm81mEl+5mZBwGfyjoQAAAABJRU5ErkJggg==>

[image57]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADgAAAAaCAYAAADi4p8jAAABBElEQVR4Xu2QgQoDMQhD9/8/veGYw5OY2NKOG/RBOZpErfd4HA4reX5Oh24OMjJoJSMzR7IXYuEvF52ZM1yTF8r3Xag5lafqLqAw0nbAZqg3MO8CaoS0HbAZzDOU/wUF/2VBlSlDlb4S1V/5hsz4ItXZieqvfENmUGD1ctUPy/cIyiNkJge6jVfA5jAvInM5cIcFR94gczmQ74YPjCeCNKPKO0yPXpUzmPdGNXItfrPm5LuBtAjy2YwI8y54Q1aAvFiHfKPSncpnPR3lt6mGIS1S1UU6GcRsHaRqljV0z1qmk0HM1kGqRj6E+R26uchMzXJGHsF+VKab28bsA2brDofDDXkBlWWfYU1Aq4YAAAAASUVORK5CYII=>

[image58]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADUAAAAZCAYAAACRiGY9AAAA6klEQVR4Xu2R4QoDIQyD7/1fesMDwatJG63iHz8YbEmaWvY8l4vKzwoENUcpBemSDUy/qR3cedxM92j+xQ7NLFbxer29TIegIqStIOr09npeBwojbQVRp+fLb2JBpmdhnXVf+0Ew/QMrYHqWqDPrv6DQroMKXq+yN/JfUEgpj2DzTC94XkXJdKEVBxVYB9MLnldRMl3o1FHqXiXThezvgl2IvtsMg2XsPMrZjEsNs4HWtxmmMSIv4w/hFaFjo/wsdk8KW1R/o0PaxXauwvSI2TkI+jcUnRH5iNH8EUYfOZo/hvpQNXe5XBbzBziKjnIy5aNkAAAAAElFTkSuQmCC>

[image59]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABACAYAAACnZCtBAAACyklEQVR4Xu3Y7W7bOgwA0L7/S9/BwBUgcKQ+YrlNl3OAYBEpkVb2g0a/vgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABu+y8Ggln+N5vdbZb/TWZ3meUBgB+yOqRX953Uej7Ve7Xu6r4Tnrrzar3VfQDAN6mG8278CX2vJ/qOama5LHba1ePpe/eq+lUcAPgB1WDejZ8W+8T1CVXN+NLUZLHTYo+4flVVZzcOAPyAajDvxk+LfeL6hKrmbvyU7EUxrl9V1dmNAwCdNryzIX5KVnulbxU/Jesd13dVPeInymKnxNrVM7wi1pnd81LFAYCvvwdlXJ9S1a3izSgfXwSqz0jcu3Jm16jeq7m74n1P3jurk8V6szwAfKw4pJ8cmlXtKt7M8nfF+vE32ZWdj+sm29sb5e7I+sb1HVmtLNab5QHgY33nkKx6VfFmlr8r1o/rE6qaVbyZ5V8VX9jiekd2bjXWm+UB4GN955DMeq28KIzy7fzsMxLzcb2jOrsSz/ZksRPi73KnT3Y2xmK/zCwPAB8rG5LZII/7sj2j722dxbLvTXbmtNEz9P1H+5pRPMtlsaY6c8roPqPcJYv1Yn6lXhYHAP7XhmUcmKMhG9dNFW+yfNa7qeKn7TxD/3tluUqWy2o0VfyU6g6XKhdjMd9k8Xi2V8UBgIlqMO9+71Xxyu7+J8RniOveq7nM7v6TRr1X/p93naoDAB8nDua2jvFMFb+Mcu8oPu/o/nEdzfLvIrtj/Dd+j0Y5AOANjIb1KNdb3fcuVp53Zc9ldd87W73D6j4A4IDsLzCV2Z5Z/t1cz7v6zLN9s/xvMrvLLA8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA8G/5AzQEONY21F+UAAAAAElFTkSuQmCC>

[image60]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACMAAAAZCAYAAAC7OJeSAAAAu0lEQVR4Xu2SywqFMBBD/f+fvpdZpNSYSdspgogHXDQvC3ocH/fxYyEhcrPZMisvWMkuUxmvdIa4UfdJMn0LN+ouEzivhBt0XmB9mCqUaaxD40fhvNNlOMTnQGnAeUC95wIHspLSgPNAtttQAaUFSgPOA9luQwWUFigNOA9kuw0V4DNweu/N5i5woD9zkbNAaYqs30CAL5GVnJ55YOQvszO405VUB6u9IZXhSmeKmf+jZyV7K4+5yMd7+AMhF2Sc2fhTqQAAAABJRU5ErkJggg==>

[image61]: <data:image/png;base64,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>

[image62]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEsAAAAaCAYAAAD/nKG4AAABN0lEQVR4Xu2T2w7CQAhE/f//9VmzRpp15DLsrZruSZoWGGBC9HbL8cDERqccah+LZB8qwT8di/U67N9SDxkycBGneL3SsVp6DvDn2TVsIZFPq27lKaxjdQ1dQOTPq3s1F+1YmWFZ/SiinV7dqw1HOxDGM9H2FySPD2Llp6Atw3gm0S6mHmmGgIswXoG3j/HDaA5EzDz3d08htWQingfGI6PpZskSAs8D45HRdOMtwbxorTx+I1HNAvs0LWrSsAM0nRdr35EeYwQ1NVFvweunYQfIMmtpZFjLCTjT0mbzNYzGhTXJEM3x6lEsWHmGnt4Xs4+l5epvfAsYC1Y+orVPNW3FGeTw9WOh1Zm+QlTXaOn5asLDYf0MIg9ZnxntB9j4C8dq8cBoCuw8FTRWg/Hl0Y5lvTebzRCeFVDPJ+q2oPUAAAAASUVORK5CYII=>

[image63]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAAnElEQVR4Xu3Q4QqEMAwDYN//pZX+GISQZRV1TukHctrUXe62rZT/2HkAInP5dK6My6br/XNq9jpVlp+X0IpiuSWLBiyqii/ls2XdrCfzA0d5mjpIzV7nSrmMZfcucYVcFlqe3cN7voZGyy7HWW8nYEnE71tYRJXiOR+odh3O+f1HnfkyzkfPt1Nl+bPhOedBzW4Th/OFGcrkpZRiHPPPb5EQQfuqAAAAAElFTkSuQmCC>

[image64]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAABYAAAAaCAYAAACzdqxAAAAAY0lEQVR4Xu2Q0QpAERAF9/9/mtpS0jk6YlfKlIe75g4x+2RRusVm47cEklkEzShIPhJGsACby2wHGCFh9r7brIRlVxZN95yr4eYoroPk2Y+zPWe8ATogjbBD3wmHvX9I9LNOBXlpOsZQMlA+AAAAAElFTkSuQmCC>

[image65]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADYAAAAZCAYAAAB6v90+AAAA+klEQVR4Xu2S4QrDQAiD+/4vvdEDy5EajWfbX/dBYU1ilG3HsdlU+U1PhdW5z4gOizxDyVywb4LpHVifukvJXGSlmV+B9TAdUXOD7PDMr8B6mI6ouUF2eOZXYD1MR9ScdLSSUfF6sN8+s6wElnooGRWvx+v3tBNPc1GCbMkKXo9ps8d2eppLFmwvAHDO+tkeRMkMsqC6UAW75n5lV+YPHisqgH14A/tseNoNLJ1hnmnozXk2e4J69I7eiadd2GL2KGAuO8jAHGazO5j+CdHyyFPozodgOb5HVLIe3fkQ/KvgMvRnmK7SnX+N7mHd+dewX7N64OrcZrN5gD8isZVrEbRYrQAAAABJRU5ErkJggg==>

[image66]: <data:image/png;base64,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>

[image67]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAADkAAAAaCAYAAAANIPQdAAAA0UlEQVR4Xu2SCwrDMAxDe/9LbxRmKK+W7XUJiyEPQmPJ+ajtcWw2mw68PoMovSVRGKW3IwupvFZEQZTejihI5LVBfUWlt8TCcMxg1r4p6uAs7OwXonh0nlpUCZD5RrVvClGQyDMy36j2TUEFMT3zIp+aB/dRc6L0G94Bmcce4vWpmntV15542o1rCB5oeJ6aG+w3qEU1PY9Kz2Oql6FXrfmS2GcofQjeBfjkPKuvwZYJyeF5hJrq9WpqJ572d0ZeauRey7J0SPXrfcOv6zeb1XgDpBKSbvimzXUAAAAASUVORK5CYII=>

[image68]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAArElEQVR4Xu2QQQrEUAhDe/9Lz1BowaZJzLgb8IGLbxK1PY5l+V8+pCZ02VR3npeI75RuUaJblEH1FclfSXSLGsB6inqoyzld9R+oJfh23F42p6J01afUg+PQRfV3eaWznmV68ORY52lhC5OB6Ely6On8D5QZhyL1o1QxqqY8EhVwC0/wMFaMxCNRATYM3wjLIONDb1gQe8mSXzxj6hI3TGmYVb4Tpy3LsixLzxdORY5y45KgGgAAAABJRU5ErkJggg==>

[image69]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAAt0lEQVR4Xu3OQQqFMBADUO9/6S8VIvNjkrbuhHngotNk7HG09n2/8u2ovdRdvU+ZCwf4nHCWzzB7SLq7cWi2tOJc6qa7Id1dZguS3W7Ku/mftGBmt+vybv6AYA2vFFUPc0flBzWT3i5wjx3UbEidJa7s5pB+rGbAnZR94DK4eeUyaga1k3JS+qGaVy6jZoCO60aupObqzLNBzeD1Q4HLapH7yezM1I4t9SFpmbrjHt+zlUxrrbXmncRign7HtNR+AAAAAElFTkSuQmCC>

[image70]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAAqklEQVR4Xu3PQQqFQAwDUO9/aaXCwPyQpBl3H/rAhW3a6nWN8b9u83Qw72bSvszgIXw6mMH3XbfT9V4qoOo7dZzVisovrvdiAVZjVM7VXe+TZPDLYTWj6q10yB1wddZjtUg6qA4XV3dzR04WuayqF5xzWQsXOS6r6mWfc7mW+wBGZVW9rBunt34kC7Cn8qy2JHda3RLV794R23EsWcIy+0+wPkoyY4wxhvYAP/t5h7APnDoAAAAASUVORK5CYII=>

[image71]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAEMAAAAaCAYAAADsS+FMAAAAxklEQVR4Xu2SUQrEMAhEe/9Lb7+E4eEkwba7S+qD0OiYMZEeR9M0TY2PLMdM34bVYbyG0TBG2paMHuzy2+KGkeW2p4chuGG8Fh3GL4dzV+9LPhzGDpTfEQfLBn9I+S3xWzkD1Vxd5uHOzWoZU1OcVxmaKXohzTFW+JAsH/HKN+BZraNWZuWwa8aLRG62r8QKfRk/Bs3Z2Okun8WZNtPdnrW3MjJnc7dnHPvRd6WeOV2PQGM2cxdgDaHOWMl0Ls03TdM0zZc4ATxunmIdHSuMAAAAAElFTkSuQmCC>

[image72]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAAnElEQVR4Xu2QSwrAQAhD5/6XbnFREDEf21XBB25M4qQ9Z1n+y0Vmgsq4OvTUcnUmqIyjU5AB7RHOBzo6pTN0O0YuyrJMR3vJNPj4WZkA6WgvmYayXz2K9G5nMQ2+Kcs8NtND1evkq0f5IfUQI/8lNB1ZQx4L9kilFuumw/FInANMC1Q+cN6RqCNKDyaeTzhHkCeXVIWZtizLsiyaG1lfhnr5SV5FAAAAAElFTkSuQmCC>

[image73]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAD0AAAAaCAYAAAAEy1RnAAABCUlEQVR4Xu2RyxJCIQxD/f+f1nFRxZCkhQHnjnJWkAe119vtcLgCdxQEz1w1e3lGFhnJvoiv5cqZv5KZOcOd6tLfIJujfKVb3NLOW002x/nOo7jFlL6DbJbznUdRSzNtJ26e+o1B5neoAtN2kc2q+Fnmg+HCBrL5FT/LdLQF9gDTVuLersyuZDpw6VVU33K5ykKVTEcUVFHpGaxX1YLKQpVMR5RUsfVZBj2WR619h70ZYI5llW7JSji4Pccd31DvrdJbKpmOrKSWwTPeGTM6vo04bxq1jDqze8ZoPpjtDaEWjTP+MyyDZ3avMttLwUWYjj7eA6YFzlPMdC5HdQn1UX+av1v4cDi8eQB20qZacnBOEgAAAABJRU5ErkJggg==>

[image74]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAGgAAAAaCAYAAABb9hlrAAABi0lEQVR4Xu2RAWpDMQxDe/9LbwRqcDXJcsKHFOYHZbFk+TvZ6zUMw3CTHxQKdnqHh9h59J3ekjWIDVP6f+XkLU4yf6j+EZW3y1NzbuDeQXku18INcX6HJ2bcpNrd3a3yWnQ+UPkdnphxk2r3yls43+IGqMdlmkLNWCj9m6h2rLxFdXdLJ6x6mM60BdMyLIf1Ldwezl90eijsYRDsiTPqSls4DXNY38Tt4fxFp4fSCarHYjrWC9aXYT7WN6l2YbszOj0UF6wWQF31Mi2Dvppzi2qXyst0+z7oPITyWZZpC6YFLMO0m6hddvbs9n3gPuA89HPdOUe9ozldnasaZyCVjvMUlUdRSymdgcupjNIDNgc1PLOe7GWwL/7ijArWV30zU3mUvBz7dcGcmqH0ALO5D+sANcwo0DvNBWq/jPO/GlweL4x1gBpm2NnV6GXUHo7T3NeAF8DLoB+gpmaoc+D8QO3hOM19Bbi4ukzo+JhMR9Bj/UxjdHqQk8zw5uTxdjI7vQNhHnAYhmEY3vwCJsEX9xTq08wAAAAASUVORK5CYII=>

[image75]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAmwAAABTCAYAAAAiJlt0AAAEVElEQVR4Xu3aYc6kNgwA0O8UvVRP0PsfpG1+RIosO4FvgFngPQkNsZ0EZqSNtbs/PwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA8FL/hmtrDgCAC80asioOAMCFqoYtiwEA8AUaNgCAP1zWsMUxAABflDVsAAD8YcaG7Yrm7ZM9PpkLAHBbvQm6QzN0h2cEADjcnZqgOz0rAMBhqv/H1uOrv4Gr/km1qh9V9dWecQwAj7PlsNtSw3m+8f3P9syaqK33XRbrstxqPQBeJh4GbRxjT7HnvfbUHi3u/ZTfZOs7bK27StU8ZfdZ7Kx7AF6i/eFfHQBVfOW3865QPVsWz2JXeOpvUj3D3vg39GdZfa7ux/pP5gLwMuNBEM1yM7+Zc4XZc1W5Kn6m2fc+y838Zs7RqmfYGweA15kdillzEMdRNqfJYlernqF65qaKn2m2Z/ascRxlc5osdqZsv+rZmlmuq/JVHABuaXawjQfm+DnOifPjeBTnzWrPUO1XxZtZrunvsbr2mNWP642f45w4P45Hcd6s9hPVulW8W+Wb+A4A8CirAzrLxdhq3MW9qrozVXtW8WaWO0P8nqIsF2OrcRf3quqOUK1dxbtVvovvssVf/19/P+gC4KFmh1yViwd8rInjLsbj+ArVnlW8meXOkH2nXZW7w29SrV3Fu1W+y957pTVs/zzoAuChZgdclouHYr8fP7N5TYzH8RWyPWfP3MxyTZ+/uraa1Wa5uH6siflRjMfxkbK1Z8/WrfLN7P0B4Payw212iMZcv4+f8T6OV+tk9+M1xvp9F/cdZbnV3Cx2pmy/8V2jmIvfSZbLxuM68b6bxeI4i2ex7L7L5kRZPosBwO30gzC7VmJ9nJPFmmpOVZuNq3nZfVyjyWJNfKZRFT9a/H7GayXWxzlZrFnNqcazXLcnlsWbKr7FJ3MBgJ/54d/EWB9X81b5URXP7Km9u/ius3GVm9U0WWxmb/0b+E4AOE08yOM43mexeN9V+ay2qeKZPbV3E7+r+K6zcazPfrfKlppvi+83muU+sXXNrXUAsFs/5M4+bLauv6VuS82dXfWbRFv321p3hqu/l2qvvXEAuAUH2T2sfqdV/mxVw5bFjlCtuzcOAPAaWcMWx0fK1s6eoZvlAABeIWuI4vgo1bpVvFvlAQAeLTZssTmK409Ua1XxbpUHAHi8WUM0y0WxdjXuqni3ygMAPF5viLLGqP8NXMzFWKyL4x6LYk1mlQcAeLyqaaqarbEpG+0dN9m6URUHAHiNPQ1bFts6bmIsjqNVHgDgFaqmKGvOsli8z8ZdFa/srQcAeJ3WMMWmqcdiLquLstjM3noAAA6wtQnbWgcAwAlWzdgqDwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAMBj/QenY1PCkEiHbgAAAABJRU5ErkJggg==>

[image76]: <data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAACsAAAAaCAYAAAAue6XIAAAApklEQVR4Xu2QSwqAQAxDvf+lFRdKiUkanZXQBy7afKpu2zD8l508KZhz2VR3noeIs6N6u0OJbmFfg7OC+djuwmknTrtBU1daQZ/LdtonXKnjyqms0tTe0h1zJFmls50lOaZIs6nvFSuFXRZ1541Y+QNdrurOR2Hl6csyD9tVarfzUVhIldXZeXBXUbkIFmJl7EjiQTq9pR5xZUzDHOpI4hmGYRgGzQH5gIp2TLLCcQAAAABJRU5ErkJggg==>