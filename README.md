# Inverted_Furuta_Pendulum
Real-time ESP32 control system for a Furuta pendulum, combining energy-based swing-up, balance-assist, and feedback stabilization. Includes AS5600 sensing, velocity estimation, calibration, safety limits, fault handling, OLED monitoring, and serial telemetry for tuning.

# Furuta Pendulum — ESP32 Controller

Real-time ESP32 control system for a **Furuta pendulum**, combining energy-based swing-up with feedback-based upright stabilization.

## Overview

This project controls a rotary inverted pendulum using an ESP32, two AS5600 magnetic encoders, and a TB6612FNG motor driver.

The controller operates through three main stages:

```text
Hanging Pendulum
       │
       ▼
   SWING-UP
       │
       ▼
BALANCE ASSIST
       │
       ▼
    BALANCE
       │
       ▼
 Upright Pendulum
```

The system estimates the arm and pendulum angles and their velocities in real time. It uses the pendulum's estimated mechanical energy to drive the swing-up motion and feedback control to stabilize the pendulum near the upright position.

Additional features include sensor calibration, velocity filtering, arm soft-limit braking, motor output limiting, fault detection, OLED monitoring, and serial telemetry for controller tuning and failure diagnosis.

## Hardware

* ESP32
* 2× AS5600 magnetic rotary encoders

  * Arm encoder → `Wire`
  * Pendulum encoder → `Wire1`
* TB6612FNG motor driver
* DC motor
* SSD1306 128×64 OLED
* 1/2-inch PVC structural frame
* Furuta pendulum mechanism

### Pin Configuration

| Component           | ESP32           |
| ------------------- | --------------- |
| Arm AS5600 SDA      | GPIO 18         |
| Arm AS5600 SCL      | GPIO 19         |
| Pendulum AS5600 SDA | GPIO 21         |
| Pendulum AS5600 SCL | GPIO 22         |
| Motor PWM           | GPIO 12         |
| Motor IN1           | GPIO 27         |
| Motor IN2           | GPIO 14         |
| Motor STBY          | GPIO 26         |
| OLED                | `Wire1`, `0x3C` |

## Structural Frame

The main structural frame uses **1/2-inch PVC pipe** rather than fully 3D-printed supports. This provides a lightweight structure while avoiding potential long-term deformation or layer separation from 3D-printed parts under continuous mechanical loads.

3D-printed components are used where custom geometry is required, such as sensor and bearing mounts.

## Control Architecture

### 1. Swing-Up

The controller estimates the pendulum's mechanical energy and drives the arm to increase the pendulum's energy until it approaches the upright position.

The swing-up controller also includes:

* Periodic kick control at low pendulum velocity
* Energy-based pumping
* Arm soft-limit braking
* Wall-retreat bias
* Motor command slew limiting

### 2. Balance Assist

When the pendulum approaches the upright position, a short intermediate control stage helps capture the pendulum before full stabilization.

The transition requires both:

* Pendulum angle within the capture gate
* Pendulum angular velocity below the specified threshold

### 3. Balance

The balance controller uses feedback from:

* Pendulum angle
* Pendulum angular velocity
* Arm position
* Arm angular velocity

The controller gradually blends in its output when entering balance mode to avoid an abrupt control transition.

## Sensor Processing

The AS5600 sensors provide angular measurements that are converted into continuous/unwrapped angles. Angular velocity is estimated using configurable multi-sample windows and IIR filtering.

The velocity window changes depending on the control mode:

* **Swing-up:** 16 ms window
* **Balance:** 8 ms window

The shorter balance window reduces control latency, while additional filtering helps reduce measurement noise.

## Calibration

On startup, the pendulum must be held **still and pointing straight down**.

The controller samples the pendulum encoder and calculates `ALPHA_DOWN_OFFSET`.

The resulting value is printed to the Serial Monitor and can then be hardcoded into:

```cpp
float ALPHA_DOWN_OFFSET = ...;
```

Before operation, verify:

1. Moving the arm in the positive direction increases `theta`.
2. Moving the pendulum toward upright increases `alpha` toward `180°`.
3. A positive pendulum displacement produces the correct arm response.

Direction settings can be adjusted using:

```cpp
MOTOR_DIR_INVERT
PEND_DIR_INVERT
BALANCE_SIGN
```

## Tuning

The recommended tuning sequence is:

1. Verify sensor and motor directions.
2. Calibrate `ALPHA_DOWN_OFFSET`.
3. Tune the swing-up controller.
4. Tune the balance controller.
5. Adjust capture gates and velocity thresholds if necessary.
6. Verify the arm soft limits and safety behavior.

Important parameters include:

```cpp
SWING_GAIN
ENERGY_TARGET_MARGIN
K_ALPHA
K_ALPHA_DOT
K_THETA
K_THETA_DOT
CAPTURE_ANGLE_GATE1_DEG
CAPTURE_ANGLE_GATE2_DEG
CAPTURE_RATE_GATE2_DEG_S
```

The controller also records the longest successful balance duration and reports the conditions when balance is lost. Losses are classified as:

* `BLEND_LOSS`
* `FAST_FALL`
* `OSCILLATING`
* `DRIFTING`

## Safety

The controller includes several protective mechanisms:

* Motor PWM limit
* Arm soft-limit braking
* Sensor failure detection
* Invalid encoder-step detection
* Motor shutdown on fault
* Arm-limit fault detection
* Controlled swing-up command slew

If a fault occurs, the motor is disabled and the system requires a power cycle to recover.

## Monitoring

The OLED displays the current control mode, pendulum angle, arm position, energy during swing-up, balance duration, and motor command.

Serial telemetry provides:

```text
theta, theta_dot, alpha, alpha_dot, alpha_err, hold_s, mode, cmd
```

This data can be used to analyze oscillations, tuning problems, and balance failures.

## 3D-Printed Components

The project uses some externally created 3D-printable components.

### AS5600 Bearing Mount

The project uses the **AS5600 Bearing Mount** from Scott Bez1's `AS5600Knob` project.

Original model:

* [AS5600BearingMount.stl](https://github.com/scottbez1/AS5600Knob/blob/master/AS5600BearingMount.stl)
* [Original repository](https://github.com/scottbez1/AS5600Knob)

Print settings used:

* 0.15 mm layer height

Please refer to the original repository for the applicable license and attribution requirements.

## Project Status

Experimental control system under development. Controller parameters are tuned for the current mechanical configuration and may require adjustment for different pendulum dimensions, mass, motor characteristics, or mechanical geometry.
