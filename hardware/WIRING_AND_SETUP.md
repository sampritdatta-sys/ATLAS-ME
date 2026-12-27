# ATLAS Real Hardware Wiring & Bringup Guide

Configured directly for your parts list (~Rs 67,200):

| Part | Role | Connection |
|---|---|---|
| **Raspberry Pi 5 (8GB)** | Brain (Ubuntu 24.04 + ROS 2 Jazzy, SLAM Toolbox, Nav2) | Powered by **5V / 5A buck converter**; USB to RPLIDAR + ESP32 |
| **RPLIDAR A1M8** | 360° laser scanner (12 m range) | Top deck (clear 360° view), USB → Pi 5 (`/dev/ttyUSB0`) |
| **ESP32** | Real-time PID, encoders, IMU, 500 ms watchdog | USB → Pi 5 (`/dev/ttyUSB1`) @ `115200` baud |
| **Cytron MDD10A** | Dual brushed DC motor driver | 3S LiPo power input; `PWM`/`DIR` from ESP32 |
| **2× Geared 12V Motors w/ Encoders** | Drive wheels + odometry feedback | M1/M2 outputs on Cytron; encoders → ESP32 (via 3.3V divider if 5V!) |
| **Chassis Kit** | 2 decks, 2 mid drive wheels, front & rear casters | Heavy parts on lower deck; Pi 5 + Lidar on top deck |
| **3S LiPo (11.1V) + 5V/5A Buck** | Single power source | LiPo → 10A fuse → switch → Cytron + Buck → Pi 5 |
| **MPU6050 IMU** | Gyro Z turn stabilization & odometry fusion | ESP32 I2C (`SDA=21`, `SCL=22`, `3.3V`, `GND`, addr `0x68`) |

## ESP32 Pinout (`hardware/esp32_pid_cytron/esp32_pid_cytron.ino`)

All 4 encoder pins support internal `INPUT_PULLUP` and interrupts (no GPIOs 34/35).

| Signal | ESP32 Pin | Connects To |
|---|---|---|
| Left Motor PWM | `GPIO 25` | Cytron `PWM1` |
| Left Motor DIR | `GPIO 26` | Cytron `DIR1` |
| Right Motor PWM | `GPIO 27` | Cytron `PWM2` |
| Right Motor DIR | `GPIO 14` | Cytron `DIR2` |
| Left Encoder A / B | `GPIO 32` / `33` | Left encoder A/B (use 3.3V divider if 5V!) |
| Right Encoder A / B | `GPIO 18` / `19` | Right encoder A/B (use 3.3V divider if 5V!) |
| IMU SDA / SCL | `GPIO 21` / `22` | MPU6050 `SDA` / `SCL` (power from `3.3V`) |
| Common GND | `GND` | Tie **ALL** grounds together |

## Pre-Set Defaults (Common Amazon India Parts)
All code files already ship with these standard off-the-shelf defaults so you can flash & test immediately:

| Parameter | Default Value | Typical Amazon India Part |
|---|---|---|
| `WHEEL_RADIUS` | `0.0325 m` | 65 mm × 26 mm rubber wheel |
| `WHEEL_SEPARATION` | `0.22 m` | 2-deck chassis (220 mm track width) |
| `GEAR_RATIO` | `30:1` | JGB37-520 12V (~110–150 RPM) metal gear motor *(change to `45` if you buy 1:45)* |
| `ENCODER_PPR` | `11` (`1320 ticks/rev @ 4×`) | JGB37-520 integrated Hall-effect quadrature encoder |
| `MPU_ADDR` | `0x68` | Standard GY-521 MPU6050 I2C breakout (`SDA=21, SCL=22`) |

Typical JGB37-520 6-pin wire colors *(double-check your motor's listing!)*:
- **Red / White** → Motor +/- (Cytron MDD10A `M1A`/`M1B` or `M2A`/`M2B`)
- **Blue** → Encoder VCC (connect to **ESP32 3.3V** for safe direct 3.3V logic)
- **Black** → Encoder GND (common GND)
- **Yellow / Green** → Encoder A / B signals (ESP32 `32`/`33` left, `18`/`19` right)

## Before Your First Real Drive (5-Minute Calibration)
1. **Verify or adjust** the defaults above if your delivered motor/chassis differs:
   - `WHEEL_RADIUS`, `WHEEL_SEPARATION`, `GEAR_RATIO`, `ENCODER_PPR` (firmware uses full **4× quadrature** interrupts on A and B)
2. **Keep ATLAS completely still for 1.5 seconds after power-on** while the MPU6050 calibrates its gyro Z bias.
3. **Wheels-off-the-ground direction test**: send `V,0.15,0.0` in Serial Monitor (`115200` baud). If either wheel spins backward, flip `INVERT_LEFT_MOTOR` or `INVERT_RIGHT_MOTOR`. Check that `leftTicks` and `rightTicks` both **increase** when moving forward (otherwise flip `INVERT_LEFT_ENC` / `INVERT_RIGHT_ENC`).
4. **Test the watchdog**: stop sending `V,...` lines — both motors must stop within `0.5 s`.

## Running on the Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy)
```bash
# 1. Install ROS 2 packages, serial permissions & build workspace
chmod +x pi5_setup.sh && ./pi5_setup.sh

# 2. Bring up real hardware (RPLIDAR A1M8 + ESP32 + IMU fusion)
ros2 launch atlas_navigation real_robot_bringup.launch.py \
  lidar_port:=/dev/ttyUSB0 esp32_port:=/dev/ttyUSB1

# 3. Map the room live with SLAM Toolbox
ros2 launch atlas_slam slam.launch.py use_sim_time:=false

# 4. Option A: Autonomous collision-free wandering to scan the room
ros2 run atlas_firmware_test wander_search_node

# 5. Option B: Follow a person in front of the RPLIDAR A1M8
ros2 run atlas_firmware_test lidar_follow_node

# 6. Option C: Manual keyboard drive
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 7. Option D: Full Nav2 navigation (set 2D Goal Pose in RViz)
ros2 launch atlas_navigation real_robot_nav.launch.py
```

## Power Safety Notes
- Always use a **10A inline fuse**, **main power switch**, and a **3S LiPo low-voltage buzzer** (stop before `9.9V` / `3.3V` per cell).
- Use a **5V / 5A** regulated buck converter for the Raspberry Pi 5 so SLAM + Nav2 don't trigger under-voltage resets.
- Check wheel contact height: the two middle drive wheels must press firmly on the floor alongside the front and rear casters.
