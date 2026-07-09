# QEA Robotic Arm

Visual-guided mobile robotic arm project for the QEA II final project.

The system combines a differential-drive chassis, a K230 vision module, and an STM32-controlled robotic arm. The chassis is manually driven close to the target area by Bluetooth remote control. After stopping near the blocks, the K230 detects target color/digit information and sends a compact 9-byte packet to the arm controller. The arm then performs visual alignment, inverse-kinematics motion, grasping, lifting, and reset.

## Repository Layout

```text
QEA-Robotic-Arm/
├── vision/
│   └── k230/                    # K230 vision recognition script
├── firmware/
│   ├── arm/                     # STM32 robotic arm CubeMX/Keil project
│   └── chassis/                 # STM32 differential chassis Keil project
├── docs/
│   └── task_materials/          # Task definition, photos, hardware materials
└── LICENSE
```

## Main Features

- K230 camera-based color block detection.
- Digit ROI classification with a KPU model interface.
- Fixed-length I2C vision packet: `id, cx, cy, w, h`.
- STM32 robotic arm state machine for search, visual alignment, grasp, lift, release, and reset.
- Two-wheel differential chassis with Bluetooth joystick control, encoder feedback, PID control, PWM limiting, and timeout stop.

## Hardware Overview

- Vision: Yahboom K230 vision module with camera.
- Robotic arm: LeArm-style multi-servo arm with gripper.
- Arm controller: STM32F103-based control project.
- Chassis: rear dual-wheel differential-drive platform.
- Chassis controller: STM32F103 with motor driver, encoders, Bluetooth serial module.
- Power: independent chassis power and servo-side regulated power.

## Key Parameters

| Item | Value |
| --- | --- |
| Camera resolution | 640 x 480 RGB565 |
| K230 I2C slave address | `0x10` |
| Vision packet length | 9 bytes |
| Arm alignment center | `(320, 135)` |
| Alignment deadband | 10 px / 6 px |
| Chassis control period | 50 ms |
| Chassis command timeout | 500 ms |
| Gripper open / close pulse | 600 / 1300 |

## Firmware Entry Points

| Module | Entry / Key Files |
| --- | --- |
| K230 vision | `vision/k230/main.py` |
| Robotic arm main control | `firmware/arm/Core/Src/main.c` |
| Robotic arm IK/control | `firmware/arm/Hiwonder/Arm/src/robot_arm.c` |
| Arm vision data parsing | `firmware/arm/Hiwonder/Peripherals/Src/wonder_mv.c` |
| Chassis main control | `firmware/chassis/User/main.c` |
| Chassis control loop | `firmware/chassis/User/Chassis.c` |
| Chassis PID | `firmware/chassis/User/PID.c` |
| Bluetooth serial | `firmware/chassis/Hardware/BlueSerial.c` |

## Build Notes

### K230

Copy `vision/k230/main.py` and the digit model file expected by the script to the K230 SD card. The script expects the digit model at:

```text
/sdcard/digit.kmodel
```

### Robotic Arm

Open the STM32 arm project in STM32CubeMX/Keil:

```text
firmware/arm/LeArm.ioc
firmware/arm/MDK-ARM/LeArm.uvprojx
```

### Chassis

Open the chassis Keil project:

```text
firmware/chassis/Project.uvprojx
```

## Team

Project team: Li Wenqing, Shao Xingming, Wang Haoyu, Liu Changhong, Guo Jingxiang, Shen Jiawei.

Instructor: Zhou Xuan.

Date: 2026-07-09.
