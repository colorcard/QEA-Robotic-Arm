# Source Index

## Vision

- `vision/k230/main.py`
  - Captures RGB565 frames.
  - Performs LAB-threshold color block detection.
  - Crops and resizes digit ROI to 32 x 32.
  - Runs KPU digit classification.
  - Writes 9-byte target data through I2C slave mode.

## Robotic Arm Firmware

- `firmware/arm/Core/Src/main.c`
  - Main state machine for target command reception, vision alignment, grasping, lifting, release, and reset.
- `firmware/arm/Core/Inc/main.h`
  - Key alignment and mechanical parameters.
- `firmware/arm/Hiwonder/Arm/src/robot_arm.c`
  - Arm coordinate control, servo mapping, gripper and wrist interfaces.
- `firmware/arm/Hiwonder/Peripherals/Src/wonder_mv.c`
  - I2C visual result parsing.
- `firmware/arm/MDK-ARM/LeArm.uvprojx`
  - Keil project file.
- `firmware/arm/LeArm.ioc`
  - STM32CubeMX configuration.

## Chassis Firmware

- `firmware/chassis/User/main.c`
  - Chassis main loop and scheduling.
- `firmware/chassis/User/Chassis.c`
  - Differential-drive mixing, encoder feedback, speed control, ramp limiting.
- `firmware/chassis/User/PID.c`
  - PID controller implementation.
- `firmware/chassis/Hardware/BlueSerial.c`
  - Bluetooth serial packet reception.
- `firmware/chassis/Project.uvprojx`
  - Keil project file.

## Documentation

- `docs/task_materials/QEA课程任务定义.md`
  - Original task definition.
- `docs/task_materials/设施材料清单.md`
  - Hardware/materials list.
- `docs/task_materials/实物照片/`
  - Prototype and field demonstration photos.
