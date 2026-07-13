# *This is a readme file for old version test program! Will create now readme file later.*

# SOUL-SYNC HARDWARE TEST PROGRAM BASED ON XIAOZHI FRAMEWORK

This project is a hardware bring-up and validation test built on top of the XiaoZhi framework for a custom ESP32-S3-based device. It is used to verify whether the core hardware modules can be initialized and operated correctly within the XiaoZhi software architecture, including display, audio, communication, power monitoring, sensing, and external peripheral interfaces.

## Overview
Soul-Sync is intended as a board-level validation project rather than a standalone application demo. The project focuses on confirming that the custom ESP32-S3 hardware platform can run stably with the XiaoZhi framework and that the main onboard or connected peripherals work as expected.

## Validation Scope

### Direct hardware validation
- [x] ESP32-S3 boot and serial logging
- [x] Motor interface
- [x] Battery voltage reading
- [x] IMU function
- [x] NFC communication
- [x] Display initialization and basic screen output

### Validation through XiaoZhi framework integration
- [x] Display interaction within XiaoZhi
- [x] Speaker / audio playback
- [x] Wi-Fi communication
- [x] General framework runtime stability

### Notes
- NFC basic communication has been verified. The hardware design may still be upgraded in future iterations.

## Development Environment
- Framework: [XiaoZhi-esp32-2.2.2](https://xiaozhi.me/home/en/)
- ESP-IDF: v5.5.3
- Target: esp32s3
- Python: 3.13
- OS: Windows 11
- Build system: CMake + Ninja + idf.py

## Hardware Platform

### MCU
- ESP32-S3-WROOM-1-N16R8

### Peripherals
- Display: SH8601 QSPI AMOLED
- Audio amplifier: MAX98357
- NFC: ST25DV04KC
- Storage: TF card via SDMMC
- Battery ADC: ADC1 Channel 4
- IMU: onboard / external IMU module used for motion sensing
- Motor interface: validated for external motor-related connection testing

### Pin Configuration
All board-level pin definitions are centralized in `config.h`, including the pin assignments for display, audio, storage, sensors, and other peripheral modules. Please refer to `config.h` for the complete hardware pin mapping.

## Software Architecture
This project is built on top of the XiaoZhi framework.

Main responsibilities:
- XiaoZhi core: task scheduling, audio pipeline, interaction logic, and communication framework
- Board support layer: peripheral initialization and pin configuration
- Application test logic: hardware verification and runtime diagnostics

Key customized parts:
- Board configuration
- Display driver adaptation
- Audio device configuration
- ADC battery measurement
- IMU and NFC test integration
- External peripheral interface tests

## Build and Flash

Before building this project, make sure the ESP32 / ESP-IDF development environment has been set up correctly.

### Step 1. Prepare the ESP-IDF environment
Install and configure the ESP-IDF environment first, and make sure the target platform is `esp32s3`.

### Step 2. Prepare the XiaoZhi framework source code
Copy or clone the complete XiaoZhi framework source tree, and place the Soul-Sync board/project files in the corresponding framework directory.

### Step 3. Generate the release binary
Run the following command in the project root directory:

```bash
python scripts/release.py esp32-soul-sync-test01
```
This command generates the release package for the Soul-Sync hardware test target.

### Step 4. Extract the generated binary package

After the release package is generated, extract the corresponding output files under:

releases/v2.2.2_esp32-soul-sync-test01/
### Step 5. Flash the firmware

Use esptool to flash the merged binary to the ESP32-S3 device:

python -m esptool --chip esp32s3 --port COMx --baud 460800 write_flash 0x0 releases/v2.2.2_esp32-soul-sync-test01/merged-binary.bin

Replace COMx with the actual serial port of your device.

## Functional Test Summary

The current test program is mainly used to validate the following hardware and system functions:

- Motor-related hardware interface
- Battery voltage acquisition
- IMU communication and function
- NFC communication
- Display initialization and rendering
- Speaker playback through XiaoZhi
- Wi-Fi communication through XiaoZhi
- General boot and framework runtime behavior

## Expected Behavior

After flashing, the device should:

- Boot normally
- Output logs through the serial port
- Initialize the display successfully
- Enter the XiaoZhi runtime framework
- Support speaker playback and Wi-Fi-related framework functions
- Report valid readings for battery, IMU, NFC, and other tested hardware modules

## Current Status

| Module | Status | Notes |
|--------|--------|-------|
| ESP32-S3 boot | OK | Stable |
| Serial logging | OK | Normal output |
| Display | OK | Initialization and rendering verified |
| Speaker | OK | Verified through XiaoZhi |
| Wi-Fi | OK | Verified through XiaoZhi |
| Battery ADC | OK | Reading available |
| IMU | OK | Functional |
| NFC | OK | Basic communication verified |
| Motor interface | OK | Interface validated |
| TF card | OK | Available via SDMMC |

## Known Issues

- NFC hardware may still be upgraded in future hardware revisions.
- Some modules are currently validated mainly from a bring-up and functional perspective rather than through long-term stress testing.
