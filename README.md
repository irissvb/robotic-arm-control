# Robotic Arm Control (Arduino Mega & MIT App Inventor)

Robotic arm control project, including the final non-blocking Arduino Mega firmware, auxiliary calibration/PID scripts, the MIT App Inventor Android project, CAD models, and reference media.

## System Scope & Hardware
- **Microcontroller:** Arduino Mega 2560 (USB serial at 115200 baud for diagnostics; `Serial1` at 9600 baud for HC-05 Bluetooth)
- **Active Control Architecture (Final Firmware):** 3-DOF operation with **Base** (`0–270°`), **Shoulder** (`275–315°`, PID + gravity/linearization), and **Gripper servo** (`45–90°` on pin 4). The elbow motor is left unpowered and mechanically fixed to the shoulder in the final demonstration.
- **Sensors & Multiplexing:** AS5600 magnetic encoders on channels `0` and `1` of a TCA9548A I2C multiplexer (`0x70`)
- **Actuation & PWM:** L298N drivers with custom timers (`20 kHz` on Base/Shoulder via Timers 1 & 4; `31.3 kHz` on Elbow via Timer 2)
- **Power:** 24 V supply with emergency stop stepped down to 12 V via DC-DC converter

## Joint Limits (Final 3-DOF Firmware)
In the final version of the robotic arm, the active joints are bounded to **Base: 0°–540°** (multi-turn tracking with software safety cutoff at ±15° margin), **Shoulder: 275°–315°** (gravity-compensated PID control with filtered encoder cutoffs), and **Gripper: 45°–90°** (servo on pin 4, with 90° open and 45° closed presets); the elbow remains mechanically fixed and unpowered in this configuration.

## Repository Structure
- `src/robotic-arm/robotic-arm.ino` — Final non-blocking firmware (`TS_MS = 10 ms`) integrating PID control, safety cutoffs, USB/Bluetooth parsers, and telemetry.
- `app-inventor/RoboticArm.aia` — Exported MIT App Inventor project for wireless slider control.
- `cad/` — Modified Solid Edge assemblies and parts in `.stp` format.
- `tools/` — Auxiliary validation scripts and tuning artifacts (`encoder-test/`, `gravity/`, `PID-calculation/`, `tuning.py`, and `pid-optimum-*.json`).
- `media/` — Electrical diagram, CAD render, app screenshots, and block diagrams.
- `docs/` — Final project report (PDF) and presentation slides (PPTX).

## Demonstration Videos
**YouTube Playlist:** https://www.youtube.com/playlist?list=PLaq8SJXE11Ow