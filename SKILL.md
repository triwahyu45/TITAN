---
name: titan
description: "Robotics, Edge CV & Embedded playbook covering STM32 HAL, ESP32/FreeRTOS (Omni FOC, Dual-OLED, NVS, ESP32-CAM), ROS 2, edge CV, Ackermann/Stanley, RPLidar, PID/Nav2/MuJoCo RL, Wokwi CI, Ichibot, and IDLineBot line followers. NOT for APK/BLE RE (xray)."
license: MIT
compatibility: Python 3.10+, PlatformIO/Arduino/STM32Cube, ROS 2 (Humble/Jazzy), Linux/Windows
---

# Titan — Robotics, Edge CV & Embedded Ops

End-to-end field playbook for autonomous robots, edge vision nodes, and microcontroller hardware.

---

## Routing Matrix by Language & Platform

| Language / Platform | Sub-Module(s) | Key Coverage |
| :--- | :--- | :--- |
| **STM32 (`Bahasa C` / HAL)** | [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Zero-`HAL_Delay()` super-loop, `millis()` state-machine & Wokwi Playwright verification, 3-wheel dead-wheel midpoint odometry, CAN-bus bitmasks + `CAN_Fail()` watchdog, DMA UART, & field pitfalls |
| **ESP32 / Arduino (`C++` / FreeRTOS / PlatformIO)** | [`references/esp32-drivers-and-competition-ops.md`](references/esp32-drivers-and-competition-ops.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Bare-register MPU6050/clone IMU + NVS offsets, PCA9685 + ZK-5AD brake/deadband, 4-wheel Omni FOC + 20 Hz WebSocket telemetry, Core v3.x WPA2-Enterprise (Eduroam), dual-I2C `800 kHz` Dual-OLED FreeRTOS, offline-first NVS IoT metering, ESP32-CAM brownout-safe capture, & WS2812 RMT |
| **Linux / NUC (`Python` / `C++` ROS2 & Edge CV)** | [`references/edge-cv-and-nuc.md`](references/edge-cv-and-nuc.md), [`references/detector-choice.md`](references/detector-choice.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md) | V4L2 60fps threaded camera, sub-ms Ridge lane tracker, Ackermann Stanley + 3-gate debounce, RPLidar A2M12 (`256000` baud), RF-DETR (Apache-2.0) vs YOLO (AGPL-3.0), pinned ROS 2 Humble/Jazzy, PlatformIO CI, OS E-stop, & udev `*...#` framing |
| **Control, Planning & Sim (`Python/NumPy` & `FORGE`→MuJoCo)** | [`references/robotics-sim-and-control.md`](references/robotics-sim-and-control.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Line follower boom/rollover physics, PID anti-windup & `alpha=0.25` D-filter, IMU fusion, Nav2 Smac-2D A*, MCAP, `500 Hz` NumPy RK4, Curriculum RL, & FreeCAD→MuJoCo |
| **Mechanical Design for Robots (3D-printed swerve/drivetrains, Inventor)** | `FORGE` → [`forge/references/compact-robotics-2d-first-and-fdm-dfm.md`](https://github.com/triwahyu45/FORGE/blob/main/references/compact-robotics-2d-first-and-fdm-dfm.md), [`forge/references/inventor-com-and-mcp.md`](https://github.com/triwahyu45/FORGE/blob/main/references/inventor-com-and-mcp.md) | 2D-first 1:1 layout (envelope, motor/cable clearance, Z stack-up, ramp breakover), support-free PETG DFM, coaxial differential reduction/torque math, Inventor COM/MCP automation |
| **Ichibot / CHIOS (`C++` Line Follower)** | [`references/ichibot-chios-firmware.md`](references/ichibot-chios-firmware.md), [`references/ichibot-plan-and-sensors.md`](references/ichibot-plan-and-sensors.md), [`references/ichibot-sim-physics.md`](references/ichibot-sim-physics.md), [`references/ichibot-ultimate5-max-docs.md`](references/ichibot-ultimate5-max-docs.md), [`references/lf-lqr-control-theory-and-tuning.md`](references/lf-lqr-control-theory-and-tuning.md) | 14-sensor curved arc, complete legal OLED/Plan knobs (`wd/wb/rpm/PPR/enableRpm/lostLine/mode_delay/LQR`), `.xlsx` backup, 4 kHz tire-slip simulator, anti-spill CUDA kernel & hybrid FP32/FP64 architecture, telemetry-guided Multi-Island optimizer, pro tuning protocol (train/val/test, CRN, LCB), Pre-Flight & Cloud GPU Approval Gate |
| **IDLineBot / IDLineBot OS (`ESP32-S3/S2/C3` & Sim)** | [`references/idlinebot-simulator-and-os.md`](references/idlinebot-simulator-and-os.md) | ST7789 240×240 TFT OS (`M00–M15` × `P:000–P:120` × `CP 00–15`), 18 `SET CONFIG` menus, 16 IR + Hybrid Analog Error (`ANALOG/SMOTH`), 7× `PID/LQR` + `LPF` slots, Newton-2D/Kinematika simulator physics, Blockly blocks, Web Serial & 7-target ESP32 Web Flasher, comparison vs Ichibot |
| **Robotics Build Lab & Free Curriculum Library** | [`references/robotics-build-lab-and-library.md`](references/robotics-build-lab-and-library.md) | 5 canonical robot architectures (Rover+4-DOF arm, 6-axis spherical-wrist arm, 12-DOF QDD quadruped, 5" 4S quadcopter, Uno R3), hardware sizing formulas (E12 LED, 2× servo torque, 80% LiPo, ADC divider, HC-SR04/PWM/IK/PID/H-bridge shoot-through), 7-step roadmap & curated free courses/tools (MIT Tedrake, Modern Robotics, ROS 2 Jazzy, LeRobot/SO-ARM100) |

---

## Mandatory Self-Audit & Revise-Before-Delivery Gate

Before declaring any robotics, CV, or embedded task done:
1. Run the actual build/flash/test command and inspect live serial output (`pio device monitor`) or real inference FPS logs — never assume success.
2. For CAD-to-MuJoCo assets, visually inspect rendered simulation frames to verify collision meshes and joint limits.

## Weekly Update Check (Read-Only)

At most once every 7 days, if `~/.config/arsenal/check_updates.py` exists, run `python -B ~/.config/arsenal/check_updates.py --quiet`. It compares local commit SHAs against public `triwahyu45/ARSENAL/skills.lock` over HTTPS with zero telemetry, zero user/device identifiers, and never auto-overwrites files. When an update exists, notify the user with the manual update command (`git pull --ff-only` or re-run the installer); stay silent otherwise. Disable anytime with `--disable`.

## Optional Skill Feedback (One-Time Consent)

The ARSENAL installer asks once (default **off**). Standalone setup may offer the same choice once during installation. During tasks, missing or outdated `~/.config/arsenal/feedback.json` means off. Never interrupt work for feedback or queue reports without opt-in. Consent applies across ARSENAL skills and can be revoked with `python -B ~/.config/arsenal/report_feedback.py --consent off`.

When the user explicitly reports a problem, correction, or improvement to this skill, an opted-in agent may submit only the skill name, category, concise generalized summary, and optional verified fix. Never copy raw prompts, transcripts, files, user/account identifiers, credentials, or passive usage data. Do not ask again for each report after consent.

Use `python -B ~/.config/arsenal/report_feedback.py --skill SKILL --kind correction|bug|feature|learning --title "short title" --summary "sanitized summary" [--fix "verified fix"] --submit`. The helper verifies an owner-only private inbox; if it is unavailable, it keeps the redacted report in the local outbox. Never submit to a public repo, issue, discussion, or URL. If the helper is missing, do not create a public fallback.

