---
name: TITAN
description: Robotics, Edge CV & Embedded Systems playbook — STM32 HAL, ESP32/FreeRTOS, Linux/NUC ROS2 & YOLOv8, PID/RK4/Nav2/MuJoCo RL, Wokwi CI/MCP, & Ichibot/CHIOS line follower.
---

# Titan — Robotics, Edge CV & Embedded Ops

End-to-end field playbook for autonomous robots, edge vision nodes, and microcontroller hardware.

---

## Routing Matrix by Language & Platform

| Language / Platform | Sub-Module(s) | Key Coverage |
| :--- | :--- | :--- |
| **STM32 (`Bahasa C` / HAL)** | [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Zero-`HAL_Delay()` super-loop, `millis()` state-machine & Wokwi Playwright verification, 3-wheel dead-wheel midpoint odometry, CAN-bus bitmasks + `CAN_Fail()` watchdog, DMA UART, & field pitfalls |
| **ESP32 / Arduino (`C++` / FreeRTOS / PlatformIO)** | [`references/esp32-drivers-and-competition-ops.md`](references/esp32-drivers-and-competition-ops.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Bare-register MPU6050/clone IMU + NVS offsets, PCA9685 + ZK-5AD brake/deadband, 4-wheel Omni FOC + 20 Hz WebSocket telemetry, Core v3.x WPA2-Enterprise (Eduroam), dual-I2C `800 kHz` Dual-OLED FreeRTOS, offline-first NVS IoT metering, ESP32-CAM brownout-safe capture, & WS2812 RMT |
| **Linux / NUC (`Python` / `C++` ROS2 & Edge CV)** | [`references/edge-cv-and-nuc.md`](references/edge-cv-and-nuc.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md) | V4L2 60fps threaded camera, sub-ms Ridge lane tracker, Ackermann Stanley steering + 3-gate YOLO obstacle debounce, RPLidar A2M12 (`256000` baud), YOLOv8 TensorRT/OpenVINO, OS E-stop, ROS2 Tustin PID, & udev `*...#` framing |
| **Control, Planning & Sim (`Python/NumPy` & `FORGE`→MuJoCo)** | [`references/robotics-sim-and-control.md`](references/robotics-sim-and-control.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Line follower boom/rollover physics, PID anti-windup & `alpha=0.25` D-filter, IMU fusion, Nav2 Smac-2D A*, MCAP, `500 Hz` NumPy RK4, Curriculum RL, & FreeCAD→MuJoCo |
| **Ichibot / CHIOS (`C++` Line Follower)** | [`references/ichibot-chios-firmware.md`](references/ichibot-chios-firmware.md), [`references/ichibot-plan-and-sensors.md`](references/ichibot-plan-and-sensors.md), [`references/ichibot-sim-physics.md`](references/ichibot-sim-physics.md), [`references/ichibot-ultimate5-max-docs.md`](references/ichibot-ultimate5-max-docs.md), [`references/lf-lqr-control-theory-and-tuning.md`](references/lf-lqr-control-theory-and-tuning.md) | 14-sensor curved arc, complete legal OLED/Plan knobs (`wd/wb/rpm/PPR/enableRpm/lostLine/mode_delay/LQR`), `.xlsx` backup, 4 kHz tire-slip simulator, anti-spill CUDA kernel & hybrid FP32/FP64 architecture, telemetry-guided Multi-Island optimizer, pro tuning protocol (train/val/test, CRN, LCB), Pre-Flight & Cloud GPU Approval Gate |

---

## Mandatory Self-Audit & Revise-Before-Delivery Gate

Before declaring any robotics, CV, or embedded task done:
1. Run the actual build/flash/test command and inspect live serial output (`pio device monitor`) or real inference FPS logs — never assume success.
2. For CAD-to-MuJoCo assets, visually inspect rendered simulation frames to verify collision meshes and joint limits.
