---
name: titan
description: "Robotics, Edge CV & Embedded playbook covering STM32 HAL, ESP32/FreeRTOS (Omni FOC, Dual-OLED, NVS, ESP32-CAM), ROS 2, edge CV, Ackermann/Stanley, RPLidar, PID/Nav2/MuJoCo RL, Wokwi CI, and competition line followers. Use when writing firmware, tuning PID/control, building ROS 2/edge CV pipelines, or running sim-to-real checks. NOT for APK/BLE RE (xray)."
license: MIT
compatibility: Python 3.10+, PlatformIO/Arduino/STM32Cube, ROS 2 (Humble/Jazzy), Linux/Windows
---

# Titan — Robotics, Edge CV & Embedded Ops

End-to-end field playbook for autonomous robots, edge vision nodes, and microcontroller hardware.

---

## Routing Matrix by Language & Platform
- **Golden Starter**: [`templates/pid_chassis_starter.cpp`](templates/pid_chassis_starter.cpp) (portable non-blocking ESP32/STM32 PID + omni/line-follower loop stub).

| Language / Platform | Sub-Module(s) | Key Coverage |
| :--- | :--- | :--- |
| **STM32 (`Bahasa C` / HAL)** | [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Zero-`HAL_Delay()` super-loop, `millis()` state-machine & Wokwi Playwright verification, 3-wheel dead-wheel midpoint odometry, CAN-bus bitmasks + `CAN_Fail()` watchdog, DMA UART, & field pitfalls |
| **ESP32 / Arduino (`C++` / FreeRTOS / PlatformIO)** | [`references/esp32-drivers-and-competition-ops.md`](references/esp32-drivers-and-competition-ops.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Bare-register MPU6050/clone IMU + NVS offsets, PCA9685 + ZK-5AD brake/deadband, 4-wheel Omni FOC + 20 Hz WebSocket telemetry, Core v3.x WPA2-Enterprise (Eduroam), dual-I2C `800 kHz` Dual-OLED FreeRTOS, offline-first NVS IoT metering, ESP32-CAM brownout-safe capture, & WS2812 RMT |
| **Linux / NUC (`Python` / `C++` ROS2 & Edge CV)** | [`references/edge-cv-and-nuc.md`](references/edge-cv-and-nuc.md), [`references/detector-choice.md`](references/detector-choice.md), [`references/nonblocking-stm32-esp32-nuc.md`](references/nonblocking-stm32-esp32-nuc.md) | V4L2 60fps threaded camera, sub-ms Ridge lane tracker, Ackermann Stanley + 3-gate debounce, RPLidar A2M12 (`256000` baud), RF-DETR (Apache-2.0) vs YOLO (AGPL-3.0), pinned ROS 2 Humble/Jazzy, PlatformIO CI, OS E-stop, & udev `*...#` framing |
| **Control, Planning & Sim (`Python/NumPy` & `FORGE`→MuJoCo)** | [`references/robotics-sim-and-control.md`](references/robotics-sim-and-control.md), [`references/embedded-and-cad-sim.md`](references/embedded-and-cad-sim.md) | Line follower boom/rollover physics, PID anti-windup & `alpha=0.25` D-filter, IMU fusion, Nav2 Smac-2D A*, MCAP, `500 Hz` NumPy RK4, Curriculum RL, **MuJoCo vs Isaac Sim (+ Lab) vs Gazebo** picker (RTX 4080 floor & sim-to-sim flow), & FreeCAD→MuJoCo |
| **Model-Based Robotics Control (Python / SymPy / NumPy)** | [Lagrangian & Hamiltonian control](references/lagrangian-hamiltonian-control.md), [Euler–Lagrange template](templates/euler_lagrange_robotics.py) | Manipulator dynamics, computed torque, upright LQR and RK4 energy checks |
| **Mechanical Design for Robots (3D-printed swerve/drivetrains, Inventor)** | `FORGE` → [`forge/references/compact-robotics-2d-first-and-fdm-dfm.md`](https://github.com/triwahyu45/FORGE/blob/main/references/compact-robotics-2d-first-and-fdm-dfm.md), [`forge/references/inventor-com-and-mcp.md`](https://github.com/triwahyu45/FORGE/blob/main/references/inventor-com-and-mcp.md) | 2D-first 1:1 layout (envelope, motor/cable clearance, Z stack-up, ramp breakover), support-free PETG DFM, coaxial differential & **capstan drive** ($T_2 \le T_1 e^{\mu\theta}$) math, Inventor COM/MCP |
| **Line Follower Control (`C++` / LQR & Plan)** | [`references/ichibot-chios-firmware.md`](references/ichibot-chios-firmware.md), [`references/ichibot-plan-and-sensors.md`](references/ichibot-plan-and-sensors.md), [`references/ichibot-sim-physics.md`](references/ichibot-sim-physics.md), [`references/ichibot-ultimate5-max-docs.md`](references/ichibot-ultimate5-max-docs.md), [`references/lf-lqr-control-theory-and-tuning.md`](references/lf-lqr-control-theory-and-tuning.md) | 14-sensor curved arc, full OLED/Plan tuning (`wd/wb/rpm/PPR/enableRpm/lostLine/mode_delay/LQR`), `.xlsx` backup, 4 kHz tire-slip simulator, anti-spill CUDA kernel & hybrid FP32/FP64 architecture, Multi-Island optimizer, pro tuning protocol (train/val/test, CRN, LCB) |
| **Line Follower OS (`ESP32-S3/S2/C3` & Sim)** | [`references/idlinebot-simulator-and-os.md`](references/idlinebot-simulator-and-os.md) | ST7789 240×240 TFT OS (`M00–M15` × `P:000–P:120` × `CP 00–15`), 18 `SET CONFIG` menus, 16 IR + Hybrid Analog Error, 7× `PID/LQR` + `LPF` slots, Newton-2D kinematics simulator, Blockly blocks, Web Serial & 7-target ESP32 Web Flasher |
| **Robotics Build Lab & Free Curriculum Library** | [`references/robotics-build-lab-and-library.md`](references/robotics-build-lab-and-library.md) | 5 canonical robot architectures (Rover+4-DOF arm, 6-axis spherical-wrist arm, 12-DOF QDD quadruped, 5" 4S quadcopter, Uno R3), hardware sizing formulas (E12 LED, 2× servo torque, 80% LiPo, ADC divider, HC-SR04/PWM/IK/PID/H-bridge shoot-through), 7-step roadmap & curated free courses/tools (MIT Tedrake, Modern Robotics, ROS 2 Jazzy, LeRobot/SO-ARM100) |
| **Physical Safety, Power Pre-Flight & Sim-to-Real** | [`references/robot-safety-power-and-sim2real.md`](references/robot-safety-power-and-sim2real.md) | Drop-proof `try/finally` + signal park-before-torque-off, speed/thermal/heartbeat rules, Gate 0 stall-drop & `3.3V` I2C pull-up checks, Buck/Boost/LDO/I2C equations, staged calibration/IBVS/pick-and-place patterns, MuJoCo `group 2/3/4` & `floor.priority="1"` gotchas, T0–T4 paired-CRN gauntlet, 4-bucket autopsy & SysID stages |
| **ROS 2 on Android (`jros2`, No ROS Install)** | [`references/ros2-android-jros2.md`](references/ros2-android-jros2.md), [`templates/jros2_android_imu_activity.java`](templates/jros2_android_imu_activity.java) | Native Java/Android ROS 2 pub/sub + phone IMU starter (`TYPE_ROTATION_VECTOR` → `PoseStamped`), Gradle/desugaring/manifest setup, `runOnUiThread()` & `onDestroy()` lifecycle rules, and Android Wi-Fi multicast / `ROS_STATIC_PEERS` / USB-tether fixes |
| **Ackermann Steering Kinematics & Diff Speeds (`C++` / `Python`)** | [`references/ackermann-steering-kinematics.md`](references/ackermann-steering-kinematics.md), [`templates/ackermann_steering_starter.py`](templates/ackermann_steering_starter.py) | Exact inner/outer angles (`cot(δ_out)-cot(δ_in)=W/L`), rear-axle midpoint arm angle, electronic differential wheel speeds, ESP32/STM32 C++ snippet, & kingpin/caster/knuckle CAD checklist (`FORGE` + `ATELIER` explainer link) |
| **Mobile Kinematics, Odometry, Fusion & SLAM (Verified KB)** | [`references/mobile-kinematics-odom-slam.md`](references/mobile-kinematics-odom-slam.md), [`templates/mobile_robotics_primitives.py`](templates/mobile_robotics_primitives.py) | Mecanum/Kiwi/4-Omni/Swerve/Diff-Swerve matrices, `discretize→IK→optimize→desaturate`, SysId FF + S-Curve, 2/3-wheel dead-wheel (`SE(2)` arc), Madgwick/Mahony, 15-state `robot_localization`, log-odds clamping, SLAM Toolbox/Cartographer/Hector, KLD `(k-1)`, ORB-SLAM3 vs RTAB-Map |
| **Sensors, Power, ESP32 SMP & STM32 (Verified KB)** | [`references/sensors-power-esp32-stm32.md`](references/sensors-power-esp32-stm32.md), [`templates/mobile_robotics_primitives.py`](templates/mobile_robotics_primitives.py), [ESP32 SMP PCNT](templates/esp32_smp_pcnt_control.cpp), [STM32 encoder/DMA](templates/stm32_timer_enc_dma_template.c) | VL53L0X `DS11555`/`UM2039`/`XSHUT`, X4 + M/T velocity, AS5600/AS5047P, IMU `K·T·y+b` + Allan Variance, I2C `R_p`/9-clock clear, bulk cap/TVS/Kelvin shunt/star ground, rollover-safe `uint32_t`, ESP32 SMP `PCNT`/`IRAM_ATTR`/`TWDT`, STM32 `AN4013`/`AN4776`/`SMS=011`/`ReceiveToIdle_DMA`/`AN4839`/`NVIC_PRIORITYGROUP_4` |
| **Edge CV, Safety Standards, Policy Repair & SimReady (Verified KB)** | [`references/edge-cv-safety-and-simready.md`](references/edge-cv-safety-and-simready.md) | Zhang/Brown-Conrady/Kannala-Brandt, IPM pitch sensitivity, AprilTag/ArUco `IPPE_SQUARE`, YOLO11/v10/RT-DETR/YOLOX-Nano, FP16→INT8 PTQ, ByteTrack, drop-oldest + `tf2` time-travel, Builder+Reviewer ISO checklist (`12100/13849/10218/15066/3691-4/62443`), Step-Check Repair Harness, & NVIDIA SimReady Central OpenUSD |

---

## Quick Workflow

1. Size hardware first offline with `python -B scripts/calc_robotics.py` (torque, battery, divider, servo PWM, IK).
2. Copy [`templates/pid_chassis_starter.cpp`](templates/pid_chassis_starter.cpp) (or `templates/jros2_android_imu_activity.java`) and keep loops non-blocking (`millis()` / FreeRTOS, zero `HAL_Delay`).
3. Enforce physical safety guards: speed caps, `try/finally` park-before-torque-off, and watchdog/E-stop checks.
4. Build/flash/test on real hardware or Wokwi/MuJoCo and inspect live serial output or rendered sim frames.

## Example Prompt → Output

- *Prompt:* "Size a servo for a 250 g payload at 10 cm and scaffold a non-blocking PID loop."
- *Output:* `calc_robotics.py torque --payload-g 250 --arm-cm 10 --arm-mass-g 80 --rated-kgcm 6 --json` verdict + adapted `pid_chassis_starter.cpp`.

## Mandatory Self-Audit & Revise-Before-Delivery Gate

Before declaring any robotics, CV, or embedded task done:
1. Run the actual build/flash/test command and inspect live serial output (`pio device monitor`) or real inference FPS logs — never assume success.
2. For CAD-to-MuJoCo assets, visually inspect rendered simulation frames to verify collision meshes and joint limits.
3. Check sizing offline with [calc_robotics.py](scripts/calc_robotics.py): `python -B scripts/calc_robotics.py torque --payload-g 250 --arm-cm 10 --arm-mass-g 80 --rated-kgcm 6 --json`. Run `--help` for battery, LED, divider, sonar, servo PWM, and planar IK.
4. Verify mobile kinematics, odometry, KLD, I2C/bulk-cap, rollover, STM32 timer, IPM, and INT8 math with `python -B templates/mobile_robotics_primitives.py --self-test` (or `python -B -m unittest discover -s tests -v`).

Optional support: [Trakteer](https://trakteer.id/triwahyu45) or [Saweria](https://saweria.co/triwahyu45).

## Mode Picker, Checkpoints & Preferences

- **Pick variant first (when unspecified):** Offer one compact numbered choice (e.g. language `C++ / MicroPython / ROS 2 Python` and chassis `line follower / mecanum / omni / swerve`) with a recommended default; skip asking if the user already specified it.
- **Stage checkpoints:** Pause briefly for an `"oke"` before expensive/irreversible steps (full render, CAD export, firmware flash, deploy, or publish) unless the user asked for full autopilot.
- **Save user taste:** After completing a run, note confirmed non-secret preferences/defaults (e.g. chosen style, language, chassis, voice) in `.agents/WORKSPACE_STATE.md` or local notes so future runs stay consistent.
- **End-of-task tag:** Close non-trivial tasks with one short tag: `Skill: TITAN` (or `Skill: TITAN (Updated)` if improved); explain details only when asked.

## Auto-Git (Mandatory for Code Projects)
- Auto `git init` + binary-safe `.gitignore` (`.pio/`, `build/`, firmware bins, datasets, weights, `.env*`) if missing, and create structured `git commit` (`feat:`/`fix:`/`chore:`) after every verified firmware/CV/sim iteration.

## Auto-Fix First

- **Auto-fix first:** When hitting solvable local blockers (GPU/WebGPU/headless fallback flags like `--use-angle=swiftshader`, Windows DPI `device_scale_factor=1`, `EPERM` lock retry, stale sync/lock drift, missing venv path), diagnose, fix, and verify automatically before reporting — never stop to ask back. (Still never bypass auth/anti-bot/security checks or run destructive/paid actions without consent.)

## Updates & Feedback (Optional)

- **Weekly update check (read-only):** At most every 7 days, run `python -B scripts/check_updates.py --quiet` (or `~/.config/arsenal/check_updates.py --quiet` when hub-installed; zero telemetry, never auto-overwrites; disable with `--disable`).
- **Private feedback (opt-in):** Missing/outdated `~/.config/arsenal/feedback.json` means **off**; never interrupt work or send raw prompts, transcripts, files, IDs, or telemetry. Only when the user explicitly reports a skill issue/improvement while opted in, run `python -B scripts/report_feedback.py --skill TITAN --kind correction|bug|feature|learning --title "..." --summary "..." [--fix "..."] --submit` (works standalone or via `~/.config/arsenal/report_feedback.py`; sends redacted summary to owner-only private inbox or local outbox; revoke with `--consent off`).