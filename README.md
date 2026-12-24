# TITAN — Robotics, Edge CV & Embedded Systems Ops

![TITAN preview](social-preview.jpg)

AI Agent Skill for **Antigravity**, **Claude Code**, and **OpenAI Codex**. Field playbook for Linux/NUC ROS2, omni/swerve kinematics, YOLOv8/OpenCV FPS optimization, ESP32/STM32 PlatformIO serial & OLED workflows, and FreeCAD-to-MuJoCo simulation.

---

## Quick Install (Claude Code / Codex / Antigravity)

Clone this skill into your agent's global or project skills directory:

| Agent | Global Install Path | Project-Local Path |
| :--- | :--- | :--- |
| **Antigravity** | Global Antigravity skills dir | `.agents/skills/TITAN` |
| **Claude Code** | `~/.claude/skills/TITAN` | `.claude/skills/TITAN` |
| **OpenAI Codex** | `~/.codex/skills/TITAN` | `.agents/skills/TITAN` |

```bash
# Example (Antigravity / Claude Code / Codex — pick your path):
git clone https://github.com/triwahyu45/TITAN.git ~/.claude/skills/TITAN
```

---

## Requirements & Dependencies (For Agents)

- **Runtime / Tools**: **PlatformIO CLI** (`pio`) for ESP32/STM32; **Python 3.10+** (`ultralytics`, `opencv-python`, `onnxruntime`/`tensorrt`, `mujoco`) for CV & sim; **ROS2** on Ubuntu/NUC
- **MCP Servers**: Optional: `freecad` (if generating CAD meshes from FreeCAD)
- **Related Skills**: Optional pairing with [`forge`](https://github.com/triwahyu45/FORGE) for parametric CAD before MuJoCo export
- **API Keys / Secrets**: None

---

## Included Files

- `SKILL.md` — Field verification rules & Self-Audit Gate
- `references/nonblocking-stm32-esp32-nuc.md` — STM32F4 C HAL, CAN watchdog, ESP32 FreeRTOS, 3-wheel odometry, & 5 pitfalls
- `references/esp32-drivers-and-competition-ops.md` — Bare-register IMU, PCA9685/ZK-5AD, Bluepad32/NVS dual-boot, & WS2812 RMT
- `references/edge-cv-and-nuc.md` — V4L2 60fps camera, Ridge lane tracker, YOLOv8, OS E-stop, & ROS2 Tustin PID
- `references/embedded-and-cad-sim.md` — PlatformIO flash/serial, 128x64 OLED, Wokwi CLI/`wokwi-cli mcp` firmware sim, kinematics, & FreeCAD->MuJoCo
- `references/robotics-sim-and-control.md` — Line follower geometry/rollover, PID windup/noise, IMU fusion, Nav2 A*/MCAP, 500 Hz NumPy RK4 sim, & Curriculum RL
- `references/ichibot-chios-firmware.md` — Line follower 14-sensor firmware, LQR/PID/RPM PI, odometry, & quirks
- `references/ichibot-plan-and-sensors.md` — Line follower 37 sensor trigger masks, 21-field Plan/Index, OLED UI, & `.xlsx` backup
- `references/ichibot-sim-physics.md` — Line follower 4 kHz 2D tire-slip physics, SDF sensor model, & built-in tracks/plans

## When to Trigger / Search Keywords

`titan`, `ros2`, `yolov8`, `opencv fps`, `esp32`, `stm32`, `freertos`, `odometry`, `pid`, `imu`, `a*`, `mcap`, `rk4`, `curriculum learning`, `reinforcement learning`, `quadruped`, `bluepad32`, `pca9685`, `ws2812 rmt`, `can bus`, `v4l2`, `lane tracker`, `tustin pid`, `platformio`, `wokwi`, `wokwi-cli`, `omni kinematics`, `swerve`, `mujoco`, `nuc`, `line follower`, `lqr`, `plan/index`

## Optional Support (Global & Indonesia)

All ARSENAL skills are **100% free & open source (MIT License)**. If this skill saved you time or helped your project, any optional tip genuinely helps keep it maintained and free for everyone!

| Platform | Best For | Payment Methods |
| :--- | :--- | :--- |
| **Direct QRIS** | **Indonesia · 0% Fee (Scan below)** | All m-Banking & E-Wallets (GoPay · DANA · OVO · ShopeePay) |
| [**SociaBuzz TRIBE**](https://sociabuzz.com/triwahyu45/tribe) | **Global / International** | PayPal · Visa · Mastercard · Amex · UnionPay · Apple Pay · Google Pay |
| [**Trakteer**](https://trakteer.id/triwahyu45) | **Indonesia** | QRIS · GoPay · DANA · OVO · Bank Transfer |
| [**Saweria**](https://saweria.co/triwahyu45) | **Indonesia** | QRIS · GoPay · DANA · OVO · ShopeePay · Virtual Account |

<p align="center">
  <img src="https://raw.githubusercontent.com/triwahyu45/ARSENAL/main/docs/assets/qris-detronics.png" width="220" alt="Direct QRIS DETRONICS ID - ELECTRONICS NMID ID1026581652942" /><br />
  <sub><b>DETRONICS ID - ELECTRONICS</b> · NMID: <code>ID1026581652942</code> · <a href="https://raw.githubusercontent.com/triwahyu45/ARSENAL/main/docs/assets/qris-detronics.png">Download QRIS</a></sub>
</p>

More skills, live demos & audio: [**ARSENAL Launcher**](https://triwahyu45.github.io/ARSENAL/#support-hub) · [**GitHub Hub**](https://github.com/triwahyu45/ARSENAL)
