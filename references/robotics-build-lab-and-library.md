# Robotics Build Lab — 5-Machine Reference Specs, Calculators & Free Curriculum Library

Distilled from interactive 3D robotics build-lab engineering patterns (`robot-build-lab.space.fast`) for rapid hardware sizing, pinout/power sanity checks, teaching, and curated free study resources.

---

## 1. Five Canonical Robot Reference Architectures

| Machine | Core Hardware & Actuators | Key Engineering Specs & Constraints |
| :--- | :--- | :--- |
| **1. Rover + 4-DOF Arm** | 2–3 mm acrylic/Al chassis, 4× TT DC gear motors (`3–6 V`, `1:48`) + 65 mm wheels, L298N dual H-bridge (`~2 A/ch`, `~2 V` drop), Arduino Nano (ATmega328P 16 MHz), MPU-6050 (I2C `A4/A5`), HC-SR04 (`2–400 cm`, `40 kHz`, `5 V`), 3× MG996R (`~9.4 kg·cm @4.8 V`, base/shoulder/elbow), 2× SG90 (`~1.8 kg·cm`, wrist/gripper) | **Power:** 2×18650 series (`7.4 V`) → switch → `5 A` fuse → L298N; separate `5 V / 3 A` buck for servos & logic; **mandatory common GND**. **Pins:** Servo `D9`, HC-SR04 `TRIG=D10 / ECHO=D11`, L298N `ENA=D3(PWM) / IN1=D5 / IN2=D6`. **Assembly order:** chassis+standoffs → TT motors → wheels → battery+switch (OFF) → L298N → Nano+IMU → HC-SR04 → base servo (center `90°` before horn!) → shoulder → links+elbow → wrist → gripper → common GND. |
| **2. Industrial 6-Axis Arm** | Pedestal + J1–J6 rotary joints, strain-wave (harmonic) drives (`30:1–100+:1`, near-zero backlash), encoders, ISO 9409-1 tool flange, cable dress pack | **Kinematics split:** J1–J3 position the wrist center; J4–J6 form a **spherical wrist** enabling closed-form analytical IK. Mount J3 motor behind the joint as a counterweight; J2 shoulder bears peak static torque. |
| **3. Quadruped Robot Dog (12-DOF)** | 4 legs × 3 DOF (hip ab/ad, hip pitch, knee via linkage with knee motor mounted near hip), Quasi-Direct-Drive (QDD) BLDC (`6:1–10:1`), low-slung swappable battery, IMU + stereo depth + LiDAR, 100s Hz balance computer | **Gait:** Trot alternates diagonal pairs. Keeping knee actuators near the hip minimizes distal leg inertia for fast foot placement and compliant impact recovery. |
| **4. 5" FPV Quadcopter** | Carbon X-frame, 4× `2306` BLDC outrunners (23 mm stator Ø × 6 mm H), `5×4.3×3` props (2 CW / 2 CCW to cancel yaw reaction torque), 4-in-1 DShot ESC, Gyro FC (Betaflight / ArduPilot / PX4), 4S LiPo (`14.8 V` nom / `16.8 V` full), tilted FPV cam + 5.8 GHz VTX + 2.4 GHz/900 MHz RX + mast-mounted GPS/compass | **Flight:** Hover lift typically `>~50%` throttle; independent per-axis PID loops (roll/pitch/yaw). Keep GPS/compass on a mast away from high-current ESC/LiPo magnetic interference. |
| **5. Arduino Uno R3 Controller** | PCB `68.6×53.4 mm`, ATmega328P (32 KB flash, 2 KB SRAM, 1 KB EEPROM), ATmega16U2 USB-serial, `16 MHz` crystal, `5 V` + `3.3 V (<=50 mA)` regs | **Limits:** DC jack `7–12 V` recommended; Digital `0–13` (`<=20 mA/pin` safe); **6 PWM pins (`3, 5, 6, 9, 10, 11`)**; Analog `A0–A5` (10-bit; `A4=SDA`, `A5=SCL`); Built-in LED `L = D13`; ICSP (`MISO, 5V, SCK, MOSI, RESET, GND`). |

---

## 2. Quick-Check Engineering Formulas & Safety Rules

- **H-Bridge Shoot-Through Guard:** Never close same-side high+low switches (`S1 && S3` or `S2 && S4`) simultaneously — causes direct battery **short circuit**.
- **LED Current-Limiting Resistor:** `R = (V_supply - V_f) / I_led` (e.g. `(5 V - 2 V) / 0.02 A = 150 Ω`), round up to nearest E12 standard value.
- **Servo Torque Sizing (2× Margin Rule):** `T_need = m_payload · L + m_arm · (L / 2)`; require rated servo torque `>= 2 × T_need` (verdict: `<1.2×` weak, `1.2–2×` tight, `>=2×` holds).
- **LiPo Runtime (80% Safe Rule):** `t_hours = 0.80 × (Capacity_mAh / Draw_mA)`. Never discharge below `3.5 V/cell` under load; check `Max_A = C_rating × Ah`.
- **Voltage Divider ADC Safety:** `V_out = V_in · R2 / (R1 + R2)` — enforce `V_out <= 5.0 V` (AVR) or `<= 3.3 V` (ESP32/STM32) before wiring to ADC.
- **Ultrasonic (HC-SR04):** `distance_cm = echo_us × 0.0343 / 2` (`10 cm ≈ 583 µs`).
- **Standard Hobby Servo PWM:** `50 Hz` (`20 ms` period), `1000–2000 µs` pulse (`1500 µs = 90°`, `7.5%` duty); `angle = (pulse_us - 1000) / 1000 × 180`.
- **IMU Complementary Filter:** `angle = 0.98 * (angle + gyro_dps * dt) + 0.02 * accel_angle`.
- **2-Link Planar IK (Law of Cosines):** `cos(θ2) = (x² + y² - L1² - L2²) / (2 · L1 · L2)` (check `|cos(θ2)| <= 1` for reachability; choose elbow-up vs elbow-down sign).
- **PID Reference Plant & Anti-Windup:** `u = Kp·e + Ki·∫e + Kd·de/dt` with integral clamp (anti-windup) + output saturation; judge quality by **overshoot %**, **2% settling time**, and **steady-state error** (I-term eliminates constant gravity/load offset).

---

## 3. 7-Step Robotics Roadmap & Curated Free Library

**Roadmap Sequence:**
1. Electronics basics (Ohm, power tree, common GND) → 2. Microcontrollers (GPIO/PWM/I2C/UART) → 3. Motors & drivers (DC/Servo/Stepper/BLDC) → 4. Sensors (Ultrasonic/IR/IMU/LiDAR/Camera) → 5. Kinematics & Control (FK/IK/PID) → 6. ROS 2 & Simulation → 7. Robot Learning (SO-ARM100 + LeRobot).

**Free University Courses:**
- MIT Robotic Manipulation (Russ Tedrake): `https://manipulation.csail.mit.edu`
- MIT Underactuated Robotics (Russ Tedrake): `https://underactuated.csail.mit.edu`
- Northwestern Modern Robotics: `https://hades.mech.northwestern.edu/index.php/Modern_Robotics`
- QUT Robot Academy (Peter Corke): `https://robotacademy.net.au`
- MIT OCW 2.12 Intro to Robotics: `https://ocw.mit.edu/courses/2-12-introduction-to-robotics-fall-2005/`

**Official Docs & Free Tools:**
- **Docs:** ROS 2 Jazzy (`docs.ros.org/en/jazzy/Tutorials.html`), MoveIt 2 (`moveit.picknik.ai`), Gazebo (`gazebosim.org/docs`), ESP-IDF (`docs.espressif.com`), Arduino (`docs.arduino.cc`), Adafruit & SparkFun Learn.
- **Sim & CAD:** Wokwi (`wokwi.com`), KiCad (`kicad.org`), FreeCAD (`freecad.org`), MuJoCo (`mujoco.org`), NVIDIA IsaacLab (`isaac-sim.github.io/IsaacLab/`), Peter Corke `robotics-toolbox-python`.
- **Open-Source Robot Learning:** Hugging Face LeRobot (`github.com/huggingface/lerobot`) + printable SO-ARM100 (`github.com/TheRobotStudio/SO-ARM100`).
