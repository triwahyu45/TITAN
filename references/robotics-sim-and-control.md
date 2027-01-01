# Robotics Control, Sensor Fusion, Planning & Physics Simulation

Field-verified control-theory, navigation, telemetry, and pre-hardware `Python/NumPy` simulation rules for differential-drive, balancing, and autonomous mobile robots.

---

## 1. Line Follower Geometry & Rollover Physics

- **Sensor Boom Lookahead vs Motor Lag (`~30 ms`)**:
  - Too short (`20 mm`) → robot oscillates side-to-side and loses straight lines at `1 m/s`.
  - Too long (`140 mm`) → robot cuts corners (`~25 mm` inside a `150 mm` curve vs `6 mm` at `60 mm` boom).
  - Higher target speed (`2 m/s+`) requires longer lookahead; real tyres saturate around `~1 g` lateral grip.
- **Differential Turn Rate**: `omega = (v_R - v_L) / track_width`. Narrower track turns faster (`0.5 m/s` delta at `100 mm` = `286 deg/s` vs `150 mm` = `191 deg/s`) but tips easier.
- **Lateral Rollover Limit**: `a_tip = (track_width / 2) / h_CG * g`. Keep chassis plate flat and battery low (`100 mm` track + `20 mm` CG = `2.5 g` rollover vs `60 mm` CG = `0.83 g`).

---

## 2. Real-World PID Pitfalls & Verified Fixes

| Pitfall | Mechanism | Verified Fix |
|---|---|---|
| **Integral Windup** | When actuator output saturates (e.g., motor capped at `3 V` or max PWM) while robot is held/blocked, `I += e * dt` keeps growing and catapults past setpoint on release | **Conditional integration**: freeze `I` accumulation whenever motor output is saturated (still allow unwinding if `sign(e)` opposes `I`) |
| **Derivative Noise Chatter** | Raw `Kd * (e_k - e_{k-1}) / dt` amplifies high-frequency sensor/encoder jitter into violent motor chatter | **Exponential low-pass filter** before `D`: `smooth = 0.75 * smooth + 0.25 * raw` (`alpha ≈ 0.25`) |

---

## 3. IMU Sensor Fusion (Accel + Gyro + Mag)

- **Accelerometer**: Measures linear acceleration + gravity (`roll`/`pitch` only, **zero yaw/heading**); noisy under vibration/jolts.
- **Gyroscope**: Measures angular rate smoothly and instantaneously, but integrating small bias errors causes continuous angle **drift** (`~1°/s` uncalibrated).
- **Sensor Fusion**: Combine via complementary filter, Madgwick, or EKF (high-pass gyro for fast transients + low-pass accel to cancel roll/pitch drift; add a magnetometer in 9-DOF chips like BNO055 to anchor yaw).

---

## 4. Non-Minimum Phase Control (Self-Balancing Robot)

- Required steady lean angle for forward acceleration `a` is `tan(theta) ≈ a / g` (`0.5 m/s²` → `~3°`).
- Starting upright, the only way to tip the center of gravity forward is to **pull the wheels backward first** (`~15 mm` in `~0.125 s` for `0 → 0.5 m/s`), then drive forward to chase the fall.
- **Hard Physics Law**: No controller can eliminate this initial opposite-direction kickback (*non-minimum phase*); only commanding gentler acceleration shrinks it.

---

## 5. Path Planning (`Nav2 Smac-2D A*`) & Telemetry (`MCAP`)

- **Nav2 Planner Choice**: Stock Nav2 `navfn` defaults to Dijkstra (`~1,546` expanded cells). Use **Smac Planner 2D** with **octile distance** heuristic `f = g + h` over an inflated costmap (`~222–474` expanded cells) with parent-pointer backtracking.
- **Telemetry Format (`MCAP`)**: Record multi-sensor fleet/robot logs in **MCAP** (`.mcap`) instead of ad-hoc CSV/JSON dumps so timestamps stay indexed for root-cause correlation (e.g., correlating battery voltage sag `15.9V → 13.8V` with lockstep motor RPM collapse).

---

## 6. Pre-Hardware Physics Verification (`Python/NumPy RK4 500 Hz`)

- Validate control laws in a lightweight `500 Hz` **Python/NumPy RK4** ODE model using real datasheet motor torque, back-EMF, voltage ceiling, and measured part masses before flashing hardware.
- Downsample state snapshots to `60 fps` JSON to drive `STUDIO` (`SIM-GRID` Three.js/Remotion) for visual debugging of overshoot, windup, and trajectory tracking.

---

## 7. Curriculum Reinforcement Learning (Sparse-Reward Locomotion & Obstacle Climbing)

- **Why Direct Full-Difficulty Training Fails**: Training a quadruped/legged policy directly on a hard sparse-reward obstacle (e.g., a `40 cm` step) yields `0` early successes → zero positive gradient → policy learns nothing (`0/10` clears across 320 tries).
- **Adaptive Difficulty Curriculum Loop**:
  1. Start at a trivially solvable stage (e.g., `5 cm` step).
  2. **Promote** difficulty incrementally (`5 cm → 23 cm → 26 cm → 40 cm`) once rolling success rate clears `70–80%`.
  3. **Demote** on collapse (bidirectional terrain curriculum) and mix `10–20%` easier stages to prevent catastrophic forgetting (reaches `10/10` clears on `40 cm`).
- **Reward Shaping, Domain Randomization & Compute Offload**:
  - Pair terminal goal reward with dense progress/stability shaping + torque and action-rate penalties.
  - Add domain randomization (friction, mass, motor lag) **only after** the base curriculum clears the target obstacle.
  - Offload heavy MuJoCo / MJX PPO training runs to **`NOVA`** (free Colab T4/L4 GPU).

---

## 8. Robotics Simulator Picker — MuJoCo vs Isaac Sim (+ Lab) vs Gazebo Sim

Choose the simulator by task, ROS 2 stack, and GPU budget — teams often pair **two** simulators rather than picking one forever.

| Simulator | Core Strength | Sensors & Ecosystem | Hardware Floor | When to Pick |
| :--- | :--- | :--- | :--- | :--- |
| **MuJoCo** *(open-source, Apache-2.0)* | Fast, accurate **contact physics** for articulated/jointed robots (arms, humanoids, quadrupeds) | Lightweight MJCF (`model.xml`), MJX GPU option, MuJoCo Playground | **CPU laptop is enough** (runs cleanly without discrete GPU) | First-principles dynamics, control/IK tuning, rapid policy cross-checks, low-spec dev machines |
| **NVIDIA Isaac Sim + Isaac Lab** *(Omniverse / OpenUSD)* | Photorealistic **RTX camera & LiDAR** + massively parallel GPU RL (thousands of envs at once) | OpenUSD / SimReady assets, Isaac Lab RL, synthetic vision datasets | **Heavy:** Ubuntu 22.04/24.04 or Win 11, **32 GB RAM** min (`64 GB` good), **RTX 4080 (16 GB VRAM)** min (`RTX 5080` good, `RTX PRO 6000 Blackwell` ideal), `500 GB SSD` (`1 TB NVMe` ideal) | Large-scale GPU RL, vision-heavy sim-to-real, warehouse/factory digital twins |
| **Gazebo Sim** *(open-source, Apache-2.0)* | Default **ROS 2** pairing (`ros2 topic`, `/camera`, `/navsat` GPS, LiDAR) | URDF/SDF, `ros_gz_bridge`, Nav2/MoveIt 2 integration | Moderate laptop/desktop (CPU + modest GPU) | Mobile robots, ROS 2 node/SLAM/Nav2 testing, GPS/LiDAR/camera system checks before hardware |

### Hardware & Version Notes (NVIDIA Isaac Sim 5.1 Docs)
- **CPU:** Intel Core i7 (7th Gen+) / AMD Ryzen 5 (`4` cores min, `8` good, `16` ideal).
- **VRAM warning:** GPUs under `16 GB VRAM` may struggle with complex scenes rendering `> 16 MP/frame` or heavy Isaac Lab workloads.
- **Drivers:** Match the exact validated driver branch in `docs.isaacsim.omniverse.nvidia.com` for your installed release (e.g., `580.65.06` Linux / `580.88` Windows for Isaac Sim 5.1).
- **No RTX 4080?** Stay on **MuJoCo** (laptop CPU) + **Gazebo Sim** for ROS 2, and offload MJX/PPO training via **`NOVA`** (cloud GPU).

### Sim-to-Sim-to-Real Dual-Simulator Pattern (Unitree Go2 / Legged Flow)
1. **Train at scale:** Run thousands of parallel RL rollouts in **Isaac Sim / Isaac Lab** on GPU.
2. **Cross-validate physics (sim-to-sim):** Replay the trained policy in **MuJoCo** to catch contact/solver overfitting before touching hardware.
3. **Deploy:** Test on real robot hardware only after passing both simulators + safety checks (see [`robot-safety-power-and-sim2real.md`](robot-safety-power-and-sim2real.md)).

*Distilled from Alloy Robotics (`MuJoCo vs Isaac Sim vs Gazebo`) and verified against NVIDIA Isaac Sim 5.1 system requirements.*
