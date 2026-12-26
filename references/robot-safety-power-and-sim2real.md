# Physical Robot Safety, Power Pre-Flight & Sim-to-Real Standards

Clean-room field rules for physical manipulators, actuator power rails, calibration, vision-guided grasping, MuJoCo assets, and sim-to-real verification.

---

## 1. Physical Robot Safety & Drop-Proof Teardown

Apply on every physical arm, gripper, or motor bus:

- **Speed limits:** default `≤ 0.50 rad/s` (hard ceiling `1.00 rad/s`) on any unknown or uncalibrated robot; ramp trajectories smoothly with zero endpoint velocity (cosine/S-curve interpolation) — never send large raw step jumps.
- **Guard-proof park before torque-off:** inside `try/except/finally` **and** `SIGINT`/`SIGTERM` handlers, read *actual* joint angles, retreat vertically/clear obstacles first if holding or inside a bin, then interpolate smoothly back to the rest pose in bounded steps before disabling torque or closing. Never leave an elevated arm in pure gravity-compensation mode.
- **Protect the motor heartbeat:** keep fast local math (`< 50 ms`) inside the control loop, and move multi-second blocking stalls (video encoding, slow network/VLM calls, `input()`) to a separate process or after parking. Keep one owning process per CAN/serial bus — never open two processes on the same port.
- **Actuator thermal guard:** never leave a motor or gripper hard-clamped against a rigid stop during long idle waits; a single thermal fault can drop the whole bus thread.
- **Unmodeled hardware & bimanual clearance:** wrist-camera mounts and cables rarely appear in URDF/MJCF. Avoid direct face-to-face wrist approaches; roll cameras outward or approach orthogonally (`~90°`), step slowly, and watch frames for cable snags.

---

## 2. Gate 0 Power-Rail, Analog & PCB Pre-Flight

Verify electrical contracts **before** building CAD or energizing hardware:

- **Variant & bus-limit audit:** check lookalike actuator voltages (e.g., `5 V` vs `12 V` models sharing identical shells), logic domain (`3.3 V` vs `5 V`), and `N × I_stall` against controller PCB bus trace limits (use an external power hub bypass when stall current exceeds board rating).
- **Cable drop dominates short stalls:** during `12–20 ms` simultaneous motor stalls, compare a short thick feed (`≤ 0.25 Ω`) vs. a thin USB/phone cord (`~0.60 Ω`) — wire resistance drives brownout far more than extra bulk capacitors.
- **Anti-backfeed isolation:** fit a Schottky diode (e.g., `1N5819`) or enforce unplugging laptop USB before connecting an external `5 V` supply.
- **I2C logic-domain safety:** tie breakout `VCC` pull-ups to the MCU's logic rail (e.g., `PCA9685 VCC → 3V3` on `3.3 V` MCUs) so onboard `10 kΩ` pull-ups cannot back-power `SDA/SCL` above `3.3 V`.
- **Fast analytical regulator bounds (verify critical rails in SPICE when available):**
  - **Buck:** `D = Vout / (η · Vin)`; check `t_on ≥ t_on,min` at `Vin,max` and `t_off ≥ t_off,min` at `Vin,min`.
  - **Boost:** `D = 1 − (η · Vin) / Vout`; bound crossover `f_c ≤ f_RHPZ / 5` where `f_RHPZ = R_load · (1 − D)² / (2π · L)`.
  - **Inductor:** size `L` for `25–40%` ripple `ΔI_L`; require `I_sat ≥ 1.25 · I_peak` and `I_dc ≥ 1.15 · I_rms`.
  - **MLCC & LDO:** derate X5R/X7R ceramic caps to `30–60%` under DC bias; check `C_out ≥ L · ΔI² / (2 · Vout · ΔV)`; verify LDO `T_J = T_A + ((Vin,max − Vout) · Iout,max + Vin,max · Iq) · R_θJA < T_J,max` and PSRR at `1 kHz / 100 kHz / 1 MHz`.
  - **I2C pull-up rise time:** `t_r ≈ 0.8473 · Rp · C_bus` (`≤ 1000 ns` @100 kHz, `≤ 300 ns` @400 kHz, `≤ 120 ns` @1 MHz) and `Rp ≥ (VDD − VOL,max) / IOL,min`.
  - **LC/ferrite rail filter:** add parallel RC snubber (`Cd ≈ 4C`, `Rd ≈ √(L/C)`) if peaking exceeds `2 dB`.
- **PCB review checklist:** zero ERC/DRC errors, local low-ESR decoupling per IC pin, TVS/ESD on external ports (`V_RWM > V_rail,max`, `V_cl < V_abs,max`), no I2C 7-bit address collisions, UART TX/RX crossover, and differential pair `P`/`N` polarity verified.

---

## 3. Staged Manipulation, Calibration & Vision Loop

- **Stage-by-stage scripts:** split long tasks into independent sub-goal scripts with timeouts; write multi-line checks to files rather than fragile inline shell strings. **"Done" means measured after release and settle** — never trust a commanded pose or printed `"SUCCESS"`.
- **Unbiased failure triage:** when a stage keeps failing, review the rollout video *without* telling the reviewer what the code intended so diagnosis stays objective.
- **Pick-and-place fundamentals:**
  - Localize movable destinations *before* picking while the gripper is empty and unoccluded.
  - Separate `z_top = surface_z + visible_height` (for ray-plane math) from `z_grasp` (descend flush to `surface_z` + `0–2 mm` on top-down jaw grasps to maximize pad contact).
  - Keep `0°` vertical pitch on top-down grasps whenever IK reaches it (even `10–15°` tilt puts one jaw in the air).
  - Close until contact stall, **verify grasp post-lift**, descend vertically to place, retreat vertically first, cap retries at `≤ 3` with live re-localization.
- **Lazy workspace calibration (`.robot_calibration.json`):**
  - Store poses in robot base frame and camera extrinsics in OpenCV optical axes (`+X` right, `+Y` down, `+Z` forward). Never share sim caches with real hardware.
  - Guard fixed-camera extrinsics with a border fingerprint staleness check; rescale intrinsics `K` on resolution changes.
  - Overhead 3D PnP needs `≥ 8` non-coplanar poses spanning multiple Z heights and quadrants (bounded `fx` scan). Unknown wrist mount: run two orthogonal hover nudges to fit a local `2×2` empirical Jacobian.
  - ChArUco printed boards: export exact-scale **PDF** (never PNG), print at **100% / Actual Size**, mount flat/rigid, and measure the `100 mm` ruler bar to apply `--scale-x/--scale-y` correction before capture.
- **Eye-in-hand visual servoing & motion planning:**
  - Flush buffered frames before every capture; pair frame timestamp with `q_actual`. On lost target or border clip, retract `3–5 cm` and re-detect — never extrapolate. Stop servoing before gripper occlusion and finish with a short open-loop move.
  - Check initial clearance at `t = 0` and escape collision before planning. Decompose hollow vessels into wall/floor primitives (never solid blocks); pad unlatched hinged doors (`~18–25 mm`). Stop geometry overlay tweaking once within `~1–1.5 cm` safety margin.
  - Use free-space planning between cleared poses and **linear Cartesian strokes** for approach, lift, place, and cavity insert. Prefer safe **surface staging** (place → release → re-observe → regrasp) over risky mid-air bimanual handovers.

---

## 4. MuJoCo Assets, Sim-to-Real Verification & SysID

- **Canonical asset frame & groups:** SI units (`m`, `kg`, `s`, `radian`), `+Z` up / `+X` front / `+Y` left (watch the viewer-facing trap: looking from `+X` toward `-X`, viewer's left is `-Y`!). Keep root body at zero transform with no `<freejoint>` inside reusable `model.xml`. Split geoms into `group="2"` visual (`contype="0" conaffinity="0" density="0" mass="0"`), `group="3"` collision (volume-proportional mass, semi-transparent `rgba` — never `alpha=0`), and `group="4"` affordance sites. Omit `<compiler settotalmass/>`.
- **Thin decals & PBR gotchas:** add `inertia="shell"` on flat visual meshes to avoid small-volume compile errors. Set `colorspace="sRGB"` on albedo maps and `colorspace="linear"` on normal/roughness/metallic/ORM maps. Set `roughness="1.0"` and `metallic="1.0"` on `<material>` whenever attaching roughness/metallic textures (Filament multiplies scalar × texture).
- **Friction-sweep trap:** set `priority="1"` on the floor `<geom>` when sweeping low friction; otherwise MuJoCo takes `max(floor.friction, part.friction)` and silently clamps tests upward. Remember `priority="1"` also overrides `condim`, `solref`, and `solimp` on those contacts.
- **Mass sanity check:** verify `ρ_eff = m_total / V_hull` and beware e-commerce multi-pack or boxed shipping weights when modeling real items.
- **Perturbation gauntlet & CRN verdicts:** test controllers across `T0` nominal, `T1/T2` pose/mass/friction/noise/lighting shifts, `T3` slip/push/knockout, and `T4` terminal faults (`camera_freeze`, `dead_gripper` — must abort cleanly; spurious aborts fail). Compare `v0` vs `v1` using **paired Common Random Numbers** (`≥ 6` discordant pairs, exact McNemar test, safety veto) and deterministic episode forking from the earliest causal failure tick. Never claim gains from single-seed or `T0`-only checks.
- **4-bucket failure autopsy:** route every failed episode to one fix track:
  1. `hardware_gap` — high wrench, base slip, or interference → edit CAD/process
  2. `workspace_limit` — IK unreachable / joint limit → move fixture or widen reach
  3. `camera_gap` — occlusion / blind drop → add scan pose or fail-closed visual check
  4. `skill_gap` — reachable, visible, safe loads → tune waypoints, grip, or retry logic
- **SysID excitation order:** run zero-motion preflight + camera/cable check first, then smooth rest-to-rest C2 stages (`hold`, `pass`, `step`, `dynamic`, `validation` + `repeat`) with dry-run default before fitting `armature`, `frictionloss`, and `damping`.
