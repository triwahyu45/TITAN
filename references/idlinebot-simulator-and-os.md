# IDLineBot OS & Web Simulator (`idlinebot.idrislaode.com/simulation`)

Verified via headless Playwright inspection of `https://idlinebot.idrislaode.com/simulation` and `https://idlinebot.idrislaode.com/docs/`. Unlike the simpler `idrislaode.com/idlinesim` PID toy, **`idlinebot.idrislaode.com/simulation`** is a full virtual **IDLineBot OS (ST7789 TFT + 6-button) + 2D/3D Physics + Blockly + Web Serial USB** competition simulator sharing strong architectural DNA with Ichibot CHIOS while adding several distinct features.

---

## 1. Comparison vs Ichibot Simulator (`robotics.ichibot.id/simulator`)

| Aspect | IDLineBot Simulator (`idlinebot.idrislaode.com/simulation`) | Ichibot Simulator (`robotics.ichibot.id/simulator`) |
| :--- | :--- | :--- |
| **Virtual Screen & UI** | `240×240` color **TFT ST7789** + 6 buttons (`UP`, `DW`, `ENT`, `BCK`, `PL`, `MN`) | `128×128` monochrome **OLED** + 6 buttons (`UPL/OKL/DWNL/UPR/OKR/DWNR`) |
| **Sensors & Error** | `16` IR sensors (`31` error patterns `0..30`, **Hybrid Analog Error** `ANALOG / SMOTH / NORMAL` + `ADC Noise %`) | `14` curved arc sensors (`27` center priorities, binary thresholded via `Sensitivity%`) |
| **Memory & Plans** | **`16` slots (`M00–M15`)** × **`121` plans (`P:000–P:120`)** × **`16` CPs (`CP 00–15`)**, `22` internal fields | **`9` Plans** × **`151` indexes (`i:000–i:150`)** × **`10` CPs (`CP0–CP9`)**, `21` fields |
| **Controller Slots** | **`7` slots (`0–6`)** for both `PID` & `LQR` + dedicated **LPF menu** (`D-Filter Tf`, `Error Smooth %`) | **`5` slots (`1–5`)** for `LQR` / `PID` (`Tf` per LQR slot) |
| **Action Timer Phases** | Dual post-action phases: **`TIMER1` (`SPEED1`) -> `TIMER2` (`SPEED2`)** + `ACCELERATE` & `DECELERATE` profiles | Single `Speed A` (with `Throttle` ramp) -> `Speed B` |
| **Visuals & Coding** | **2D + 3D Three.js** (`2`/`3` toggle), **Blockly** visual blocks, custom Track Photo upload | **2D Canvas** only, fixed competition tracks |
| **Physics Model** | **`Dinamika` (Newton 2D)** & **`Kinematika`**, `5` Config Modes; `Closed-Loop RPM` marked **Coming Soon** | `4 kHz` Newton-2D dynamics with active **RPM PI** (`192 PPR`) |
| **USB & Backup** | In-simulator **Web Serial** (`↓ Ambil / ↑ Kirim M00–M15`), `.bin` (`planning_00.bin`) / `.txt` / `.json`, built-in **Web Flasher** | Separate `/sync-plan` & `/firmware` pages, `.xlsx` (`ichibot-robot-backup-v1`) |
| **Access Gate** | **Demo Version** locks Hardware/Physics Config & Block editor until registered login or USB robot connection | Open web simulator (competition submit requires login) |

---

## 2. Hardware Specs & Firmware Web Flasher Targets

- **Default Robot Specs (`IDLINEBOT S3`)**: `18.5 cm × 19.3 cm`, wheelbase `16.7 cm`, wheel `Ø 38 mm`, mass `415 g`, `16` IR sensors + `ST7789 240×240` TFT, rear-axle pivot, cyan/RGB status LEDs, arena scale `2×2 m` to `6×6 m` (`2.0 cm` line width).
- **Web Flasher (`Update Firmware`, 7 ESP32 targets)**:
  - `ESP32-S3 (IDLineBot S3)`, `ESP32-S3 (RBL)`, `ESP32-S3 (IDLineBot S3 RBL)`, `ESP32-S2 (IDLineBot S2)`, `ESP32-C3 (IDLineBot C3)`, `ESP32 (KKR)`, `ESP32 (ICHI)`.
  - Supports **Official Manifest** or manual `.bin` (`Merged Binary 0x0` vs `App Only 0x10000`), baud `115200 / 230400 / 460800`, and `1200 bps` USB CDC bootloader trigger (`Reset` button).

---

## 3. Home Screen, Physical Buttons & Simulator Shortcuts

- **6 Physical Buttons**: `UP` / `DW` (cursor), `PL` / `MN` (`+1/-1`, hold = fast step; change `Memory` / `Plan`), `ENT` (enter / confirm / start), `BCK` (back / emergency stop).
- **Home Screen Items**:
  - Top Bar: Battery (`% / V / USB`), active Memory (`M00–M15`), Robot Name.
  - `CHECK SENSOR`, `MEMORY` (`M00–M15`), `START CP` / `PLAN CP` (`CP 00–15`; hold `BCK` toggles mode; hold `ENT` -> ready LED -> release = run), `FROM PLAN` (`000–120`), `SET STOP` (`AFTER ACTION` / `AFTER DETECT` / `AFTER SPEED1` / `AFTER SPEED2`).
  - Quick Shortcuts: `BCK` on `START CP` (or `2× BCK`) opens `SET CONFIG` / `PATH PLAN`; `ENT` on `MEMORY` opens `PATH PLAN`; `BCK` while running stops immediately.
- **Web Simulator Keyboard Shortcuts**: `Space` (Start/Pause), `E` (Run), `R` (Pause/Resume), `Ctrl` (Reset to Start), `Q` (Toggle Auto Reset Start), `F` (Fit arena), `X` (Lock camera to robot), `2` / `3` (2D/3D view), `←`/`→` (`UP`/`DW`), `↑`/`↓` (`PL`/`MN`), `Enter`/`Shift` (`ENT`/`BCK`, hold = long press), `W/A/S/D` (Free Move).

---

## 4. Sensor Menu (`CHECK SENSOR`) & Path Planning (`M00–M15` × `P:000–P:120`)

- **Sensor Sub-Menus**: `CAL.AUTO` (sweep across line & floor), `CAL.MANUAL` (separate line/floor capture), `SENSI` (`1–99%`), `SENS ON/OFF` (per-channel enable up to `16` channels). Calibration supports 5 banks (`CAL.A–CAL.E`).
- **22 Internal Plan Step Fields** (`createFactoryDefaultPlanStep`):
  `selSensor`, `scanSensor`, `countScan`, `Action`, `speedPlan`, `colorPlan`, `calSensor`, `pidPlan`, `modeTimerAction`, `timerAction`, `speedL`, `speedR`, `modeTimer1`, `varTimer1`, `speedTimer1`, `accTimer`, `pidTimer`, `modeTimer2`, `varTimer2`, `speedTimer2`, `decTimer`, `followPlan`.
- **On-Screen Plan Parameters & `ENT` Dual-Function Sub-Modes**:
  - `MODE`: `SCAN` (sensor mask logic) ↔ `COUNT` (`C00–C99` line crossings; hold `ENT` to toggle).
  - `ACTION`: `FINISH`, `RIGHT`, `LEFT`, `FORWARD`, `BACKWARD`, `STOP`, `ON FAN`, `GRIP` (`PICK/PLACE/CLOSE/OPEN`), `LIFT` (`UP/DOWN`), `SERVO`, `TO PLAN` (jump to Plan/Memory), `EMPTY`. Press `ENT` cycles `FINISH ↔ EMPTY` or `4` Default Action presets (hold `ENT` to edit preset).
  - `SPEED SCAN` (`0–255`), `PID SCAN` (`PID:1–PID:5` / `0–6`), `FOLLOW` (`CENTER`, `RIGHT`, `LEFT`).
  - `CAL.A COLOR`: `PL/MN` picks line color (`BLACK`, `WHITE`, `BL-WH`, `WH-BL`, `AUTO`); press `ENT` picks calibration bank `CAL.A–CAL.E`.
  - `ACT TIME` / `SET TIMER1` / `SET TIMER2`: press `ENT` switches unit `D:`/`T:` (ms) ↔ `CM:` (cm) ↔ `EL:`/`ER:` (encoder pulses).
  - `SPEED1` / `SPEED2`: press `ENT` enters `ACCELERATE` / `DECELERATE` profile (`SLOW`, `NRMAL`, `FAST`, `OFF`), active across transitions (bounded by `Threshold Speed`).
  - `PID TIMER`: single PID/LQR slot governing both `TIMER1` and `TIMER2`.
  - **Additional Config** (hold `ENT` on `P:xxx`): `Mirror Plan`, `Insert Plan`, `Delete Plan`, `Copy Plan`.

---

## 5. Complete 18 `SET CONFIG` Onboard Menus (Exact Order & Defaults)

1. **`MEMORY PLAN M00`**: Opens `PATH PLAN` editor for active Memory (`M00–M15`).
2. **`CHECK POINT M00`**: Maps `CP0–CP15` to starting Plan index (`P:000–P:120`).
3. **`COPY Mxx to Myy`**: Copies `2` split Plan ranges (`P000–P120`) across `M00–M15` with optional automatic **Mirror**.
4. **`MIRROR Mxx`**: Flips `RIGHT ↔ LEFT` actions, `FOLLOW`, sensor masks, and `EL ↔ ER` across up to **`4` split Plan ranges**.
5. **`RESET Mxx`**: Clears up to **`4` split Plan ranges** (full `P000–P120` also resets CPs & Stop; keeps global PID/Speed/Cal).
6. **`SHARE Mxx`**: Wireless Memory sharing between IDLineBot robots.
7. **`WiFi`** / 8. **`HOTSPOT`** / 9. **`BLUETOOTH`** *(Coming Soon)*.
10. **`SET GRIPPER`**: `Close Grip` (`90`), `Open Grip` (`90`), `Lift Down` (`90`), `Lift Up` (`90`), `Delay Grip` (`350`), `Delay Lift` (`350`), `Test Pick`, `Test Place`.
11. **`SET PID` (`CONTROL MODE`)**:
    - `Controller Mode`: **`PID`** or **`LQR`**.
    - `Error Mode`: **`ANALOG`** (hybrid analog interpolation) / `SMOTH` (`ADC Noise 5–60%`, default `22%`) / `NORMAL`.
    - **`LOW PASS FILTER` (`LPF`)**: `Low Pass Filter` (`OFF/ON`), `D-Filter Tf` (`0–100 mS`, default `12 mS`), `Error Smooth` (`10–100%`, default `100%`).
    - **`PID 0–6`**: `Kp` (`0–255`, default `3`), `Ki` (`0.00–2.55`, default `0.00`), `Kd` (`0–255`, default `40`), `Max Speed` (`255`), `Min Speed` (`-100`), `Sampling Time` (`6 ms`), `Set Error` (`31` patterns `0..30`, default weights `0, ±1..±15`).
    - **`LQR 0–6`**: `Q0 (Integral)` (`0–2000`, `0`), `Q1 (Position)` (`0–5000`, `55`), `Q2 (Rate)` (`0–50000`, `350`), `R (Effort)` (`1–500`, `10`), `Max Speed` (`255`), `Min Speed` (`-100`), `Sampling Time` (`6 ms`).
12. **`SET MOTOR` / `SET ENCODER`**:
    - Motor: `Test Motor` (`100`), `Direction Left/Right` (`Normal`), `Balance Forward/Backward` (`0`), `Encoder` (`On`), `Frequency` (`700Hz`), `Power` (`100%`), `Auto Power` (`Off`), `Voltage Reference` (`12.0v`).
    - Encoder: `Set Encoder` (`Left`), `Encoder PPR` (`96`), `Wheel Diameter` (`38 mm`), `Encoder Mode` (`Cm`), `Wheel Track` (`0 cm`), `Encoder Wire` (`2 wire`), `Direction` (`Normal`), `Divider` (`1`).
13. **`SET SPEED` & `SPEED CALIBRATION`**:
    - Speed: `Acceleration` (`Fast`), `Speed Step` (`20`), `Timer Step` (`10 mS`), `Deceleration` (`Off`), `Speed Push` (`0`), `Timer Push` (`0 mS`), `Threshold Speed` (`100`), `Speed Break` (`-100`), `Delay Break` (`0 mS`), `DB After Action` (`5 mS`), `Speed Finish` (`-100`), `Delay Finish` (`50 mS`).
    - Speed Calibration: `Cal PWM 50/90/140/200` (`22/46/75/108 cm/s`), `Deadzone PWM` (`15`), `Set PWM 1–4` (`50/90/140/200`), `Set Time 1–4` (`500/400/300/250 ms`).
14. **`SET APPEARANCE`**: `TFT Color Mode` (`RGB`), `Screen Rotate` (`0`), `Frame/Text/Value/Cursor Color`, `LED Scan/Action/Timer1/Timer2/Sensors` (`Statis`), `Sensors Color`, `LED Brightness` (`10%`), `Display Brightness` (`50%`), `Screen Run Plan` (`ON`), `Home Screen Mode` (`0`), `Config Entry Mode` (`0`).
15. **`SET BATTERY`**: `V-Calib` (`5.00`), `Max. Volt` (`12.60v`), `Min. Volt` (`11.20v`), `Enable Warning` (`OFF`), `Display Battery` (`Volt`), `Batt Sensor` (`ADC`), `Batt Volt` (`12.60v`), `ADC Volt` (`2.52v`).
16. **`OTHER CONFIG` & `GPIO CONFIG`**:
    - Other: `Lost Line` (`OFF`), `Max Sensor` (`16`), `Mirror Sensor` (`NO`), `Inverse Sensor` (`NO`), `Robot Name` (`IDLineBot`), `Screen Saver` (`OFF`), `Disable Motor` (`NO`), `Enable Debug` (`NO`), `Menu Last Config` (`NO`), `Enable Servo` (`NO`), `Enable Fan` (`NO`), `Enable Scan XOR` (`NO`), `Enable Expert Mode` (`YES`), `GPIO Config`.
    - GPIO Config: `Enter Button` (`MODE 1`), `Enable Buzzer` (`On`), `Buzzer Volume` (`60`), `Button Volume` (`50`), `Enable Tone` (`On`), `Button Tone` (`On`), `ENTER/PLUS/MIN/BACK/UP/DOWN/Default Tone` (`2200/2000/1800/1500/2100/1900/2000`), `Sensors Channel`.
17. **`FACTORY RESET`** | 18. **`ABOUT ROBOT`**.

*(Also via Default Action Editor: `Mode 1`, `Action RIGHT`, `Speed Plus +200`, `Speed Minus -090`, `Turn Target Time Delay`, `Delay 90`.)*

---

## 6. Web Simulator Settings, Physics & Blockly

- **Display & Free Move**: `Bahasa/Language` (`ID/EN`), `Enable Guide`, `Kecepatan Maju` (`2–100%`, default `20%` = PWM `51` / `580 RPM`), `Kecepatan Putar` (`1–100%`, default `20%`), `Line Trail` (`Ujung Sensor / Tengah Robot / Tengah Roda`, max `300 cm` or `∞`, width `0.20 cm`), `Scale Grid` (`10 cm`, `2–100 cm`), Export/Import scopes (`Semua`, `Config Saja`, `Memory Aktif`, `planning_X.txt (Robot)`, `Semua Robot`).
- **Hardware & Physics (`Dinamika` Newton 2D default vs `Kinematika`, `5` Config Modes)**:
  - Shared: `Motor RPM` (`2900`), `Wheel Diam` (`3.8 cm`), `Length` (`18.5 cm`), `Width` (`19.3 cm`), `Wheelbase` (`16.7 cm`), `Weight` (`415 g`), `Tire μ` (`4`), `Linear Eff` (`0.6`), `Turn Eff` (`0.37`), `Detect Delay` (`5 ms`), `Torque` (`5 kg·cm`, optional `Sinkron`), `Accel τ` (`5.9 ms`), `Brake τ` (`60 ms`), `Turn Slip` (`0.15`), `PID Slip` (`0.05`), `Reverse Eff` (`0.58`), `Turn Drag` (`5`).
  - Newton 2D Extras: `Battery` (`12 V`), `Rint` (`0.15 Ω`), `Rated Motor` (`12.6 V`), `Gear Loss` (`0.04 kg·cm`), `Gear Eff` (`0.5`), `Tire Slip` (`0.008 m/s`), `Skid μ` (`0.15`), `Drive Weight Share` (`0.8`), `CoM Offset` (`30 mm`), `Wheel Inertia` (`0.00005 kg·m²`), `Body Iz Factor` (`0.0035`), `Corner Scrub Drag` (`0.65`), `Closed-Loop RPM` (`Coming Soon`, `Mult ×10 = 11`, `PPR = 192`), `Efek Jumping / Wheelie (Admin)`.
- **Track Parameters**: Default (`SQUARE`, `BINUS ROBOTIC CUP 6×3 m`) or Upload Photo (`Keep Aspect / Stretch Fill`, `Rotate 90°`), `Width/Length` (`1–15 m`), `Line Width` (`0.5–5.0 cm`), `Free Area` (`0–100 cm`), `1 / 2 / 4 Starts`, JSON export (`idlinebot_track_config` with ordered anti-shortcut `targets`), `Print Track`.
- **Blockly Custom Blocks**: `idlb_setup_block`, `idlb_setup_cp`, `idlb_setup_pid_mode`, `idlb_pid_preset`, `idlb_pid_custom`, `idlb_plan_use_ctrl`, `idlb_plan_compact`, `idlb_memory_simple`, `idlb_until_timer`, `idlb_sensor_cal`, `idlb_sensor_setup`, `idlb_wait_sensor`, `idlb_motor_lr`, `idlb_pause_stop`.

---

## 7. Control Math & Automation Pitfalls

- **Control Math (`computeLqrGains` & `stepArduinoPID`)**:
  - `computeLqrGains(Q0, Q1, Q2, R)` uses the exact 32-iteration Riccati solver (`k0 = sqrt(Q0*R)/R`, iterating `h = sqrt(2*R*n + R*Q2)`, `n = sqrt(2*r*h + R*Q1)`).
  - `stepArduinoPID` integrates both `LQR` (`iError` clamped to `±0.5 * maxSPEED / k0` and zeroed when `|Error| < 0.5`) and `PID` (`iError` clamped to `±maxSPEED / varKi`), with optional `LPF` (`D-Filter Tf` and `Error Smooth %` alpha).
- **Playwright Pitfall**:
  - **Failed Attempt**: `page.goto("https://idlinebot.idrislaode.com/simulation", wait_until="networkidle")` -> **Root Cause**: Firestore persistent `Listen/channel` keeps long-lived HTTP connections open -> **Verified Fix**: Use `wait_until="domcontentloaded"` followed by `page.wait_for_timeout(3500)`.
