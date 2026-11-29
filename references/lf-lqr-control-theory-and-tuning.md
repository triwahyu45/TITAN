# Line-Follower LQR Control Theory, Pro Tuning Protocol & Glossary

Source of truth: the Ichibot firmware control law (`followLine` / `lqrStep` / `lqrSolve` in the simulator source) plus web research on high-speed line followers. Numbers below were verified numerically against `lqrSolve`.

## 1. Exact control law (Ichibot CHIOS)

```
errPos  : integer from sensor-bit table (0, ±1, ±2 ... ±13, ±16 at edges). 1 unit ~ half a sensor pitch.
period  : process only when millis()-last > DT  ->  DT=1 ms really runs at ~2 ms (integer millis).
edot    : (err - prevErr)/period, optional 1st-order LPF with Tf (ms):  edot += period/(period+Tf)*(raw-edot)
out     : k0*Integral + k1*err + k2*edot          (Integral only if Q0>0, anti-windup lim = 0.5*Max/k0)
mix     : out>=0 -> left = v - 1.7*out, right = v + out     out<0 -> left = v - out, right = v + 1.7*out
clip    : each wheel in [-Min, +Max]   (Min is the REVERSE limit -> large Min allows pivot turns)
```

`lqrSolve(Q0,Q1,Q2,R)` is the analytic Riccati solution of a **triple-integrator chain** (states: integral of e, e, edot). So the "LQR" is really a PD(+I) controller whose gains come from Q/R.

## 2. Closed-form inverse (Q0 = 0) — tune in physical space

```
k1 = Kp = sqrt(Q1 / R)
k2 = Kd = sqrt(2*Kp + Q2 / R)            ->  Q2 = R*(Kd^2 - 2*Kp)  (needs Kd^2 >= 2*Kp)
zeta_model = Kd / (2*sqrt(Kp))  >= 0.707 always (Q2 >= 0 cannot be under-damped in the model)
```

Only the ratios matter, so fix `R` (e.g. 10) and search `(Kp, zeta)` log-uniformly, then convert to `(Q1, Q2)`. Verified: `lqrSolve(0,41,311,10)` -> `k1=2.025, k2=5.929` equals the formula.

## 3. Derivative noise (the real enemy, not damping)

- One quantized step flip (`Δerr = 1`) at 2 ms gives output spike `Kd / 0.002`.
- Example slots (R=10): Kd 5.9 / 10.1 / 16.6 / 21.5 / 23.6 -> spikes 2.9k / 5.0k / 8.3k / 10.7k / 11.8k, all far above the 255 clip -> bang-bang chatter on straights.
- Models were heavily over-damped (`zeta_model` 2.1–4.4). Better: lower `zeta` toward ~1, and add `Tf` (3–10 ms) **per slot** (straights only; global `Tf>0` broke tight corners).
- Web consensus: filter the derivative `D(s)=Kd·s/(1+s/(N·...))`, interpolate sensor position for sub-step resolution, tune with Bayesian/CMA-ES instead of Ziegler–Nichols at high speed.

## 4. Verified unit conversions (RPM mode, `m` = multiplier)

| Quantity | Value |
| :--- | :--- |
| Wheel speed per `SA` unit | `0.0125 * m` m/s (38 mm wheel) — 1 unit = 1/9.549 rev/s |
| Motor saturation (v_max 4.74 m/s @ 38mm) | Steady-state `SA_sat ≈ 379 / m`, **BUT `SA=255` IS STILL VALUABLE** during transient acceleration (keeps PI error `ref - n` large so PWM stays pinned at `255` longer). Never cap `saSatCap = 379/m`; allow `SA` up to `255`. |
| Steering gain (quasi-static) | `ω ≈ 0.2009 * m * out` rad/s (diff = 2.7·out, track 0.168 m) |
| Max cornering speed | `v = sqrt(mu*g*R)`, `tireMu=1.3` |

## 5. Gain scheduling by speed

Lateral dynamics `e'' = v·c·out` -> `wn² = v·c·Kp`, `2·zeta·wn = v·c·Kd`. At fixed gains, bandwidth and damping both grow with `sqrt(v)`, while dead time (2 ms + motor lag) eats phase margin. So higher-speed slots need **lower** `Kp, Kd` (∝ 1/v for constant poles). Practical: one LQR slot per speed band, derived from `(wn, zeta)` targets, not hand-picked Q.

## 6. Pro vocabulary -> Ichibot knobs

| Term | Meaning | Ichibot lever |
| :--- | :--- | :--- |
| Feedforward / speed profile | Act from the known map before error appears | The Plan itself (`SA/SB/TA/TB`, `D/L/R`) |
| Racing line / apex | Cut inside of corners | `RUN_MODE` 1/2, short open-loop `D/L/R` |
| Trail braking | Brake while turning in | `TB` stage with low `SB`, `B` (ms reverse brake) |
| Dead time / phase margin | Delay that limits max gain | 2 ms effective `DT`, motor lag |
| Lookahead | Sense geometry ahead | Wide sensor bits, `SB_MODE` early sync |
| Anti-windup | Clamp integral | `Q0>0` clamps at `0.5*Max/k0`, reset on bits `480` |
| Gain scheduling | Gains vs speed | 5 LQR slots via `PID_NUM` |
| System ID | Fit plant from step tests | Identify steer gain `c` and delay from sim step response |
| Bryson's rule | `q=1/x_max²`, `R=1/u_max²` | Starting Q guess only |
| Common random numbers (CRN) | Same seeds for all candidates in a generation | Fair, low-variance comparison |
| LCB / Wilson CI | Lower confidence bound of pass rate | `170/200` = `85% ± ~5%`; 98% needs N ≥ 500 |
| Winner's curse | Best-of-many is lucky | Re-test top candidates on fresh seeds |
| Hard-seed replay | Reuse seeds that failed before | Prioritized-replay style buffer |
| Domain randomization | Train at harsher noise than test | 1.5x noise in training |

## 7. Professional tuning protocol (evolutionary / black-box "RL")

This search is episodic derivative-free policy optimization (ES-style). Treat it like ML training:
1. **Split** train / validation / test seeds. Never select on the test set.
2. **Epoch = fresh seed batch** + hard-seed replay; CRN inside a generation.
3. **Confirm** top-k on fresh seeds; accept only if LCB improves. Keep best-by-validation checkpoint, early-stop with patience, log the learning curve.
4. **Constraint form**: pass-rate LCB >= target, then minimize time (avoid hand-weighted scalar fitness).
5. **Robustness**: train at 1.5x run variation, test at 1.0x; verify with exact FP64 on N >= 500 plus a corner-case stress set.
6. Adaptive step size (1/5 rule or CMA-ES) instead of fixed cooling.

## 8. Pitfalls found (Failed -> Root Cause -> Fix)

- Split plan scored 0% pass -> stop index lives in `plan.settings.stopAtIndex` (not only `plan.stopAtIndex`) -> update both after inserting rows.
- Identity-splitting at a triangle apex broke the run -> segment entry resets `errPos`/`maskShift`; apex rows need the line visible -> split only on-line, long straights, and re-verify pass at generation 0.
- Reusing one validation seed set for selection and reporting inflated pass rates -> see section 7.
- Open-loop (`D`/`B`) phases inject grip noise, line-following (`TA`/`TB`) does not -> keep open-loop short, hand back to `TA/TB` quickly.
- RPM sweep: per-tier full optimization needed; naive `+-0.1x` mutation breaks plan/Q scaling -> rescale `SA/SB/L/R` by `m0/m1` and `Q` by `(m0/m1)^2`.

## 9. Free GPU offload (Kaggle CLI)

`pip install kaggle`, place the API token file under the user `.kaggle` folder (never commit or paste it), then `kaggle datasets create|version -p <dir> -r zip`, `kaggle kernels push -p <dir>`, `kaggle kernels status <owner/slug>`, `kaggle kernels output`. Compile with the detected compute capability (`nvidia-smi --query-gpu=compute_cap`), pin each worker with `CUDA_VISIBLE_DEVICES`. Kernel title should slug to the kernel id to avoid a warning.

## 10. Complete Legal OLED & Plan Reference (Ichibot Ultimate 5 Max)

Verified directly from simulator firmware & UI source:
- **OLED `Motor DC`**:
  - `enableRpm` (`On` / `Off`): `On` uses PI encoder control (`rpmTick` runs at `LQR.DT` during `followLine`, `5 ms` during open-loop `action`); `Off` sends direct PWM at 1000 Hz (`DT=1`) with zero PI lag (test locally against `±1%` motor gain noise).
  - `rpmMultiplierX10`: **`5..50` (`0.5x–5.0x`)**.
  - `throttleMode`: `0=Off` (always fastest; no soft-start ramp), `1=Slow`, `2=Medium`, `3=Fast`.
- **OLED `Encoder`**:
  - `wheelDiameterMm`: **`1..60 mm`** (changes physical `rw = wd/2000`; `38mm` ~4.44 m/s, `46mm` ~5.24 m/s, `54–60mm` ~5.88–6.4+ m/s).
  - `wheelbaseMm`: **`1..200 mm`** (changes `halfTrack = wb/2000` while inertia `iz = 0.0037*m` stays fixed → **`200 mm`** gives fastest yaw snap!).
  - `encoderPpr`: **`1..500`** (`500` minimizes discrete quantization jitter in `rpmWheel()`).
- **OLED `LQR 1..5`** (`runControl = 0`):
  - `Q0` (`0..99999`, integral auto-resets when center sensors `480 & bits` hit line — helps pull wide drifts back onto long fast curves), `Q1` (`1..99999`), `Q2` (`0..99999`), `R` (`1..9999`, keep `10` since `lqrSolve` only depends on `Q/R` ratios), `Tf` (`0..200 ms`, derivative LPF), `DT` (`1..1000 ms`, also sets `rpmSetInterval(DT)` during `followLine`), `Max` (`0..255`), `Min` (`0..255` → `-Min` reverse wheel limit).
- **OLED `Sensor & Safety`**: `sensorSensitivity` (`1..99%`), `lostLine` (`0` = disabled, prevents false `LOST_LINE` stops during apex cuts).
- **Plan Global & Per-Row (`stopAtIndex 0..150`, max 151 rows)**:
  - `defaultSpeed` (`0..255`): **dual role** — reverse brake torque (`-defaultSpeed` during `B > 0`) AND wait-for-intersection follow speed. Never leave low (e.g. `52`).
  - `mode_delay` (`D`): `0=ms`, `1=deg` (odometry turn angle, best for turns), `2=encL mm`, `3=encR mm` (best for straight/arc blasts).
  - `mode_TA` / `mode_TB`: `0=2×ms` (speed-sensitive), `1=odo mm` (most precise & speed-invariant), `2=encL mm`, `3=encR mm`.
  - `skipSearch`: when `D>0, TA=0, TB=0` and next row has `sensor_type=0`, firmware skips `"Cari garis"` for seamless slalom chains.
  - `SB_MODE=1`: detects next intersection directly during `SB` without dropping to `defaultSpeed`.
  - Fixed by competition server (`defaultPhysics`): `massKg`, `batteryV`, `motorStallTorqueKgCm`, `motorNoLoadRpm`, `gearEfficiency`, `tireMu`, `skidMu`, `comOffsetMm`, `sensorNoise`, `runVariation`.

## 11. CUDA Simulator Performance & Zero-Drift Architecture

- **Eliminate `Vec2R sensorPoly[47]` local-memory spill**: storing 47 points per thread (`376B` FP32 / `752B` FP64) spills to VRAM and crushes occupancy. Instead, inverse-transform each waypoint `(wp.x, wp.y)` into the robot local frame (1 rotation) and reject via a precomputed local AABB before checking the static `__constant__` polygon (rejects 99.9% of waypoints in 4 float comparisons).
- **Trig hygiene**: use `sincosf()` and avoid redundant `cos/sin` calls inside the 4 kHz (`0.25 ms`) step loop.
- **Keep GPU saturated**: launch `>= 2,048–4,096` threads per batch on T4 / consumer RTX GPUs (small batches of `200–1,024` leave >75% of SMs idle).
- **Hybrid precision**: T4 (`sm_75`) & consumer RTX (`sm_86`) run FP64 at 1/32–1/64× of FP32. Run massive exploration in FP32, then perform elite selection, epoch confirmation, and final `N >= 500` benchmarks in **TRUE FP64** (`nvcc -DSIM_REAL=double`, **NEVER** `-DUSE_FP64`).

## 12. Smart Learning Optimizer Design & Newly Caught Pitfalls

- **Coupled-Rescale Zero-Speedup Trap**: mutating `wd/wb/rpm` while scaling `SA` down by `old/new` yields `0.00s` immediate speedup, so new physics candidates fail `+4.0` fitness thresholds and die. **Fix**: spawn **Multi-Island physical seeds** in parallel (e.g. `44/200`, `48/200`, `54/200`, `enableRpm=Off`, `PPR=500`) + apply a small grace speed push (`+3..8%`) on physics mutations.
- **Telemetry-Guided Targeting & Adaptive Operator Bandit**: log per-row `rowTimeMs[i]` (direct ~60% of speed/split/slalom mutations to Top-15 time-sink rows) and `failIdx` + fail reason (`LOST_LINE` / `SHORTCUT`), and weight mutation operators dynamically by recent improvement success rate.
- **Unlock All Artificial Mutation Caps**: allow `B` `0..120 ms` (even when `D=0`), allow `D → 0` and `TB → 0`, unlock `mode_delay 0..3`, LQR `Q0 0..5000`, `DT 1..4`, `Tf 0..40`, `Max 150..255`, `Kp 0.5..40`, `zeta 0.71..5.0`.
- **Complete `hashGenome()` & JSON I/O**: hash and load/save **every** active OLED & LQR field (`wheelDiameterMm`, `wheelbaseMm`, `rpmMultiplierX10`, `encoderPpr`, `enableRpm`, `throttleMode`, `lostLine`, `sensorSensitivity`, `Q0`, `DT`, `Max`, `defaultSpeed`). Never hardcode `38`/`168` in `savePlanJson()` or `loadPlanJson()`.
- **Mandatory Pre-Flight Assertion**: before ANY cloud GPU job, verify locally (and at start of cloud script): (1) non-default OLED round-trip (`wd/wb/rpm/ppr/sens`), (2) `CUDA_FP64` macro active, (3) `0.00s` parity vs JS simulator, and (4) verified local FP64 speedup.

## 13. Hard Cloud GPU Approval Gate

**NEVER** execute `kaggle kernels push` or launch any remote cloud GPU training job (Kaggle/Colab) until:
1. All local code edits pass compile, Pre-Flight Assertion, and local FP64 improvement verification (0 cloud quota spent).
2. The user **explicitly approves** the finalized training plan and gives the go-ahead to launch.
