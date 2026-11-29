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
| Motor saturation (v_max 4.74 m/s) | `SA_sat ≈ 379 / m` -> **211 at 1.8x** (higher `SA` is wasted) |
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
