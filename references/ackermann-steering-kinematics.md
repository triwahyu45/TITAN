# Ackermann Steering Kinematics, Wheel Speeds & Mechanical CAD Rules

Complete engineering reference linking **math/firmware (`TITAN`)**, **mechanical CAD (`FORGE`)**, and **3D explainer rigs (`ATELIER`)** so Ackermann cars, competition robots, and rovers turn cleanly with zero tire scrub.

---

## 1. Core Ackermann Equations (Exact Identity)

Given **wheelbase** $L$ (front-to-rear axle distance), **track width** $W$ (left-to-right kingpin/wheel center distance), and desired **center turn radius** $R$ (measured from the Instantaneous Center of Rotation `ICR` on the rear-axle line to the vehicle centerline):

- **Inner front wheel angle:** $\delta_{\text{in}} = \arctan\!\left(\dfrac{L}{R - W/2}\right)$
- **Outer front wheel angle:** $\delta_{\text{out}} = \arctan\!\left(\dfrac{L}{R + W/2}\right)$
- **Exact Ackermann identity:** $\cot(\delta_{\text{out}}) - \cot(\delta_{\text{in}}) = \dfrac{W}{L}$
- **Rear-wheel speed ratio** (electronic differential / dual rear motors):
  - $v_{\text{in}} = v \cdot \dfrac{R - W/2}{R}$, $v_{\text{out}} = v \cdot \dfrac{R + W/2}{R}$
- **Front steering-arm geometry (the rear-axle midpoint rule):**
  - Draw a line from each front kingpin pivot to the **midpoint of the rear axle** (`(0, 0)`). Align the steering arms along those lines to approximate true Ackermann angles with a single rigid tie rod:
  - $\theta_{\text{arm}} = \arctan\!\left(\dfrac{W}{2L}\right)$ (inward toe angle of each rear-facing arm).

> **Why parallel steering fails:** forcing $\delta_{\text{in}} = \delta_{\text{out}} = \arctan(L/R)$ creates lateral tire scrub (typically `3°–6°` mismatch on tight turns), hurting grip, efficiency, and odometry accuracy.

---

## 2. Mechanical CAD Checklist (`FORGE` Handoff)

When modeling physical Ackermann steering brackets in FreeCAD / Inventor / PETG 3D print:
- **Knuckle & kingpin:** avoid flat hinges — use a double-shear **clevis + rigid steel pin / flanged bearings** (`M3–M5` shoulder bolt) so bumps cannot twist the wheel axis.
- **Scrub radius:** keep the kingpin axis intersecting the ground close to the tire contact-patch center to reduce steering servo torque spikes.
- **Caster angle (`3°–8°` positive):** tilt the top of the kingpin slightly rearward so the wheel naturally **self-centers** when moving forward.
- **Tie-rod clearance:** verify full-lock sweep (`±35°`) clears chassis rails, wheel inner rims, and servo horns with `>= 2 mm` margin (`interference == 0` in CAD).

---

## 3. Firmware Snippet (C++ / ESP32 / STM32)

```cpp
// Compute left/right Ackermann servo angles (deg) and rear wheel speeds (m/s)
struct AckermannCmd { float leftDeg, rightDeg, vLeft, vRight; };

AckermannCmd computeAckermann(float L, float W, float steerCenterRad, float vCenter) {
  AckermannCmd cmd{0.0f, 0.0f, vCenter, vCenter};
  if (fabsf(steerCenterRad) < 1e-4f) return cmd;
  float R = L / tanf(steerCenterRad); // +R = left turn, -R = right turn
  float absR = fabsf(R);
  float dIn  = atan2f(L, absR - 0.5f * W) * 57.29578f;
  float dOut = atan2f(L, absR + 0.5f * W) * 57.29578f;
  if (R > 0.0f) { // Left turn: left wheel is inner
    cmd.leftDeg  =  dIn;  cmd.rightDeg =  dOut;
    cmd.vLeft    = vCenter * (absR - 0.5f * W) / absR;
    cmd.vRight   = vCenter * (absR + 0.5f * W) / absR;
  } else {        // Right turn: right wheel is inner
    cmd.leftDeg  = -dOut; cmd.rightDeg = -dIn;
    cmd.vLeft    = vCenter * (absR + 0.5f * W) / absR;
    cmd.vRight   = vCenter * (absR - 0.5f * W) / absR;
  }
  return cmd;
}
```

- **Runnable Python CLI & test:** [`templates/ackermann_steering_starter.py`](../templates/ackermann_steering_starter.py) (`--self-test` verifies exact Ackermann identity, arm angle, scrub error, and rear-wheel differential speeds).
- **3D visual explainer workflow:** `ATELIER` `references/mechanical-failure-fix-explainer.md` (naive build → scrub trace → ICR string proof → color-coded payoff).
