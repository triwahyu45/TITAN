# Mobile Kinematics, Control, Odometry, Fusion & SLAM (Verified Ref)

Compact engineering synthesis of live HTTP-verified sources (`2026-12-27`). Frame convention: **RHS / FLU** (`+x` forward, `+y` left, CCW `+θ`). Runnable math checks: [`templates/mobile_robotics_primitives.py`](../templates/mobile_robotics_primitives.py).

## 1. Holonomic & Swerve Kinematics
- **Field → Body:** `[vx, vy]ᵀ = R(-θ)[Ẋ, Ẏ]ᵀ`. Always apply **proportional desaturation** `λ = min(1, min_i Ω_max/|ω_i|)` (never clip individual wheels independently).
- **Mecanum (45° X-pattern; FL, FR, RL, RR; `c = a + b`):**
  `ω = (1/r)[[1,-1,-c],[1,1,c],[1,1,-c],[1,-1,c]][vx,vy,ωz]ᵀ`; FK `v = (r/4)[[1,1,1,1],[-1,1,1,-1],[-1/c,1/c,-1/c,1/c]]ω`.
- **3-Wheel Omni (Kiwi `0°,120°,240°`):**
  `ω = (1/r)[[0,1,L],[-√3/2,-1/2,L],[√3/2,-1/2,L]]v` (isotropic translation: `JᵀJ = diag(3/2, 3/2, 3L²)`).
- **4-Wheel Omni (Plus `90°` vs X `45°`):** both have `JᵀJ = diag(2, 2, 4L²)` & self-stress null-space `ker(Jᵀ) = span([1,-1,1,-1]ᵀ)`. X-Drive yields `2√2 F` peak on `+x/+y` vs Plus `2F` (reversed on `45°` diagonal).
- The Gram identities above use the geometric Jacobian `J` in `r·ω_wheels = J·v`. The angular-rate mapping is `J/r`, whose Gram matrix gains a factor of `1/r²`.
- **Swerve Drive Pipeline:** `discretize_se2(v, dt)` → `IK(u_i = [vx - ωy_i, vy + ωx_i])` → `optimize(|δ| > π/2 → flip +π & negate speed)` + `cosineScale(cos δ)` → `desaturate()`.
  - `SE(2)` twist discretization: `v_d = V(φ)⁻¹ v_xy`, `V(φ) = [[sinφ/φ, -(1-cosφ)/φ],[(1-cosφ)/φ, sinφ/φ]]` (Taylor near `0`: `A≈1-φ²/6`, `B≈φ/2-φ³/24`).
  - Heavy desaturation after discretization introduces opposite translational skew. Leave speed headroom or rescale the continuous twist and recompute discretization against the limits. [WPILib ChassisSpeeds](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/kinematics/ChassisSpeeds.html)
- **Ether 4WID4WIS:** wheelbase `L`, track `W`, corner radius `R = √((L/2)²+(W/2)²)`. In Ether axes (+x right, +y forward, positive yaw clockwise), `A = Vx - ΩL/2`, `B = Vx + ΩL/2`, `C = Vy - ΩW/2`, `D = Vy + ΩW/2`.
  - Vectors `(B,C),(B,D),(A,D),(A,C)` correspond to FR, FL, RL, RR. Each speed is `sqrt(Vix²+Viy²)` and angle is `atan2(Viy,Vix)` from +x. Divide all speeds by their peak when it exceeds 1. For normalized yaw input, use `Ω = yaw_input/R`.
  - For the “180 problem,” reverse the wheel and shift the steering target by π when the shortest error exceeds 90°. The `convert_XY_degrees` wrap for `[-180,180)` is `theta -= 360*floor(0.5 + theta/360)`.
  - Run `ether_swerve_ik` and `optimize_swerve_module`. For four omnis, use `omni4_plus_ik/fk` (0°, 90°, 180°, 270° radial order) or `omni4_x_ik/fk` (same order rotated by 45°).
- **Differential Bevel Swerve (ratios `G_d, G_s`, motors `A, B`):**
  `ω_wheel = (ω_A+ω_B)/(2G_d)`, `ω_steer = (ω_A-ω_B)/(2G_s)`; `τ_wheel = G_d(τ_A+τ_B)`, `τ_steer = G_s(τ_A-τ_B)`. Motor bound: `|G_d ω_w ± G_s ω_s| ≤ Ω_motor`. Always mount an absolute encoder on azimuth.

## 2. Motion Control & Path Following
- **PID + Anti-Windup + D-on-Measurement + LPF:** clamp integrator when saturated & `e·(u_raw-u) > 0` (or back-calc `T_t ≈ √(T_i T_d)`). `u_D[k] = (T_f/(T_f+dt))u_D[k-1] - (K_d/(T_f+dt))(y[k]-y[k-1])`, `T_f = T_d/N`, `N ∈ [5,20]`.
- **Feedforward (`SysId`):** `V = kS·sgn(v) + kV·v + kA·a (+ kG·cosθ for arms)`.
- **Profiles:** prefer **7-segment S-Curve / Ruckig** (jerk-limited) over raw trapezoidal to avoid slip/pitch shock.
- **Path Followers:** Pure Pursuit (`κ = 2e_y/L_d²`, speed-regulated `L_d`), Stanley (`δ = ψ_e + atan(k·e_fa/(v+k_soft))` for Ackermann), Ramsete (`k=2ζ√(ω_d²+b v_d²)`, `b=2, ζ=0.7` or `LTVUnicycleController` for differential).

- Run `pid_step` with the previous sample and feed back its integral and D contributions. Use `pure_pursuit_curvature` for the body-relative lookahead point, `stanley_steer` with corrective errors and forward speed, and `ramsete_cmd` with desired twist and body-frame pose error.

## 3. Dead-Wheel Odometry & `SE(2)` Integration
- **2-Wheel + IMU (`y_p`, `x_s`):** `φ = wrap(θ_k - θ_{k-1})`, `u_x = q_p + y_p φ`, `u_y = q_s - x_s φ`. Run `deadwheel_2_imu_step` then `se2_arc_step` with the previous heading.
- **3-Wheel (left `+s_L`, right `-s_R`, strafe `x_s`):** CCW **`φ = (ΔR-ΔL)/(s_L+s_R)`**, `u_x = (s_R ΔL + s_L ΔR)/(s_L+s_R)`, `u_y = ΔS - x_s φ`. **PiLons 5225A trap:** PiLons uses **CW-positive** `(ΔL-ΔR)/(s_L+s_R)` — never paste CW sign into CCW matrices!
- **Arc Integration (`SE(2)`):** `p_{k+1} = p_k + R(θ_k)V(φ)u`, `θ_{k+1} = wrap(θ_k + φ)`. Never use raw Euler (chord error `~(φ/2)Ju`).

## 4. Sensor Fusion, Occupancy Grid, SLAM & AMCL
- **AHRS:** Complementary `α=τ/(τ+dt)` (roll/pitch only — gravity cannot correct yaw); **Madgwick** (gradient quaternion update) vs **Mahony** (`SO(3)` observer `ω_c = ω_m - b̂ + K_p e`, `b̂̇ = -K_i e`).
- **EKF (Joseph Form) / `robot_localization` (15-state):** `P+ = (I-KH)P-(I-KH)ᵀ + KRKᵀ`; gate outliers via `rᵀS⁻¹r > χ²`. `robot_localization` has **no explicit gyro/accel bias state** (calibrate upstream), enable `two_d_mode: true` on flat floors, **never double-count** pose+twist from same ticks or gyro+AHRS from same IMU, and do **not** feed raw `Range` ToF directly (convert to pose/landmark upstream).
- **Occupancy Grid:** additive log-odds `ℓ_t = clamp(ℓ_{t-1} + inv_model - ℓ_0, ℓ_min, ℓ_max)` + endpoint-inclusive rays from `bresenham_line`. **Clamping prevents saturation lock** on moving obstacles/doors.
- **2D LiDAR SLAM:** **SLAM Toolbox** (default ROS 2, OpenKarto+Ceres, lifelong) · **Cartographer** (large 2D/3D precision, branch-and-bound) · **Hector** (no wheel odom, **no loop closure**, fails on fast yaw slip).
- **AMCL KLD-Sampling (Fox 2003, exact `(k-1)` numerator!):** `N = ((k-1)/(2ε))[1 - 2/(9(k-1)) + z_{1-δ}√(2/(9(k-1)))]³`. For `k > 1`, `kld_particle_count_int` rounds up before clamping to particle bounds. Set nonzero `alpha_slow` (`~0.001`) / `alpha_fast` (`~0.1`) only when kidnapped-robot recovery is needed (default `0.0` disables recovery).
- **Edge Visual SLAM (RPi 5 `arXiv:2611.16472`):** **ORB-SLAM3** (`26–62 ms/frame`, lower/stable RAM, ~27% run-to-run error variance) vs **RTAB-Map** (`150–462 ms/frame`, **must cap STM/WM/LTM time threshold** to avoid OOM on 4–8 GB SBCs).

## 5. Verified Primary Sources
- Kinematics/Control: [Modern Robotics](https://modernrobotics.org) · [PMC9589656 Comparison](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC9589656/) · [WPILib Mecanum](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/mecanum-drive-kinematics.html) / [Swerve](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html) / [FF](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-feedforward.html) / [SysId](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html) / [Ramsete](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/ramsete.html) · [Controls in FRC (PDF)](https://file.tavsys.net/control/controls-engineering-in-frc.pdf) · [Regulated PP (`arXiv:2305.20026`)](https://arxiv.org/abs/2305.20026) · [Stanley](https://doi.org/10.1109/ACC.2007.4282788) · [Ruckig](https://arxiv.org/abs/2105.04830) · [Feedback Systems](https://www.fbswiki.org/wiki/index.php/Feedback_Systems:_An_Introduction_for_Scientists_and_Engineers)
- Visual/Community Primers: [Ether 4WID4WIS Swerve Paper](https://www.chiefdelphi.com/t/paper-4-wheel-independent-drive-independent-steering-swerve/107383) · [Khan Academy Swerve Sim](https://www.khanacademy.org/computer-programming/swerve-sim-wip/5001686707503104) · [Mecanum in 200s (YT)](https://www.youtube.com/watch?v=gnSW2QpkGXQ&feature=youtu.be) · [Odometry 101 (YT)](https://www.youtube.com/watch?v=Av9ZMjS--gY&feature=youtu.be)
- Odom/Fusion/SLAM: [PiLons Tracking.pdf](https://nickmertin.ca/Tracking.pdf) · [Mahony 2008](https://doi.org/10.1109/TAC.2008.923738) · [UKF 2004](https://doi.org/10.1109/JPROC.2003.823141) · [robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst) · [SLAM Toolbox](https://doi.org/10.21105/joss.02783) · [Cartographer PDF](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf) · [Hector SLAM](https://doi.org/10.1109/SSRR.2011.6106777) · [ORB-SLAM3](https://arxiv.org/abs/2007.11898) · [RTAB-Map](https://introlab.github.io/rtabmap/) · [RPi 5 SLAM Bench](https://arxiv.org/abs/2611.16472)
