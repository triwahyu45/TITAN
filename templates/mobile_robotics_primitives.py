"""Pure-stdlib robotics kinematics, odometry, sensor, RTOS, and CV primitives.

Frame convention: RHS / FLU (+x forward, +y left, CCW +theta).
Run directly: python -B mobile_robotics_primitives.py --self-test
"""

from __future__ import annotations

import argparse
import math
from typing import Iterable, List, Optional, Tuple


def wrap_angle(rad: float) -> float:
    """Wrap angle to [-pi, pi)."""
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def desaturate_speeds(speeds: Iterable[float], max_abs: float) -> List[float]:
    """Scale wheel speeds proportionally so max(|s_i|) <= max_abs."""
    vals = list(speeds)
    if max_abs <= 0.0:
        raise ValueError("max_abs must be > 0")
    peak = max((abs(v) for v in vals), default=0.0)
    if peak <= max_abs or peak == 0.0:
        return vals
    scale = max_abs / peak
    return [v * scale for v in vals]


def mecanum_ik(vx: float, vy: float, omega: float, a: float, b: float, r: float) -> List[float]:
    """Return [FL, FR, RL, RR] wheel angular velocities (rad/s)."""
    c = a + b
    return [
        (vx - vy - c * omega) / r,
        (vx + vy + c * omega) / r,
        (vx + vy - c * omega) / r,
        (vx - vy + c * omega) / r,
    ]


def mecanum_fk(w: Tuple[float, float, float, float], a: float, b: float, r: float) -> Tuple[float, float, float]:
    """Return body twist (vx, vy, omega) from [FL, FR, RL, RR] rad/s."""
    c = a + b
    fl, fr, rl, rr = w
    return (
        0.25 * r * (fl + fr + rl + rr),
        0.25 * r * (-fl + fr + rl - rr),
        0.25 * r * (-fl + fr - rl + rr) / c,
    )


def kiwi_ik(vx: float, vy: float, omega: float, radius_l: float, r: float) -> List[float]:
    """3-wheel 120-deg omni (beta = 0, 120, 240 deg) IK."""
    s3_2 = math.sqrt(3.0) * 0.5
    return [
        (vy + radius_l * omega) / r,
        (-s3_2 * vx - 0.5 * vy + radius_l * omega) / r,
        (s3_2 * vx - 0.5 * vy + radius_l * omega) / r,
    ]


def kiwi_fk(w: Tuple[float, float, float], radius_l: float, r: float) -> Tuple[float, float, float]:
    """3-wheel 120-deg omni FK."""
    s3_3 = math.sqrt(3.0) / 3.0
    w0, w1, w2 = w
    return (
        r * (-s3_3 * w1 + s3_3 * w2),
        r * ((2.0 / 3.0) * w0 - (1.0 / 3.0) * w1 - (1.0 / 3.0) * w2),
        r * (w0 + w1 + w2) / (3.0 * radius_l),
    )


def omni4_plus_ik(vx: float, vy: float, omega: float, radius_l: float, r: float) -> List[float]:
    """Wheel rad/s in radial order 0, 90, 180, 270 degrees (FLU, CCW)."""
    turn = radius_l * omega
    return [(vy + turn) / r, (-vx + turn) / r, (-vy + turn) / r, (vx + turn) / r]


def omni4_plus_fk(w: Tuple[float, float, float, float], radius_l: float, r: float) -> Tuple[float, float, float]:
    """Body twist for the plus wheel order."""
    w0, w1, w2, w3 = w
    return r * (w3 - w1) / 2, r * (w0 - w2) / 2, r * sum(w) / (4 * radius_l)


def omni4_x_ik(vx: float, vy: float, omega: float, radius_l: float, r: float) -> List[float]:
    """Wheel rad/s in radial order 45, 135, 225, 315 degrees (FLU, CCW)."""
    plus_x, plus_y = (vx + vy) / math.sqrt(2), (vy - vx) / math.sqrt(2)
    return omni4_plus_ik(plus_x, plus_y, omega, radius_l, r)


def omni4_x_fk(w: Tuple[float, float, float, float], radius_l: float, r: float) -> Tuple[float, float, float]:
    """Body twist for the X wheel order."""
    plus_x, plus_y, omega = omni4_plus_fk(w, radius_l, r)
    return (plus_x - plus_y) / math.sqrt(2), (plus_x + plus_y) / math.sqrt(2), omega


def ether_swerve_ik(vx: float, vy: float, omega: float, L: float, W: float) -> Tuple[List[float], List[float]]:
    """Ether-frame normalized IK: +x right, +y forward, +omega clockwise.

    L is wheelbase, W is track width. Returns [FR, FL, RL, RR] speeds and
    atan2(Viy, Vix) angles, zero along +x. Scale omega by 1/R first if
    converting a normalized rotation input into rate per unit length.
    """
    a, b = vx - omega * L / 2, vx + omega * L / 2
    c, d = vy - omega * W / 2, vy + omega * W / 2
    vectors = ((b, c), (b, d), (a, d), (a, c))
    speeds = desaturate_speeds((math.hypot(x, y) for x, y in vectors), 1.0)
    return speeds, [math.atan2(y, x) for x, y in vectors]


def _ab_sinc(phi: float) -> Tuple[float, float]:
    """Return A = sin(phi)/phi and B = (1 - cos(phi))/phi with Taylor stability."""
    if abs(phi) < 1e-4:
        p2 = phi * phi
        p4 = p2 * p2
        return 1.0 - p2 / 6.0 + p4 / 120.0, 0.5 * phi - (phi * p2) / 24.0 + (phi * p4) / 720.0
    return math.sin(phi) / phi, (1.0 - math.cos(phi)) / phi


def discretize_se2(vx: float, vy: float, omega: float, dt: float) -> Tuple[float, float, float]:
    """Apply V(phi)^-1 twist discretization before swerve IK to avoid skew."""
    phi = omega * dt
    a, b = _ab_sinc(phi)
    det = a * a + b * b
    return (a * vx + b * vy) / det, (-b * vx + a * vy) / det, omega


def optimize_swerve_module(speed: float, target_rad: float, current_rad: float, cosine_scale: bool = True) -> Tuple[float, float]:
    """Shortest-path steering with wheel reversal (>90 deg) and optional cosine scaling."""
    delta = wrap_angle(target_rad - current_rad)
    if abs(delta) > 0.5 * math.pi:
        target_rad = wrap_angle(target_rad + math.pi)
        speed = -speed
        delta = wrap_angle(target_rad - current_rad)
    if cosine_scale:
        speed *= math.cos(delta)
    return speed, target_rad


def diff_swerve_fk(wa: float, wb: float, gd: float, gs: float) -> Tuple[float, float]:
    """Differential bevel swerve: (omega_wheel, omega_steer) from motor speeds (A, B)."""
    return (wa + wb) / (2.0 * gd), (wa - wb) / (2.0 * gs)


def diff_swerve_torque(ta: float, tb: float, gd: float, gs: float) -> Tuple[float, float]:
    """Differential bevel swerve: (tau_wheel, tau_steer) from motor torques (A, B)."""
    return gd * (ta + tb), gs * (ta - tb)


def se2_arc_step(x: float, y: float, theta: float, ux: float, uy: float, phi: float) -> Tuple[float, float, float]:
    """Exact SE(2) pose exponential integration under piecewise-constant body twist."""
    a, b = _ab_sinc(phi)
    dx_b = a * ux - b * uy
    dy_b = b * ux + a * uy
    ct, st = math.cos(theta), math.sin(theta)
    return x + ct * dx_b - st * dy_b, y + st * dx_b + ct * dy_b, wrap_angle(theta + phi)


def deadwheel_3_step(dl: float, dr: float, ds: float, s_l: float, s_r: float, x_s: float) -> Tuple[float, float, float]:
    """CCW/FLU 3-wheel dead-wheel body delta (ux, uy, phi). NOTE: opposite sign to CW PiLons."""
    phi = (dr - dl) / (s_l + s_r)
    ux = (s_r * dl + s_l * dr) / (s_l + s_r)
    uy = ds - x_s * phi
    return ux, uy, phi


def deadwheel_2_imu_step(qp: float, qs: float, yp: float, xs: float, yaw_now: float, yaw_prev: float) -> Tuple[float, float, float]:
    """FLU body displacement with signed tracking-wheel offsets and IMU yaw."""
    phi = wrap_angle(yaw_now - yaw_prev)
    return qp + yp * phi, qs - xs * phi, phi


def pid_step(
    setpoint: float, measurement: float, prev_measurement: float,
    integral: float, derivative: float, kp: float, ki: float, kd: float,
    dt: float, tau: float, u_min: float, u_max: float,
) -> Tuple[float, float, float]:
    """Return (output, integral contribution, filtered D contribution).

    Initialize both contributions to zero and prev_measurement to the first
    sample. Feed the returned contributions back into the next call.
    """
    if dt <= 0 or tau < 0 or u_min > u_max:
        raise ValueError("require dt > 0, tau >= 0 and ordered output bounds")
    error = setpoint - measurement
    derivative = (tau * derivative - kd * (measurement - prev_measurement)) / (tau + dt)
    delta_i = ki * error * dt
    base = kp * error + integral + derivative
    candidate = base + delta_i
    if u_min <= candidate <= u_max or (candidate > u_max and delta_i < 0) or (candidate < u_min and delta_i > 0):
        integral += delta_i
        base = candidate
    return max(u_min, min(u_max, base)), integral, derivative


def pure_pursuit_curvature(ey: float, ld: float) -> float:
    """Lookahead point lateral offset / distance, yielding signed curvature."""
    if ld <= 0:
        raise ValueError("lookahead distance must be positive")
    return 2 * ey / ld ** 2


def stanley_steer(psi_e: float, efa: float, v: float, k: float, k_soft: float) -> float:
    """Stanley steering for forward travel and signed corrective errors."""
    if v < 0 or k < 0 or k_soft <= 0:
        raise ValueError("require v and k >= 0 and k_soft > 0")
    return psi_e + math.atan2(k * efa, v + k_soft)


def ramsete_cmd(vx_d: float, w_d: float, ex: float, ey: float, e_theta: float, b: float, zeta: float) -> Tuple[float, float]:
    """Unicycle (vx, omega) from desired twist and body-frame pose error."""
    e_theta = wrap_angle(e_theta)
    gain = 2 * zeta * math.hypot(w_d, math.sqrt(b) * vx_d)
    sinc, _ = _ab_sinc(e_theta)
    return vx_d * math.cos(e_theta) + gain * ex, w_d + gain * e_theta + b * vx_d * sinc * ey


def kld_particle_count(k_bins: int, eps: float = 0.01, z_quantile: float = 2.326347874) -> float:
    """Fox (2003) KLD-sampling Wilson-Hilferty approximation with exact (k-1) numerator."""
    if k_bins <= 1 or eps <= 0.0:
        raise ValueError("k_bins must be > 1 and eps > 0")
    dof = k_bins - 1
    term = 1.0 - 2.0 / (9.0 * dof) + z_quantile * math.sqrt(2.0 / (9.0 * dof))
    return (dof / (2.0 * eps)) * (term ** 3)


def kld_particle_count_int(k_bins: int, eps: float, z_quantile: float, min_p: int, max_p: int) -> int:
    """Ceil the KLD estimate and clamp it to inclusive integer bounds."""
    if min_p < 1 or min_p > max_p:
        raise ValueError("require 1 <= min_p <= max_p")
    return max(min_p, min(max_p, math.ceil(kld_particle_count(k_bins, eps, z_quantile))))


def bresenham_line(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """Return integer grid cells in traversal order, including both endpoints."""
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    error = dx + dy
    cells = []
    while (x0, y0) != (x1, y1):
        cells.append((x0, y0))
        twice_error = 2 * error
        if twice_error >= dy:
            error += dy
            x0 += sx
        if twice_error <= dx:
            error += dx
            y0 += sy
    cells.append((x1, y1))
    return cells


def log_odds_update(lo_prev: float, lo_obs: float, lo_prior: float = 0.0, lo_min: float = -5.0, lo_max: float = 5.0) -> float:
    """Clamped additive binary Bayes occupancy update."""
    return max(lo_min, min(lo_max, lo_prev + lo_obs - lo_prior))


def i2c_pullup_bounds(vdd: float, vol_max: float, iol: float, tr_max_s: float, cb_f: float) -> Tuple[float, float]:
    """Return (Rp_min, Rp_max) in ohms per TI SLVA689A."""
    return (vdd - vol_max) / iol, tr_max_s / (0.8473 * cb_f)


def bulk_cap_min(inductance_h: float, i_peak_a: float, delta_v: float) -> float:
    """Minimum DC-link bulk capacitance (F) to absorb inductive surge (TI SLVAFT0)."""
    return inductance_h * (i_peak_a ** 2) / (delta_v ** 2)


def u32_elapsed(now: int, last: int) -> int:
    """Rollover-safe uint32 elapsed ticks (C11 6.2.5p9)."""
    return (now - last) & 0xFFFFFFFF


def stm32_timer_hz(f_tim_hz: float, psc: int, arr: int, center_aligned: bool = False) -> float:
    """PWM frequency in Hz (RM0090), independent of the repetition counter."""
    if f_tim_hz <= 0 or psc < 0 or arr < int(center_aligned):
        raise ValueError("require a positive timer clock, PSC >= 0 and a valid ARR")
    period = 2 * arr if center_aligned else arr + 1
    return f_tim_hz / ((psc + 1) * period)


def stm32_basepri_shift(lib_prio: int, prio_bits: int) -> int:
    """Convert an unshifted priority to the left-aligned 8-bit BASEPRI value."""
    if not 1 <= prio_bits <= 8 or not 0 <= lib_prio < (1 << prio_bits):
        raise ValueError("priority must fit the implemented priority bits (1..8)")
    return lib_prio << (8 - prio_bits)


def stm32_enc16_delta(cnt_now: int, cnt_last: int) -> int:
    """Overflow-safe signed delta for 16-bit STM32 hardware quadrature timer."""
    d = (cnt_now - cnt_last) & 0xFFFF
    return d - 0x10000 if d >= 0x8000 else d


_QUAD_X4 = (
    (0, 1, None, -1),
    (-1, 0, 1, None),
    (None, -1, 0, 1),
    (1, None, -1, 0),
)


def quad_x4_step(prev_ab: int, curr_ab: int) -> Optional[int]:
    """Decode raw binary AB (0b00..0b11) via gray_idx; None means invalid."""
    gray_idx = (0, 1, 3, 2)  # binary AB -> Gray index
    return _QUAD_X4[gray_idx[prev_ab & 3]][gray_idx[curr_ab & 3]]


def ipm_pitch_sensitivity(height_m: float, depression_rad: float) -> Tuple[float, float]:
    """Return (ground_range_m, |dX/dalpha| m/rad) for flat-ground IPM."""
    s = math.sin(depression_rad)
    return height_m / math.tan(depression_rad), height_m / (s * s)


def ipm_exact_pitch_delta(height_m: float, alpha_rad: float, d_alpha_rad: float) -> float:
    """Signed ground-range change for a finite perturbation of depression angle."""
    return height_m * (1 / math.tan(alpha_rad + d_alpha_rad) - 1 / math.tan(alpha_rad))


def hsv_hue_distance(h1: int, h2: int) -> int:
    """Circular hue distance in OpenCV's 180-step hue representation."""
    delta = abs(h1 - h2) % 180
    return min(delta, 180 - delta)


def wilson_ci(successes: int, n: int, z: float = 1.95996) -> Tuple[float, float]:
    """Wilson score interval for n Bernoulli trials (default: approximately 95%)."""
    if n <= 0 or not 0 <= successes <= n or z <= 0:
        raise ValueError("require n > 0, 0 <= successes <= n and z > 0")
    p = successes / n
    z2 = z * z
    denom = 1 + z2 / n
    center = (p + z2 / (2 * n)) / denom
    margin = z * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n)) / denom
    return (0.0 if successes == 0 else center - margin, 1.0 if successes == n else center + margin)


def quantize_affine(x: float, scale: float, zero_point: int, qmin: int = -128, qmax: int = 127) -> int:
    """Affine uniform quantization (Jacob et al., CVPR 2018)."""
    return max(qmin, min(qmax, int(round(x / scale)) + zero_point))


def dequantize_affine(q: int, scale: float, zero_point: int) -> float:
    return scale * (q - zero_point)


def _self_test() -> None:
    w = mecanum_ik(1.2, -0.4, 0.8, 0.2, 0.2, 0.05)
    assert all(abs(a - b) < 1e-12 for a, b in zip((1.2, -0.4, 0.8), mecanum_fk(tuple(w), 0.2, 0.2, 0.05)))
    kw = kiwi_ik(0.7, -0.5, 1.1, 0.22, 0.05)
    assert all(abs(a - b) < 1e-12 for a, b in zip((0.7, -0.5, 1.1), kiwi_fk(tuple(kw), 0.22, 0.05)))
    wa, wb, gd, gs = 40.0, -15.0, 5.0, 10.0
    ta, tb = 1.2, 0.4
    ww, ws = diff_swerve_fk(wa, wb, gd, gs)
    tw, ts = diff_swerve_torque(ta, tb, gd, gs)
    assert abs((wa * ta + wb * tb) - (ww * tw + ws * ts)) < 1e-12
    x, y, th = se2_arc_step(0.0, 0.0, 0.0, 1.0, 0.0, math.pi / 2.0)
    assert abs(x - 2.0 / math.pi) < 1e-12 and abs(y - 2.0 / math.pi) < 1e-12
    assert u32_elapsed(0x00000010, 0xFFFFFFF0) == 32
    assert stm32_enc16_delta(5, 65530) == 11
    assert quad_x4_step(0b00, 0b11) is None
    assert stm32_timer_hz(84_000_000, 83, 999) == 1000
    assert math.isclose(stm32_timer_hz(84_000_000, 83, 999, True), 500.5005005005005)
    assert stm32_basepri_shift(5, 4) == 0x50
    rp_min, rp_max = i2c_pullup_bounds(3.3, 0.4, 0.003, 300e-9, 100e-12)
    assert 960.0 < rp_min < 975.0 and 3530.0 < rp_max < 3550.0
    assert wrap_angle(math.pi) == -math.pi
    assert desaturate_speeds([2, -4], 1) == [0.5, -1]
    assert _ab_sinc(0) == (1, 0)
    assert discretize_se2(1, 2, 0, 0.02) == (1, 2, 0)
    assert optimize_swerve_module(1, math.pi, 0) == (-1, 0)
    assert deadwheel_3_step(1, 1, 2, 0.1, 0.2, 0) == (1, 2, 0)
    assert deadwheel_2_imu_step(1, 2, 0.1, 0.2, 0, 0) == (1, 2, 0)
    for ik, fk in ((omni4_plus_ik, omni4_plus_fk), (omni4_x_ik, omni4_x_fk)):
        wheel_rates = ik(1.2, -0.4, 0.8, 0.2, 0.05)
        assert all(math.isclose(a, b) for a, b in zip((1.2, -0.4, 0.8), fk(tuple(wheel_rates), 0.2, 0.05)))
    assert ether_swerve_ik(0, 2, 0, 2, 1) == ([1] * 4, [math.pi / 2] * 4)
    assert pid_step(2, 0, 0, 0, 0, 1, 1, 1, 1, 1, -1, 1) == (1, 0, 0)
    assert pure_pursuit_curvature(1, 2) == 0.5
    assert stanley_steer(0, 1, 0, 1, 1) == math.pi / 4
    assert ramsete_cmd(1, 0, 0, 0, 0, 2, 0.7) == (1, 0)
    assert math.isclose(kld_particle_count(100), 6732.8, abs_tol=0.5)
    assert kld_particle_count_int(100, 0.01, 2.326347874, 10, 7000) == 6733
    assert log_odds_update(4, 2) == 5
    assert bresenham_line(0, 0, 2, 1) == [(0, 0), (1, 1), (2, 1)]
    assert math.isclose(bulk_cap_min(50e-6, 10, 2), 0.00125)
    rng, slope = ipm_pitch_sensitivity(0.3, math.radians(10))
    assert math.isclose(rng, 1.701, abs_tol=0.001)
    assert math.isclose(slope * math.radians(1), 0.174, abs_tol=0.001)
    assert math.isclose(ipm_exact_pitch_delta(0.3, math.radians(10), math.radians(-1)), 0.193, abs_tol=0.001)
    assert hsv_hue_distance(179, 1) == 2
    lower, upper = wilson_ci(9, 10)
    assert 0.59 < lower < 0.60 and 0.98 < upper < 0.99
    assert quantize_affine(0.37, 0.02, -10) == 8
    assert math.isclose(dequantize_affine(8, 0.02, -10), 0.36)
    print("mobile_robotics_primitives self-test: PASS")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Pure-stdlib robotics math & hardware primitives")
    p.add_argument("--self-test", action="store_true", help="Run built-in verification checks")
    args = p.parse_args()
    if args.self_test:
        _self_test()
    else:
        p.print_help()
