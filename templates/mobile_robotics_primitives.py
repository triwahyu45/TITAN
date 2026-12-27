"""Pure-stdlib robotics kinematics, odometry, sensor, RTOS, and CV primitives.

Frame convention: RHS / FLU (+x forward, +y left, CCW +theta).
Run directly: python -B mobile_robotics_primitives.py --self-test
"""

from __future__ import annotations

import argparse
import math
from typing import Iterable, List, Optional, Tuple


def wrap_angle(rad: float) -> float:
    """Wrap angle to (-pi, pi]."""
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


def kld_particle_count(k_bins: int, eps: float = 0.01, z_quantile: float = 2.326347874) -> float:
    """Fox (2003) KLD-sampling Wilson-Hilferty approximation with exact (k-1) numerator."""
    if k_bins <= 1 or eps <= 0.0:
        raise ValueError("k_bins must be > 1 and eps > 0")
    dof = k_bins - 1
    term = 1.0 - 2.0 / (9.0 * dof) + z_quantile * math.sqrt(2.0 / (9.0 * dof))
    return (dof / (2.0 * eps)) * (term ** 3)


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
    """Exact STM32 timer update / PWM frequency."""
    denom = (psc + 1) * (arr + 1) * (2 if center_aligned else 1)
    return f_tim_hz / denom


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
    """Decode one X4 transition in Gray order (00=0, 01=1, 11=2, 10=3); None = invalid."""
    gray_idx = (0, 1, 3, 2)  # binary AB -> Gray index
    return _QUAD_X4[gray_idx[prev_ab & 3]][gray_idx[curr_ab & 3]]


def ipm_pitch_sensitivity(height_m: float, depression_rad: float) -> Tuple[float, float]:
    """Return (ground_range_m, |dX/dalpha| m/rad) for flat-ground IPM."""
    s = math.sin(depression_rad)
    return height_m / math.tan(depression_rad), height_m / (s * s)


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
    assert abs(stm32_timer_hz(84_000_000, 83, 999, center_aligned=True) - 500.0) < 1e-9
    rp_min, rp_max = i2c_pullup_bounds(3.3, 0.4, 0.003, 300e-9, 100e-12)
    assert 960.0 < rp_min < 975.0 and 3530.0 < rp_max < 3550.0
    print("mobile_robotics_primitives self-test: PASS")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Pure-stdlib robotics math & hardware primitives")
    p.add_argument("--self-test", action="store_true", help="Run built-in verification checks")
    args = p.parse_args()
    if args.self_test:
        _self_test()
    else:
        p.print_help()
