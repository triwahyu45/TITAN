#!/usr/bin/env python3
"""ackermann_steering_starter.py — Exact Ackermann steering angles, tie-rod arm
angle, parallel scrub error, and electronic differential wheel speeds (TITAN).

Usage:
  python -B ackermann_steering_starter.py --self-test
  python -B ackermann_steering_starter.py --wheelbase 0.25 --track 0.18 --steer-deg 20 --speed 1.2
"""

from __future__ import annotations

import argparse
import json
import math


def solve_ackermann(wheelbase_m: float, track_m: float, steer_center_deg: float, speed_mps: float = 1.0) -> dict[str, float]:
    """Solve Ackermann geometry for +left / -right center steering angle."""
    if wheelbase_m <= 0 or track_m <= 0:
        raise ValueError("wheelbase_m and track_m must be > 0")
    arm_toe_deg = math.degrees(math.atan2(0.5 * track_m, wheelbase_m))
    if abs(steer_center_deg) < 1e-4:
        return {
            "turn_radius_m": 0.0,
            "left_deg": 0.0,
            "right_deg": 0.0,
            "parallel_scrub_deg": 0.0,
            "v_left_mps": round(speed_mps, 4),
            "v_right_mps": round(speed_mps, 4),
            "arm_inward_angle_deg": round(arm_toe_deg, 3),
            "cot_diff_err": 0.0,
        }
    steer_rad = math.radians(steer_center_deg)
    R = wheelbase_m / math.tan(steer_rad)
    r_abs = abs(R)
    if r_abs <= 0.5 * track_m:
        raise ValueError("Turn radius is tighter than half the track width")
    in_rad = math.atan2(wheelbase_m, r_abs - 0.5 * track_m)
    out_rad = math.atan2(wheelbase_m, r_abs + 0.5 * track_m)
    avg_rad = abs(steer_rad)
    cot_err = abs(((1.0 / math.tan(out_rad)) - (1.0 / math.tan(in_rad))) - (track_m / wheelbase_m))
    if R > 0:  # left turn
        left_deg, right_deg = math.degrees(in_rad), math.degrees(out_rad)
        v_left = speed_mps * (r_abs - 0.5 * track_m) / r_abs
        v_right = speed_mps * (r_abs + 0.5 * track_m) / r_abs
    else:      # right turn
        left_deg, right_deg = -math.degrees(out_rad), -math.degrees(in_rad)
        v_left = speed_mps * (r_abs + 0.5 * track_m) / r_abs
        v_right = speed_mps * (r_abs - 0.5 * track_m) / r_abs
    return {
        "turn_radius_m": round(R, 4),
        "left_deg": round(left_deg, 3),
        "right_deg": round(right_deg, 3),
        "parallel_scrub_deg": round(math.degrees(in_rad - avg_rad), 3),
        "v_left_mps": round(v_left, 4),
        "v_right_mps": round(v_right, 4),
        "arm_inward_angle_deg": round(arm_toe_deg, 3),
        "cot_diff_err": round(cot_err, 9),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Ackermann steering + differential wheel-speed solver")
    ap.add_argument("--wheelbase", type=float, default=0.25, help="Wheelbase L (m)")
    ap.add_argument("--track", type=float, default=0.18, help="Track width W (m)")
    ap.add_argument("--steer-deg", type=float, default=20.0, help="Center steering angle deg (+left, -right)")
    ap.add_argument("--speed", type=float, default=1.0, help="Centerline speed (m/s)")
    ap.add_argument("--self-test", action="store_true", help="Run built-in math checks")
    args = ap.parse_args()

    if args.self_test:
        left = solve_ackermann(0.25, 0.18, 20.0, 1.0)
        right = solve_ackermann(0.25, 0.18, -20.0, 1.0)
        assert left["cot_diff_err"] < 1e-6, left
        assert left["left_deg"] > left["right_deg"] > 0, left
        assert left["v_left_mps"] < left["v_right_mps"], left
        assert abs(left["left_deg"] + right["right_deg"]) < 1e-3, (left, right)
        print(json.dumps({"self_test": "PASS", "left_turn": left}, indent=2))
        return

    print(json.dumps(solve_ackermann(args.wheelbase, args.track, args.steer_deg, args.speed), indent=2))


if __name__ == "__main__":
    main()
