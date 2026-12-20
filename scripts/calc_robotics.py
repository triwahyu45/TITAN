#!/usr/bin/env python3
"""Calculate common robotics sizing and planar kinematics values offline."""

import argparse
import json
import math
import sys

E12 = (10, 12, 15, 18, 22, 27, 33, 39, 47, 56, 68, 82)


def torque(a):
    required = (a.payload_g + a.arm_mass_g / 2) * (a.arm_cm / 1000)
    minimum = 1.2 * required
    recommended = 2 * required
    verdict = "WEAK" if a.rated_kgcm < minimum else "TIGHT" if a.rated_kgcm < recommended else "HOLDS"
    return {"required_kgcm": required, "recommended_kgcm": recommended, "verdict": verdict}, verdict == "WEAK"


def lipo(a):
    hours = 0.8 * (a.mah / a.draw_ma)
    result = {
        "runtime_hours": hours, "runtime_minutes": hours * 60,
        "nominal_voltage": 3.7 * a.cells, "full_voltage": 4.2 * a.cells,
    }
    if a.c_rating is not None:
        result["max_continuous_amps"] = a.mah / 1000 * a.c_rating
    return result, False


def led(a):
    drop = a.vin - a.vf
    if drop <= 0:
        raise ValueError("vin must exceed vf")
    exact = drop / (a.ma / 1000)
    if not math.isfinite(exact) or exact <= 0:
        raise ValueError("resistance is outside numeric range")
    decade = math.floor(math.log10(exact)) - 1
    standard = next(
        value for scale in (decade, decade + 1)
        for base in E12
        if (value := float(f"{base}e{scale}")) >= exact
    )
    return {
        "exact_ohms": exact, "e12_ohms": standard,
        "resistor_power_mw": drop * (drop / standard) * 1000,
    }, False


def divider(a):
    scale = max(a.r1, a.r2)
    r1, r2 = a.r1 / scale, a.r2 / scale
    vout = a.vin * (r2 / (r1 + r2))
    unsafe = vout > a.adc_max
    return {"vout": vout, "unsafe": unsafe}, unsafe


def sonar(a):
    half_speed = 0.0343 / 2
    us = a.us if a.us is not None else a.cm / half_speed
    cm = a.cm if a.cm is not None else a.us * half_speed
    return {"us": us, "cm": cm}, False


def servo_pwm(a):
    if a.us is not None:
        if not 1000 <= a.us <= 2000:
            raise ValueError("pulse width must be within 1000..2000 us")
        us, deg = a.us, (a.us - 1000) * 180 / 1000
    else:
        if not 0 <= a.deg <= 180:
            raise ValueError("angle must be within 0..180 degrees")
        us, deg = 1000 + a.deg * 1000 / 180, a.deg
    return {"us": us, "deg": deg, "duty_pct": us / 200, "frequency_hz": 50}, False


def ik2(a):
    radius = math.hypot(a.x, a.y)
    tolerance = 1e-12 * max(a.l1, a.l2)
    if radius > a.l1 + a.l2 + tolerance or radius < abs(a.l1 - a.l2) - tolerance:
        return {"reachable": False}, True
    scale = max(radius, a.l1, a.l2)
    l1, l2, r = a.l1 / scale, a.l2 / scale, radius / scale
    cosine = (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    elbow = math.acos(max(-1, min(1, cosine)))
    if a.elbow == "up":
        elbow = -elbow
    shoulder = 0.0 if radius == 0 else math.atan2(a.y, a.x) - math.atan2(
        l2 * math.sin(elbow), l1 + l2 * math.cos(elbow)
    )
    return {"reachable": True, "elbow": a.elbow, "shoulder_deg": math.degrees(shoulder),
            "elbow_deg": math.degrees(elbow)}, False


def add_values(parser, *names):
    for name in names:
        parser.add_argument("--" + name, type=float, required=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true")
    sub = parser.add_subparsers(dest="command", required=True)
    parsers = {}
    for handler in (torque, lipo, led, divider, sonar, servo_pwm, ik2):
        child = sub.add_parser(handler.__name__.replace("_", "-"))
        child.add_argument("--json", action="store_true", default=argparse.SUPPRESS)
        child.set_defaults(handler=handler)
        parsers[handler] = child
    add_values(parsers[torque], "payload-g", "arm-cm", "arm-mass-g", "rated-kgcm")
    add_values(parsers[lipo], "mah", "draw-ma")
    parsers[lipo].add_argument("--cells", type=int, required=True)
    parsers[lipo].add_argument("--c-rating", type=float)
    add_values(parsers[led], "vin", "vf", "ma")
    add_values(parsers[divider], "vin", "r1", "r2", "adc-max")
    for handler, alternate in ((sonar, "cm"), (servo_pwm, "deg")):
        group = parsers[handler].add_mutually_exclusive_group(required=True)
        group.add_argument("--us", type=float)
        group.add_argument("--" + alternate, type=float)
    add_values(parsers[ik2], "l1", "l2", "x", "y")
    parsers[ik2].add_argument("--elbow", choices=("up", "down"), default="down")
    args = parser.parse_args(argv)
    try:
        for name, value in vars(args).items():
            if type(value) not in (int, float):
                continue
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            if name in ("x", "y"):
                continue
            if value < 0 or (value == 0 and name in {
                "mah", "draw_ma", "cells", "c_rating", "ma", "r1", "r2", "adc_max", "l1", "l2"
            }):
                raise ValueError(f"{name} is outside its valid range")
        result, failed = args.handler(args)
        encoded = json.dumps(result, allow_nan=False)
    except (ValueError, ArithmeticError, StopIteration) as error:
        print(json.dumps({"error": str(error)}) if args.json else f"Error: {error}")
        return 1
    print(encoded if args.json else "\n".join(f"{key}: {value}" for key, value in result.items()))
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
