"""Offline unit tests."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from contextlib import redirect_stdout
from io import StringIO
import json
import math
import unittest

import calc_robotics


class RoboticsTests(unittest.TestCase):
    def run_calc(self, command):
        output = StringIO()
        with redirect_stdout(output):
            code = calc_robotics.main(command.split() + ["--json"])
        return code, json.loads(output.getvalue())

    def test_torque_boundaries(self):
        command = "torque --payload-g 200 --arm-cm 10 --arm-mass-g 100 --rated-kgcm "
        for rated, code, verdict in ((2.99, 1, "WEAK"), (3, 0, "TIGHT"), (5, 0, "HOLDS")):
            with self.subTest(rated=rated):
                actual, report = self.run_calc(command + str(rated))
                self.assertEqual((actual, report["verdict"]), (code, verdict))
                self.assertAlmostEqual(report["required_kgcm"], 2.5)
                self.assertAlmostEqual(report["recommended_kgcm"], 5)

    def test_lipo_80_percent(self):
        code, report = self.run_calc("lipo --mah 2000 --draw-ma 500 --cells 3 --c-rating 20")
        self.assertEqual(code, 0)
        self.assertAlmostEqual(report["runtime_hours"], 3.2)
        self.assertAlmostEqual(report["runtime_minutes"], 192)
        self.assertAlmostEqual(report["nominal_voltage"], 11.1)
        self.assertAlmostEqual(report["full_voltage"], 12.6)
        self.assertAlmostEqual(report["max_continuous_amps"], 40)
        code, result = self.run_calc("lipo --mah 1000 --draw-ma 0 --cells 1")
        self.assertEqual(code, 1)
        self.assertIn("error", result)

    def test_led_rounds_up_and_handles_exact(self):
        code, report = self.run_calc("led --vin 5 --vf 2 --ma 20")
        self.assertEqual(code, 0)
        self.assertEqual(report["e12_ohms"], 150)
        self.assertAlmostEqual(report["resistor_power_mw"], 60)
        self.assertEqual(self.run_calc("led --vin 5.1 --vf 2 --ma 20")[1]["e12_ohms"], 180)
        self.assertEqual(self.run_calc("led --vin 2 --vf 2 --ma 20")[0], 1)

    def test_divider_at_and_over_limit(self):
        command = "divider --r1 1000 --r2 1000 --adc-max 3.3 --vin "
        self.assertEqual(self.run_calc(command + "6.6"), (0, {"vout": 3.3, "unsafe": False}))
        self.assertEqual(self.run_calc(command + "8"), (1, {"vout": 4.0, "unsafe": True}))

    def test_sonar_round_trip_and_zero(self):
        self.assertAlmostEqual(self.run_calc("sonar --us 2000")[1]["cm"], 34.3)
        self.assertAlmostEqual(self.run_calc("sonar --cm 34.3")[1]["us"], 2000)
        self.assertEqual(self.run_calc("sonar --us 0"), (0, {"us": 0.0, "cm": 0.0}))
        self.assertEqual(self.run_calc("sonar --cm -1")[0], 1)

    def test_servo_limits_and_duty(self):
        self.assertEqual(self.run_calc("servo-pwm --us 1000")[1]["deg"], 0)
        self.assertEqual(self.run_calc("servo-pwm --deg 180")[1]["us"], 2000)
        self.assertEqual(self.run_calc("servo-pwm --us 1500")[1]["duty_pct"], 7.5)
        self.assertEqual(self.run_calc("servo-pwm --us 2001")[0], 1)
        self.assertEqual(self.run_calc("servo-pwm --deg 181")[0], 1)

    def test_ik2_reachability_and_both_branches(self):
        for branch in ("up", "down"):
            code, report = self.run_calc(f"ik2 --l1 1 --l2 1 --x 1 --y 1 --elbow {branch}")
            self.assertEqual(code, 0)
            shoulder, elbow = map(math.radians, (report["shoulder_deg"], report["elbow_deg"]))
            self.assertAlmostEqual(math.cos(shoulder) + math.cos(shoulder + elbow), 1)
            self.assertAlmostEqual(math.sin(shoulder) + math.sin(shoulder + elbow), 1)
        self.assertEqual(self.run_calc("ik2 --l1 1 --l2 1 --x 2 --y 0")[0], 0)
        self.assertEqual(self.run_calc("ik2 --l1 1 --l2 1 --x 2.001 --y 0")[0], 1)
        self.assertEqual(self.run_calc("ik2 --l1 2 --l2 1 --x 0 --y 0")[0], 1)
