"""Unit tests for templates/mobile_robotics_primitives.py."""

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "templates"))
import mobile_robotics_primitives as mrp  # noqa: E402


class TestMobileRoboticsPrimitives(unittest.TestCase):
    def test_mecanum_and_desaturate(self):
        w = mrp.mecanum_ik(1.0, 0.5, -0.7, 0.25, 0.2, 0.05)
        vx, vy, om = mrp.mecanum_fk(tuple(w), 0.25, 0.2, 0.05)
        self.assertAlmostEqual(vx, 1.0, places=12)
        self.assertAlmostEqual(vy, 0.5, places=12)
        self.assertAlmostEqual(om, -0.7, places=12)
        scaled = mrp.desaturate_speeds([10.0, -20.0, 5.0, 0.0], 10.0)
        self.assertAlmostEqual(max(abs(v) for v in scaled), 10.0)
        self.assertAlmostEqual(scaled[0] / scaled[1], -0.5)

    def test_kiwi_roundtrip(self):
        w = mrp.kiwi_ik(-0.3, 0.9, 1.5, 0.2, 0.04)
        vx, vy, om = mrp.kiwi_fk(tuple(w), 0.2, 0.04)
        self.assertAlmostEqual(vx, -0.3, places=12)
        self.assertAlmostEqual(vy, 0.9, places=12)
        self.assertAlmostEqual(om, 1.5, places=12)

    def test_swerve_optimize_and_discretize(self):
        spd, ang = mrp.optimize_swerve_module(2.0, math.pi, 0.0, cosine_scale=True)
        self.assertAlmostEqual(spd, -2.0, places=12)
        self.assertAlmostEqual(ang, 0.0, places=12)
        vx, vy, _ = mrp.discretize_se2(1.0, 0.0, 0.0, 0.02)
        self.assertAlmostEqual(vx, 1.0, places=12)
        self.assertAlmostEqual(vy, 0.0, places=12)
        # Small-angle Taylor continuity
        v1 = mrp.discretize_se2(1.0, 0.3, 1e-6, 0.02)
        v2 = mrp.discretize_se2(1.0, 0.3, 2e-4, 0.02)
        self.assertAlmostEqual(v1[0], v2[0], places=4)

    def test_diff_swerve_power_conservation(self):
        wa, wb, ta, tb, gd, gs = 35.0, 12.0, -0.8, 1.5, 6.0, 12.0
        ww, ws = mrp.diff_swerve_fk(wa, wb, gd, gs)
        tw, ts = mrp.diff_swerve_torque(ta, tb, gd, gs)
        self.assertAlmostEqual(wa * ta + wb * tb, ww * tw + ws * ts, places=12)

    def test_deadwheel_and_se2_arc(self):
        s_l, s_r, x_s, phi = 0.15, 0.17, -0.12, 0.25
        ux, uy, ph = mrp.deadwheel_3_step(-s_l * phi, s_r * phi, x_s * phi, s_l, s_r, x_s)
        self.assertAlmostEqual(ux, 0.0, places=12)
        self.assertAlmostEqual(uy, 0.0, places=12)
        self.assertAlmostEqual(ph, phi, places=12)
        x, y, th = mrp.se2_arc_step(0.0, 0.0, 0.0, 1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(x, 2.0 / math.pi, places=12)
        self.assertAlmostEqual(y, 2.0 / math.pi, places=12)
        self.assertAlmostEqual(th, math.pi / 2.0, places=12)

    def test_kld_and_log_odds(self):
        n = mrp.kld_particle_count(100, eps=0.01)
        self.assertAlmostEqual(n, 6732.8, delta=0.5)
        self.assertEqual(mrp.log_odds_update(4.8, 1.0, lo_min=-5.0, lo_max=5.0), 5.0)
        self.assertEqual(mrp.log_odds_update(-4.8, -1.0, lo_min=-5.0, lo_max=5.0), -5.0)

    def test_sensors_rtos_stm32_and_cv(self):
        rp_min, rp_max = mrp.i2c_pullup_bounds(3.3, 0.4, 0.003, 300e-9, 100e-12)
        self.assertAlmostEqual(rp_min, 966.67, delta=0.1)
        self.assertAlmostEqual(rp_max, 3540.66, delta=0.1)
        self.assertAlmostEqual(mrp.bulk_cap_min(50e-6, 10.0, 2.0), 1.25e-3, places=6)
        self.assertEqual(mrp.u32_elapsed(0x00000010, 0xFFFFFFF0), 32)
        self.assertEqual(mrp.stm32_timer_hz(84_000_000, 83, 999, center_aligned=False), 1000.0)
        self.assertEqual(mrp.stm32_timer_hz(84_000_000, 83, 999, center_aligned=True), 500.0)
        self.assertEqual(mrp.stm32_enc16_delta(5, 65530), 11)
        self.assertEqual(mrp.stm32_enc16_delta(65530, 5), -11)
        self.assertEqual(mrp.quad_x4_step(0b00, 0b01), 1)
        self.assertEqual(mrp.quad_x4_step(0b01, 0b00), -1)
        self.assertIsNone(mrp.quad_x4_step(0b00, 0b11))
        rng, sens = mrp.ipm_pitch_sensitivity(0.3, math.radians(10.0))
        self.assertAlmostEqual(rng, 1.701, delta=0.01)
        self.assertAlmostEqual(sens * math.radians(1.0), 0.174, delta=0.01)
        q = mrp.quantize_affine(0.37, 0.02, -10)
        self.assertEqual(q, 8)
        self.assertAlmostEqual(mrp.dequantize_affine(q, 0.02, -10), 0.36, places=12)


if __name__ == "__main__":
    unittest.main()
