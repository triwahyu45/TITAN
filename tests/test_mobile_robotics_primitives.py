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
        self.assertAlmostEqual(mrp.stm32_timer_hz(84_000_000, 83, 999, center_aligned=True), 500.5005005005005, places=10)
        self.assertEqual(mrp.stm32_timer_hz(84_000_000, 0, 1, True), 42_000_000)
        with self.assertRaises(ValueError):
            mrp.stm32_timer_hz(84_000_000, 0, 0, True)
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

    def test_wrap_angle_and_raw_quadrature(self):
        self.assertEqual(mrp.wrap_angle(math.pi), -math.pi)
        self.assertEqual(mrp.wrap_angle(-math.pi), -math.pi)
        cycle = (0b00, 0b01, 0b11, 0b10)
        for a, b in zip(cycle, cycle[1:] + cycle[:1]):
            self.assertEqual(mrp.quad_x4_step(a, b), 1)
            self.assertEqual(mrp.quad_x4_step(b, a), -1)
            self.assertEqual(mrp.quad_x4_step(a, a), 0)
            self.assertIsNone(mrp.quad_x4_step(a, a ^ 0b11))

    def test_kld_integer_rounding_and_bounds(self):
        params = (100, 0.01, 2.326347874)
        self.assertEqual(mrp.kld_particle_count_int(*params, 10, 10000), 6733)
        self.assertEqual(mrp.kld_particle_count_int(*params, 10, 1000), 1000)
        self.assertEqual(mrp.kld_particle_count_int(*params, 7000, 10000), 7000)
        with self.assertRaises(ValueError):
            mrp.kld_particle_count_int(*params, 100, 10)

    def test_basepri_encoding(self):
        self.assertEqual(mrp.stm32_basepri_shift(5, 4), 0x50)
        self.assertEqual(mrp.stm32_basepri_shift(7, 3), 0xE0)
        self.assertEqual(mrp.stm32_basepri_shift(0, 4), 0)
        for args in ((16, 4), (-1, 4), (0, 0), (0, 9)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                mrp.stm32_basepri_shift(*args)

    def test_ether_swerve_normalization_and_geometry(self):
        speeds, angles = mrp.ether_swerve_ik(0, 0, 1, 4, 2)
        self.assertEqual(speeds, [1] * 4)
        expected_vectors = ((2, -1), (2, 1), (-2, 1), (-2, -1))
        for angle, (x, y) in zip(angles, expected_vectors):
            self.assertAlmostEqual(math.cos(angle), x / math.sqrt(5))
            self.assertAlmostEqual(math.sin(angle), y / math.sqrt(5))
        self.assertEqual(mrp.ether_swerve_ik(0.5, 0, 0, 4, 2), ([0.5] * 4, [0.0] * 4))
        speeds, _ = mrp.ether_swerve_ik(2, 0, 1, 2, 2)
        self.assertAlmostEqual(speeds[2], math.sqrt(0.2))

    def test_omni4_geometry_and_roundtrip(self):
        self.assertEqual(mrp.omni4_plus_ik(1, 0, 0, 0.2, 1), [0, -1, 0, 1])
        self.assertEqual(mrp.omni4_x_ik(1, 0, 0, 0.2, 1), [-1 / math.sqrt(2)] * 2 + [1 / math.sqrt(2)] * 2)
        for ik, fk in ((mrp.omni4_plus_ik, mrp.omni4_plus_fk), (mrp.omni4_x_ik, mrp.omni4_x_fk)):
            self.assertEqual(ik(0, 0, 1, 0.2, 0.05), [4] * 4)
            twist = (1.1, -0.7, 0.6)
            for actual, expected in zip(fk(tuple(ik(*twist, 0.2, 0.05)), 0.2, 0.05), twist):
                self.assertAlmostEqual(actual, expected, places=12)

    def test_imu_odometry_crosses_pi(self):
        phi = math.radians(2)
        delta = mrp.deadwheel_2_imu_step(-0.12 * phi, -0.18 * phi, 0.12, -0.18,
                                         math.radians(-179), math.radians(179))
        for actual, expected in zip(delta, (0, 0, phi)):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_pid_filter_and_conditional_integration(self):
        def step(setpoint, measurement, prev_measurement, integral=0, derivative=0):
            return mrp.pid_step(setpoint, measurement, prev_measurement, integral, derivative,
                                kp=0.5, ki=1, kd=2, dt=1, tau=1, u_min=-2, u_max=2)
        self.assertEqual(step(10, 0, 0), (2, 0, 0))  # No D kick or I windup.
        self.assertEqual(step(-10, 0, 0), (-2, 0, 0))
        self.assertEqual(step(0.5, 1, 0), (-1.75, -0.5, -1))
        self.assertEqual(step(1, 1, 1, -1, -1), (-1.5, -1, -0.5))
        self.assertEqual(step(-1, 0, 0, 5), (2, 4, 0))  # Unwinds while still saturated.

    def test_path_followers(self):
        self.assertAlmostEqual(mrp.pure_pursuit_curvature(-0.5, 2), -0.25)
        with self.assertRaises(ValueError):
            mrp.pure_pursuit_curvature(0, 0)
        self.assertAlmostEqual(mrp.stanley_steer(0.1, -1, 0, 2, 2), 0.1 - math.pi / 4)
        vx, omega = mrp.ramsete_cmd(1, 0, 0.5, 0.25, 0, 2, 0.7)
        self.assertAlmostEqual(vx, 1 + 0.7 * math.sqrt(2))
        self.assertAlmostEqual(omega, 0.5)
        vx, omega = mrp.ramsete_cmd(1, 0, 0, 0.25, math.pi / 2, 2, 0.7)
        self.assertAlmostEqual(vx, 0)
        self.assertAlmostEqual(omega, 1.4 * math.sqrt(2) * math.pi / 2 + 1 / math.pi)

    def test_hsv_and_exact_ipm(self):
        self.assertEqual(mrp.hsv_hue_distance(0, 179), 1)
        self.assertEqual(mrp.hsv_hue_distance(179, 0), 1)
        self.assertEqual(mrp.hsv_hue_distance(20, 110), 90)
        alpha, degree = math.radians(10), math.radians(1)
        self.assertAlmostEqual(mrp.ipm_exact_pitch_delta(0.3, alpha, -degree), 0.193, delta=0.0005)
        self.assertAlmostEqual(mrp.ipm_exact_pitch_delta(0.3, alpha, degree), -0.158, delta=0.0005)
        self.assertEqual(mrp.ipm_exact_pitch_delta(0.3, alpha, 0), 0)

    def test_wilson_interval(self):
        low, high = mrp.wilson_ci(9, 10)
        self.assertAlmostEqual(low, 0.59585, places=5)
        self.assertAlmostEqual(high, 0.98212, places=5)
        low, high = mrp.wilson_ci(5, 5)
        self.assertAlmostEqual(low, 0.56552, places=5)
        self.assertEqual(high, 1)
        self.assertEqual(mrp.wilson_ci(0, 5)[0], 0)
        with self.assertRaises(ValueError):
            mrp.wilson_ci(0, 0)

    def test_bresenham_endpoints_and_octants(self):
        self.assertEqual(mrp.bresenham_line(2, -1, 2, -1), [(2, -1)])
        self.assertEqual(mrp.bresenham_line(0, 0, 2, 4), [(0, 0), (1, 1), (1, 2), (2, 3), (2, 4)])
        for end in ((4, 2), (2, -4), (-2, 4), (-4, -2), (0, 4), (-4, 0)):
            for start, finish in (((0, 0), end), (end, (0, 0))):
                cells = mrp.bresenham_line(*start, *finish)
                self.assertEqual((cells[0], cells[-1]), (start, finish))
                self.assertEqual(len(cells), max(map(abs, end)) + 1)
                for (x0, y0), (x1, y1) in zip(cells, cells[1:]):
                    self.assertEqual(max(abs(x1 - x0), abs(y1 - y0)), 1)


if __name__ == "__main__":
    unittest.main()
