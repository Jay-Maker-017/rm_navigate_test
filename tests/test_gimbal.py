import unittest

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from rm_nav.common import ASSETS
from rm_nav.gimbal import (FOLDED_ANGLE, GROUND_SPIN_RATE, TUCK_YAW, ground_heading,
                           joint_speed_for_ground_spin, lidar_to_imu, wrap)
from rm_nav.passages import Crossing, MAX_GIMBAL_ERROR, MIN_WALL_MARGIN, PASSAGES, PROFILE, split_route
from rm_nav.terrain import Terrain


class GimbalTests(unittest.TestCase):
    def test_ground_rate_remains_opposite_on_a_sloped_rotating_chassis(self):
        dt = .0001
        original = Rotation.from_euler("xyz", [.2, -.3, .9]).as_matrix()
        rotated = Rotation.from_euler("xyz", [.20002, -.30003, .9+4.*dt]).as_matrix()
        for angle in (-2.5, .2, 2.9):
            speed = joint_speed_for_ground_spin(angle, rotated, original, dt, GROUND_SPIN_RATE)
            result = wrap(ground_heading(rotated, angle+speed*dt)-ground_heading(original, angle))/dt
            self.assertAlmostEqual(result, GROUND_SPIN_RATE, places=3)

    @unittest.skipUnless((ASSETS / "arena.obj").exists(), "Bake RM27 assets first")
    def test_encoder_compensation_matches_cad_for_an_arbitrary_joint_angle(self):
        model = mujoco.MjModel.from_xml_path(str(ASSETS / "nav_scene.xml"))
        data = mujoco.MjData(model)
        sample = np.array([[1., 2., .5], [-.4, 3., .7]])
        start = None
        for yaw in (0., 1.3, -2.2, 13.4):
            data.joint("large_yaw").qpos[0] = yaw
            mujoco.mj_forward(model, data)
            laser, imu = data.site("mid360_left"), data.site("imu")
            in_world = sample @ laser.xmat.reshape(3, 3).T + laser.xpos
            in_imu = (in_world - imu.xpos) @ imu.xmat.reshape(3, 3)
            np.testing.assert_allclose(in_imu, lidar_to_imu(sample, yaw), atol=2e-7)
            if start is None:
                start = in_imu
            elif yaw == 1.3:
                self.assertGreater(np.linalg.norm(start-in_imu), 1.)

    @unittest.skipUnless(PROFILE.exists(), "Bake RM27 passage profiles first")
    def test_all_six_portals_require_a_stable_fold_and_have_two_approaches(self):
        terrain = Terrain()
        ready = [(2*np.pi, 0.), (FOLDED_ANGLE, 0.), (TUCK_YAW, 0.)]
        for gate in PASSAGES:
            with self.subTest(gate=gate.name):
                self.assertTrue(gate.ready(ready))
                self.assertFalse(gate.ready([(MAX_GIMBAL_ERROR+.04, .15), *ready[1:]]))
                self.assertTrue(terrain.segment(gate.point(gate.lane[0]), gate.point(gate.lane[1])))
                for direction in (1, -1):
                    ends = gate.lane[::direction]
                    points = gate.point(np.linspace(*ends, 50))
                    plan = split_route(points, terrain)
                    self.assertEqual(len(plan), 3)
                    crossing = plan[1]
                    self.assertEqual(crossing.direction, direction)
                    self.assertTrue(terrain.segment(crossing.entry, crossing.exit))
                    self.assertGreater(crossing.release_distance, gate.protected_depth)
                    self.assertLess(crossing.fold_distance, .70)
                    if gate.early_align:
                        self.assertAlmostEqual(crossing.entry_distance, abs(ends[0]))
                        self.assertGreater(crossing.entry_distance-crossing.fold_distance, .6)
                    else:
                        np.testing.assert_allclose(crossing.entry, crossing.fold_point)
                    self.assertLess(crossing.progress(crossing.entry), -gate.protected_depth)
                    self.assertGreater(crossing.progress(crossing.exit), crossing.release_distance)
                    np.testing.assert_allclose(plan[0][-1], crossing.entry)
                    np.testing.assert_allclose(plan[2][0], crossing.exit)
                    close = gate.point(direction*np.linspace(-gate.protected_depth-.03,
                                                             gate.protected_depth+.03, 30))
                    self.assertIs(split_route(close, terrain)[1].passage, gate)

    @unittest.skipUnless(PROFILE.exists(), "Bake RM27 passage profiles first")
    def test_road_gate_clearance_uses_the_mesh_walls(self):
        terrain = Terrain()
        for gate in (p for p in terrain.passages if p.measure_walls):
            with self.subTest(gate=gate.name):
                bounds = terrain.wall_bounds[gate.name]
                _, _, left, right = bounds
                self.assertLess(abs((left+right)*.5), .005)
                self.assertGreater(gate.wall_margin(gate.center, gate.heading(1), bounds), .09)
                old_xy = (np.copysign(4.85, gate.center[0]), gate.center[1])
                self.assertLess(gate.wall_margin(old_xy, gate.heading(1), bounds), 0.)
                for side in (-.09, .09):
                    self.assertLess(gate.wall_margin(gate.point(.35, side),
                                                    gate.heading(1), bounds), MIN_WALL_MARGIN)

    def test_square_chassis_uses_the_closest_aligned_side(self):
        gate = PASSAGES[2]
        crossing = Crossing(gate, -1)
        for quarter in range(4):
            desired = crossing.heading + quarter*np.pi/2
            selected = crossing.nearest_heading(desired+.19)
            self.assertAlmostEqual(wrap(selected-desired), 0.)
            self.assertAlmostEqual(gate.yaw_error(selected), 0.)
            self.assertAlmostEqual(gate.footprint_halfspan(selected), gate.footprint_halfspan(crossing.heading))


if __name__ == "__main__":
    unittest.main()
