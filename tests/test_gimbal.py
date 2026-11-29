import unittest

import mujoco
import numpy as np

from rm_nav.common import ASSETS
from rm_nav.gimbal import FOLDED_ANGLE, TUCK_YAW, lidar_to_imu
from rm_nav.passages import MAX_GIMBAL_ERROR, PASSAGES, PROFILE, split_route
from rm_nav.terrain import Terrain


class GimbalTests(unittest.TestCase):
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
                self.assertTrue(terrain.segment(gate.point(gate.staging[0]), gate.point(gate.staging[1])))
                for direction in (1, -1):
                    ends = gate.staging[::direction]
                    points = gate.point(np.linspace(*ends, 50))
                    plan = split_route(points, terrain)
                    self.assertEqual(len(plan), 3)
                    self.assertEqual(plan[1].direction, direction)
                    np.testing.assert_allclose(plan[1].entry, points[0])
                    np.testing.assert_allclose(plan[1].exit, points[-1])


if __name__ == "__main__":
    unittest.main()
