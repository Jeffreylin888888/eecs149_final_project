import math
import unittest

from eecs149_robot.grasp_alignment import AlignmentConfig, CubeObservation, FaceAligner
from eecs149_robot.model import Pose
from eecs149_robot.motion import integrate_odometry, wheels_from_twist, wrap


class AlignmentTests(unittest.TestCase):
    def config(self):
        # Simulation fixtures, not calibrated hardware dimensions.
        return AlignmentConfig(grasp_reach_m=.20, base_radius_m=.06)

    def simulate(self, yaw, start=Pose(0, 0, .8)):
        cfg = self.config()
        controller = FaceAligner('red', cfg)
        pose, phases = start, set()
        for tick in range(4000):
            now = tick * .025
            observation = CubeObservation('red', .8, .3, yaw, .045, now)
            step = controller.update(pose, observation, now)
            phases.add(step.phase)
            self.assertLessEqual(abs(step.command.linear_m_s), cfg.max_linear_m_s)
            self.assertLessEqual(abs(step.command.angular_rad_s), cfg.max_angular_rad_s)
            self.assertGreater(math.hypot(pose.x - .8, pose.y - .3), .045 / math.sqrt(2) + .06)
            if step.ready:
                self.assertEqual(step.command.linear_m_s, 0)
                self.assertEqual(step.command.angular_rad_s, 0)
                # Independently check the gripper's assumed forward reach lands at the cube center.
                grasp_x = pose.x + cfg.grasp_reach_m * math.cos(pose.theta)
                grasp_y = pose.y + cfg.grasp_reach_m * math.sin(pose.theta)
                self.assertLess(math.hypot(grasp_x - .8, grasp_y - .3), .012)
                face_error = abs((pose.theta - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)
                self.assertLess(face_error, cfg.heading_tolerance_rad)
                self.assertTrue({'STAGING', 'FACE', 'APPROACH', 'SETTLING', 'READY'} <= phases)
                return controller, pose, now
            left, right = wheels_from_twist(step.command, .14)
            pose = integrate_odometry(pose, left * .025, right * .025, .14)
        self.fail(f'Alignment did not converge for cube yaw {math.degrees(yaw)}')

    def test_faces_at_multiple_cube_angles(self):
        for degrees in (0, 20, 45, 70, 110, 170):
            with self.subTest(degrees=degrees):
                self.simulate(math.radians(degrees))

    def test_loss_and_stale_observation_stop(self):
        ctl = FaceAligner('red', self.config())
        pose = Pose(0, 0, 0)
        good = CubeObservation('red', .8, .3, 0, .045, 0)
        ctl.update(pose, good, 0)
        for observation, now in ((None, .1), (good, 1),
                                  (CubeObservation('blue', .8, .3, 0, .045, 1), 1)):
            result = ctl.update(pose, observation, now)
            self.assertEqual(result.command.linear_m_s, 0)
            self.assertEqual(result.command.angular_rad_s, 0)
            self.assertFalse(result.ready)

    def test_ready_revoked_when_target_is_lost(self):
        ctl, pose, now = self.simulate(.3)
        result = ctl.update(pose, None, now + .025)
        self.assertFalse(result.ready)
        self.assertEqual(result.phase, 'WAITING')

    def test_moved_cube_requires_replan(self):
        ctl = FaceAligner('red', self.config())
        ctl.update(Pose(0, 0, 0), CubeObservation('red', .8, .3, 0, .045, 0), 0)
        result = ctl.update(Pose(0, 0, 0), CubeObservation('red', .85, .3, 0, .045, .1), .1)
        self.assertEqual(result.command.linear_m_s, 0)
        self.assertIn('moved', result.reason)

    def test_unreachable_grasp_does_not_move_base(self):
        ctl = FaceAligner('red', AlignmentConfig(grasp_reach_m=.05, base_radius_m=.06))
        result = ctl.update(Pose(0, 0, 0), CubeObservation('red', .8, .3, 0, .045, 0), 0)
        self.assertEqual(result.phase, 'WAITING')
        self.assertEqual(result.command.linear_m_s, 0)
        self.assertIn('reach', result.reason)

    def test_nonfinite_observation_is_rejected(self):
        ctl = FaceAligner('red', self.config())
        result = ctl.update(Pose(0, 0, 0), CubeObservation('red', float('nan'), .3, 0, .045, 0), 0)
        self.assertEqual(result.phase, 'WAITING')
        self.assertFalse(result.ready)


if __name__ == '__main__':
    unittest.main()
