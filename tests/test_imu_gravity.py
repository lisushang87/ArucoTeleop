import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from tracking.imu_gravity import IMUGravityAlign, align_rotation, reference_to_child_quaternion
from rtabmap.launch_config import camera_arguments


class GravityTests(unittest.TestCase):
    def test_roll_pitch(self):
        for euler in ([0, 0, 0], [25, 0, 35], [-40, 0, -20], [180, 0, 0]):
            down = Rotation.from_euler('xyz', euler, degrees=True).apply([0, 1, 0])
            align = IMUGravityAlign(alpha=1.)
            # Accelerometer measures specific force opposite gravity.
            R = align.update_imu_data(-9.81 * down)
            np.testing.assert_allclose(R @ down, [0, 1, 0], atol=1e-7)
            np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-7)
            self.assertAlmostEqual(np.linalg.det(R), 1.)
            # TF parent<-child is inverse. Looking up child<-parent must
            # produce exactly the same position/orientation correction.
            parent_from_child = Rotation.from_quat(reference_to_child_quaternion(R))
            point = np.array([0.4, 0.1, 0.8])
            np.testing.assert_allclose(align.correct_position(point),
                                       parent_from_child.inv().apply(point), atol=1e-7)
            np.testing.assert_allclose(align.correct_orientation(np.eye(3)), R, atol=1e-7)

    def test_odom_gravity(self):
        down = np.array([0.1, 0.2, -0.97])
        down /= np.linalg.norm(down)
        R = align_rotation(down, [0, 0, -1])
        np.testing.assert_allclose(R @ down, [0, 0, -1], atol=1e-7)

    def test_invalid_and_filter(self):
        align = IMUGravityAlign(alpha=0.1)
        with self.assertRaises(ValueError):
            align.correct_position([0, 0, 1])
        for sample in ([0, 0, 0], [float('nan'), 0, 1], [20., 0, 0]):
            with self.assertRaises(ValueError):
                align.update_imu_data(sample)
        align.update_imu_data([0, -9.81, 0])
        v = [0, -9.0, -3.9]
        align.update_imu_data(v)
        np.testing.assert_allclose(align.accel_data, [0, 9.729, 0.39], atol=1e-8)
        old = align.correction_matrix.copy()
        with self.assertRaises(ValueError):
            align.update_imu_data([0, 0, 0])
        np.testing.assert_allclose(align.correction_matrix, old)

    def test_driver_default_and_opt_in(self):
        tracking = dict(camera=dict(serial_number='', width=640, height=480, fps=30))
        shared = dict(camera=dict(namespace='camera', name='camera',
                                  depth_width=480, depth_height=270, depth_fps=60))
        base = camera_arguments(tracking, shared)
        new = camera_arguments(tracking, shared, imu_enabled=True)
        self.assertNotIn('enable_accel', base)
        self.assertEqual(new['enable_accel'], 'true')
        self.assertEqual(new['enable_gyro'], 'true')
        self.assertEqual(new['unite_imu_method'], '0')
        for k, v in base.items():
            self.assertEqual(new[k], v)


if __name__ == '__main__':
    unittest.main()
