"""Validate wrist FT attachment and ROS topics without building or running ROS."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from test_camera_mounts import expand_description, forward_kinematics, origin

PACKAGE = Path(__file__).resolve().parents[1]


class WristForceSensorsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.description = expand_description()
        cls.scenes = {
            variant: ET.parse(PACKAGE / f'scenarios/cirtesub/{variant}.scn').getroot().find('robot')
            for variant in ('cirtesub_alpha', 'cirtesub_alpha_lowpoly')
        }

    def test_both_wrists_have_six_axis_sensors_and_requested_topics(self):
        for variant, robot in self.scenes.items():
            sensors = robot.findall("sensor[@type='forcetorque']")
            self.assertEqual(len(sensors), 2)
            for side, suffix in (('left', 'L'), ('right', 'R')):
                with self.subTest(variant=variant, side=side):
                    sensor = robot.find(f"sensor[@name='alpha_{side}/ee_base_link']")
                    self.assertEqual(sensor.get('type'), 'forcetorque')
                    self.assertEqual(float(sensor.get('rate')), 100.0)
                    self.assertEqual(sensor.find('history').get('samples'), '1')
                    joint_name = sensor.find('joint').get('name')
                    self.assertEqual(joint_name, f'alpha_{side}/axis_b')
                    joint = robot.find(f"joint[@name='{joint_name}']")
                    self.assertEqual(joint.find('child').get('name'), 'rs1_124' + suffix)
                    self.assertEqual(sensor.find('ros_publisher').get('topic'),
                                     f'/cirtesub/sensors/alpha_{side}/wrench/sensed')
                    self.assertEqual(float(sensor.find('noise').get('force')), 0.0)
                    self.assertEqual(float(sensor.find('noise').get('torque')), 0.0)
                    frame = f"{robot.get('name')}/{sensor.get('name')}"
                    self.assertIsNotNone(self.description.find(f"link[@name='{frame}']"))

    def test_sensor_frames_are_distinct_and_joint_children_connected_to_body(self):
        for robot in self.scenes.values():
            frames = [f"{robot.get('name')}/{s.get('name')}"
                      for s in robot.findall("sensor[@type='forcetorque']")]
            self.assertEqual(set(frames), {'cirtesub/alpha_left/ee_base_link',
                                          'cirtesub/alpha_right/ee_base_link'})
            parents = {j.find('child').get('name'): j.find('parent').get('name')
                       for j in robot.findall('joint')}
            for palm in ('rs1_124L', 'rs1_124R'):
                seen = set()
                while palm != 'Vehicle':
                    self.assertNotIn(palm, seen)
                    seen.add(palm)
                    palm = parents[palm]

    def test_mount_aligns_urdf_ee_frame_at_reference_pose(self):
        urdf = forward_kinematics(self.description, 'cirtesub/base_link', urdf=True)
        for variant, robot in self.scenes.items():
            vehicle_from_base = origin(robot.find("sensor[@name='Odometry']/origin"))
            scene = forward_kinematics(robot, 'Vehicle')
            for side, suffix in (('left', 'L'), ('right', 'R')):
                with self.subTest(variant=variant, side=side):
                    sensor = robot.find(f"sensor[@name='alpha_{side}/ee_base_link']")
                    actual = scene['rs1_124' + suffix] @ origin(sensor.find('origin'))
                    expected = vehicle_from_base @ urdf[f'cirtesub/alpha_{side}/ee_base_link']
                    np.testing.assert_allclose(actual, expected, atol=1e-10)

    def test_ee_base_and_previous_jaws_base_are_coincident_in_urdf(self):
        urdf = forward_kinematics(self.description, 'cirtesub/base_link', urdf=True)
        for side in ('left', 'right'):
            np.testing.assert_allclose(urdf[f'cirtesub/alpha_{side}/ee_base_link'],
                                       urdf[f'cirtesub/alpha_{side}/standard_jaws_base_link'],
                                       atol=1e-12)

    def test_sensor_axes_follow_existing_wrist_rotation(self):
        # As in the camera mounts, rounded CAD angles leave a small orientation
        # residual. Sensor names must not merely relabel unrotated CAD axes.
        for variant, robot in self.scenes.items():
            vehicle_from_base = origin(robot.find("sensor[@name='Odometry']/origin"))
            for side, suffix in (('left', 'L'), ('right', 'R')):
                sensor = robot.find(f"sensor[@name='alpha_{side}/ee_base_link']")
                for angle in (0.2, 0.7, 3.22):
                    with self.subTest(variant=variant, side=side, angle=angle):
                        scene = forward_kinematics(robot, 'Vehicle', {f'alpha_{side}/axis_b': angle})
                        urdf = forward_kinematics(self.description, 'cirtesub/base_link',
                                                 {f'cirtesub/alpha_{side}/axis_b': angle}, True)
                        actual = scene['rs1_124' + suffix] @ origin(sensor.find('origin'))
                        expected = vehicle_from_base @ urdf[f'cirtesub/alpha_{side}/ee_base_link']
                        error = Rotation.from_matrix(expected[:3, :3].T @ actual[:3, :3]).magnitude()
                        self.assertLess(error, 0.03)

    def test_net_scenario_includes_instrumented_lowpoly_robot(self):
        net = ET.parse(PACKAGE / 'scenarios/cirtesub_cirtesu_net.scn').getroot()
        self.assertTrue(net.find('include').get('file').endswith(
            '/scenarios/cirtesub_cirtesu_arucos_lowpoly.scn'))
        scene = ET.parse(PACKAGE / 'scenarios/cirtesub_cirtesu_arucos_lowpoly.scn').getroot()
        self.assertTrue(any(include.get('file').endswith('/cirtesub_alpha_lowpoly.scn')
                            for include in scene.findall('include')))


if __name__ == '__main__':
    unittest.main()
