"""Check Xacro frames and camera geometry directly, without building or running ROS."""

from pathlib import Path
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation
import xacro


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parent
DESCRIPTION = SOURCE / "cirtesub_description"
CAMERAS = {
    "stereo_left_camera": ("base_link", (0.20, -0.06, 0.03), "Vehicle", "left_camera"),
    "stereo_right_camera": ("base_link", (0.20, 0.06, 0.03), "Vehicle", "right_camera"),
    "wrist_left_camera": ("alpha_left/ee_base_link", (0.05, 0, -0.05), "rs1_124L", "wrist_left_camera"),
    "wrist_right_camera": ("alpha_right/ee_base_link", (0.05, 0, -0.05), "rs1_124R", "wrist_right_camera"),
}


def expand_description(robot="cirtesub", arms="dual"):
    # Resolve this checkout's Alpha sources, not a possibly stale installed Xacro.
    local_packages = {
        "alpha_description": SOURCE / "alpha/alpha_description",
        "cirtesub_description": DESCRIPTION,
    }

    def find_package(name):
        if name in local_packages:
            return str(local_packages[name])
        return get_package_share_directory(name)

    with patch("ament_index_python.packages.get_package_share_directory", side_effect=find_package):
        document = xacro.process_file(
            str(DESCRIPTION / "urdf/cirtesub_dual_alpha.urdf.xacro"),
            mappings={"robot_name": robot, "arms": arms},
        )
    return ET.fromstring(document.toxml())


def origin(node):
    result = np.eye(4)
    if node is not None:
        result[:3, :3] = Rotation.from_euler(
            "xyz", tuple(map(float, node.get("rpy", "0 0 0").split()))
        ).as_matrix()
        result[:3, 3] = tuple(map(float, node.get("xyz", "0 0 0").split()))
    return result


def forward_kinematics(model, root, angles=None, urdf=False):
    """Compose the actual declared joints; zero is the reference for all DOFs."""
    angles = angles or {}
    poses = {root: np.eye(4)}
    pending = list(model.findall("joint"))
    key = "link" if urdf else "name"
    while pending:
        ready = [joint for joint in pending if joint.find("parent").get(key) in poses]
        if not ready:
            raise ValueError("Disconnected or cyclic joint graph")
        for joint in ready:
            motion = np.eye(4)
            angle = angles.get(joint.get("name"), 0.0)
            if joint.get("type") in ("revolute", "continuous", "prismatic"):
                axis_node = joint.find("axis")
                axis = np.array(tuple(map(float, axis_node.get("xyz").split()))
                                if axis_node is not None else (1.0, 0.0, 0.0))
                axis /= np.linalg.norm(axis)
                if joint.get("type") == "prismatic":
                    motion[:3, 3] = axis * angle
                else:
                    motion[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            parent = joint.find("parent").get(key)
            child = joint.find("child").get(key)
            poses[child] = poses[parent] @ origin(joint.find("origin")) @ motion
            pending.remove(joint)
    return poses


def camera_mounts(description, scene):
    """Return parent-relative mounts calibrated at B=C=D=E=0 for both arms."""
    vehicle_from_base = origin(scene.find("sensor[@name='Odometry']/origin"))
    urdf_poses = forward_kinematics(description, "cirtesub/base_link", urdf=True)
    scene_poses = forward_kinematics(scene, "Vehicle")
    return {
        name: np.linalg.inv(scene_poses[parent]) @ vehicle_from_base
        @ urdf_poses[f"cirtesub/{name}/optical_frame"]
        for name, (_, _, parent, _) in CAMERAS.items()
    }


class CameraMountsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.description = expand_description()
        cls.scenes = {
            variant: ET.parse(PACKAGE / f"scenarios/cirtesub/{variant}.scn").getroot().find("robot")
            for variant in ("cirtesub_alpha", "cirtesub_alpha_lowpoly")
        }

    def test_original_cad_centres_and_b_direction(self):
        for variant, scene in self.scenes.items():
            for side, suffix in (("left", "L"), ("right", "R")):
                with self.subTest(variant=variant, side=side):
                    # Physical CAD frames must not be replaced by URDF frames with
                    # compensating mesh offsets: that displaces mechanical pivots.
                    for name in ("m3_inline", "m2_1_1", "m2", "m2_1_3", "rs1"):
                        link = scene.find(f"link[@name='{name}{suffix}']")
                        for kind in ("physical", "visual"):
                            np.testing.assert_allclose(origin(link.find(f"{kind}/origin")), np.eye(4), atol=1e-12)
                    expected = {
                        "e": ("m3_inline", "m2_1_1", (0.120683, -0.021096, -0.025), (3.14, 0, 3.14), (0, 0, 1), 6.1),
                        "d": ("m2_1_1", "m2", (0.023, 0, 0.033), (0, 1.92, 0), (0, -1, 0), 3.49),
                        "c": ("m2", "m2_1_3", (0.13, -0.015, 0.08), (0, 2.8, 0), (0, 1, 0), 3.22),
                        "b": ("rs1", "rs1_124", (0.1025, 0, 0), (0, 0, 0), (-1, 0, 0), 3.22),
                    }
                    for axis, (parent, child, xyz, rpy, direction, upper) in expected.items():
                        joint = scene.find(f"joint[@name='alpha_{side}/axis_{axis}']")
                        self.assertEqual(joint.find("parent").get("name"), parent + suffix)
                        self.assertEqual(joint.find("child").get("name"), child + suffix)
                        np.testing.assert_allclose(list(map(float, joint.find("origin").get("xyz").split())), xyz)
                        np.testing.assert_allclose(list(map(float, joint.find("origin").get("rpy").split())), rpy)
                        np.testing.assert_allclose(list(map(float, joint.find("axis").get("xyz").split())), direction)
                        self.assertEqual(float(joint.find("limits").get("min")), 0.0)
                        self.assertEqual(float(joint.find("limits").get("max")), upper)
                    fixed = scene.find(f"joint[@name='alpha_axis_c_3.1{suffix}']")
                    self.assertEqual(fixed.find("parent").get("name"), "m2_1_3" + suffix)
                    self.assertEqual(fixed.find("child").get("name"), "rs1" + suffix)
                    np.testing.assert_allclose(origin(fixed.find("origin"))[:3, 3], [0.031, 0.0165, -0.0225])

    def test_b_rotation_follows_urdf_without_moving_the_pivot(self):
        for variant, scene in self.scenes.items():
            base = origin(scene.find("sensor[@name='Odometry']/origin"))
            for side, suffix in (("left", "L"), ("right", "R")):
                sensor = scene.find(f"sensor[@name='wrist_{side}_camera/optical_frame']")
                mount = origin(sensor.find("origin"))
                for angle in (0.2, 0.7, 3.22):
                    with self.subTest(variant=variant, side=side, angle=angle):
                        poses = forward_kinematics(scene, "Vehicle", {f"alpha_{side}/axis_b": angle})
                        actual = poses["rs1_124" + suffix] @ mount
                        urdf = forward_kinematics(self.description, "cirtesub/base_link",
                                                 {f"cirtesub/alpha_{side}/axis_b": angle}, True)
                        expected = base @ urdf[f"cirtesub/wrist_{side}_camera/optical_frame"]
                        error = Rotation.from_matrix(expected[:3, :3].T @ actual[:3, :3]).magnitude()
                        # Rounded CAD rotations leave a residual; the old sign
                        # produced 0.4 rad of disagreement for a 0.2 rad command.
                        self.assertLess(error, 0.03)
                        zero = forward_kinematics(scene, "Vehicle")
                        np.testing.assert_allclose(poses["rs1_124" + suffix][:3, 3],
                                                   zero["rs1_124" + suffix][:3, 3], atol=1e-12)

    def test_single_dual_and_namespaced_descriptions_are_valid_trees(self):
        for robot in ("cirtesub", "camera_test_robot"):
            for arms in ("single", "dual"):
                with self.subTest(robot=robot, arms=arms):
                    model = expand_description(robot, arms)
                    links = [link.get("name") for link in model.findall("link")]
                    joints = model.findall("joint")
                    self.assertEqual(len(links), len(set(links)))
                    self.assertEqual(len(joints), len({joint.get("name") for joint in joints}))
                    children = [joint.find("child").get("link") for joint in joints]
                    self.assertEqual(len(children), len(set(children)))
                    self.assertEqual(set(links) - set(children), {f"{robot}/base_link"})
                    poses = forward_kinematics(model, f"{robot}/base_link", urdf=True)
                    self.assertEqual(set(links), set(poses))
                    for name in CAMERAS:
                        expected = arms == "dual" or name != "wrist_right_camera"
                        for suffix in ("camera", "optical_frame"):
                            self.assertEqual(f"{robot}/{name}/{suffix}" in links, expected)

    def test_camera_mount_positions_and_optical_axes(self):
        for name, (parent, xyz, _, _) in CAMERAS.items():
            with self.subTest(camera=name):
                joint = self.description.find(f"joint[@name='cirtesub/{name}/camera_joint']")
                self.assertEqual(joint.get("type"), "fixed")
                self.assertEqual(joint.find("parent").get("link"), f"cirtesub/{parent}")
                np.testing.assert_allclose(origin(joint.find("origin"))[:3, 3], xyz, atol=1e-12)
                np.testing.assert_allclose(origin(joint.find("origin"))[:3, :3], np.eye(3), atol=1e-12)
                optical = self.description.find(f"joint[@name='cirtesub/{name}/optical_frame_joint']")
                self.assertEqual(optical.get("type"), "fixed")
                self.assertEqual(optical.find("parent").get("link"), f"cirtesub/{name}/camera")
                optical_pose = origin(optical.find("origin"))
                np.testing.assert_allclose(optical_pose[:3, 3], np.zeros(3), atol=1e-12)
                # CIRTESUB base axes are forward/right/down; camera Z is forward.
                expected_axes = (np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
                                 if name.startswith("stereo_") else np.eye(3))
                np.testing.assert_allclose(optical_pose[:3, :3], expected_axes, atol=1e-12)

    def test_mount_positions_and_wrist_reference_poses(self):
        for variant, scene in self.scenes.items():
            expected = camera_mounts(self.description, scene)
            for name, (_, _, parent, _) in CAMERAS.items():
                with self.subTest(variant=variant, camera=name):
                    sensor = scene.find(f"sensor[@name='{name}/optical_frame']")
                    self.assertIsNotNone(sensor)
                    self.assertEqual(sensor.find("link").get("name"), parent)
                    actual = origin(sensor.find("origin"))
                    np.testing.assert_allclose(actual[:3, 3], expected[name][:3, 3], atol=1e-10)
                    if name.startswith("wrist_"):
                        np.testing.assert_allclose(actual[:3, :3], expected[name][:3, :3], atol=1e-10)

    def test_stereo_optical_frames_match_the_forward_lowpoly_cameras(self):
        scene = self.scenes["cirtesub_alpha_lowpoly"]
        vehicle_from_base = origin(scene.find("sensor[@name='Odometry']/origin"))
        urdf_poses = forward_kinematics(self.description, "cirtesub/base_link", urdf=True)
        for side in ("left", "right"):
            with self.subTest(side=side):
                name = f"stereo_{side}_camera/optical_frame"
                urdf_rotation = urdf_poses[f"cirtesub/{name}"][:3, :3]
                np.testing.assert_allclose(urdf_rotation[:, 2], [1, 0, 0], atol=1e-12)
                sensor_rotation = origin(scene.find(f"sensor[@name='{name}']/origin"))[:3, :3]
                in_base = vehicle_from_base[:3, :3].T @ sensor_rotation
                error = Rotation.from_matrix(urdf_rotation.T @ in_base).magnitude()
                # The edited scene uses rounded angles 1.57 and 3.1416.
                self.assertLess(error, 0.001)

    def test_topics_optical_frames_and_camera_settings(self):
        signatures = []
        for variant, scene in self.scenes.items():
            sensors = scene.findall("sensor")
            self.assertEqual(len(sensors), len({sensor.get("name") for sensor in sensors}))
            # Reuse the old pair: four requested cameras plus the existing down camera.
            self.assertEqual(sum(sensor.get("type") == "camera" for sensor in sensors), 5)
            signature = {}
            for name, (_, _, _, topic) in CAMERAS.items():
                sensor = scene.find(f"sensor[@name='{name}/optical_frame']")
                self.assertEqual(sensor.get("type"), "camera")
                self.assertEqual(float(sensor.get("rate")), 10.0)
                self.assertEqual(sensor.find("specs").attrib,
                                 {"resolution_x": "800", "resolution_y": "600", "horizontal_fov": "82.0"})
                publisher = sensor.find("ros_publisher")
                expected_topic = (f"/cirtesub/{topic}/camera" if variant.endswith("lowpoly")
                                  else f"/cirtesub/stonefish/{topic}")
                self.assertEqual(publisher.get("topic"), expected_topic)
                # Stonefish prefixes the sensor name; both Image and CameraInfo use it.
                self.assertEqual(publisher.get("frame_id", f"cirtesub/{sensor.get('name')}"),
                                 f"cirtesub/{name}/optical_frame")
                # The variants now intentionally use different stereo rotations and topics.
                signature[name] = (dict(sensor.attrib), dict(sensor.find("specs").attrib),
                                   dict(sensor.find("link").attrib), sensor.find("origin").get("xyz"))
            signatures.append(signature)
        self.assertEqual(signatures[0], signatures[1])

    def test_wrist_cameras_follow_their_physical_palms(self):
        for variant, scene in self.scenes.items():
            reference = forward_kinematics(scene, "Vehicle")
            for side, palm in (("left", "rs1_124L"), ("right", "rs1_124R")):
                sensor = scene.find(f"sensor[@name='wrist_{side}_camera/optical_frame']")
                parent = sensor.find("link").get("name")
                local = origin(sensor.find("origin"))
                initial = reference[parent] @ local
                for axis in ("b", "c", "d", "e"):
                    for angle in (0.2, 0.7):
                        with self.subTest(variant=variant, side=side, axis=axis, angle=angle):
                            poses = forward_kinematics(scene, "Vehicle", {f"alpha_{side}/axis_{axis}": angle})
                            camera = poses[parent] @ local
                            np.testing.assert_allclose(np.linalg.inv(poses[palm]) @ camera, local, atol=1e-12)
                            self.assertGreater(np.linalg.norm(camera - initial), 0.01)


if __name__ == "__main__":
    unittest.main()
