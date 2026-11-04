"""Independent initial-grasp geometry checks; no compilation or simulation."""

import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from test_zip_tie_asset import apply, hull, intersects, transform, vertices


PACKAGE = Path(__file__).resolve().parents[1]


def origin(node):
    if node is None:
        return np.eye(4)
    return transform(tuple(map(float, node.get("xyz", "0 0 0").split())),
                     tuple(map(float, node.get("rpy", "0 0 0").split())))


class ZipTieMidstripPoseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = ET.parse(PACKAGE / "scenarios/cirtesub_cirtesu_net.scn").getroot().find("zip_tie")
        cls.from_tip = float(cls.config.get("grasp_from_tip"))
        cls.model = ET.parse(PACKAGE / "scenarios/cirtesub/cirtesub_alpha_lowpoly.scn").getroot().find("robot")
        cls.joints = cls.model.findall("joint")
        cls.initial_angles = {
            actuator.find("joint").get("name"): float(actuator.find("initial").get("position"))
            for actuator in cls.model.findall("actuator") if actuator.get("type") == "servo"
        }
        cls.palm = cls.config.get("palm")
        cls.finger_joints = {
            suffix: next(joint for joint in cls.joints
                         if joint.find("child").get("name") == cls.config.get("finger_" + suffix))
            for suffix in ("a", "b")
        }
        cls.variants = {}
        for count in (6, 24):
            metadata_path = PACKAGE / "data" / cls.config.get("asset").replace("{segments}", str(count))
            metadata = json.loads(metadata_path.read_text())
            anchor = np.asarray(metadata["root"]) + (0, 0, -(metadata["length"] - cls.from_tip))
            placement = transform(tuple(map(float, cls.config.get("grasp_xyz").split())),
                                  tuple(map(float, cls.config.get("grasp_rpy").split())))
            placement[:3, 3] -= placement[:3, :3] @ anchor
            pieces = [metadata["support"], metadata["head"]] + metadata["segments"]
            bodies = [(piece["physical"],
                       apply(placement, vertices(metadata_path.parent / piece["physical"]) + piece["origin"]))
                      for piece in pieces]
            selected = min(count - 1, int((metadata["length"] - cls.from_tip) / (metadata["length"] / count)))
            cls.variants[count] = metadata, anchor, placement, bodies, selected

        cls.meshes = []
        for link in [cls.model.find("base_link")] + cls.model.findall("link"):
            parts = [link] if link.get("type") == "model" else link.findall("external_part")
            for part in parts:
                physical = part.find("physical")
                mesh = physical.find("mesh")
                points = vertices(PACKAGE / "data" / mesh.get("filename")) * float(mesh.get("scale", "1"))
                mesh_pose = origin(physical.find("origin"))
                if part is not link:
                    mesh_pose = origin(part.find("compound_transform")) @ mesh_pose
                cls.meshes.append((link.get("name") + "/" + part.get("name"),
                                   link.get("name"), apply(mesh_pose, points)))

    def robot_meshes(self, finger_angles):
        angles = dict(self.initial_angles)
        for suffix, angle in finger_angles.items():
            angles[self.finger_joints[suffix].get("name")] = angle
        poses = {self.model.find("base_link").get("name"): np.eye(4)}
        while len(poses) < len(self.joints) + 1:
            before = len(poses)
            for joint in self.joints:
                parent, child = (joint.find(tag).get("name") for tag in ("parent", "child"))
                if child in poses or parent not in poses:
                    continue
                motion = np.eye(4)
                if joint.get("type") == "revolute":
                    axis = np.asarray(tuple(map(float, joint.find("axis").get("xyz").split())))
                    motion[:3, :3] = Rotation.from_rotvec(axis * angles.get(joint.get("name"), 0)).as_matrix()
                elif joint.get("type") != "fixed":
                    self.fail("Unsupported joint type in geometry check: " + joint.get("type"))
                poses[child] = poses[parent] @ origin(joint.find("origin")) @ motion
            self.assertGreater(len(poses), before, "The robot joint tree must be connected")
        inverse_palm = np.linalg.inv(poses[self.palm])
        return [(name, apply(inverse_palm @ poses[link], points)) for name, link, points in self.meshes]

    def fit_fingers(self, bodies, selected):
        grasp_body = hull(bodies[selected + 2][1])
        result = {}
        for suffix in ("a", "b"):
            safe = float(self.config.get("open_" + suffix))
            touching = float(self.config.get("closed_" + suffix))

            def finger(angle):
                meshes = self.robot_meshes({suffix: angle})
                name = self.config.get("finger_" + suffix)
                return hull(next(points for key, points in meshes if key == name + "/" + name))

            gap = float(self.config.get("grasp_clearance"))
            self.assertFalse(intersects(finger(safe), grasp_body, gap), suffix + " starts clear of the strip")
            self.assertTrue(intersects(finger(touching), grasp_body), suffix + " must reach the strip")
            for _ in range(22):
                middle = (safe + touching) / 2
                if intersects(finger(middle), grasp_body, gap):
                    touching = middle
                else:
                    safe = middle
            self.assertFalse(intersects(finger(safe), grasp_body))
            result[suffix] = safe
        return result

    def test_grasp_anchor_is_thirty_centimetres_from_free_tip(self):
        self.assertAlmostEqual(self.from_tip, 0.30)
        for count, (metadata, anchor, placement, _, _) in self.variants.items():
            with self.subTest(segments=count):
                tip = np.asarray(metadata["root"]) + (0, 0, -metadata["length"])
                self.assertAlmostEqual(np.linalg.norm(tip - anchor), 0.30)
                np.testing.assert_allclose(apply(placement, anchor[None, :])[0],
                                           tuple(map(float, self.config.get("grasp_xyz").split())), atol=1e-12)

    def test_anchor_belongs_to_the_selected_ribbon_body(self):
        expected = {6: 2, 24: 11}
        for count, (_, _, _, bodies, selected) in self.variants.items():
            with self.subTest(segments=count):
                self.assertEqual(selected, expected[count])
                anchor_in_palm = np.asarray(tuple(map(float, self.config.get("grasp_xyz").split())))
                equations = ConvexHull(bodies[selected + 2][1]).equations
                self.assertTrue(np.all(equations[:, :3] @ anchor_in_palm + equations[:, 3] < 0))

    def test_initial_strip_pose_is_clear_of_every_robot_collision_mesh(self):
        # Fit both fingers independently to the chosen strip body, then check
        # the complete zip tie against every robot part in that same pose.
        # This catches a half-length grasp sending the rigid head into the arm.
        self.assertEqual({link for _, link, _ in self.meshes},
                         {self.model.find("base_link").get("name")} |
                         {link.get("name") for link in self.model.findall("link")})
        for count, (_, _, _, bodies, selected) in self.variants.items():
            with self.subTest(segments=count):
                robot_meshes = [(name, points, hull(points))
                                for name, points in self.robot_meshes(self.fit_fingers(bodies, selected))]
                for body_name, points in bodies:
                    body_hull = hull(points)
                    for link_name, robot_points, robot_hull in robot_meshes:
                        if np.any(points.max(axis=0) < robot_points.min(axis=0)) or \
                                np.any(points.min(axis=0) > robot_points.max(axis=0)):
                            continue
                        self.assertFalse(intersects(body_hull, robot_hull),
                                         f"{count} segments: {body_name} penetrates {link_name}")


if __name__ == "__main__":
    unittest.main()
