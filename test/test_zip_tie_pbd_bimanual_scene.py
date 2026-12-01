"""Geometría inicial de la brida bimanual, sin cargar Stonefish."""

import json
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from test_zip_tie_asset import apply, hull, intersects, transform, vertices
from test_zip_tie_midstrip_pose import PACKAGE, origin


def vector(value):
    return np.asarray(tuple(map(float, value.split())))


class ZipTiePbdBimanualSceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scene = PACKAGE / "scenarios/cirtesub_cirtesu_zip_tie_pbd_bimanual_insertion.scn"
        cls.config = ET.parse(scene).getroot().find("zip_tie_pbd_bimanual")
        cls.model = ET.parse(PACKAGE / "scenarios/cirtesub/cirtesub_alpha_lowpoly.scn").getroot().find("robot")
        cls.count = int(cls.config.get("segments"))
        asset = PACKAGE / "data" / cls.config.get("asset").replace("{segments}", str(cls.count))
        cls.asset = json.loads(asset.read_text())
        cls.asset_dir = asset.parent
        cls.from_tip = float(cls.config.get("grasp_from_tip"))
        cls.length = cls.asset["length"]
        cls.axis = np.asarray(cls.asset["segments"][1]["joint"]) - cls.asset["segments"][0]["joint"]
        cls.axis /= np.linalg.norm(cls.axis)

        joints = cls.model.findall("joint")
        initial = {
            servo.find("joint").get("name"): float(servo.find("initial").get("position"))
            for servo in cls.model.findall("actuator[@type='servo']")
        }
        cls.poses = {cls.model.find("base_link").get("name"): np.eye(4)}
        while len(cls.poses) < len(joints) + 1:
            before = len(cls.poses)
            for joint in joints:
                parent, child = (joint.find(tag).get("name") for tag in ("parent", "child"))
                if child in cls.poses or parent not in cls.poses:
                    continue
                motion = np.eye(4)
                if joint.get("type") == "revolute":
                    axis = vector(joint.find("axis").get("xyz"))
                    angle = initial.get(joint.get("name"), 0)
                    motion[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
                elif joint.get("type") != "fixed":
                    raise AssertionError("Tipo de articulación no contemplado: " + joint.get("type"))
                cls.poses[child] = cls.poses[parent] @ origin(joint.find("origin")) @ motion
            if len(cls.poses) == before:
                raise AssertionError("El árbol de articulaciones no está conectado")

        cls.palms = [cls.poses[cls.config.get(side + "_palm")] for side in ("head", "tip")]
        cls.grasps = [transform(vector(cls.config.get(side + "_grasp_xyz")),
                                vector(cls.config.get(side + "_grasp_rpy"))) for side in ("head", "tip")]
        cls.head, cls.right = [palm @ grasp for palm, grasp in zip(cls.palms, cls.grasps)]

    def test_initial_chord_is_shorter_than_free_span(self):
        nominal = [apply(palm, np.array([0.077, 0., 0.])) for palm in self.palms]
        np.testing.assert_allclose(nominal, [[0.207923, -0.194730, -0.139290],
                                             [-0.205565, -0.343542, -0.137905]], atol=1e-6)
        self.assertAlmostEqual(np.linalg.norm(nominal[1] - nominal[0]), 0.439454, places=6)
        self.assertAlmostEqual(self.from_tip, 0.10)
        grasp_arc = self.length - self.from_tip
        self.assertAlmostEqual(grasp_arc, 0.493140, places=6)
        self.assertLess(np.linalg.norm(self.right[:3, 3] - self.head[:3, 3]), grasp_arc)

        ds = self.length / self.count
        root = np.asarray(self.asset["root"]) - self.asset["head"]["origin"]
        left_exit = apply(self.head, root + ds * self.axis)
        right_particle = round(grasp_arc / ds)
        right_inner = right_particle - int(self.config.get("clamp_neighbors"))
        right_exit = apply(self.right, (right_inner * ds - grasp_arc) * self.axis)
        chord = np.linalg.norm(right_exit - left_exit)
        arc = (right_inner - 1) * ds
        self.assertAlmostEqual(chord, 0.409947, places=6)
        self.assertAlmostEqual(arc, 0.444855, places=6)
        self.assertLess(chord, arc)

    def test_head_lies_between_left_fingers(self):
        left = np.linalg.inv(self.palms[0])
        head = apply(self.grasps[0], vertices(self.asset_dir / self.asset["head"]["physical"]))
        min_x, max_x = head[:, 0].min(), head[:, 0].max()
        finger_z = []
        for name in ("rs1_130L", "rs1_139L"):
            physical = self.model.find(f"link[@name='{name}']/physical")
            mesh = physical.find("mesh")
            points = vertices(PACKAGE / "data" / mesh.get("filename")) * float(mesh.get("scale", "1"))
            finger = apply(left @ self.poses[name] @ origin(physical.find("origin")), points)
            fingertips = finger[(finger[:, 0] >= min_x) & (finger[:, 0] <= max_x)]
            self.assertGreater(len(fingertips), 0)
            finger_z.append(fingertips[:, 2].mean())
            self.assertTrue(intersects(hull(finger), hull(head)))
        self.assertLess(finger_z[0], self.grasps[0][2, 3])
        self.assertLess(self.grasps[0][2, 3], finger_z[1])

    def test_strip_and_free_tail_point_from_left_to_right(self):
        chord = self.right[:3, 3] - self.head[:3, 3]
        direction = chord / np.linalg.norm(chord)
        # La tira sale de la pinza derecha hacia fuera, en la dirección de la cuerda.
        self.assertGreater((self.right[:3, :3] @ self.axis).dot(direction), 0.95)
        # La cabeza va girada 90 grados sobre el X de la palma izquierda (eje de axis_b): la tira sale de ella
        # perpendicular a la cuerda y perpendicular al X de la palma.
        head_axis = self.head[:3, :3] @ self.axis
        self.assertLess(abs(head_axis.dot(direction)), 0.05)
        self.assertLess(abs(head_axis.dot(self.palms[0][:3, 0])), 0.05)
        # En la palma derecha la punta sale por el lateral positivo de las mordazas.
        tail = apply(self.grasps[1], self.from_tip * self.axis)
        self.assertGreater(tail[1], 0.08)


if __name__ == "__main__":
    unittest.main()
