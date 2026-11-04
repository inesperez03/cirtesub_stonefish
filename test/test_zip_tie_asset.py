"""Asset and initial-grasp geometry checks; no ROS, compilation or simulation."""

import hashlib
import importlib.util
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull


PACKAGE = Path(__file__).resolve().parents[1]
ASSET = PACKAGE / "data/zip_tie"


def vertices(path):
    return np.asarray([list(map(float, line.split()[1:4]))
                       for line in path.read_text().splitlines() if line.startswith("v ")])


def mesh_triangles(path):
    points = vertices(path)
    faces = [[int(item.split("/")[0]) - 1 for item in line.split()[1:4]]
             for line in path.read_text().splitlines() if line.startswith("f ")]
    return points[np.asarray(faces)]


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    x, y, z = rpy
    cx, cy, cz, sx, sy, sz = np.cos(x), np.cos(y), np.cos(z), np.sin(x), np.sin(y), np.sin(z)
    result = np.eye(4)
    result[:3, :3] = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array(
        [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    result[:3, 3] = xyz
    return result


def apply(pose, points):
    return points @ pose[:3, :3].T + pose[:3, 3]


def hull(points):
    # Millimetres avoid poor conditioning in the feasibility solver.
    return ConvexHull(points * 1000).equations


def intersects(a, b, padding=0):
    equations = np.vstack((a, b))
    bounds = -equations[:, 3]
    bounds[len(a):] += padding * 1000
    result = linprog([0, 0, 0], A_ub=equations[:, :3], b_ub=bounds,
                     bounds=[(None, None)] * 3, method="highs")
    if result.status not in (0, 2):
        raise AssertionError(result.message)
    return result.success


class ZipTieAssetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = ET.parse(PACKAGE / "scenarios/cirtesub_cirtesu_net.scn").getroot().find("zip_tie")
        cls.segments = int(cls.config.get("segments"))
        cls.derived = PACKAGE / "data" / cls.config.get("asset").replace("{segments}", str(cls.segments))
        cls.derived = cls.derived.parent
        cls.metadata = json.loads((cls.derived / "asset.json").read_text())
        cls.grasp_piece = cls.metadata["support"]
        cls.grasp_point = np.asarray(cls.grasp_piece["origin"])
        if cls.config.get("grasp_from_tip") is not None:
            from_tip = float(cls.config.get("grasp_from_tip"))
            length = cls.metadata["length"]
            if not 0 < from_tip < length:
                raise AssertionError("grasp_from_tip must lie inside the flexible strip")
            index = min(cls.segments - 1, int((length - from_tip) / (length / cls.segments)))
            cls.grasp_piece = cls.metadata["segments"][index]
            cls.grasp_point = np.asarray(cls.metadata["root"]) + (0, 0, -length + from_tip)
        cls.grasp_pose = transform(list(map(float, cls.config.get("grasp_xyz").split())),
                                   list(map(float, cls.config.get("grasp_rpy").split())))
        cls.grasp_pose[:3, 3] -= cls.grasp_pose[:3, :3] @ cls.grasp_point

    def test_source_and_reproducible_derivatives(self):
        self.assertEqual(self.metadata["sha256"], hashlib.sha256((ASSET / "ziptie.obj").read_bytes()).hexdigest())
        spec = importlib.util.spec_from_file_location("prepare_zip_tie", ASSET / "prepare_zip_tie.py")
        generator = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(generator)
        for count in (6, 24):
            files = generator.derive(ASSET / "ziptie.obj", count)
            directory = ASSET / f"articulated_{count}"
            self.assertEqual({p.name for p in directory.iterdir() if p.is_file()}, set(files))
            for name, content in files.items():
                self.assertEqual((directory / name).read_text(), content, f"{count}/{name}")

    def test_both_grippers_have_consistent_contact_and_pressure_settings(self):
        scene = ET.parse(PACKAGE / "scenarios/cirtesub_cirtesu_net.scn").getroot()
        grip = scene.find("gripper_contact")
        self.assertGreater(float(grip.get("static_friction")), 0)
        self.assertLessEqual(float(grip.get("dynamic_friction")), float(grip.get("static_friction")))
        self.assertLessEqual(float(self.config.get("grasp_torque")), float(grip.get("max_torque")))
        self.assertGreater(float(grip.get("hold_preload")), 0)
        model = ET.parse(PACKAGE / "scenarios/cirtesub/cirtesub_alpha_lowpoly.scn").getroot().find("robot")
        links = {link.get("name") for link in model.findall("link")}
        servos = {servo.get("name"): servo for servo in model.findall("actuator")}
        fingers = grip.findall("finger")
        self.assertEqual(len({f.get("link") for f in fingers}), 4)
        for finger in fingers:
            self.assertIsNone(finger.get("hold_on_contact"))
            self.assertIsNone(finger.get("closing_speed"))
            self.assertIn(finger.get("link"), links)
            self.assertIn(finger.get("servo"), servos)
            name = servos[finger.get("servo")].find("joint").get("name")
            joint = next(j for j in model.findall("joint") if j.get("name") == name)
            self.assertEqual(joint.find("child").get("name"), finger.get("link"))
            expected_sign = "1" if "130" in finger.get("link") else "-1"
            self.assertEqual(finger.get("close_sign"), expected_sign)

    def test_software_grasp_capture_region_and_both_grippers(self):
        assist = self.config.find("grasp_assist")
        self.assertIsNotNone(assist)
        self.assertEqual(assist.get("enabled"), "true")
        self.assertEqual(assist.get("initial_grasp"), "true")
        self.assertGreater(float(assist.get("max_force")), 0)
        self.assertGreater(float(assist.get("max_torque")), 0)
        self.assertGreater(float(assist.get("erp")), 0)
        self.assertLessEqual(float(assist.get("erp")), 0.5)
        self.assertGreater(float(assist.get("max_distance")), 0)
        self.assertLessEqual(float(assist.get("max_distance")), 0.03)
        self.assertGreater(float(assist.get("min_closure")), 0)
        self.assertLess(float(assist.get("min_closure")), 1)
        self.assertGreater(float(assist.get("release_angle")), 0)
        center = np.asarray(list(map(float, assist.get("capture_xyz").split())))
        extents = np.asarray(list(map(float, assist.get("capture_half_extents").split())))
        self.assertTrue(np.all(np.isfinite(extents) & (extents > 0)))
        self.assertTrue(np.all(np.isfinite(center)))
        # A long strip can extend outside the capture box; the grasp point
        # must be inside both the box and the selected collision body.
        anchor = apply(self.grasp_pose, self.grasp_point[None, :])[0]
        self.assertTrue(np.all(np.abs(anchor - center) <= extents))
        points = apply(self.grasp_pose, vertices(self.derived / self.grasp_piece["physical"]) +
                       self.grasp_piece["origin"])
        equations = hull(points)
        self.assertTrue(np.all(equations[:, :3] @ (anchor * 1000) + equations[:, 3] < 0))
        model = ET.parse(PACKAGE / "scenarios/cirtesub/cirtesub_alpha_lowpoly.scn").getroot().find("robot")
        links = {node.get("name") for node in model.findall("link")}
        servos = {node.get("name"): node for node in model.findall("actuator")}
        grippers = assist.findall("gripper")
        self.assertEqual({g.get("palm") for g in grippers}, {"rs1_124L", "rs1_124R"})
        self.assertEqual(len(grippers), 2)
        for gripper in grippers:
            self.assertIn(gripper.get("palm"), links)
            for suffix in ("a", "b"):
                finger = gripper.get("finger_" + suffix)
                self.assertIn(finger, links)
                servo = servos[gripper.get("servo_" + suffix)]
                joint = next(j for j in model.findall("joint")
                             if j.get("name") == servo.find("joint").get("name"))
                self.assertEqual(joint.find("parent").get("name"), gripper.get("palm"))
                self.assertEqual(joint.find("child").get("name"), finger)
                limits = joint.find("limits")
                for state in ("open_", "closed_"):
                    angle = float(gripper.get(state + suffix))
                    self.assertGreaterEqual(angle, float(limits.get("min")))
                    self.assertLessEqual(angle, float(limits.get("max")))

    def test_original_dimensions_and_complete_partition(self):
        self.assertEqual(len(self.metadata["segments"]), self.segments)
        self.assertAlmostEqual(self.metadata["length"], 0.5931401, places=7)
        self.assertAlmostEqual(self.metadata["width"], 0.008, places=7)
        self.assertAlmostEqual(self.metadata["thickness"], 0.0015, places=6)
        pieces = [self.metadata["support"], self.metadata["head"]] + self.metadata["segments"]
        derived = np.vstack([vertices(self.derived / p["visual"]) + p["origin"] for p in pieces])
        original = vertices(ASSET / "ziptie.obj")
        np.testing.assert_allclose(derived.min(axis=0), original.min(axis=0), atol=1e-10)
        np.testing.assert_allclose(derived.max(axis=0), original.max(axis=0), atol=1e-10)
        previous_z = self.metadata["root"][2]
        for piece in self.metadata["segments"]:
            points = vertices(self.derived / piece["physical"]) + piece["origin"]
            self.assertAlmostEqual(points[:, 2].max(), previous_z, places=10)
            self.assertAlmostEqual(piece["joint"][2], previous_z, places=10)
            previous_z = points[:, 2].min()
        self.assertAlmostEqual(previous_z, original[:, 2].min(), places=10)

    def test_six_and_twenty_four_segment_variants_preserve_mass_and_rigid_parts(self):
        variants = {}
        for count in (6, 24):
            directory = ASSET / f"articulated_{count}"
            metadata = json.loads((directory / "asset.json").read_text())
            self.assertEqual(len(metadata["segments"]), count)
            volume = 0
            for piece in metadata["segments"]:
                triangles = mesh_triangles(directory / piece["physical"])
                volume += np.einsum("ij,ij->i", triangles[:, 0],
                                    np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6
            variants[count] = (metadata, volume)
        self.assertAlmostEqual(variants[6][1] / variants[24][1], 1, places=8)
        for name in ("head", "support"):
            self.assertEqual(variants[6][0][name], variants[24][0][name])
            for key in ("visual", "physical"):
                filename = variants[6][0][name][key]
                self.assertEqual((ASSET / "articulated_6" / filename).read_bytes(),
                                 (ASSET / "articulated_24" / filename).read_bytes())

    def test_scene_has_positive_configurable_stiffness(self):
        scale = float(self.config.get("stiffness_scale"))
        young = float(self.config.get("young_modulus"))
        damping = float(self.config.get("damping_ratio"))
        self.assertTrue(np.isfinite(young * scale))
        self.assertGreater(young * scale, 0)
        self.assertGreaterEqual(damping, 0)
        self.assertLessEqual(damping, 1)
        self.assertIn("{segments}", self.config.get("asset"))

    def test_physics_meshes_have_closed_positive_volumes(self):
        paths = [p for count in (6, 24) for p in (ASSET / f"articulated_{count}").glob("*_phy.obj")]
        for path in sorted(paths):
            points = vertices(path)
            triangles = mesh_triangles(path)
            volume = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6
            self.assertGreater(volume, 0, path.name)
            self.assertAlmostEqual(volume / ConvexHull(points).volume, 1, places=7, msg=path.name)
            edges = {}
            for triangle in triangles:
                for i in range(3):
                    a, b = (tuple(np.round(p, 10)) for p in (triangle[i], triangle[(i + 1) % 3]))
                    key = tuple(sorted((a, b)))
                    edges[key] = edges.get(key, 0) + 1
            self.assertTrue(all(count == 2 for count in edges.values()), path.name)

    def test_ribbon_vertices_stay_unique_when_loaded_by_stonefish(self):
        for count in (6, 24):
            for path in sorted((ASSET / f"articulated_{count}").glob("strip_*_phy.obj")):
                # Stonefish loads OBJ coordinates as float32 and duplicates a
                # position if different faces reference different normals.
                points = vertices(path).astype(np.float32)
                self.assertEqual(len(points), len(np.unique(points, axis=0)), str(path))
                for line in path.read_text().splitlines():
                    if line.startswith("f "):
                        for item in line.split()[1:]:
                            position, normal = item.split("//")
                            self.assertEqual(position, normal, str(path))
                triangles = mesh_triangles(path)
                area = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                               triangles[:, 2] - triangles[:, 0]), axis=1) / 2
                self.assertLessEqual(area.max(), 0.00025 + 1e-12, str(path))

    def test_added_mass_ellipsoid_initial_variances_are_positive(self):
        for count in (6, 24):
            for path in sorted((ASSET / f"articulated_{count}").glob("strip_*_phy.obj")):
                points = vertices(path).astype(np.float32).astype(float)
                triangles = mesh_triangles(path).astype(np.float32).astype(float)
                volume6 = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2]))
                center = np.sum(triangles.sum(axis=1) * volume6[:, None] / 4, axis=0) / volume6.sum()
                points -= center
                # Mirror the choice of extreme points in Stonefish's AUTO
                # ellipsoid: std::minmax_element takes first min and last max.
                limits = np.array([points[i] for axis in range(3) for i in (
                    np.argmin(points[:, axis]), np.flatnonzero(points[:, axis] == points[:, axis].max())[-1])])
                weights = np.any(np.all(points[:, None, :] == limits[None, :, :], axis=2), axis=1) / 6
                self.assertLessEqual(weights.sum(), 1 + 1e-12, str(path))
                mean = weights @ points
                variance = weights @ (points * points) - mean * mean
                self.assertTrue(np.all(np.isfinite(variance) & (variance > 0)), str(path))

    def test_fingers_can_close_around_initial_grasp_piece(self):
        config = self.config
        piece = self.grasp_piece
        points = vertices(self.derived / piece["physical"]) + piece["origin"]
        grasp_body = hull(apply(self.grasp_pose, points))
        model = ET.parse(PACKAGE / "scenarios/cirtesub/cirtesub_alpha_lowpoly.scn").getroot().find("robot")
        links = {node.get("name"): node for node in model.findall("link")}
        gap = float(config.get("grasp_clearance"))
        for suffix in ("a", "b"):
            link = links[config.get("finger_" + suffix)]
            physical = link.find("physical")
            points = vertices(PACKAGE / "data" / physical.find("mesh").get("filename"))
            origin = physical.find("origin")
            mesh_pose = transform(list(map(float, origin.get("xyz").split())),
                                  list(map(float, origin.get("rpy").split())))
            joint = next(j for j in model.findall("joint") if j.find("child").get("name") == link.get("name"))
            origin = joint.find("origin")
            joint_pose = transform(list(map(float, origin.get("xyz").split())),
                                   list(map(float, origin.get("rpy").split())))

            def finger(angle):
                return hull(apply(joint_pose @ transform(rpy=(0, angle, 0)) @ mesh_pose, points))

            safe, touching = float(config.get("open_" + suffix)), float(config.get("closed_" + suffix))
            self.assertFalse(intersects(finger(safe), grasp_body, gap))
            self.assertTrue(intersects(finger(touching), grasp_body))
            # Resolve well below the 50 µm clearance without asking the LP solver
            # to distinguish almost coincident hulls at its feasibility tolerance.
            for _ in range(12):
                middle = (safe + touching) / 2
                if intersects(finger(middle), grasp_body, gap):
                    touching = middle
                else:
                    safe = middle
            self.assertFalse(intersects(finger(safe), grasp_body))
            assist = config.find("grasp_assist")
            if assist is not None and assist.get("enabled") == "true":
                fraction = (safe - float(config.get("open_" + suffix))) / (
                    float(config.get("closed_" + suffix)) - float(config.get("open_" + suffix)))
                self.assertGreaterEqual(fraction, float(assist.get("min_closure")))
            target = safe + np.sign(touching - safe) * float(config.get("grasp_preload"))
            self.assertTrue(intersects(finger(target), grasp_body))
            limits = joint.find("limits")
            self.assertGreaterEqual(target, float(limits.get("min")))
            self.assertLessEqual(target, float(limits.get("max")))


if __name__ == "__main__":
    unittest.main()
