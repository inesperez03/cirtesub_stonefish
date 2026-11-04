"""Check the new net's wall ties against the actual tank mesh, without compiling."""

import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def intersects_triangle(start, end, triangle):
    """Independent segment/triangle intersection (Moller-Trumbore)."""
    a, b, c = triangle
    direction = end - start
    edge1, edge2 = b - a, c - a
    cross = np.cross(direction, edge2)
    determinant = np.dot(edge1, cross)
    if abs(determinant) < 1e-10:
        return False
    offset = start - a
    u = np.dot(offset, cross) / determinant
    q = np.cross(offset, edge1)
    v = np.dot(direction, q) / determinant
    t = np.dot(edge2, q) / determinant
    return u >= -1e-9 and v >= -1e-9 and u + v <= 1 + 1e-9 and -1e-9 <= t <= 1 + 1e-9


class UpperMooringGeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = yaml.safe_load((PACKAGE / "config/cirtesub_net.yaml").read_text())
        cls.mooring = cls.cfg["mooring"]
        scene = ET.parse(PACKAGE / "scenarios/cirtesu/cirtesu_arucos.scn").getroot()
        tank = scene.find("./static[@name='Tank']")
        physical = tank.find("physical")
        mesh = physical.find("mesh")
        source = (PACKAGE / "data" / mesh.get("filename")).read_text().splitlines()
        points = np.array([list(map(float, line.split()[1:4])) for line in source if line.startswith("v ")])
        faces = [[int(item.split("/")[0]) - 1 for item in line.split()[1:4]]
                 for line in source if line.startswith("f ")]
        pose = tank.find("world_transform")
        roll, pitch, yaw = map(float, pose.get("rpy").split())
        assert roll == pitch == 0
        rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                             [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        offset = np.array(list(map(float, pose.get("xyz").split())))
        cls.triangles = (points * float(mesh.get("scale", "1")) @ rotation.T + offset)[np.array(faces)]
        cls.rim_z = points[:, 2].min()
        cls.radius = cls.cfg["frame_rope"]["diameter"] / 2
        net, location = cls.cfg["net"], cls.cfg["pose"]
        hy = net["bar"] * math.sin(math.radians(net["opening_deg"] / 2))
        count = max(2, 2 * math.floor(net["width"] / (2 * hy) + 0.5))
        half_width = count * hy / 2
        cls.routes = []
        for sign in (-1, 1):
            start = np.array([location["x"], location["y_center"] + sign * half_width, location["z_top"]])
            # The new solver fixes the endpoint 1 cm inside the side wall.
            end = np.array([start[0], sign * (cls.mooring["wall_y"] - 0.01), cls.mooring["wall_z"]])
            cls.routes.append((start, end))

    def test_two_top_wall_ties_and_leads_without_a_bottom_tube(self):
        self.assertEqual(self.mooring["top"]["to"], "wall")
        self.assertEqual(self.mooring["bottom"]["to"], "none")
        self.assertNotIn("mode", self.mooring)
        self.assertNotIn("bottom_tube", self.cfg)
        self.assertFalse(self.cfg["buoys"]["enabled"])
        self.assertGreater(self.cfg["leads"]["mass"], 0.0)
        self.assertEqual(len(self.routes), 2)
        for start, end in self.routes:
            self.assertEqual(start[2], self.cfg["pose"]["z_top"])
            self.assertEqual(start[0], end[0])
            self.assertGreater(abs(end[1]), abs(start[1]))
            self.assertLess(abs(end[1]), 4.0)

    def test_rope_radius_fits_inside_the_tank(self):
        for start, end in self.routes:
            self.assertGreater(min(start[2], end[2]) - self.radius, self.rim_z)
            self.assertLess(max(start[2], end[2]) + self.radius, self.cfg["mooring"]["floor_z"])
            self.assertLessEqual(abs(end[1]) + self.radius, 4.0 + 1e-9)

    def test_wall_ties_do_not_intersect_any_tank_triangle(self):
        self.assertEqual(self.mooring["top"]["slack"], 1.0)
        for start, end in self.routes:
            for triangle in self.triangles:
                self.assertFalse(intersects_triangle(start, end, triangle), (start, end, triangle))

    def test_intersection_detects_an_unsafe_direct_route(self):
        # Known unsafe routes ensure the geometric check actually detects walls.
        # These fixtures do not constrain subsequent edits to the net's YAML.
        for sign in (-1, 1):
            start = np.array([-2.5, sign * 2.0, 0.35])
            end = np.array([-2.5, sign * 4.5, -0.3])
            self.assertTrue(any(intersects_triangle(start, end, triangle) for triangle in self.triangles))


if __name__ == "__main__":
    unittest.main()
