#!/usr/bin/env python3
"""Derive a configurable articulated zip tie without changing ziptie.obj.

Run with Python, numpy and scipy. These are asset preparation dependencies only.
Coordinates in the source and in asset.json are metres. The flexible part starts
outside the support, so the shaft inside the rigid support cannot collide with it.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull


# Stonefish refines faces above 3 * max(mean_area, 100 mm²). Keep physics
# triangles below that floor so its per-face refinement cannot duplicate the
# shared positions used by the ellipsoidal added-mass approximation.
MAX_PHYSICS_FACE_AREA = 0.00025  # 250 mm², in m²


def read_obj(path):
    vertices, groups = [], {}
    group = "default"
    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "v":
            vertices.append(tuple(map(float, fields[1:4])))
        elif fields[0] == "g":
            group = " ".join(fields[1:])
        elif fields[0] == "f":
            indices = [int(f.split("/")[0]) for f in fields[1:]]
            indices = [i - 1 if i > 0 else len(vertices) + i for i in indices]
            for i in range(1, len(indices) - 1):
                groups.setdefault(group, []).append((indices[0], indices[i], indices[i + 1]))
    points = np.asarray(vertices)
    return {name: points[np.asarray(faces)] for name, faces in groups.items()}


def clip(triangles, z, keep_above):
    """Clip oriented triangles against a plane and close its convex cross-section."""
    result, section = [], []
    for triangle in triangles:
        polygon = []
        previous = triangle[-1]
        previous_in = previous[2] >= z if keep_above else previous[2] <= z
        for point in triangle:
            inside = point[2] >= z if keep_above else point[2] <= z
            if inside != previous_in:
                intersection = previous + (point - previous) * ((z - previous[2]) / (point[2] - previous[2]))
                intersection[2] = z
                polygon.append(intersection)
                section.append(intersection)
            if inside:
                polygon.append(point)
            previous, previous_in = point, inside
        for i in range(1, len(polygon) - 1):
            result.append((polygon[0], polygon[i], polygon[i + 1]))
    if section:
        points = np.unique(np.round(section, 12), axis=0)
        if len(points) >= 3:
            ring = points[ConvexHull(points[:, :2]).vertices]  # CCW viewed from +z
            if keep_above:
                ring = ring[::-1]
            for i in range(1, len(ring) - 1):
                result.append((ring[0], ring[i], ring[i + 1]))
    return np.asarray(result)


def convex_mesh(points):
    points = np.unique(np.round(points.reshape(-1, 3), 12), axis=0)
    hull = ConvexHull(points)
    faces = []
    for face, equation in zip(hull.simplices, hull.equations):
        a, b, c = points[face]
        if np.dot(np.cross(b - a, c - a), equation[:3]) < 0:
            b, c = c, b
        faces.append((a, b, c))
    return np.asarray(faces)


def obj_text(triangles, origin):
    lines = ["# Derived from ziptie.obj; metres; vertices relative to asset.json origin."]
    count = 0
    for triangle in triangles:
        normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-16:
            continue
        for point in triangle - origin:
            lines.append("v " + " ".join(f"{v:.12g}" for v in point))
        lines.append("vn " + " ".join(f"{v:.12g}" for v in normal / norm))
        count += 1
        lines.append("f " + " ".join(f"{3 * count - 2 + i}//{count}" for i in range(3)))
    return "\n".join(lines) + "\n"


def ribbon_physics_obj_text(triangles, origin):
    """Closed, indexed mesh with one vertex/normal per position.

    Per-triangle duplicate vertices distort Stonefish's initial ellipsoid
    weights. On a long tip its subsequent refinement can produce negative
    variances, NaN added mass/inertia, and invalidate the attached robot.
    Uniform subdivision retains shared edges and changes no collision surface.
    """
    triangles = triangles - origin
    while np.max(np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                        triangles[:, 2] - triangles[:, 0]), axis=1) / 2) > MAX_PHYSICS_FACE_AREA:
        a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        triangles = np.concatenate([np.stack([a, ab, ca], axis=1), np.stack([b, bc, ab], axis=1),
                                    np.stack([c, ca, bc], axis=1), np.stack([ab, bc, ca], axis=1)])
    points, indices = np.unique(np.round(triangles.reshape(-1, 3), 12), axis=0, return_inverse=True)
    faces = indices.reshape(-1, 3)
    normals = np.zeros_like(points)
    face_points = points[faces]
    face_normals = np.cross(face_points[:, 1] - face_points[:, 0], face_points[:, 2] - face_points[:, 0])
    for i in range(3):
        np.add.at(normals, faces[:, i], face_normals)
    lengths = np.linalg.norm(normals, axis=1)
    if np.any(lengths <= 0):
        raise ValueError("Invalid normal in ribbon physics mesh")
    normals /= lengths[:, None]
    lines = ["# Indexed ribbon physics mesh; metres; shared vertices and normals."]
    lines.extend("v " + " ".join(f"{x:.12g}" for x in point) for point in points)
    lines.extend("vn " + " ".join(f"{x:.12g}" for x in normal) for normal in normals)
    lines.extend("f " + " ".join(f"{i + 1}//{i + 1}" for i in face) for face in faces)
    return "\n".join(lines) + "\n"


def derive(source, segments=6):
    if not isinstance(segments, int) or not 2 <= segments <= 64:
        raise ValueError("Expected an integer from 2 to 64 segments")
    groups = read_obj(source)
    support, tie = groups["zip_tie_support"], groups["Part 1"]
    root_z = float(support[:, :, 2].min())
    tip_z = float(tie[:, :, 2].min())
    length = root_z - tip_z
    if not 0.55 < length < 0.65:
        raise ValueError("Expected the 60 cm ziptie asset, in metres")
    files = {}

    def piece(name, triangles):
        points = triangles.reshape(-1, 3)
        origin = (points.min(axis=0) + points.max(axis=0)) / 2
        files[f"{name}_vis.obj"] = obj_text(triangles, origin)
        writer = ribbon_physics_obj_text if name.startswith("strip_") else obj_text
        files[f"{name}_phy.obj"] = writer(convex_mesh(triangles), origin)
        return {"origin": origin.tolist(), "visual": f"{name}_vis.obj", "physical": f"{name}_phy.obj"}

    metadata = {"source": source.name, "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                "support": piece("support", support), "head": piece("head", clip(tie, root_z, True)),
                "length": length, "segments": []}
    # The cross-section at the root is rectangular, including in the newer asset.
    section = clip(tie, root_z, False)
    cross = section.reshape(-1, 3)
    cross = cross[np.isclose(cross[:, 2], root_z, atol=1e-10, rtol=0)]
    low, high = cross.min(axis=0), cross.max(axis=0)
    metadata["width"], metadata["thickness"] = float(high[0] - low[0]), float(high[1] - low[1])
    root = (low + high) / 2
    metadata["root"] = root.tolist()
    for i in range(segments):
        proximal = root_z - length * i / segments
        distal = root_z - length * (i + 1) / segments
        triangles = clip(clip(tie, proximal, False), distal, True)
        entry = piece(f"strip_{i:02d}", triangles)
        entry["joint"] = [float(root[0]), float(root[1]), proximal]
        metadata["segments"].append(entry)
    files["asset.json"] = json.dumps(metadata, indent=2, sort_keys=True) + "\n"
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify reproducibility without writing files")
    parser.add_argument("--segments", type=int, default=6,
                        help="number of articulated segments, 2 to 64 (default: 6)")
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    files = derive(directory / "ziptie.obj", args.segments)
    output = directory / f"articulated_{args.segments}"
    if args.check:
        mismatches = [name for name, data in files.items()
                      if not (output / name).is_file() or (output / name).read_text() != data]
        if mismatches:
            raise SystemExit("Outdated derived assets: " + ", ".join(mismatches))
        print(f"Verified {len(files)} derived files; source unchanged.")
    else:
        output.mkdir(exist_ok=True)
        for name, data in files.items():
            (output / name).write_text(data)
        print(f"Prepared {len(files)} files in {output}")


if __name__ == "__main__":
    main()
