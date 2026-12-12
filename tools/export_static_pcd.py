#!/usr/bin/env python3
"""
Sample surface points from Assets/Models/Field2027/field_static.obj and export a
ROS REP-103 PointCloud2-compatible ASCII PCD file for gn10-pointcloud-localization.

Usage:
  python tools/export_static_pcd.py [output.pcd] [spacing_m]
"""

import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OBJ_PATH = os.path.join(ROOT, "Assets", "Models", "Field2027", "field_static.obj")
DEFAULT_OUT = os.path.join(ROOT, "config", "kourobo2027_static.pcd")


def load_obj_triangles_ros(path):
    verts_ros = []
    tris_ros = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            if line.startswith("v "):
                parts = line.split()
                # OBJ stores (+ros_y, ros_z, ros_x) for Unity importer
                oy, oz, ox = float(parts[1]), float(parts[2]), float(parts[3])
                verts_ros.append((ox, oy, oz))
            elif line.startswith("f "):
                parts = line.split()[1:]
                idx = [int(p.split("/")[0]) - 1 for p in parts]
                tris_ros.append((verts_ros[idx[0]], verts_ros[idx[1]], verts_ros[idx[2]]))
    return tris_ros


def tri_area(a, b, c):
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cx = ab[1] * ac[2] - ab[2] * ac[1]
    cy = ab[2] * ac[0] - ab[0] * ac[2]
    cz = ab[0] * ac[1] - ab[1] * ac[0]
    return 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)


def sample_triangle(a, b, c, n, rng):
    pts = []
    for _ in range(n):
        r1 = math.sqrt(rng.random())
        r2 = rng.random()
        w0 = 1.0 - r1
        w1 = r1 * (1.0 - r2)
        w2 = r1 * r2
        pts.append((
            w0 * a[0] + w1 * b[0] + w2 * c[0],
            w0 * a[1] + w1 * b[1] + w2 * c[1],
            w0 * a[2] + w1 * b[2] + w2 * c[2],
        ))
    return pts


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_OUT
    spacing = float(sys.argv[2]) if len(sys.argv) > 2 else 0.025  # 2.5cm spacing
    density = 1.0 / (spacing * spacing)

    tris = load_obj_triangles_ros(OBJ_PATH)
    rng = random.Random(42)
    points = []
    for a, b, c in tris:
        area = tri_area(a, b, c)
        count = max(1, int(round(area * density)))
        points.extend(sample_triangle(a, b, c, count, rng))

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z\n")
        f.write("SIZE 4 4 4\n")
        f.write("TYPE F F F\n")
        f.write("COUNT 1 1 1\n")
        f.write(f"WIDTH {len(points)}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {len(points)}\n")
        f.write("DATA ascii\n")
        for x, y, z in points:
            f.write(f"{x:.4f} {y:.4f} {z:.4f}\n")

    print(f"Exported {len(points)} static points to {out_path}")


if __name__ == "__main__":
    main()
