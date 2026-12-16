#!/usr/bin/env python3
"""
Sample surface points from Assets/Models/Field2027/robocon2027_field.fbx and export a
ROS REP-103 PointCloud2-compatible ASCII PCD file for gn10-pointcloud-localization.

Usage:
  python tools/export_static_pcd.py [output.pcd] [spacing_m]
"""

import math
import os
import random
import struct
import sys
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FBX_PATH = os.path.join(ROOT, "Assets", "Models", "Field2027", "robocon2027_field.fbx")
DEFAULT_OUT = os.path.join(ROOT, "config", "kourobo2027_static.pcd")

NON_TRIVIAL_TRANSFORM_PROPS = (
    "Lcl Rotation",
    "Lcl Scaling",
    "PreRotation",
    "PostRotation",
    "RotationOffset",
    "RotationPivot",
    "ScalingOffset",
    "ScalingPivot",
    "GeometricTranslation",
    "GeometricRotation",
    "GeometricScaling",
)


def _read_fbx_node(data, pos, is64):
    if is64:
        end_offset, num_props, _ = struct.unpack_from("<QQQ", data, pos)
        pos += 24
    else:
        end_offset, num_props, _ = struct.unpack_from("<III", data, pos)
        pos += 12
    name_len = data[pos]
    pos += 1
    if end_offset == 0:
        return None, pos
    name = data[pos : pos + name_len].decode("utf-8", errors="replace")
    pos += name_len

    props = []
    for _ in range(num_props):
        tc = chr(data[pos])
        pos += 1
        if tc == "Y":
            props.append(struct.unpack_from("<h", data, pos)[0])
            pos += 2
        elif tc == "C":
            props.append(bool(data[pos]))
            pos += 1
        elif tc == "I":
            props.append(struct.unpack_from("<i", data, pos)[0])
            pos += 4
        elif tc == "F":
            props.append(struct.unpack_from("<f", data, pos)[0])
            pos += 4
        elif tc == "D":
            props.append(struct.unpack_from("<d", data, pos)[0])
            pos += 8
        elif tc == "L":
            props.append(struct.unpack_from("<q", data, pos)[0])
            pos += 8
        elif tc in ("S", "R"):
            length = struct.unpack_from("<I", data, pos)[0]
            pos += 4
            raw = data[pos : pos + length]
            pos += length
            props.append(raw.decode("utf-8", errors="replace") if tc == "S" else raw)
        elif tc in ("f", "d", "l", "i", "b"):
            arr_len, enc, comp_len = struct.unpack_from("<III", data, pos)
            pos += 12
            raw = data[pos : pos + comp_len]
            pos += comp_len
            if enc == 1:
                raw = zlib.decompress(raw)
            props.append((tc, arr_len, raw))
        else:
            raise ValueError(f"Unsupported FBX property type '{tc}'")

    children = []
    sentinel_len = 25 if is64 else 13
    while pos < end_offset - sentinel_len:
        child, pos = _read_fbx_node(data, pos, is64)
        if child is None:
            break
        children.append(child)
    return (name, props, children), end_offset


def _parse_fbx_nodes(path):
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(b"Kaydara FBX Binary  \x00"):
        raise ValueError(f"{path} is not a binary FBX file")
    version = struct.unpack_from("<I", data, 23)[0]
    is64 = version >= 7500
    pos = 27
    nodes = []
    sentinel_len = 25 if is64 else 13
    while pos < len(data) - sentinel_len:
        node, pos = _read_fbx_node(data, pos, is64)
        if node is None:
            break
        nodes.append(node)
    return nodes


def _unpack_array(prop):
    tc, arr_len, raw = prop
    fmt_char = {"f": "f", "d": "d", "l": "q", "i": "i", "b": "B"}[tc]
    return struct.unpack(f"<{arr_len}{fmt_char}", raw)


def _fbx_to_ros(fx, fy, fz):
    return (fx, -fz, fy)


def load_fbx_triangles_ros(path):
    nodes = _parse_fbx_nodes(path)
    objects_node = next((n for n in nodes if n[0] == "Objects"), None)
    connections_node = next((n for n in nodes if n[0] == "Connections"), None)
    if objects_node is None or connections_node is None:
        raise ValueError(f"Missing Objects or Connections section in {path}")

    models = {}
    geometries = {}
    for obj in objects_node[2]:
        if obj[0] == "Model":
            oid = obj[1][0]
            oname = obj[1][1].split("\x00")[0]
            translation = (0.0, 0.0, 0.0)
            for child in obj[2]:
                if child[0] != "Properties70":
                    continue
                for prop in child[2]:
                    if not prop[1]:
                        continue
                    pname = prop[1][0]
                    if pname == "Lcl Translation":
                        translation = (float(prop[1][4]), float(prop[1][5]), float(prop[1][6]))
                    elif pname in NON_TRIVIAL_TRANSFORM_PROPS:
                        vals = tuple(float(v) for v in prop[1][4:7])
                        default = (1.0, 1.0, 1.0) if "Scaling" in pname else (0.0, 0.0, 0.0)
                        if any(abs(a - b) > 1e-6 for a, b in zip(vals, default)):
                            raise ValueError(
                                f"Unsupported non-translation transform '{pname}={vals}' on FBX model '{oname}'"
                            )
            models[oid] = (oname, translation)
        elif obj[0] == "Geometry":
            gid = obj[1][0]
            v_node = next((c for c in obj[2] if c[0] == "Vertices"), None)
            p_node = next((c for c in obj[2] if c[0] == "PolygonVertexIndex"), None)
            if v_node is not None and p_node is not None:
                verts_flat = _unpack_array(v_node[1][0])
                poly_idx = _unpack_array(p_node[1][0])
                geometries[gid] = (verts_flat, poly_idx)

    parent_of = {}
    geo_of_model = {}
    for conn in connections_node[2]:
        if conn[0] == "C" and conn[1][0] == "OO":
            child_id, parent_id = conn[1][1], conn[1][2]
            if child_id in geometries and parent_id in models:
                geo_of_model[parent_id] = child_id
            elif child_id in models and parent_id in models:
                parent_of[child_id] = parent_id

    tris_ros = []
    for mid, gid in sorted(geo_of_model.items()):
        parts = []
        tx, ty, tz = 0.0, 0.0, 0.0
        cur = mid
        while cur in models:
            mname, (lx, ly, lz) = models[cur]
            parts.append(mname)
            tx += lx
            ty += ly
            tz += lz
            cur = parent_of.get(cur)
        full_path = "/".join(reversed(parts))

        # Exclude static copies of buckets and balls (dynamic physics props are separate).
        if full_path.startswith("GameObjects"):
            continue

        is_floor_mesh = full_path.startswith("Floor/")
        verts_flat, poly_idx = geometries[gid]
        verts_ros = []
        for i in range(0, len(verts_flat), 3):
            verts_ros.append(
                _fbx_to_ros(verts_flat[i] + tx, verts_flat[i + 1] + ty, verts_flat[i + 2] + tz)
            )

        poly = []
        for raw_idx in poly_idx:
            if raw_idx < 0:
                poly.append(~raw_idx)
                for k in range(1, len(poly) - 1):
                    a, b, c = verts_ros[poly[0]], verts_ros[poly[k]], verts_ros[poly[k + 1]]
                    if is_floor_mesh and max(a[2], b[2], c[2]) <= -0.0005:
                        continue
                    tris_ros.append((a, b, c))
                poly = []
            else:
                poly.append(raw_idx)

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

    tris = load_fbx_triangles_ros(FBX_PATH)
    rng = random.Random(42)
    points = []
    for a, b, c in tris:
        area = tri_area(a, b, c)
        count = max(1, int(round(area * density)))
        points.extend(sample_triangle(a, b, c, count, rng))

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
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

    print(f"Exported {len(points)} static points from {os.path.relpath(FBX_PATH, ROOT)} to {out_path}")


if __name__ == "__main__":
    main()
