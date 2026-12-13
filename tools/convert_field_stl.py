#!/usr/bin/env python3
"""
Convert field.stl (mm, CAD coordinates) into:
  - Assets/Models/Field2027/field_static.obj (meters, centered, Unity OBJ convention)
  - Assets/Models/Field2027/bucket.obj (meters, single bucket centered at base)
  - Assets/Models/Field2027/ball.obj (meters, single ball centered at sphere center)
  - config/kourobo2027_map.json (ROS REP-103 & Unity coordinates of zones, mountain, props)
"""

import json
import math
import os
import struct
from collections import deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL_PATH = os.path.join(ROOT, "Assets", "Models", "Field2027", "raw", "field.stl")
OUT_DIR = os.path.join(ROOT, "Assets", "Models", "Field2027")
CONFIG_DIR = os.path.join(ROOT, "config")

# STL center in mm (floor top is at Z=1.0 mm)
CENTER_X_MM = 3400.0
CENTER_Y_MM = 3450.0
FLOOR_Z_MM = 1.0


def read_binary_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    count = struct.unpack("<I", data[80:84])[0]
    tris = []
    for i in range(count):
        rec = struct.unpack("<12f", data[84 + 50 * i : 84 + 50 * i + 48])
        v0 = (rec[3], rec[4], rec[5])
        v1 = (rec[6], rec[7], rec[8])
        v2 = (rec[9], rec[10], rec[11])
        tris.append((v0, v1, v2))
    return tris


def split_components(tris):
    vmap = {}
    for i, tri in enumerate(tris):
        for pt in tri:
            key = (round(pt[0], 2), round(pt[1], 2), round(pt[2], 2))
            vmap.setdefault(key, []).append(i)

    visited = [False] * len(tris)
    components = []
    for i in range(len(tris)):
        if visited[i]:
            continue
        q = deque([i])
        visited[i] = True
        comp_tris = []
        mn = [1e9, 1e9, 1e9]
        mx = [-1e9, -1e9, -1e9]
        while q:
            u = q.popleft()
            tri = tris[u]
            comp_tris.append(tri)
            for pt in tri:
                for k in range(3):
                    if pt[k] < mn[k]:
                        mn[k] = pt[k]
                    if pt[k] > mx[k]:
                        mx[k] = pt[k]
                key = (round(pt[0], 2), round(pt[1], 2), round(pt[2], 2))
                for nb in vmap[key]:
                    if not visited[nb]:
                        visited[nb] = True
                        q.append(nb)
        components.append({"tris": comp_tris, "min": mn, "max": mx})
    return components


def stl_mm_to_ros_m(pt):
    rx = (pt[0] - CENTER_X_MM) * 0.001
    ry = (pt[1] - CENTER_Y_MM) * 0.001
    rz = (pt[2] - FLOOR_Z_MM) * 0.001
    return (rx, ry, rz)


def ros_to_obj_for_unity(rx, ry, rz):
    # Unity's OBJ importer negates X on import: (x, y, z) -> (-x, y, z).
    # Target Unity position (ROSCoordinateConverter): (-ry, rz, rx).
    # Therefore OBJ writes (+ry, rz, rx) so imported mesh vertices are (-ry, rz, rx).
    return (ry, rz, rx)


def write_obj(path, name, tris_ros, origin_ros=(0.0, 0.0, 0.0)):
    ox, oy, oz = origin_ros
    vert_map = {}
    verts = []
    faces = []

    def get_vid(pt_ros):
        px, py, pz = pt_ros[0] - ox, pt_ros[1] - oy, pt_ros[2] - oz
        ux, uy, uz = ros_to_obj_for_unity(px, py, pz)
        key = (round(ux, 6), round(uy, 6), round(uz, 6))
        if key not in vert_map:
            vert_map[key] = len(verts) + 1
            verts.append((ux, uy, uz))
        return vert_map[key]

    for tri in tris_ros:
        i0 = get_vid(tri[0])
        i1 = get_vid(tri[1])
        i2 = get_vid(tri[2])
        # Unity OBJ importer flips X and reverses winding, so keeping (i0, i1, i2) preserves outward normals.
        faces.append((i0, i1, i2))

    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# Converted from field.stl for Unity (meters, ROS REP-103 aligned)\n")
        f.write(f"o {name}\n")
        for x, y, z in verts:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for a, b, c in faces:
            f.write(f"f {a} {b} {c}\n")
    return len(verts), len(faces)


def extract_single_ball(ball_cluster_tris_mm):
    # A ball cluster contains 6 balls spaced by 200mm along Y.
    # Extract triangles belonging to the first ball (lowest Y).
    y_min = min(pt[1] for tri in ball_cluster_tris_mm for pt in tri)
    first_ball = [
        tri for tri in ball_cluster_tris_mm
        if all(pt[1] <= y_min + 205.0 for pt in tri)
    ]
    return first_ball


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(CONFIG_DIR, exist_ok=True)

    tris = read_binary_stl(STL_PATH)
    comps = split_components(tris)
    print(f"Loaded {len(tris)} triangles, {len(comps)} connected components.")

    field_comp = None
    bucket_comps = []
    ball_cluster_comps = []

    for c in comps:
        sz = [c["max"][k] - c["min"][k] for k in range(3)]
        if sz[0] > 6000.0:
            field_comp = c
        elif 250.0 < sz[0] < 300.0 and 240.0 < sz[2] < 270.0:
            bucket_comps.append(c)
        elif 190.0 < sz[0] < 210.0 and sz[1] > 1000.0:
            ball_cluster_comps.append(c)
        else:
            print("Unknown component:", len(c["tris"]), sz, c["min"], c["max"])

    assert field_comp is not None, "Static field component not found"
    assert len(bucket_comps) == 12, f"Expected 12 buckets, found {len(bucket_comps)}"
    assert len(ball_cluster_comps) == 4, f"Expected 4 ball clusters, found {len(ball_cluster_comps)}"

    # 1. Export static field
    field_tris_ros = [tuple(stl_mm_to_ros_m(pt) for pt in tri) for tri in field_comp["tris"]]
    fv, ff = write_obj(os.path.join(OUT_DIR, "field_static.obj"), "FieldStatic", field_tris_ros)
    print(f"Wrote field_static.obj: {fv} verts, {ff} faces")

    # 2. Export single bucket (origin at bottom center)
    b0 = bucket_comps[0]
    b0_cx = 0.5 * (b0["min"][0] + b0["max"][0])
    b0_cy = 0.5 * (b0["min"][1] + b0["max"][1])
    b0_z0 = b0["min"][2]
    b0_origin_ros = stl_mm_to_ros_m((b0_cx, b0_cy, b0_z0))
    b0_tris_ros = [tuple(stl_mm_to_ros_m(pt) for pt in tri) for tri in b0["tris"]]
    bv, bf = write_obj(os.path.join(OUT_DIR, "bucket.obj"), "Bucket", b0_tris_ros, b0_origin_ros)
    print(f"Wrote bucket.obj: {bv} verts, {bf} faces")

    # Collect all 12 bucket positions
    bucket_positions = []
    for idx, bc in enumerate(bucket_comps):
        cx = 0.5 * (bc["min"][0] + bc["max"][0])
        cy = 0.5 * (bc["min"][1] + bc["max"][1])
        rx, ry, rz = stl_mm_to_ros_m((cx, cy, bc["min"][2]))
        tag = "tag1" if ry < 0 else "tag2"
        side = "left" if rx < 0 else "right"
        bucket_positions.append({
            "id": f"bucket_{idx:02d}",
            "tag": tag,
            "side": side,
            "ros": [round(rx, 4), round(ry, 4), round(rz, 4)],
            "unity": [round(-ry, 4), round(rz, 4), round(rx, 4)],
        })

    # 3. Export single ball (origin at sphere center)
    single_ball_tris = extract_single_ball(ball_cluster_comps[0]["tris"])
    b_mn = [min(pt[k] for t in single_ball_tris for pt in t) for k in range(3)]
    b_mx = [max(pt[k] for t in single_ball_tris for pt in t) for k in range(3)]
    ball_origin_ros = stl_mm_to_ros_m((
        0.5 * (b_mn[0] + b_mx[0]),
        0.5 * (b_mn[1] + b_mx[1]),
        0.5 * (b_mn[2] + b_mx[2]),
    ))
    ball_tris_ros = [tuple(stl_mm_to_ros_m(pt) for pt in tri) for tri in single_ball_tris]
    sv, sf = write_obj(os.path.join(OUT_DIR, "ball.obj"), "Ball", ball_tris_ros, ball_origin_ros)
    print(f"Wrote ball.obj: {sv} verts, {sf} faces")

    # Collect all 24 ball positions (6 per cluster)
    ball_positions = []
    ball_idx = 0
    for cl in ball_cluster_comps:
        cx = 0.5 * (cl["min"][0] + cl["max"][0])
        y0 = cl["min"][1] + 100.0  # first ball center
        cz = cl["min"][2] + 100.0
        for k in range(6):
            cy = y0 + k * 200.0
            rx, ry, rz = stl_mm_to_ros_m((cx, cy, cz))
            tag = "tag1" if ry < 0 else "tag2"
            side = "left" if rx < 0 else "right"
            ball_positions.append({
                "id": f"ball_{ball_idx:02d}",
                "tag": tag,
                "side": side,
                "ros": [round(rx, 4), round(ry, 4), round(rz, 4)],
                "unity": [round(-ry, 4), round(rz, 4), round(rx, 4)],
            })
            ball_idx += 1

    # 4. Build coordinate map JSON (ROS REP-103 meters)
    # Note: Start zones, exchange zones, and no-entry zones are estimated from rulebook & STL geometry.
    # Adjust exact tape dimensions once the official 2D field drawing is distributed.
    map_data = {
        "meta": {
            "competition": "Kourobo 2027 - Mt. Fuji Climbing (富士登山)",
            "ros_frame": "map (REP-103: X-right/east, Y-tag1_to_tag2, Z-up, units: m)",
            "unity_conversion": "unity = (-ros_y, ros_z, ros_x)",
            "stl_origin_offset_mm": [CENTER_X_MM, CENTER_Y_MM, FLOOR_Z_MM],
        },
        "field": {
            "outer_size_m": [6.80, 6.90],
            "inner_floor_bounds_ros": {"min_x": -3.25, "max_x": 3.25, "min_y": -3.30, "max_y": 3.30},
            "fence_height_m": 0.150,
            "fence_inner_bounds_ros": {"min_x": -3.27, "max_x": 3.27, "min_y": -3.32, "max_y": 3.32},
        },
        "mountain": {
            "summit": {
                "bounds_ros": {"min_x": -0.708, "max_x": 0.708, "min_y": -0.465, "max_y": 0.465},
                "height_m": 1.520,
                "multiplier": 4,
            },
            "hut": {
                "bounds_ros": {"min_x": -1.648, "max_x": 1.648, "min_y": -0.425, "max_y": 0.425},
                "height_m": 0.600,
                "multiplier": 2,
            },
            "trailhead": {
                "height_m": 0.0,
                "multiplier": 1,
            },
        },
        "zones": {
            "no_entry_zones": [
                {
                    "id": "no_entry_tag1",
                    "description": "Front of summit (Tag 1 side, estimated from STL 91mm base / rulebook)",
                    "bounds_ros": {"min_x": -0.648, "max_x": 0.648, "min_y": -0.925, "max_y": -0.465},
                },
                {
                    "id": "no_entry_tag2",
                    "description": "Front of summit (Tag 2 side, estimated from STL 91mm base / rulebook)",
                    "bounds_ros": {"min_x": -0.648, "max_x": 0.648, "min_y": 0.465, "max_y": 0.925},
                },
            ],
            "exchange_zones": [
                {
                    "id": "exchange_tag1",
                    "tag": "tag1",
                    "description": "Object exchange zone (Tag 1 center-bottom boundary between tagmates, estimated)",
                    "bounds_ros": {"min_x": -0.45, "max_x": 0.45, "min_y": -3.30, "max_y": -2.50},
                },
                {
                    "id": "exchange_tag2",
                    "tag": "tag2",
                    "description": "Object exchange zone (Tag 2 center-top boundary between tagmates, estimated)",
                    "bounds_ros": {"min_x": -0.45, "max_x": 0.45, "min_y": 2.50, "max_y": 3.30},
                },
            ],
            "trailhead_zones": [
                {
                    "id": "trailhead_tag1_left",
                    "tag": "tag1",
                    "side": "left",
                    "description": "Mt. Fuji trailhead zone around mountain base (Tag 1 left, estimated)",
                    "bounds_ros": {"min_x": -1.95, "max_x": 0.0, "min_y": -1.35, "max_y": 0.0},
                },
                {
                    "id": "trailhead_tag1_right",
                    "tag": "tag1",
                    "side": "right",
                    "description": "Mt. Fuji trailhead zone around mountain base (Tag 1 right, estimated)",
                    "bounds_ros": {"min_x": 0.0, "max_x": 1.95, "min_y": -1.35, "max_y": 0.0},
                },
                {
                    "id": "trailhead_tag2_left",
                    "tag": "tag2",
                    "side": "left",
                    "description": "Mt. Fuji trailhead zone around mountain base (Tag 2 left, estimated)",
                    "bounds_ros": {"min_x": -1.95, "max_x": 0.0, "min_y": 0.0, "max_y": 1.35},
                },
                {
                    "id": "trailhead_tag2_right",
                    "tag": "tag2",
                    "side": "right",
                    "description": "Mt. Fuji trailhead zone around mountain base (Tag 2 right, estimated)",
                    "bounds_ros": {"min_x": 0.0, "max_x": 1.95, "min_y": 0.0, "max_y": 1.35},
                },
            ],
            "object_storage_zones": [
                {
                    "id": "storage_tag1_left",
                    "tag": "tag1",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.25, "max_x": -2.65, "min_y": -2.25, "max_y": -0.05},
                },
                {
                    "id": "storage_tag1_right",
                    "tag": "tag1",
                    "side": "right",
                    "bounds_ros": {"min_x": 2.65, "max_x": 3.25, "min_y": -2.25, "max_y": -0.05},
                },
                {
                    "id": "storage_tag2_left",
                    "tag": "tag2",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.25, "max_x": -2.65, "min_y": 0.05, "max_y": 2.25},
                },
                {
                    "id": "storage_tag2_right",
                    "tag": "tag2",
                    "side": "right",
                    "bounds_ros": {"min_x": 2.65, "max_x": 3.25, "min_y": 0.05, "max_y": 2.25},
                },
            ],
            "team_areas": [
                {
                    "id": "tag1_left",
                    "tag": "tag1",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.27, "max_x": 0.0, "min_y": -3.32, "max_y": 0.0},
                },
                {
                    "id": "tag1_right",
                    "tag": "tag1",
                    "side": "right",
                    "bounds_ros": {"min_x": 0.0, "max_x": 3.27, "min_y": -3.32, "max_y": 0.0},
                },
                {
                    "id": "tag2_left",
                    "tag": "tag2",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.27, "max_x": 0.0, "min_y": 0.0, "max_y": 3.32},
                },
                {
                    "id": "tag2_right",
                    "tag": "tag2",
                    "side": "right",
                    "bounds_ros": {"min_x": 0.0, "max_x": 3.27, "min_y": 0.0, "max_y": 3.32},
                },
            ],
            "start_zones": [
                {
                    "id": "start_tag1_left",
                    "tag": "tag1",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.25, "max_x": -2.25, "min_y": -3.30, "max_y": -2.30},
                    "spawn_ros": [-2.75, -2.80, 0.0, 1.5708],
                },
                {
                    "id": "start_tag1_right",
                    "tag": "tag1",
                    "side": "right",
                    "bounds_ros": {"min_x": 2.25, "max_x": 3.25, "min_y": -3.30, "max_y": -2.30},
                    "spawn_ros": [2.75, -2.80, 0.0, 1.5708],
                },
                {
                    "id": "start_tag2_left",
                    "tag": "tag2",
                    "side": "left",
                    "bounds_ros": {"min_x": -3.25, "max_x": -2.25, "min_y": 2.30, "max_y": 3.30},
                    "spawn_ros": [-2.75, 2.80, 0.0, -1.5708],
                },
                {
                    "id": "start_tag2_right",
                    "tag": "tag2",
                    "side": "right",
                    "bounds_ros": {"min_x": 2.25, "max_x": 3.25, "min_y": 2.30, "max_y": 3.30},
                    "spawn_ros": [2.75, 2.80, 0.0, -1.5708],
                },
            ],
        },
        "props": {
            "buckets": bucket_positions,
            "balls": ball_positions,
        },
    }

    map_path = os.path.join(CONFIG_DIR, "kourobo2027_map.json")
    with open(map_path, "w", encoding="utf-8") as f:
        json.dump(map_data, f, indent=2, ensure_ascii=False)
    print(f"Wrote {map_path}")


if __name__ == "__main__":
    main()
