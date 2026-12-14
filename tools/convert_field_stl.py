#!/usr/bin/env python3
"""
Convert field.stl (mm, CAD coordinates) into:
  - Assets/Models/Field2027/field_static.obj (meters, centered, Unity OBJ convention)
  - Assets/Models/Field2027/bucket.obj (meters, single bucket centered at base)
  - Assets/Models/Field2027/ball.obj (meters, single ball centered at sphere center)
  - config/kourobo2027_map.json (ROS REP-103 & Unity coordinates of zones, mountain, props)

The zone, mountain and obstacle sections of the JSON come from the official field drawing
(競技フィールド図面 ver2, 2026-12-13) and rulebook (ver2, 2026-12-13), not from the STL.
Only the initial bucket and ball positions are taken from the STL.

  python tools/convert_field_stl.py               # full conversion (needs raw/field.stl)
  python tools/convert_field_stl.py --zones-only  # rewrite the official sections, keep the props
"""

import json
import math
import os
import struct
import sys
from collections import deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL_PATH = os.path.join(ROOT, "Assets", "Models", "Field2027", "raw", "field.stl")
OUT_DIR = os.path.join(ROOT, "Assets", "Models", "Field2027")
CONFIG_DIR = os.path.join(ROOT, "config")

# STL center in mm (floor top is at Z=1.0 mm)
CENTER_X_MM = 3400.0
CENTER_Y_MM = 3450.0
FLOOR_Z_MM = 1.0

# Official field dimensions on the ROS map frame (m). x: left/right, y: Tag1 -> Tag2, origin at the field center.
# Plan view: 540 | 1212 | 1000 | 1296 | 1000 | 1212 | 540 across x, 2525 | 500 | 850 | 500 | 2525 along y.
FENCE_INNER_HALF_X = 3.270    # inner face of the 150 mm L-section fence wall
FENCE_INNER_HALF_Y = 3.320
FLOOR_HALF_X = 3.250          # edge of the fence flange
FLOOR_HALF_Y = 3.300
SUMMIT_HALF_X = 0.648         # four 648 x 425 desks per level, two levels: 1296 x 850, H1520
MOUNTAIN_HALF_Y = 0.425       # summit, huts and trailheads are all 850 deep
HUT_OUTER_X = 1.648           # 1000 wide huts on both sides of the summit, H600
TRAILHEAD_OUTER_X = 2.860     # trailhead floor runs from the hut to the storage tape (1212)
NO_ENTRY_HALF_X = 0.558       # no-entry zone 1116 x 410 inside the 90 mm timber frame
NO_ENTRY_FAR_Y = 0.835
NO_ENTRY_FRAME_FAR_Y = 0.925  # outer edge of the frame
TIMBER_HEIGHT = 0.090
DIVIDER_HALF_X = 0.045        # 90 mm timber between the frame and the exchange zone
EXCHANGE_HALF_X = 0.450       # exchange zone 900 x 1200 at the fence end of the tagmate boundary
EXCHANGE_NEAR_Y = 2.100
STORAGE_INNER_X = 2.900       # object storage 350 x 2400 along the side fence, from the tag boundary
STORAGE_LENGTH_Y = 2.400
STORAGE_TAPE_INNER_X = 2.860  # 40 mm tape, 3 mm thick, between the storage and the field
STORAGE_TAPE_HEIGHT = 0.003
START_INNER_X = 2.350         # start zones 900 x 900 in the corners
START_INNER_Y = 2.400

TAGS = (("tag1", -1.0), ("tag2", 1.0))
SIDES = (("left", -1.0), ("right", 1.0))


def _r(v):
    return round(v + 0.0, 4)


def _box(x0, x1, y0, y1):
    return {"min_x": _r(min(x0, x1)), "max_x": _r(max(x0, x1)), "min_y": _r(min(y0, y1)), "max_y": _r(max(y0, y1))}


def official_sections():
    """Field, mountain, zone and obstacle sections of the map JSON, from the official drawing and rulebook."""
    field = {
        "outer_size_m": [6.80, 6.90],
        "inner_floor_bounds_ros": _box(-FLOOR_HALF_X, FLOOR_HALF_X, -FLOOR_HALF_Y, FLOOR_HALF_Y),
        "fence_height_m": 0.150,
        "fence_inner_bounds_ros": _box(-FENCE_INNER_HALF_X, FENCE_INNER_HALF_X, -FENCE_INNER_HALF_Y, FENCE_INNER_HALF_Y),
    }
    mountain = {
        "description": "Mt. Fuji: summit, huts and trailheads. Both tags may enter it and its airspace, with no "
                       "front-back boundary (II-1, II-6). The desk seam x = 0 splits it into the two teams' halves; "
                       "robots must not cross it, and objects count only on the own team's half.",
        "shared_bounds_ros": _box(-TRAILHEAD_OUTER_X, TRAILHEAD_OUTER_X, -MOUNTAIN_HALF_Y, MOUNTAIN_HALF_Y),
        "summit": {
            "bounds_ros": _box(-SUMMIT_HALF_X, SUMMIT_HALF_X, -MOUNTAIN_HALF_Y, MOUNTAIN_HALF_Y),
            "height_m": 1.520,
            "multiplier": 4,
        },
        "hut": {
            "description": "Two 1000 mm wide wooden boxes at |x| 0.648..1.648; bounds include the summit footprint.",
            "bounds_ros": _box(-HUT_OUTER_X, HUT_OUTER_X, -MOUNTAIN_HALF_Y, MOUNTAIN_HALF_Y),
            "height_m": 0.600,
            "multiplier": 2,
        },
        "trailhead": {
            "description": "Floor from the hut to the storage tape, |x| 1.648..2.860 (see trailhead_zones).",
            "height_m": 0.0,
            "multiplier": 1,
        },
    }

    no_entry, exchange = [], []
    for tag, sy in TAGS:
        no_entry.append({
            "id": f"no_entry_{tag}",
            "tag": tag,
            "description": "No-entry zone 1116x410 in front of the summit, inside the timber frame. "
                           "Touching its floor is a forced retry; only the own team's half of the own tag's "
                           "zone may be entered from above (II-7).",
            "bounds_ros": _box(-NO_ENTRY_HALF_X, NO_ENTRY_HALF_X, sy * MOUNTAIN_HALF_Y, sy * NO_ENTRY_FAR_Y),
        })
        exchange.append({
            "id": f"exchange_{tag}",
            "tag": tag,
            "description": "Object exchange zone 900x1200 on the tagmate boundary at the fence; "
                           "it has no tagmate boundary inside (II-4).",
            "bounds_ros": _box(-EXCHANGE_HALF_X, EXCHANGE_HALF_X, sy * EXCHANGE_NEAR_Y, sy * FLOOR_HALF_Y),
        })

    trailheads, storages, team_areas, starts = [], [], [], []
    for tag, sy in TAGS:
        for side, sx in SIDES:
            key = f"{tag}_{side}"
            trailheads.append({
                "id": f"trailhead_{key}",
                "tag": tag,
                "side": side,
                "description": "Trailhead floor on this tag's half of the side (x1). Mt. Fuji has no "
                               "front-back boundary, so a team also scores on the other tag's half (II-6).",
                "bounds_ros": _box(sx * HUT_OUTER_X, sx * TRAILHEAD_OUTER_X, 0.0, sy * MOUNTAIN_HALF_Y),
            })
            storages.append({
                "id": f"storage_{key}",
                "tag": tag,
                "side": side,
                "description": "Object storage 350x2400; the enemy tag places 3 buckets and 6 balls anywhere "
                               "in it, and nothing is replenished (II-5).",
                "bounds_ros": _box(sx * STORAGE_INNER_X, sx * FLOOR_HALF_X, 0.0, sy * STORAGE_LENGTH_Y),
            })
            team_areas.append({
                "id": key,
                "tag": tag,
                "side": side,
                "bounds_ros": _box(0.0, sx * FENCE_INNER_HALF_X, 0.0, sy * FENCE_INNER_HALF_Y),
            })
            starts.append({
                "id": f"start_{key}",
                "tag": tag,
                "side": side,
                "description": "Start zone 900x900; the robot (700 mm max at start) starts fully inside it.",
                "bounds_ros": _box(sx * START_INNER_X, sx * FLOOR_HALF_X, sy * START_INNER_Y, sy * FLOOR_HALF_Y),
                "spawn_ros": [_r(sx * 0.5 * (START_INNER_X + FLOOR_HALF_X)), _r(sy * 0.5 * (START_INNER_Y + FLOOR_HALF_Y)),
                              0.0, round(-sy * math.pi / 2.0, 4)],
            })

    obstacles = []
    for tag, sy in TAGS:
        obstacles.append({
            "id": f"no_entry_frame_{tag}",
            "tag": tag,
            "description": "90 mm timber frame (H90) around the no-entry zone, open toward the summit. "
                           "Robots may touch its outer face but not its top or inner face; objects must not "
                           "touch its top (II-7).",
            "bounds_ros": _box(-SUMMIT_HALF_X, SUMMIT_HALF_X, sy * MOUNTAIN_HALF_Y, sy * NO_ENTRY_FRAME_FAR_Y),
            "height_m": TIMBER_HEIGHT,
        })
        obstacles.append({
            "id": f"center_divider_{tag}",
            "tag": tag,
            "description": "90 mm timber (H90) on the tagmate boundary between the frame and the exchange zone. "
                           "Robots may enter its airspace and touch their own side's face, but not its top or "
                           "the tagmate side's face; objects must not touch its top (II-1).",
            "bounds_ros": _box(-DIVIDER_HALF_X, DIVIDER_HALF_X, sy * NO_ENTRY_FRAME_FAR_Y, sy * EXCHANGE_NEAR_Y),
            "height_m": TIMBER_HEIGHT,
        })
        for side, sx in SIDES:
            obstacles.append({
                "id": f"storage_tape_{tag}_{side}",
                "tag": tag,
                "side": side,
                "description": "40 mm tape, 3 mm thick, raised between the storage and the field.",
                "bounds_ros": _box(sx * STORAGE_TAPE_INNER_X, sx * STORAGE_INNER_X, 0.0, sy * STORAGE_LENGTH_Y),
                "height_m": STORAGE_TAPE_HEIGHT,
            })

    zones = {
        "no_entry_zones": no_entry,
        "exchange_zones": exchange,
        "trailhead_zones": trailheads,
        "object_storage_zones": storages,
        "team_areas": team_areas,
        "start_zones": starts,
    }
    return field, mountain, zones, obstacles


def build_map_data(bucket_positions, ball_positions):
    field, mountain, zones, obstacles = official_sections()
    return {
        "meta": {
            "competition": "Kourobo 2027 - Mt. Fuji Climbing (富士登山)",
            "source": "競技フィールド図面 ver2 (2026-12-13), ルールブック ver2 (2026-12-13); props from field.stl",
            "ros_frame": "map (REP-103: X-right/east, Y-tag1_to_tag2, Z-up, units: m)",
            "unity_conversion": "unity = (-ros_y, ros_z, ros_x)",
            "stl_origin_offset_mm": [CENTER_X_MM, CENTER_Y_MM, FLOOR_Z_MM],
        },
        "field": field,
        "mountain": mountain,
        "zones": zones,
        "obstacles": obstacles,
        "props": {
            "buckets": bucket_positions,
            "balls": ball_positions,
        },
    }


def write_map(map_data):
    map_path = os.path.join(CONFIG_DIR, "kourobo2027_map.json")
    with open(map_path, "w", encoding="utf-8") as f:
        json.dump(map_data, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print(f"Wrote {map_path}")


def rewrite_official_sections():
    """Updates the official sections of the existing map JSON without touching the props or the STL outputs."""
    map_path = os.path.join(CONFIG_DIR, "kourobo2027_map.json")
    with open(map_path, encoding="utf-8") as f:
        props = json.load(f)["props"]
    write_map(build_map_data(props["buckets"], props["balls"]))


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

    # 4. Build coordinate map JSON (ROS REP-103 meters): official zones + STL prop positions
    write_map(build_map_data(bucket_positions, ball_positions))


if __name__ == "__main__":
    if "--zones-only" in sys.argv[1:]:
        rewrite_official_sections()
    else:
        main()
