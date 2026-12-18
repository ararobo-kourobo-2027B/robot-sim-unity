"""The Python observation code must reproduce the C# training code (fixture from tools/unity/RLNavParityExport.cs)."""
import json
import math
import random
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from kourobo2027_rl_nav.nav_features import (  # noqa: E402
    NavGeometry, NavObservationBuilder, NavSpec, PoseSample, action_to_twist)

FIXTURE = os.path.join(HERE, "fixtures", "nav_features_fixture.json")
SPEC = os.path.join(HERE, "..", "..", "..", "Assets", "StreamingAssets", "rl_nav", "kourobo2027_nav_spec.json")


def _spec():
    return NavSpec.load(SPEC)


def test_observation_matches_csharp():
    spec = _spec()
    with open(FIXTURE, encoding="utf-8") as f:
        cases = json.load(f)["cases"]
    worst = 0.0
    for i, case in enumerate(cases):
        geometry = NavGeometry(spec, case["team"])
        builder = NavObservationBuilder(spec)
        for s in case["samples"]:
            builder.add_pose(PoseSample(*s))
        obs = builder.build(case["now"], *case["goal"], case["prev_action"], geometry)
        assert len(obs) == len(case["observation"]) == spec.observation_size
        for j, (py, cs) in enumerate(zip(obs, case["observation"])):
            diff = abs(py - cs)
            worst = max(worst, diff)
            assert diff < 1e-5, f"case {i} value {j}: python {py} vs C# {cs}"
        pen = geometry.footprint_penetration(*case["pose"], spec.footprint_half_x, spec.footprint_half_y, 0.02)
        assert abs(pen - case["penetration_inflated_0_02"]) < 1e-9, f"case {i} penetration"
    print(f"{len(cases)} cases, worst difference {worst:.2e}")


def test_forbidden_regions_tag1_left():
    spec = _spec()
    g = NavGeometry(spec, "tag1_left")
    hx, hy = spec.footprint_half_x, spec.footprint_half_y
    assert g.footprint_penetration(-2.80, -2.85, math.pi / 2, hx, hy) <= 0.0  # start zone
    assert g.footprint_penetration(-0.56, -1.44, 0.0, hx, hy) <= 0.0          # summit approach
    assert g.footprint_penetration(0.10, -2.70, 0.0, hx, hy) <= 0.0           # exchange zone across x = 0
    assert g.footprint_penetration(-1.00, -0.30, 0.0, hx, hy) > 0.0           # hut
    assert g.footprint_penetration(-0.30, -0.70, 0.0, hx, hy) > 0.0           # no-entry zone
    assert g.footprint_penetration(0.30, -1.50, 0.0, hx, hy) > 0.0            # tagmate side
    assert g.footprint_penetration(-3.10, -2.00, 0.0, hx, hy) > 0.0           # fence
    mirrored = NavGeometry(spec, "tag2_right")
    assert mirrored.footprint_penetration(2.80, 2.85, -math.pi / 2, hx, hy) <= 0.0
    assert mirrored.footprint_penetration(1.00, 0.30, 0.0, hx, hy) > 0.0


def test_object_storage_and_footprint_sweep():
    spec = _spec()
    g = NavGeometry(spec, "tag1_left")
    hx, hy = spec.footprint_half_x, spec.footprint_half_y
    assert g.footprint_penetration(-2.80, -1.20, 0.0, hx, hy) > 0.0           # object storage (x <= -2.9)
    # Moving toward the storage: 0.18 m square on, 0.0475 m at 45 deg (corner reach 0.4525 m).
    assert abs(g.footprint_sweep(-2.4, -1.2, 0.0, hx, hy, math.pi, 2.0) - 0.18) < 1e-9
    assert abs(g.footprint_sweep(-2.4, -1.2, math.pi / 4, hx, hy, math.pi, 2.0) - (2.9 - 2.4 - 0.32 * math.sqrt(2))) < 1e-9
    # Against brute force: the first 2 mm step at which the translated footprint overlaps a region.
    rng = random.Random(7)
    checked = 0
    while checked < 60:
        x, y, yaw = rng.uniform(-3.25, 0.45), rng.uniform(-3.3, 0.0), rng.uniform(-math.pi, math.pi)
        if g.footprint_penetration(x, y, yaw, hx, hy) > 0.0:
            continue
        a = rng.uniform(-math.pi, math.pi)
        t = g.footprint_sweep(x, y, yaw, hx, hy, a, 1.0)
        brute = next((k * 0.002 for k in range(1, 501)
                      if g.footprint_penetration(x + k * 0.002 * math.cos(a), y + k * 0.002 * math.sin(a), yaw,
                                                 hx, hy) > 0.0), 1.0)
        assert -1e-9 <= brute - t <= 0.002 + 1e-9, (x, y, yaw, a, t, brute)
        checked += 1


def test_action_scaling():
    spec = _spec()
    assert action_to_twist([1.5, -1.0, 0.5], spec) == (spec.max_linear_speed, -spec.max_linear_speed,
                                                       0.5 * spec.max_angular_speed)


if __name__ == "__main__":
    test_observation_matches_csharp()
    test_forbidden_regions_tag1_left()
    test_object_storage_and_footprint_sweep()
    test_action_scaling()
    print("ok")
