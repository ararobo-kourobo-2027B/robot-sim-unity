"""Writes a reproducible list of evaluation goals [[x, y, yaw], ...] inside a team's allowed area.

    uv run python tools/make_eval_goals.py --team tag1_left --count 30 --seed 1 > goals.json
"""
import argparse
import json
import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "ros2", "kourobo2027_rl_nav"))
from kourobo2027_rl_nav.nav_features import NavGeometry, NavSpec  # noqa: E402

SPEC = os.path.join(ROOT, "Assets", "StreamingAssets", "rl_nav", "kourobo2027_nav_spec.json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--team", default="tag1_left")
    ap.add_argument("--count", type=int, default=30)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--start", type=float, nargs=3, default=[-2.80, -2.85, math.pi / 2])
    ap.add_argument("--margin", type=float, default=0.08)
    args = ap.parse_args()
    spec = NavSpec.load(SPEC)
    g = NavGeometry(spec, args.team)
    b = spec.data["sample_bounds"]
    xs = sorted((g.sign_x * b["min_x"], g.sign_x * b["max_x"]))
    ys = sorted((g.sign_y * b["min_y"], g.sign_y * b["max_y"]))
    rng = random.Random(args.seed)
    goals, (x, y, _) = [], args.start
    while len(goals) < args.count:
        short = len(goals) % 3 == 2  # every third goal is a short repositioning move
        gx, gy = rng.uniform(*xs), rng.uniform(*ys)
        if short:
            d, h = rng.uniform(0.05, 0.5), rng.uniform(-math.pi, math.pi)
            gx, gy = x + d * math.cos(h), y + d * math.sin(h)
        elif math.hypot(gx - x, gy - y) < 1.0:
            continue
        yaw = rng.choice([0.0, 0.5 * math.pi, math.pi, -0.5 * math.pi]) if rng.random() < 0.6 else rng.uniform(-math.pi, math.pi)
        if g.footprint_penetration(gx, gy, yaw, spec.footprint_half_x, spec.footprint_half_y, args.margin) > 0:
            continue
        goals.append([round(gx, 3), round(gy, 3), round(math.remainder(yaw, 2 * math.pi), 4)])
        x, y = gx, gy
    json.dump(goals, sys.stdout, indent=1)
    print()


if __name__ == "__main__":
    main()
