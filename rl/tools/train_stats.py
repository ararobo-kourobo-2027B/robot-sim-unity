"""Prints the latest training statistics of an ML-Agents run (TensorBoard scalars).

    uv run python tools/train_stats.py kourobo_nav_v1
"""
import glob
import os
import sys

from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

TAGS = [
    "Environment/Cumulative Reward", "Environment/Episode Length", "Nav/GoalsPerEpisode", "Nav/Violation",
    "Nav/TimeToGoal", "Nav/TimePerMeter", "Nav/ArrivalErrorXY", "Nav/ArrivalErrorYawDeg", "Nav/LocalizationErrorXY",
    "Policy/Entropy", "Environment/Lesson Number/dr_scale", "Nav/ViolationBoundary", "Nav/ViolationGoalClearance",
    "Nav/ViolationSpeed", "Nav/ViolationContact",
]


def main():
    run = sys.argv[1]
    files = glob.glob(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", run,
                                   "KouroboNav", "events.out.tfevents.*"))
    acc = EventAccumulator(max(files, key=os.path.getmtime), size_guidance={"scalars": 0})
    acc.Reload()
    have = set(acc.Tags()["scalars"])
    # Per-region violation shares (Nav/ViolationIn/<region id>) follow the fixed tags.
    for tag in TAGS + sorted(t for t in have if t.startswith("Nav/ViolationIn/")):
        if tag not in have:
            continue
        ev = acc.Scalars(tag)
        pts = ev[:: max(1, len(ev) // 6)] + ([ev[-1]] if len(ev) > 1 else [])
        series = "  ".join(f"{e.step / 1e6:.1f}M:{e.value:.3f}" for e in pts)
        print(f"{tag:46s} {series}")


if __name__ == "__main__":
    main()
