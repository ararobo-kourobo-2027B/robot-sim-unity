#!/usr/bin/env bash
# Evaluates an exported RL navigation policy in Kourobo2027_SimScene with gn10 in the loop:
# Unity (Play Mode) -> gn10-pointcloud-localization -> kourobo2027_rl_nav -> /cmd_vel -> Unity.
# Ground truth is recorded only for scoring.
#
# Usage: tools/rl_nav_sim_eval.sh <model name under ros2/kourobo2027_rl_nav/models> [goal count] [seed]
# Needs: the Unity Editor open on this project, ~/ros2_ws with gn10 built, ros2/.venv with onnxruntime,
#        ros2/kourobo2027_rl_nav built with colcon (ros2/install).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MODEL="${1:?model name}"
COUNT="${2:-30}"
SEED="${3:-1}"
OUT="$ROOT/Temp/rl_nav/eval_${MODEL}_s${SEED}"
mkdir -p "$OUT"
rm -f "$OUT/gt.stop"
U=(unity command --project-path "$ROOT")
PIDS=()
# Background jobs of a script ignore SIGINT, so each one runs in its own session and gets SIGTERM.
stop_group() { kill -TERM -- "-$1" 2>/dev/null || true; }
cleanup() {
  touch "$OUT/gt.stop"
  for p in "${PIDS[@]}"; do stop_group "$p"; done
  sleep 3
  "${U[@]}" editor.playmode stop >/dev/null 2>&1 || true
}
trap cleanup EXIT

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$ROOT/ros2/install/setup.bash"
set -u
# onnxruntime for the node comes from ros2/.venv; the uv (Python 3.10) tools must not see ROS's PYTHONPATH.
NODE_PYTHONPATH="$ROOT/ros2/.venv/lib/python3.12/site-packages:${PYTHONPATH:-}"
uvpy() { (cd "$ROOT/rl" && env -u PYTHONPATH uv run python "$@"); }

uvpy tools/make_eval_goals.py --count "$COUNT" --seed "$SEED" > "$OUT/goals.json"

"${U[@]}" script eval 'UnityEditor.SceneManagement.EditorSceneManager.OpenScene("Assets/Scenes/Kourobo2027_SimScene.unity"); return "ok";' >/dev/null
"${U[@]}" editor.playmode start >/dev/null
sleep 8
"${U[@]}" script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.PrepareScene
"${U[@]}" script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.PlaceSelfRobot --args '[-2.8, -2.85, 1.5708]'

setsid ros2 launch gn10_pointcloud_localization kourobo2027_sim.launch.py > "$OUT/gn10.log" 2>&1 &
PIDS+=($!)
sleep 10
PYTHONPATH="$NODE_PYTHONPATH" setsid ros2 launch kourobo2027_rl_nav rl_nav.launch.py model:="$MODEL" use_sim_time:=true \
  > "$OUT/node.log" 2>&1 &
PIDS+=($!)
setsid ros2 run kourobo2027_rl_nav record_localization --ros-args -p output:="$OUT/pose.csv" -p duration:=3600.0 \
  > "$OUT/record.log" 2>&1 &
REC=$!
PIDS+=($REC)
sleep 3

"${U[@]}" script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.RecordGroundTruth \
  --args "[3600, \"$OUT/gt.csv\", \"$OUT/gt.stop\"]" --timeout 4000 > "$OUT/gt.log" 2>&1 &
GT=$!
sleep 1
ros2 run kourobo2027_rl_nav goal_sequence --ros-args -p goals_file:="$OUT/goals.json" \
  -p output:="$OUT/events.csv" -p timeout_s:=15.0 -p pause_s:=1.0
touch "$OUT/gt.stop"
wait "$GT" || true
stop_group "$REC"
wait "$REC" 2>/dev/null || true

uvpy tools/analyze_eval.py "$OUT/events.csv" "$OUT/gt.csv" --json "$OUT/summary.json" | tee "$OUT/summary.txt"
uvpy tools/analyze_localization.py "$OUT/gt.csv" "$OUT/pose.csv" --json "$OUT/localization.json" > /dev/null
echo "results: $OUT"
