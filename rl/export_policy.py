"""Copies a trained policy and the nav spec it was trained with into the ROS 2 package.

    uv run python export_policy.py --run-id kourobo_nav_v1 [--onnx results/.../KouroboNav-123.onnx] [--name kourobo_nav_v1]

Writes ros2/kourobo2027_rl_nav/models/<name>/{policy.onnx, nav_spec.json, model_info.json}.
"""
import argparse
import datetime
import glob
import hashlib
import json
import os
import re
import shutil

import onnx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPEC = os.path.join(ROOT, "Assets", "StreamingAssets", "rl_nav", "kourobo2027_nav_spec.json")
MODELS = os.path.join(ROOT, "ros2", "kourobo2027_rl_nav", "models")


def latest_onnx(run_dir):
    final = os.path.join(run_dir, "KouroboNav.onnx")
    checkpoints = glob.glob(os.path.join(run_dir, "KouroboNav", "KouroboNav-*.onnx"))
    if os.path.exists(final):
        return final
    if not checkpoints:
        raise FileNotFoundError(f"no ONNX model under {run_dir}")
    return max(checkpoints, key=lambda p: int(re.search(r"-(\d+)\.onnx$", p).group(1)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-id", required=True)
    ap.add_argument("--onnx", help="model to export (default: final model, else the latest checkpoint)")
    ap.add_argument("--name", help="model directory name (default: run id)")
    args = ap.parse_args()
    run_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", args.run_id)
    src = args.onnx or latest_onnx(run_dir)

    model = onnx.load(src)
    inputs = {i.name: [d.dim_value or d.dim_param for d in i.type.tensor_type.shape.dim] for i in model.graph.input}
    outputs = [o.name for o in model.graph.output]
    with open(SPEC, encoding="utf-8") as f:
        spec = json.load(f)
    if inputs.get("obs_0", [None])[-1] != spec["observation_size"]:
        raise ValueError(f"model input {inputs.get('obs_0')} does not match spec observation_size {spec['observation_size']}")
    if "deterministic_continuous_actions" not in outputs:
        raise ValueError(f"model outputs {outputs} lack deterministic_continuous_actions")

    out = os.path.join(MODELS, args.name or args.run_id)
    os.makedirs(out, exist_ok=True)
    shutil.copyfile(src, os.path.join(out, "policy.onnx"))
    shutil.copyfile(SPEC, os.path.join(out, "nav_spec.json"))
    with open(src, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    info = {
        "run_id": args.run_id,
        "source": os.path.relpath(src, ROOT),
        "sha256": digest,
        "exported": datetime.datetime.now().isoformat(timespec="seconds"),
        "inputs": inputs,
        "outputs": outputs,
        "behavior": "KouroboNav",
        "trainer_config": "rl/config/kourobo_nav_ppo.yaml",
    }
    with open(os.path.join(out, "model_info.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    print(f"exported {src} -> {out}")
    print(json.dumps({"inputs": inputs, "outputs": outputs}, indent=2))


if __name__ == "__main__":
    main()
