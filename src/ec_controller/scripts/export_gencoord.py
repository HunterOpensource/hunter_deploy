#!/usr/bin/env python3
"""Export a GenCoord rep_state SuperMimic policy using its recorded training configuration."""

import argparse
import json
from pathlib import Path
import re
import sys

import numpy as np
import onnx
import torch

from import_supermimic import SUFFIXES, write_reference
from model_config import ROBOTS, canonical_robot, model_sha256, training_joints, write_model_section


def read_run(path):
    from wandb.proto.wandb_internal_pb2 import Record
    from wandb.sdk.internal.datastore import DataStore

    store = DataStore()
    store.open_for_scan(str(path))
    config = {}
    while (data := store.scan_data()) is not None:
        record = Record.FromString(data)
        if record.HasField("run"):
            updates = record.run.config.update
        elif record.HasField("config"):
            updates = record.config.update
        else:
            continue
        for item in updates:
            if item.key in ("env_cfg", "runner_cfg") and not item.nested_key:
                config[item.key] = json.loads(item.value_json)
        if "env_cfg" in config and "runner_cfg" in config:
            return config
    raise ValueError(f"Missing serialized environment or runner configuration in {path}")


def robot_metadata(env, robot, assets):
    asset, count = ROBOTS[robot]
    limits = training_joints(assets / asset / "xmls" / f"{asset}.xml", robot)
    names = list(limits)
    scene_robot = env["scene"]["entities"]["robot"]
    motors = {e["target_names_expr"][0]: e for e in scene_robot["articulation"]["actuators"]}
    action = env["actions"]["joint_pos"]
    if (
        action["clip"] is not None or not action["use_default_offset"]
        or set(motors) != set(names) or set(action["scale"]) != set(names)
        or env["commands"]["motion"]["anchor_body_name"] != "pelvis"
    ):
        raise ValueError("Recorded training actions or pelvis anchor do not match this deployment")
    defaults = []
    for name in names:
        values = [v for pattern, v in scene_robot["init_state"]["joint_pos"].items()
                  if re.fullmatch(pattern, name)]
        if len(values) > 1:
            raise ValueError(f"Ambiguous initial position for {name}")
        defaults.append(float(values[0]) if values else 0.0)
    return {
        "robot": robot,
        "training_task": f"SuperMimic-GenCoord-{SUFFIXES[robot]}",
        "joint_names": names,
        "joint_count": count,
        "stand_height": float(scene_robot["init_state"]["pos"][2]),
        "stand_position": defaults,
        "kp": [float(motors[name]["stiffness"]) for name in names],
        "kd": [float(motors[name]["damping"]) for name in names],
        "action_scale": [float(action["scale"][name]) for name in names],
        "lower": [limits[name][0] for name in names],
        "upper": [limits[name][1] for name in names],
        "policy_dt": env["decimation"] * env["sim"]["mujoco"]["timestep"],
    }


def export(args):
    import onnxruntime as ort
    from supermimic.representations import (
        GOAL_FRAME_STRIDE, NUM_GOAL_FRAMES, GOAL_REL_POS_DIM, GenCoordRepresentation,
    )
    from supermimic.runners.exporter import _SingleEncoderOnnx
    from supermimic.runners.run_config import load_runner_cfg
    from supermimic.runners.supermimic_runner import build_actor
    from supermimic.tasks.task_spec import build_actor_obs_td

    config = read_run(args.wandb_file)
    cfg = load_runner_cfg(config)
    if (cfg.actor_obs, cfg.representation, cfg.history_length) != ("rep_state", "gencoord", 1):
        raise ValueError("Expected the GenCoord rep_state actor with one observation frame")
    metadata = robot_metadata(config["env_cfg"], args.robot, args.training_assets)
    if not np.isclose(metadata["policy_dt"], 0.02) or NUM_GOAL_FRAMES != 10:
        raise ValueError("Deployment requires the 50 Hz policy and ten goal frames")
    n = metadata["joint_count"]
    offset = torch.tensor(metadata["stand_position"])
    scale = torch.tensor(metadata["action_scale"])
    encoded = torch.load(args.checkpoint.with_name("world_model.pt"), map_location="cpu", weights_only=True)
    for name, value in (("action_offset", offset), ("action_scale", scale)):
        torch.testing.assert_close(encoded["dynamics"][name].reshape(-1), value, rtol=1e-6, atol=1e-7)
    rep = GenCoordRepresentation(n, offset)
    goal_width = (2 * n + 6) * NUM_GOAL_FRAMES
    # build_actor uses only the representation and its observation/action dimensions.
    from types import SimpleNamespace
    wm = SimpleNamespace(representation=rep, num_actions=n, num_goals=goal_width + GOAL_REL_POS_DIM)
    actor = build_actor(cfg, wm, "cpu").eval()
    actor.load_state_dict(torch.load(args.checkpoint, map_location="cpu", weights_only=True), strict=True)
    actor.set_slot_mix({"motion": 1.0})
    wrapper = _SingleEncoderOnnx(actor, "motion", [rep.rep_state_dim]).eval()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_reference(args.motion, args.output_dir / "motion.csv", metadata)
    model = args.output_dir / "mimic.onnx"
    torch.onnx.export(
        wrapper, torch.zeros((1, wrapper.input_size)), str(model), input_names=["obs"],
        output_names=["actions"], opset_version=18, dynamo=False, external_data=False,
    )
    onnx.checker.check_model(str(model))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    runtime = ort.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(130)
    max_error = 0.0
    with torch.inference_mode():
        for _ in range(args.verify_samples):
            sample = rng.normal(size=(1, wrapper.input_size)).astype(np.float32)
            history = torch.from_numpy(sample[:, :rep.rep_state_dim]).unsqueeze(1)
            goal = torch.from_numpy(sample[:, rep.rep_state_dim:])
            expected = actor(build_actor_obs_td({"motion": goal}, history)).numpy()
            actual = runtime.run(["actions"], {"obs": sample})[0]
            np.testing.assert_allclose(actual, expected, atol=3e-5, rtol=2e-4)
            max_error = max(max_error, float(np.max(np.abs(actual - expected))))

    metadata.update({
        "schema_version": 4,
        "model_type": "supermimic",
        "history_frames": 1,
        "input_size": rep.rep_state_dim,
        "goal_size": goal_width,
        "reference_frames": NUM_GOAL_FRAMES,
        "reference_stride": GOAL_FRAME_STRIDE,
        "training_run": args.checkpoint.parent.name,
        "checkpoint_sha256": model_sha256(args.checkpoint),
        "reference_source": args.motion.name,
        "model_sha256": model_sha256(model),
    })
    write_model_section(args.output_dir / "mimic.yaml", "mimic_model", metadata, {
        "mimic_controller": {
            "joints": metadata["joint_names"], "policy_path": model.name, "motion_path": "motion.csv",
        },
    })
    print(f"Exported {metadata['training_task']} at {model}; maximum action error {max_error:.6g}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supermimic-root", type=Path, required=True)
    parser.add_argument("--training-assets", type=Path, required=True)
    parser.add_argument("--robot", type=canonical_robot, choices=ROBOTS, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--wandb-file", type=Path, required=True)
    parser.add_argument("--motion", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--verify-samples", type=int, default=64)
    args = parser.parse_args()
    if args.verify_samples < 1:
        parser.error("--verify-samples must be positive")
    sys.path.insert(0, str(args.supermimic_root.resolve() / "src"))
    torch.set_num_threads(1)
    export(args)


if __name__ == "__main__":
    main()
