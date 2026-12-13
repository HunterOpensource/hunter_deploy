#!/usr/bin/env python3
"""Prepare a deployment bundle from SuperMimic's proprioceptive policy_motion.onnx."""

import argparse
from pathlib import Path
import shutil
import sys

import numpy as np
import onnx

from model_config import ROBOTS, canonical_robot, model_sha256, training_joints, write_model_section


SUFFIXES = {
    "hunter130_25dof": "Hunter130-25DoF",
    "hunter130_29dof": "Hunter130-29DoF",
    "hunter130s": "Hunter130S",
}
OBSERVATIONS = ["projected_gravity", "base_ang_vel", "joint_pos", "joint_vel", "actions"]


def metadata_from_training(onnx_path, robot, representation):
    import supermimic.tasks  # noqa: F401
    from mjlab.tasks.registry import load_env_cfg
    from supermimic.representations import GOAL_FRAME_STRIDE, NUM_GOAL_FRAMES

    task_id = f"SuperMimic-{representation}-{SUFFIXES[robot]}"
    env = load_env_cfg(task_id)
    entity = env.scene.entities["robot"].build()
    model = entity.compile()
    asset, count = ROBOTS[robot]
    from mjlab.asset_zoo import robots
    xml = Path(robots.__file__).parent / asset / "xmls" / (asset + ".xml")
    active = training_joints(xml, robot)
    names = list(entity.joint_names)
    if names != list(active) or model.nu != count:
        raise ValueError(f"Training asset did not produce the expected {robot} joints")

    action = env.actions["joint_pos"]
    if action.clip is not None or not action.use_default_offset or not isinstance(action.scale, dict):
        raise ValueError("Expected unclipped default-offset joint actions")
    actor = env.observations["actor"]
    if list(actor.terms) != OBSERVATIONS or any(
        term.scale is not None or term.clip is not None for term in actor.terms.values()
    ):
        raise ValueError("Unsupported SuperMimic training observation terms")
    if env.commands["motion"].anchor_body_name != "pelvis":
        raise ValueError("Expected the training reference to be anchored at the pelvis")
    dt = env.sim.mujoco.timestep * env.decimation
    if not np.isclose(dt, 0.02) or NUM_GOAL_FRAMES != 10:
        raise ValueError("Controller requires a 50 Hz training policy with 10 goal frames")

    key = model.key("init_state").qpos
    actuator_by_joint = {int(joint_id): i for i, (joint_id, _) in enumerate(model.actuator_trnid)}
    joints = [model.joint(name) for name in names]
    ids = [actuator_by_joint[joint.id] for joint in joints]
    kp = model.actuator_gainprm[ids, 0].tolist()
    kd = (-model.actuator_biasprm[ids, 2]).tolist()
    defaults = [float(key[joint.qposadr[0]]) for joint in joints]
    scales = [float(action.scale[name]) for name in names]

    graph = onnx.load(onnx_path, load_external_data=False)
    embedded = {item.key: item.value for item in graph.metadata_props}
    # Older exports used the training default. Newer runs can override it.
    reference_stride = int(embedded.get("goal_frame_stride", GOAL_FRAME_STRIDE))
    if reference_stride < 1:
        raise ValueError("Expected a positive SuperMimic goal_frame_stride")
    if (embedded.get("joint_names", "").split(",") != names or
        embedded.get("observation_names", "").split(",") != [*OBSERVATIONS, "command", "motion_anchor_ori_b"] or
        embedded.get("anchor_body_name") != "pelvis"):
        raise ValueError("ONNX metadata does not match the selected proprioceptive motion task")
    if robot == "hunter130_25dof":
        body_names = embedded.get("body_names", "").split(",")
        if body_names != list(env.commands["motion"].body_names):
            raise ValueError("Export a SuperMimic policy trained with the factory Hunter130 25DoF model")
    for field, values in (
        ("joint_stiffness", kp), ("joint_damping", kd),
        ("default_joint_pos", defaults), ("action_scale", scales),
    ):
        # mjlab serializes the ONNX metadata to three decimal places.
        embedded_values = np.asarray(embedded[field].split(","), dtype=float)
        if embedded_values.shape != (count,) or not np.allclose(embedded_values, values, atol=5.01e-4, rtol=0):
            raise ValueError(f"ONNX {field} differs from the {task_id} training configuration")
    histories = [int(float(value)) for value in embedded["observation_history_lengths"].split(",")]
    history = histories[0]
    if history < 1 or histories != [history] * len(OBSERVATIONS) + [1, 1]:
        raise ValueError("Unsupported ONNX training history layout")

    def width(value):
        tensor = value.type.tensor_type
        dims = tensor.shape.dim
        if tensor.elem_type != onnx.TensorProto.FLOAT or len(dims) != 2 or dims[0].dim_value != 1:
            raise ValueError(f"Expected a float32 batch-one ONNX tensor: {value.name}")
        return dims[1].dim_value

    inputs = {value.name: width(value) for value in graph.graph.input}
    outputs = {value.name: value for value in graph.graph.output}
    input_size = (6 + 3 * count) * history
    goal_size = (2 * count + 6) * NUM_GOAL_FRAMES
    expected = {"obs": input_size + goal_size}
    if inputs not in (expected, {**expected, "time_step": 1}) or width(outputs["actions"]) != count:
        raise ValueError("ONNX input and action dimensions do not match training")

    return {
        "schema_version": 3,
        "model_type": "supermimic",
        "robot": robot,
        "training_task": task_id,
        "joint_names": names,
        "joint_count": count,
        "kp": kp,
        "kd": kd,
        "stand_position": defaults,
        "stand_height": float(key[2]),
        "lower": [float(joint.range[0]) for joint in joints],
        "upper": [float(joint.range[1]) for joint in joints],
        "action_scale": scales,
        "policy_dt": float(dt),
        "history_frames": history,
        "input_size": input_size,
        "goal_size": goal_size,
        "reference_frames": NUM_GOAL_FRAMES,
        "reference_stride": reference_stride,
    }


def write_reference(source, destination, config):
    fields = {
        "root_pos_w": ["root_tx", "root_ty", "root_tz"],
        "root_quat_w": ["root_qw", "root_qx", "root_qy", "root_qz"],
        "joint_pos": config["joint_names"],
        "joint_vel": [f"velocity_{name}" for name in config["joint_names"]],
        "root_lin_vel_w": ["root_vx", "root_vy", "root_vz"],
        "root_ang_vel_w": ["root_wx", "root_wy", "root_wz"],
    }
    with np.load(source, allow_pickle=False) as motion:
        if motion["joint_names"].tolist() != config["joint_names"] or not np.isclose(
            motion["fps"].item() * config["policy_dt"], 1.0
        ):
            raise ValueError("Motion NPZ must have the training joint order and policy frame rate")
        n = len(motion["joint_pos"])
        columns = [np.arange(n) * config["policy_dt"]]
        for field, names in fields.items():
            values = motion[field]
            if values.shape != (n, len(names)) or not np.isfinite(values).all():
                raise ValueError(f"Invalid training motion field {field}")
            columns.append(values)
        if n < 2 or not np.allclose(np.linalg.norm(motion["root_quat_w"], axis=1), 1, atol=1e-3):
            raise ValueError("Expected at least two motion frames with unit quaternions")
        if np.any(motion["joint_pos"] < np.asarray(config["lower"]) - 1e-5) or np.any(
            motion["joint_pos"] > np.asarray(config["upper"]) + 1e-5
        ):
            raise ValueError("Training motion contains joint positions outside the robot limits")
        np.savetxt(
            destination, np.column_stack(columns), fmt="%.10g", delimiter=",",
            header=",".join(["time", *(name for names in fields.values() for name in names)]),
            comments="",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supermimic-root", type=Path, required=True)
    parser.add_argument("--robot", type=canonical_robot, choices=ROBOTS, required=True)
    parser.add_argument("--representation", choices=("GenCoord", "MaxCoord"), default="GenCoord")
    parser.add_argument("--policy", type=Path, required=True, help="Training export policy_motion.onnx")
    parser.add_argument("--motion", type=Path, required=True, help="50 Hz training reference NPZ")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.supermimic_root.resolve() / "src"))
    config = metadata_from_training(args.policy, args.robot, args.representation)
    # Keep all three files together so the bundle is portable to the robot computer.
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_reference(args.motion, args.output_dir / "motion.csv", config)
    model = args.output_dir / "mimic.onnx"
    if model.resolve() != args.policy.resolve():
        shutil.copyfile(args.policy, model)
    config["model_sha256"] = model_sha256(model)
    write_model_section(args.output_dir / "mimic.yaml", "mimic_model", config, {
        "mimic_controller": {
            "joints": config["joint_names"], "policy_path": model.name, "motion_path": "motion.csv",
        },
    })
    print(f"Prepared {config['training_task']} bundle in {args.output_dir}")


if __name__ == "__main__":
    main()
