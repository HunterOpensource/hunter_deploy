#!/usr/bin/env python3
"""Sync the three body policies, MJCFs and 50 Hz clip library from hunter_sim."""

import argparse
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation
import yaml

from model_config import ROBOTS, model_sha256, training_joints

SRC = Path(__file__).resolve().parents[2]
POLICY = Path("ec_controller/config/policy")
ROBOTS_DIR = Path("ec_description/robots")
DT = 0.02
DEFAULT_MOTION = "taichi_1"


def export_motion(path, output, model, clip):
    names = model["joint_names"]
    with np.load(path, allow_pickle=False) as data:
        if data["joint_names"].tolist() != names:
            raise ValueError(f"Unexpected joint order in {path}")
        pos, quat, xyz = (data[k] for k in ("position", "rotation", "translation"))
    n = round((clip["source_frames"] - 1) / clip["source_fps"] / DT) + 1
    if (pos.shape != (n, len(names)) or xyz.shape != (n, 3) or quat.shape != (n, 4)
            or not np.allclose(np.linalg.norm(quat, axis=1), 1, atol=1e-4)
            or np.any(pos < np.array(model["lower"]) - 1e-5)
            or np.any(pos > np.array(model["upper"]) + 1e-5)):
        raise ValueError(f"Invalid reference for {path}")
    rot = Rotation.from_quat(quat[:, [1, 2, 3, 0]])
    omega = (rot[1:] * rot[:-1].inv()).as_rotvec() / DT
    angular = np.vstack((omega[0], (omega[1:] + omega[:-1]) / 2, omega[-1]))
    values = np.column_stack((np.arange(n) * DT, xyz, quat, pos, np.gradient(pos, DT, axis=0),
                              np.gradient(xyz, DT, axis=0), angular))
    if not np.isfinite(values).all():
        raise ValueError(f"Non-finite reference in {path}")
    header = ["time", "root_tx", "root_ty", "root_tz", "root_qw", "root_qx", "root_qy", "root_qz",
              *names, *("velocity_" + j for j in names), "root_vx", "root_vy", "root_vz",
              "root_wx", "root_wy", "root_wz"]
    np.savetxt(output, values, fmt="%.10g", delimiter=",", header=",".join(header), comments="")


def import_policy(source, output, robot, kind, names):
    amp = kind == "amp"
    template = "amp" if amp else "mimic"
    data = yaml.safe_load((SRC / POLICY / robot / f"{template}.yaml").read_text())
    model = data[f"{template}_model"]["ros__parameters"]
    params = data["walk_controller" if amp else "mimic_controller"]["ros__parameters"]
    path = source / POLICY / robot / f"{kind}.onnx"
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
    meta = session.get_modelmeta().custom_metadata_map
    n = len(names)
    width = 4 * (9 + 3 * n) if amp else 6 + 3 * n + 10 * (2 * n + 6)
    (inp,), (out,) = session.get_inputs(), session.get_outputs()
    if (meta["robot"] != robot or meta["joint_names"].split(",") != names
            or model["joint_names"] != names or float(meta["policy_dt"]) != DT
            or inp.name != "obs" or out.name != "actions" or inp.shape[1:] != [width]
            or out.shape[1:] != [n] or inp.type != "tensor(float)" or out.type != inp.type):
        raise ValueError(f"Unsupported policy contract in {path}")
    params.update(joints=names, policy_path=path.name)
    model.update(model_sha256=model_sha256(path), training_run=meta["run_path"])
    if amp:
        if ("clip_actions" in meta or meta["observation_names"] !=
                "base_ang_vel,projected_gravity,command,joint_pos,joint_vel,actions"):
            raise ValueError(f"Unsupported AMP observations or clipping in {path}")
        model.pop("stand_position", None)
        model.pop("checkpoint_sha256", None)  # Only the source ONNX hash is available.
        model.update(training_run=Path(meta["run_path"]).parent.name,
                     training_checkpoint=Path(meta["run_path"]).name,
                     source_sha256=meta["source_sha256"], history_length=4,
                     frame_size=9 + 3 * n, input_shape=[1, width], output_shape=[1, n],
                     policy_period_s=DT, policy_frequency_hz=50)
    else:
        if (meta["requires_odometry"] != "false" or meta["reference_source"] != "external"
                or meta["anchor_body_name"] != "pelvis" or int(meta["reference_frames"]) != 10
                or int(meta["reference_stride"]) != 2
                or list(map(float, meta["goal_frame_offsets"].split(","))) != list(range(0, 20, 2))
                or meta["observation_names"] !=
                "projected_gravity,base_ang_vel,joint_pos,joint_vel,actions,command,motion_anchor_ori_b"):
            raise ValueError(f"Unexpected SuperMimic reference format in {path}")
        params.update(motion_path=f"motions/{DEFAULT_MOTION}.csv", stand_before_duration=0.0,
                      activation_duration=0.0, preparation_duration=1.0, return_duration=1.2)
        model.update(training_steps=int(meta["checkpoint_step"]), checkpoint_sha256=meta["actor_sha256"],
                     stand_height=float(meta["stand_height"]), reference_source=f"{DEFAULT_MOTION}.npz",
                     policy_dt=DT, history_frames=1, reference_frames=10, reference_stride=2,
                     input_size=6 + 3 * n, goal_size=10 * (2 * n + 6))
    for key, field in (("default_joint_pos", "default_position" if amp else "stand_position"),
                       ("joint_stiffness", "kp"), ("joint_damping", "kd"), ("action_scale", "action_scale")):
        vector = list(map(float, meta[key].split(",")))
        if len(vector) != n or not np.isfinite(vector).all() or (field in ("kp", "action_scale") and min(vector) <= 0):
            raise ValueError(f"Invalid {key} in {path}")
        if amp:
            for name, value in zip(names, vector):
                model["joints"][name][field] = value
        else:
            model[field] = vector
    shutil.copyfile(path, output / path.name)
    (output / f"{kind}.yaml").write_text(yaml.safe_dump(data, sort_keys=False, default_flow_style=None, width=110))
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("hunter_sim", type=Path)
    assets = parser.parse_args().hunter_sim.resolve() / "assets"
    source = assets / "hunter_deploy/src"
    dances = assets / "dances"
    library = json.loads((dances / "library.json").read_text())
    clips = {clip["key"]: clip for clip in library}
    if len(clips) != len(library):
        raise ValueError("Duplicate motion names in library")
    if DEFAULT_MOTION not in clips:
        raise ValueError(f"Missing default motion {DEFAULT_MOTION} in {dances}")
    with tempfile.TemporaryDirectory(dir=SRC.parent) as tmp:
        stage = Path(tmp)
        for robot in ROBOTS:
            xmls = ROBOTS_DIR / robot / "xmls"
            shutil.copytree(source / xmls, stage / xmls)
            joints = training_joints(stage / xmls / f"{robot}.xml", robot)
            if set(joints) != set(json.loads((stage / xmls / "motors.json").read_text())):
                raise ValueError(f"Motor list differs from MJCF for {robot}")
            output = stage / POLICY / robot
            (output / "motions").mkdir(parents=True)
            for kind in ("amp", "mimic", "skills"):
                model = import_policy(source, output, robot, kind, list(joints))
                if kind != "amp" and not np.allclose(list(joints.values()), np.array([model["lower"], model["upper"]]).T):
                    raise ValueError(f"Joint limits differ from MJCF for {robot}")
            for key, clip in clips.items():
                source_motion = dances / robot / f"{key}.npz"
                export_motion(source_motion, output / "motions" / f"{key}.csv", model, clip)
            print(f"{robot}: AMP, Mimic, Skills, {len(clips)} clips")
        shutil.copyfile(dances / "library.json", stage / POLICY / "library.json")
        for path in stage.rglob("*"):
            if path.is_file():
                dest = SRC / path.relative_to(stage)
                dest.parent.mkdir(parents=True, exist_ok=True)
                if not dest.exists() or model_sha256(path) != model_sha256(dest):
                    path.replace(dest)


if __name__ == "__main__":
    main()
