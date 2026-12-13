#!/usr/bin/env python3
"""Compare installed native policy targets with hunter_sim using its Python environment."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


def sha256(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").digest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("hunter_sim", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.hunter_sim.resolve()))
    from hunter_sim.assets import BODY_LABELS, DEFAULT_DEPLOY, DeployAssets
    from hunter_sim.policies import AmpPolicy, MimicPolicy, POLICY_DT, rotation_matrix

    root = Path(__file__).resolve().parents[3]
    bundles = root / "install/ec_controller/share/ec_controller/config/policy"
    runner = root / "build/ec_controller/policy_replay"
    clips = args.hunter_sim / "assets/dances"
    library = json.loads((clips / "library.json").read_text())
    motions = [clip["key"] for clip in library]
    if len(set(motions)) != len(library) or library != json.loads((bundles / "library.json").read_text()):
        raise ValueError("Installed clip list differs from hunter_sim")
    for robot in BODY_LABELS:
        assets = DeployAssets(DEFAULT_DEPLOY, robot)
        bundle = bundles / robot
        for name in ("amp", "mimic", "skills"):
            if sha256(assets.policy(name)) != sha256(bundle / f"{name}.onnx"):
                raise ValueError(f"Model mismatch: {robot}/{name}")
        output = subprocess.check_output([runner, bundle], text=True)
        native = {}
        for line in output.splitlines():
            body, kind, *values = line.split()
            key = values.pop(0) if kind != "amp" else ""
            native[body, kind, key] = np.asarray(values, dtype=float)

        amp = AmpPolicy(assets)
        zeros = np.zeros_like(amp.stand)
        for _ in range(5):
            target = amp.target(amp.stand, zeros, np.zeros(3), np.array([0, 0, -1]), np.array([.06, -.05, .09]))
        expected = {(robot, "amp", ""): target}
        mimic_keys = [key for body, kind, key in native if body == robot and kind == "mimic"]
        if len(mimic_keys) != 1:
            raise ValueError(f"Expected one configured Mimic motion for {robot}")
        for kind in ("mimic", "skills"):
            tracker = MimicPolicy(assets, amp.names, policy=kind)
            for key in (mimic_keys if kind == "mimic" else motions):
                with np.load(clips / robot / f"{key}.npz", allow_pickle=False) as motion:
                    positions = motion["position"]
                    velocity = np.gradient(positions, POLICY_DT, axis=0)
                    rotations = np.stack([rotation_matrix(q) for q in motion["rotation"][tracker.offsets]])
                reference = (positions[tracker.offsets], velocity[tracker.offsets], rotations)
                expected[robot, kind, key] = tracker.target(
                    reference, tracker.stand, zeros, np.eye(3), np.zeros(3), tracker.stand)
        if native.keys() != expected.keys():
            raise ValueError(f"Incomplete or unexpected native replay results for {robot}")
        for key, target in expected.items():
            np.testing.assert_allclose(native[key], target, rtol=0, atol=1e-5, err_msg=str(key))
        worst = max(np.max(np.abs(native[k] - v)) for k, v in expected.items())
        print(f"{robot}: {len(expected)} comparisons, max absolute error {worst:.3g} rad")


if __name__ == "__main__":
    main()
