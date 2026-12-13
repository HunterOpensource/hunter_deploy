"""Update model parameters in the corresponding ROS policy configuration."""

import fcntl
from hashlib import file_digest
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROBOTS = {
    "hunter130_25dof": ("hunter130_25dof", 25),
    "hunter130_29dof": ("hunter130_29dof", 29),
    "hunter130s": ("hunter130s", 29),
}


def canonical_robot(name: str) -> str:
    return "hunter130s" if name == "hunter130s_29dof" else name


def model_sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def training_joints(xml: Path, robot: str) -> dict[str, tuple[float, float]]:
    asset, count = ROBOTS[robot]
    model = ET.parse(xml).getroot()
    if model.get("model") != asset or model.find("compiler").get("angle") != "radian":
        raise ValueError(f"Training MJCF does not match {robot}: {xml}")
    joints = {
        joint.attrib["name"]: tuple(map(float, joint.attrib["range"].split()))
        for joint in model.findall("./worldbody//joint")
        if joint.get("type", "hinge") == "hinge"
    }
    if len(joints) != count:
        raise ValueError(f"Expected {count} active joints in {xml}, got {len(joints)}")
    return joints


def write_model_section(path: Path, section: str, parameters: dict, controllers: dict | None = None) -> None:
    # Keep the other controllers, comments and launch substitutions verbatim.
    policy = Path(__file__).resolve().parents[1] / "config/policy"
    template = policy / parameters.get("robot", "hunter130_25dof/legacy") / path.name
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        original = path if path.exists() else template
        text = original.read_text()
        lines = text.splitlines(keepends=True)
        root = yaml.compose(text)
        for key, value in root.value:
            if key.value == section:
                start = key.start_mark.line
                end = value.end_mark.line + (value.end_mark.column > 0)
                while end > start and (not lines[end - 1].strip() or
                                       lines[end - 1].lstrip().startswith("#")):
                    end -= 1
                break
        else:
            raise ValueError(f"Missing {section} in {original}")
        block = yaml.safe_dump({section: {"ros__parameters": parameters}},
                               sort_keys=False, default_flow_style=None, width=110)
        updated = "".join(lines[:start]) + block + "".join(lines[end:])
        expected = yaml.safe_load(text)
        expected[section] = {"ros__parameters": parameters}
        if yaml.safe_load(updated) != expected:
            raise ValueError(f"Unable to update {section} in {original}")
        if controllers:
            for controller, values in controllers.items():
                expected[controller]["ros__parameters"].update(values)
            updated = yaml.safe_dump(expected, sort_keys=False)
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as out:
            temporary = Path(out.name)
            try:
                out.write(updated)
                os.fchmod(out.fileno(), original.stat().st_mode & 0o777)
            except BaseException:
                temporary.unlink()
                raise
        try:
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
    finally:
        os.close(directory)
