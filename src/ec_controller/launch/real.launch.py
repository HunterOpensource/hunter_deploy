from copy import deepcopy
from hashlib import file_digest
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOTS = {
    "hunter130_25dof": ("hunter130_25dof", 25),
    "hunter130_29dof": ("hunter130_29dof", 29),
    "hunter130s": ("hunter130s", 29),
}
ROBOT_ALIASES = {"hunter130s_29dof": "hunter130s"}
DEFAULT_ROBOT = "hunter130_25dof"
DEFAULT_HARDWARE = {
    "hunter130_25dof": "hunter130_hdv3.json",
    "hunter130s": "hunter130s.json",
}


class RosParameterDumper(yaml.SafeDumper):
    def ignore_aliases(self, _data):
        # rcl does not support aliases in parameter files.
        return True


def robot_description(robot, training_assets, description_dir, hardware, interface, imu_interface, log_dir):
    asset, _ = ROBOTS[robot]
    urdf = training_assets / asset / "xmls" / f"{asset}.urdf"
    root = ET.parse(urdf).getroot()
    root.set("name", robot)
    for mesh in root.iter("mesh"):
        if "filename" in mesh.attrib:
            path = (urdf.parent / mesh.attrib["filename"]).resolve(strict=True)
            mesh.set("filename", path.as_uri())
    hardware_template = ET.fromstring(xacro.process_file(
        str(description_dir / "urdf/ros2_control.xacro"),
    ).toxml())
    root.extend(hardware_template.findall("ros2_control"))

    joints = [joint.attrib["name"] for joint in root.findall("joint")
              if joint.attrib["type"] in {"revolute", "continuous"}]
    if len(set(joints)) != len(joints) or len(joints) != ROBOTS[robot][1]:
        raise ValueError(f"{robot} description has an unexpected set of active joints")

    hardware_config = json.loads(hardware.read_text())
    motor_data = hardware_config["joints"]
    hardware_names = [joint["name"] for joint in motor_data]
    if len(hardware_names) != len(joints) or set(hardware_names) != set(joints):
        raise ValueError(f"{hardware} must map exactly the {robot} joints")
    coupled = [joint["name"] for joint in motor_data if joint["type"] == "DoubleCoupleJoint"]

    system = root.find("ros2_control[@type='system']")
    template = deepcopy(system.find("joint"))
    for joint in system.findall("joint"):
        system.remove(joint)
    for name in hardware_names:
        joint = deepcopy(template)
        joint.set("name", name)
        system.append(joint)

    system.find("hardware/param[@name='config_file']").text = str(hardware)
    system.find("hardware/param[@name='interface_name_0']").text = interface
    system.find("hardware/param[@name='log_path']").text = log_dir
    imu = root.find("ros2_control[@type='sensor']")
    imu_config = hardware_config.get("imu", {})
    imu_device = imu_interface or imu_config.get("interface_name") or interface
    imu.find("hardware/param[@name='interface_name']").text = imu_device
    for key in ("imu_idx", "slave_idx", "bus_idx"):
        if key in imu_config:
            value = imu_config[key]
            if type(value) is not int or value < 0:
                raise ValueError(f"{hardware}: imu.{key} must be a nonnegative integer")
            imu.find(f"sensor/param[@name='{key}']").text = str(value)
    if "mount_roll_deg" in imu_config:
        roll = imu_config["mount_roll_deg"]
        if type(roll) not in (int, float):
            raise ValueError(f"{hardware}: imu.mount_roll_deg must be a number in degrees")
        ET.SubElement(imu.find("sensor"), "param", name="mount_roll_deg").text = str(roll)
    return ET.tostring(root, encoding="unicode"), hardware_names, coupled


def load_policy(kind, config, robot, joints):
    data = yaml.safe_load(config.read_text())
    metadata = data[f"{kind}_model"]["ros__parameters"]
    source_robot = metadata.get("robot")
    source_robot = ROBOT_ALIASES.get(source_robot, source_robot)
    if source_robot != robot or set(metadata["joint_names"]) != set(joints) or (
        len(metadata["joint_names"]) != len(joints)
    ):
        raise ValueError(f"{config} does not describe a policy trained for {robot}")
    controller = "walk_controller" if kind == "amp" else "mimic_controller"
    params = data[controller]["ros__parameters"]
    filename = "amp.onnx" if kind == "amp" else params.get("policy_path", "mimic.onnx")
    model = (config.parent / filename).resolve(strict=True)
    if "model_sha256" in metadata:
        with model.open("rb") as stream:
            checksum = file_digest(stream, "sha256").hexdigest()
        if checksum != metadata["model_sha256"]:
            raise ValueError(f"{model} does not match its exported configuration {config}")
    params.update(policy_path=str(model), controllers_file=str(config))
    return data, metadata


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    selected_robot = arg("robot")
    robot = ROBOT_ALIASES.get(selected_robot, selected_robot)
    namespace = arg("namespace").strip("/")
    if namespace and not re.fullmatch(r"[A-Za-z_][\w]*(/[A-Za-z_][\w]*)*", namespace, flags=re.ASCII):
        raise ValueError(f"Invalid ROS namespace: {namespace}")
    interface = arg("interface").strip()
    if not interface:
        raise ValueError("Specify the EtherCAT network interface with interface:=<name>")
    node_prefix = f"/{namespace}/" if namespace else "/"
    frame_prefix = f"{namespace}/" if namespace else ""
    description_dir = Path(get_package_share_directory("ec_description"))
    share = Path(get_package_share_directory("ec_controller"))
    policy = share / "config/policy"
    bundle = policy / robot
    if not bundle.is_dir() and selected_robot != robot:
        bundle = policy / selected_robot
    assets = (Path(arg("training_assets")).expanduser().resolve(strict=True)
              if arg("training_assets") else description_dir / "robots")
    if arg("hardware"):
        hardware = Path(arg("hardware")).expanduser().resolve(strict=True)
    elif robot in DEFAULT_HARDWARE:
        hardware = description_dir / "config" / DEFAULT_HARDWARE[robot]
    else:
        raise ValueError(f"{robot} requires its real motor mapping via hardware:=...")
    configured_log_dir = arg("log_dir")
    log_dir = (Path(configured_log_dir).expanduser().resolve() if configured_log_dir
               else Path.home() / "log" / "hunter130" / namespace)
    description, joints, coupled = robot_description(
        robot, assets, description_dir, hardware, interface, arg("imu_interface"), str(log_dir),
    )

    amp_config = (Path(arg("amp_config")).expanduser().resolve(strict=True)
                  if arg("amp_config") else bundle / "amp.yaml")
    if not amp_config.is_file():
        raise ValueError(f"{robot} requires amp_config from a matching AMP export")
    amp, amp_model = load_policy("amp", amp_config, robot, joints)

    mimic_config = Path(arg("mimic_config")).expanduser().resolve(strict=True) if arg("mimic_config") else None
    if mimic_config is None and not arg("amp_config"):
        mimic_config = next((bundle / name for name in ("skills.yaml", "mimic.yaml")
                             if (bundle / name).is_file()), None)
    if arg("motion") and mimic_config is None:
        raise ValueError("motion requires a Mimic policy")
    mimic = None
    if mimic_config is not None:
        mimic, mimic_model = load_policy("mimic", mimic_config, robot, joints)
        if mimic_model.get("schema_version") != 3:
            raise ValueError(f"{mimic_config} must describe a proprio policy (schema_version 3)")
        params = mimic["mimic_controller"]["ros__parameters"]
        default_motion = mimic_config.parent / params["motion_path"]
        motion = arg("motion")
        library = {clip["key"]: clip for clip in json.loads((policy / "library.json").read_text())}
        motion_path = (bundle / "motions" / f"{motion}.csv" if motion in library
                       else Path(motion).expanduser() if motion else default_motion)
        params["motion_path"] = str(motion_path.resolve(strict=True))
        if motion in library:
            params["returns_to_idle"] = library[motion].get("returns_to_idle", False)

    common = yaml.safe_load((share / "config/controllers.yaml").read_text())
    common["controller_switcher"]["ros__parameters"].update(controller_manager_ns=node_prefix + "controller_manager")
    parameters = {}
    for name in ("default", "stand"):
        parameters.update(yaml.safe_load((policy / f"{name}.yaml").read_text()))
    default_params = parameters["default_controller"]["ros__parameters"]
    default_params.update(default_pos=[0.0] * len(joints), default_kp=[0.0] * len(joints), default_kd=[0.5] * len(joints))
    stand = parameters["stand_controller"]["ros__parameters"]
    stand_position = amp_model.get("stand_position")
    if stand_position is None:
        stand_position = {name: amp_model["joints"][name]["default_position"] for name in joints}
    elif not isinstance(stand_position, dict) or set(stand_position) != set(joints):
        raise ValueError(f"{amp_config}: stand_position must map exactly the {robot} joints")
    stand["stand_pos"] = [float(stand_position[name]) for name in joints]
    for field, key in (("stand_kp", "kp"), ("stand_kd", "kd")):
        stand[field] = [float(amp_model["joints"][name][key]) for name in joints]
    parameters["walk_controller"] = amp["walk_controller"]
    if mimic is not None:
        parameters["mimic_controller"] = mimic["mimic_controller"]

    # Controllers use their own FQNs when controller_manager applies --param-file.
    for name, entry in parameters.items():
        data = entry["ros__parameters"]
        data.update(joints=joints, coupled_joints=coupled)
        if name in ("walk_controller", "mimic_controller") and (
            configured_log_dir or namespace or "log_dir" not in data
        ):
            data["log_dir"] = str(log_dir)
    available = list(parameters)
    if mimic is None:
        common["controller_manager"]["ros__parameters"].pop("mimic_controller")
    common["controller_switcher"]["ros__parameters"]["available_modes"] = available
    common.update(parameters)

    temporary = TemporaryDirectory(prefix="hunter-deploy-")
    config_file = Path(temporary.name) / "controllers.yaml"
    config_file.write_text(yaml.dump(
        {node_prefix + name: params for name, params in common.items()}, Dumper=RosParameterDumper,
    ))
    robot_param = {"robot_description": description}
    controller_manager = node_prefix + "controller_manager"
    control = Node(
        package="controller_manager", executable="ros2_control_node", namespace=namespace,
        parameters=[robot_param, str(config_file)],
        remappings=[("~/robot_description", node_prefix + "robot_description")], output="both",
    )
    state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace=namespace,
        parameters=[robot_param, {"frame_prefix": frame_prefix}], output="screen",
    )
    switcher = Node(
        package="ec_controller", executable="controller_switcher_node", namespace=namespace,
        name="controller_switcher", parameters=[str(config_file)], output="screen",
    )

    def spawn(name):
        args = [name, "--controller-manager", controller_manager, "--param-file", str(config_file)]
        if name not in {"joint_state_broadcaster", "default_controller"}:
            args.append("--inactive")
        return Node(package="controller_manager", executable="spawner", namespace=namespace,
                    arguments=args, output="screen")

    spawns = [spawn(name) for name in ("joint_state_broadcaster", *available)]

    def after_spawn(following):
        def handler(event, _context):
            if event.returncode:
                return [EmitEvent(event=Shutdown(reason=f"Controller spawner exited with {event.returncode}"))]
            return [following]
        return handler

    handlers = [RegisterEventHandler(OnProcessStart(target_action=control, on_start=[spawns[0]]))]
    for current, following in zip(spawns, [*spawns[1:], switcher]):
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=current, on_exit=after_spawn(following))))
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())]))
    return [cleanup, *handlers, control, state_publisher]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot", default_value=DEFAULT_ROBOT, choices=[*ROBOTS, *ROBOT_ALIASES],
        ),
        DeclareLaunchArgument("namespace", default_value="", description="ROS namespace for this robot"),
        DeclareLaunchArgument("training_assets", default_value="", description="Override the bundled training robot assets"),
        DeclareLaunchArgument("hardware", default_value="", description="Path to the calibrated hardware JSON file"),
        DeclareLaunchArgument("interface", default_value="enp86s0", description="Joint EtherCAT interface"),
        DeclareLaunchArgument("imu_interface", default_value="", description="IMU EtherCAT interface (defaults to interface)"),
        DeclareLaunchArgument("log_dir", default_value="", description="Hardware and controller log directory (defaults to ~/log/hunter130)"),
        DeclareLaunchArgument("amp_config", default_value="", description="amp.yaml exported from a training run"),
        DeclareLaunchArgument("mimic_config", default_value="", description="SuperMimic configuration (mimic.yaml or skills.yaml)"),
        DeclareLaunchArgument("motion", default_value="", description="Bundled clip key (e.g. taichi_1) or 50 Hz CSV path"),
        OpaqueFunction(function=launch_setup),
    ])
