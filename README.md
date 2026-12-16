# hunter_deploy — Quick Start for the Real Robot

[简体中文](README.zh-CN.md)

Ubuntu 24.04 · default robot: Hunter130 25DoF.

## 1. Install dependencies (env_installer)

Place [env_installer](../env_installer/README.md) side by side with `hunter_deploy`, then run as a regular user in the `env_installer` directory:

```bash
bash install.sh --ros-source ustc
```

## 2. Build hunter_deploy

On arm64, first replace the libraries in `src/ec_controller/thirdparty/onnxruntime/lib` with the arm64 build of ONNX Runtime 1.28.1. Then run in `hunter_deploy`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 3. Daily startup

Before starting, verify the motor mapping, calibration, and IMU mounting angles in [control_v3.json](src/ec_description/config/control_v3.json). Check the network interface with `ip -br link`; if it is not `enp86s0`, append `interface:=<actual name>` to the controller command. For other robots, add `robot:=hunter130_29dof` or `robot:=hunter130s` together with the matching `hardware:=/path/to/control.json`.

Hunter130 25DoF ships in three hardware revisions. They share the joint order and motor mapping; the only differences are the IMU bus and which bus carries the waist yaw motor. v3 is the default; for another revision pass the matching preset (the presets change exactly those two things — calibration still has to be verified per machine):

| Revision | Preset | IMU bus | IMU baud | Waist yaw bus |
| --- | --- | --- | --- | --- |
| v1 | [control_v1.json](src/ec_description/config/control_v1.json) | bus7 | 500k (set explicitly in `adapters.extend`) | bus2 |
| v2 | [control_v2.json](src/ec_description/config/control_v2.json) | bus0 | 1M (bus0 arbitration rate, shared with the CANFD motors) | bus2 |
| v3 (default) | [control_v3.json](src/ec_description/config/control_v3.json) | bus0 | 1M | bus1 (right leg) |

On v3 the waist yaw motor is wired onto the right-leg bus: its `busId` becomes 1 while `motorId` stays 13.

```bash
# Terminal 1 — controller
source install/setup.bash
ros2 launch ec_controller real.launch.py
# For another hardware revision append: hardware:=/path/to/control_v1.json
```

```bash
# Terminal 2 — radio
source install/setup.bash
ros2 run ec_radio radio_node
```

## 4. Radio control

Switch modes in order, one at a time; releasing CH4–CH6 returns to damping mode.

1. **CH4 Ready** — keep external support until the robot reaches the ready pose.
2. **CH5 Walk** — CH2 forward/backward, CH3 lateral, CH0 turning.
3. **CH6 Tai Chi** — once standing steadily, center the sticks, then switch to CH6. The default opening of the Tai Chi routine plays once and balance recovery follows automatically.

To exit early or replay, switch back to CH5 first and wait for the robot to recover. To change the motion, see [library.json](src/ec_controller/config/policy/library.json) and append `motion:=<name>` to the controller launch command, e.g. `motion:=taichi_long`.
