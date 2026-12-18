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

Before starting, verify the motor mapping, calibration, and IMU mounting angles for the selected configuration. The IMU defaults to bus0 if the hardware configuration omits `imu.bus_idx`. Check the network interface with `ip -br link`. If it differs from `enp86s0`, append `interface:=<actual name>` to the controller command.

- **Hunter130 25DoF** defaults to HDV3. For HDV1 or HDV2, select the matching preset below with `hardware:=<path>`.
- **Hunter130S** loads [hunter130s.json](src/ec_description/config/hunter130s.json) automatically with `robot:=hunter130s`. The joint adapter in this file uses a fixed `enp86s0` interface. If you change interfaces, also update `adapters[0].name`. The IMU uses bus0 and has the same mounting orientation as the Hunter130. The driver applies a −90° roll correction (`mount_roll_deg: -90`).
- **Hunter130 29DoF** requires both `robot:=hunter130_29dof` and `hardware:=<path>` pointing to its motor mapping.

The three Hunter130 25DoF revisions share the same joint order and motor IDs. They differ in which buses carry the IMU and waist yaw motor.

| Revision | Preset | IMU bus | IMU baud | Waist yaw bus |
| --- | --- | --- | --- | --- |
| HDV1 | [hunter130_hdv1.json](src/ec_description/config/hunter130_hdv1.json) | bus7 | 500k (set explicitly in `adapters.extend`) | bus2 |
| HDV2 | [hunter130_hdv2.json](src/ec_description/config/hunter130_hdv2.json) | bus0 | 1M (bus0 arbitration rate, shared with the CANFD motors) | bus2 |
| HDV3 (default) | [hunter130_hdv3.json](src/ec_description/config/hunter130_hdv3.json) | bus0 | 1M | bus1 (right leg) |

On HDV3 the waist yaw motor uses the right-leg bus with `busId` 1 and the same `motorId` 13.

```bash
# Terminal 1 — controller
source install/setup.bash
ros2 launch ec_controller real.launch.py
# For HDV1, run from hunter_deploy and append hardware:=src/ec_description/config/hunter130_hdv1.json
```

```bash
# Terminal 2 — radio
source install/setup.bash
ros2 run ec_radio radio_node
```

By default, the radio node tries `usb-1a86_USB_Serial-if00-port0` followed by `usb-1a86_USB2.0-Serial-if00-port0` under `/dev/serial/by-id/`. If neither opens, it retries every second. To use only one port, append `--ros-args -p serial_port:=/dev/ttyUSB0`. The user running the node needs read and write access to the port.

## 4. Radio control

Switch modes in order, one at a time; releasing CH4–CH6 returns to damping mode.

1. **CH4 Ready** — keep external support until the robot reaches the ready pose.
2. **CH5 Walk** — CH2 forward/backward, CH3 lateral, CH0 turning.
3. **CH6 Tai Chi** — once standing steadily, center the sticks, then switch to CH6. The default opening of the Tai Chi routine plays once and balance recovery follows automatically.

To exit early or replay, switch back to CH5 first and wait for the robot to recover. To change the motion, see [library.json](src/ec_controller/config/policy/library.json) and append `motion:=<name>` to the controller launch command, e.g. `motion:=taichi_long`.
