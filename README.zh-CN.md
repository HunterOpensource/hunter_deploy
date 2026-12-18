# hunter_deploy — Hunter 实机部署快速上手

[English](README.md)

Ubuntu 24.04 · 默认机型 Hunter130 25DoF。

## 1. 安装依赖（env_installer）

将 [env_installer](../env_installer/README.zh-CN.md) 与 `hunter_deploy` 放在同一父目录，用普通用户在 `env_installer` 目录运行：

```bash
bash install.sh --ros-source ustc
```

## 2. 编译 hunter_deploy

arm64 请先将 `src/ec_controller/thirdparty/onnxruntime/lib` 中的库换为 arm64 版 ONNX Runtime 1.28.1。然后在 `hunter_deploy` 目录运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 3. 日常启动

启动前核对所选配置的电机映射、标定和 IMU 安装角。硬件配置未指定 `imu.bus_idx` 时，IMU 默认使用 bus0。用 `ip -br link` 确认网卡，若不是 `enp86s0`，在控制器命令末尾加 `interface:=实际网卡名`。

- **Hunter130 25DoF** 默认使用 HDV3。HDV1 和 HDV2 通过 `hardware:=配置文件路径` 选择下表中的预设。
- **Hunter130S** 在命令末尾加 `robot:=hunter130s`，自动加载 [hunter130s.json](src/ec_description/config/hunter130s.json)。与 Hunter130 一样，启动时由 `ros2_control` 提供适配器类型和网卡名，换网卡只需指定 `interface:=实际网卡名`。IMU 使用 bus0，驱动按 `mount_roll_deg: -90` 补偿横滚角。
- **Hunter130 29DoF** 需同时指定 `robot:=hunter130_29dof` 和 `hardware:=对应配置文件路径`。

Hunter130 25DoF 的三个版本关节顺序和电机编号相同，区别在于 IMU 和腰 yaw 电机所在的总线。

| 版本 | 预设 | IMU 总线 | IMU 波特率 | 腰 yaw 总线 |
| --- | --- | --- | --- | --- |
| HDV1 | [hunter130_hdv1.json](src/ec_description/config/hunter130_hdv1.json) | bus7 | 500k（在 `adapters.extend` 显式配置） | bus2 |
| HDV2 | [hunter130_hdv2.json](src/ec_description/config/hunter130_hdv2.json) | bus0 | 1M（bus0 仲裁段，随电机 CANFD） | bus2 |
| HDV3（默认） | [hunter130_hdv3.json](src/ec_description/config/hunter130_hdv3.json) | bus0 | 1M | bus1（右腿） |

HDV3 把腰 yaw 电机接在右腿总线上，`busId` 改为 1，`motorId` 仍是 13。

```bash
# 终端 1 启动控制器
source install/setup.bash
ros2 launch ec_controller real.launch.py
# 从 hunter_deploy 目录启动 HDV1 时，在上面的命令末尾加 hardware:=src/ec_description/config/hunter130_hdv1.json
```

```bash
# 终端 2 启动遥控器
source install/setup.bash
ros2 run ec_radio radio_node
```

遥控器节点默认按顺序尝试打开 `/dev/serial/by-id/` 下的 `usb-1a86_USB_Serial-if00-port0` 和 `usb-1a86_USB2.0-Serial-if00-port0`。如果都打不开，节点每秒重试一次。要固定使用某个串口，可在命令末尾加 `--ros-args -p serial_port:=/dev/ttyUSB0`。运行用户需要有该串口的读写权限。

## 4. 遥控操作

按顺序切换，每次只选一个模式；CH4–CH6 全松开回到阻尼模式。

1. **CH4 准备**　保持外部支撑，进入准备姿态。
2. **CH5 行走**　CH2 前后，CH3 横移，CH0 转向。
3. **CH6 打太极**　站稳后摇杆回中再切 CH6；默认播放一次太极拳开篇，结束后自动恢复平衡。

提前退出或重播：先切回 CH5，等机器人恢复平衡。更换动作见 [library.json](src/ec_controller/config/policy/library.json)，在控制器启动命令末尾加 `motion:=动作名`，例如 `motion:=taichi_long`。
