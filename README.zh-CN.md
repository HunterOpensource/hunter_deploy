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

启动前核对 [control_v3.json](src/ec_description/config/control_v3.json) 的电机映射、标定和 IMU 安装角；用 `ip -br link` 确认网卡，若不是 `enp86s0`，在控制器命令末尾加 `interface:=实际网卡名`。其他机型加 `robot:=hunter130_29dof` 或 `robot:=hunter130s`，并传入对应的 `hardware:=/path/to/control.json`。

Hunter130 25DoF 有三个硬件版本，关节顺序和电机映射相同，差异只在 IMU 总线和腰 yaw 的总线归属。默认是 v3；用别的版本时改传对应预设（预设只改这两处，标定值仍需按机器核对）：

| 版本 | 预设 | IMU 总线 | IMU 波特率 | 腰 yaw 总线 |
| --- | --- | --- | --- | --- |
| v1 | [control_v1.json](src/ec_description/config/control_v1.json) | bus7 | 500k（在 `adapters.extend` 显式配置） | bus2 |
| v2 | [control_v2.json](src/ec_description/config/control_v2.json) | bus0 | 1M（bus0 仲裁段，随电机 CANFD） | bus2 |
| v3（默认） | [control_v3.json](src/ec_description/config/control_v3.json) | bus0 | 1M | bus1（右腿） |

v3 把腰 yaw 电机接在右腿总线上，`busId` 改为 1，`motorId` 仍是 13。

```bash
# 终端 1 启动控制器
source install/setup.bash
ros2 launch ec_controller real.launch.py
# 其他硬件版本追加：hardware:=/path/to/control_v1.json
```

```bash
# 终端 2 启动遥控器
source install/setup.bash
ros2 run ec_radio radio_node
```

## 4. 遥控操作

按顺序切换，每次只选一个模式；CH4–CH6 全松开回到阻尼模式。

1. **CH4 准备**　保持外部支撑，进入准备姿态。
2. **CH5 行走**　CH2 前后，CH3 横移，CH0 转向。
3. **CH6 打太极**　站稳后摇杆回中再切 CH6；默认播放一次太极拳开篇，结束后自动恢复平衡。

提前退出或重播：先切回 CH5，等机器人恢复平衡。更换动作见 [library.json](src/ec_controller/config/policy/library.json)，在控制器启动命令末尾加 `motion:=动作名`，例如 `motion:=taichi_long`。
