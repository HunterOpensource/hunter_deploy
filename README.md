# Hunter 实机快速上手

Ubuntu 24.04，默认机型 Hunter130 25DoF。所有命令都在 `hunter_deploy` 目录下用 Bash 运行。

## 1. 首次安装

将 [hunter-ubuntu24.04-installer](../hunter-ubuntu24.04-installer/README.zh-CN.md) 与 `hunter_deploy` 放在同一父目录，用普通用户运行。安装会升级系统软件包并启用 SSH。

```bash
./setup.sh --ros-source ustc
```

## 2. 日常启动

- 核对 [control.json](src/ec_description/config/control.json) 中的电机映射、标定和 IMU 安装角。
- 用 `ip -br link` 确认网卡。若不是 `enp86s0`，在控制器命令末尾加 `interface:=实际网卡名`。
- 其他机型还需指定 `robot:=hunter130_29dof` 或 `robot:=hunter130s`，并传入对应的 `hardware:=/path/to/control.json`。

```bash
# 终端 1 启动控制器
source install/setup.bash
ros2 launch ec_controller real.launch.py
```

```bash
# 终端 2 启动遥控器
source install/setup.bash
ros2 run ec_radio radio_node
```

## 3. 遥控操作

按顺序切换，每次只选一个模式。CH4–CH6 全松开回到阻尼模式。

1. **CH4 准备**　保持外部支撑，让机器人进入准备姿态。
2. **CH5 行走**　CH2 前后，CH3 横移，CH0 转向。
3. **CH6 打太极**　站稳后将摇杆回中，再切到 CH6。默认播放一次太极拳开篇，结束后自动恢复平衡。

提前退出或重播时，先切回 CH5，等机器人恢复平衡。要[更换动作](src/ec_controller/config/policy/library.json)，在控制器启动命令末尾加 `motion:=动作名`，例如 `motion:=taichi_long`。
