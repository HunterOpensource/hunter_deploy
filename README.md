# Hunter 系列实机部署

支持 **Hunter130 25DoF、Hunter130 29DoF 和 Hunter130S**。适用于已安装 **Ubuntu 24.04 和 ROS 2 Jazzy Desktop** 的 amd64 机器人电脑。仓库内置训练用的 URDF、MJCF 和网格、三种机型的 AMP 与 GenCoord SuperMimic 策略，以及 x86_64 版 ONNX Runtime 1.28.1。使用 ARM64 时，需要换用对应架构的 Encos 安装包和 ONNX Runtime。

首次部署按下面的顺序安装依赖、配置硬件并编译。之后日常使用可直接从[启动实机](#启动实机)开始。所有命令均在仓库根目录的 Bash 终端执行。

## 首次部署

### 1. 安装 Encos 驱动和关节 SDK

关节 SDK 和硬件驱动用于编译及运行硬件插件，`emcli` 用于设备检查和调试。将以下三个 amd64 安装包下载到同一个目录。 [仓库 Releases](https://github.com/HunterOpensource/hunter_deploy/releases)

| 安装包                         | 版本  | 额外依赖                                                |
| ------------------------------ | ----- | ------------------------------------------------------- |
| `libencosdriver` · 硬件驱动 | 4.3.3 | `libsystemd0`、`polkitd` |
| `jointsdk` · 关节 SDK       | 1.5.9 | `libeigen3-dev` ≥ 3.3.4、`libencosdriver` ≥ 4.0.0 |
| `emcli` · 命令行工具        | 2.1.7 | `libcap2-bin` |

硬件插件已经按这组 SDK 适配了关节的 `PVTControlMode`、抱闸生命周期、JSON 适配器扩展和反馈生命周期接口。

输入安装包所在目录的绝对路径，再将三个 `.deb` 和开发库一起交给 APT。

```bash
read -r -p 'Encos 安装包目录 ' encos_dir
sudo apt update
sudo apt install -y \
  libeigen3-dev libcap-dev libcap2-bin \
  "$encos_dir/libencosdriver_4.3.3_linux-glibc2.28_amd64.deb" \
  "$encos_dir/jointsdk_1.5.9_linux-glibc2.28_amd64.deb" \
  "$encos_dir/emcli_2.1.7_linux_amd64.deb"
```

确认三项状态均为 `installed`。

```bash
dpkg-query -W -f='${Package} ${Version} ${db:Status-Status}\n' libencosdriver jointsdk emcli
```

### 2. 安装额外的 ROS 2 包和构建工具

在 Ubuntu 24.04 的 ROS 2 Jazzy Desktop 环境中，补齐 colcon、YAML 与 JSON 开发库，以及控制器、机器人描述、里程计消息和遥控器串口相关的 ROS 2 包。

```bash
sudo apt install -y \
  build-essential python3-colcon-common-extensions nlohmann-json3-dev \
  libyaml-cpp-dev python3-yaml \
  ros-jazzy-controller-manager ros-jazzy-joint-state-broadcaster ros-jazzy-ros2controlcli \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-nav-msgs \
  ros-jazzy-serial-driver ros-jazzy-asio-cmake-module
```

### 3. 核对实机配置

| 项目          | 核对内容                                                                                                                                   | 文件                                                                                                                                                                          |
| ------------- | ------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| EtherCAT 网卡 | 默认使用本机的 `enp86s0`。更换电脑或网卡时，用 `ip -br link` 确认并通过 `interface:=` 覆盖。IMU 默认共用该接口，可通过 `imu_interface:=` 或硬件 JSON 单独指定。 | [real.launch.py](src/ec_controller/launch/real.launch.py) |
| IMU CAN 总线 | 波特率为 `500000` bit/s，默认使用 EtherCAT 从站 0 的 CAN 总线 7。 | [ros2_control.xacro](src/ec_description/urdf/ros2_control.xacro) |
| IMU 安装角 | 随附的 Hunter130 25DoF 实机配置将 `imu.mount_roll_deg` 设为 `-90`，把姿态、角速度和加速度转换到骨盆坐标系。 | [control.json](src/ec_description/config/control.json) |
| 遥控器串口 | 默认使用本机的 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`（当前对应 `/dev/ttyUSB0`），波特率 `115200`。可通过 `serial_port` 和 `baud_rate` 覆盖。 | [radio_node.cpp](src/ec_radio/src/radio_node.cpp) |
| 关节映射      | 对照实机核对总线、电机 ID、转动方向和标定参数。仓库内的映射对应 Hunter130 25DoF，其他型号使用各自实机标定的映射。                           | [control.json](src/ec_description/config/control.json)                                                                                                                         |
| 日志目录      | 默认写入运行账号的 `~/log/hunter130`。启用命名空间时按命名空间分目录，使用 `log_dir:=` 可同时指定硬件和策略日志目录。 | [real.launch.py](src/ec_controller/launch/real.launch.py) |

### 4. 编译工作空间

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
```

编译完成后会生成 `install/setup.bash`。每个用于启动或查看状态的新终端都要加载它。

## 启动实机

### 使用随附的策略

在第一个终端启动控制器。启动完成后，机器人进入 Default 阻尼模式。

```bash
source install/setup.bash
ros2 launch ec_controller real.launch.py
```

启动时按 `robot` 加载对应的 AMP 和 GenCoord SuperMimic。三套 SuperMimic 都来自完成 100,000 步训练后的最终权重，CH6 默认播放各自训练中的 `dance1_subject1`。

| `robot` | SuperMimic 训练目录名 | AMP 检查点 |
| --- | --- | --- |
| `hunter130_25dof` | [2026-12-01_11-09-33](src/ec_controller/config/policy/hunter130_25dof/mimic.yaml) | [model_40000.pt](src/ec_controller/config/policy/hunter130_25dof/amp.yaml) |
| `hunter130_29dof` | [2026-12-01_11-09-58](src/ec_controller/config/policy/hunter130_29dof/mimic.yaml) | [model_40000.pt](src/ec_controller/config/policy/hunter130_29dof/amp.yaml) |
| `hunter130s` | [2026-12-01_11-09-23](src/ec_controller/config/policy/hunter130s/mimic.yaml) | [model_40000.pt](src/ec_controller/config/policy/hunter130s/amp.yaml) |

Hunter130 25DoF 使用原厂模型和 STL，Hunter130 29DoF 在 Hunter130 的左右肘关节处接入 Hunter130S 小臂。 [Hunter130 25DoF](src/ec_description/robots/hunter130_25dof) · [Hunter130 29DoF](src/ec_description/robots/hunter130_29dof)

GenCoord Mimic 通过 `nav_msgs/msg/Odometry` 读取骨盆状态。`pose.pose.position.z` 是骨盆离地高度，`twist.twist.linear` 是骨盆坐标系线速度。IMU 提供姿态和角速度。话题默认为 `odom`，父坐标系默认为 `odom`，子坐标系默认为 `pelvis`（启用命名空间时为 `<namespace>/pelvis`）。启动参数 `odometry`、`odometry_frame` 和 `odometry_child_frame` 可覆盖默认值。切入 CH6 需要有效里程计。运行中里程计超过 150 ms 未更新时，Mimic 切入阻尼故障状态。

### 部署训练产物

| 机型 | `robot` | AMP 任务前缀 | SuperMimic 任务后缀 |
| --- | --- | --- | --- |
| Hunter130 25DoF | `hunter130_25dof` | `Hunter130-25DoF-AMP` | `Hunter130-25DoF` |
| Hunter130 29DoF | `hunter130_29dof` | `Hunter130-29DoF-AMP` | `Hunter130-29DoF` |
| Hunter130S | `hunter130s` | `Hunter130S-AMP` | `Hunter130S` |

在训练机器上，用 AMP 的 Python 环境运行导出脚本。导出器从检查点旁的 `params/env.yaml`、`params/agent.yaml` 和训练 MJCF 加载关节顺序、默认姿态、PD 增益、动作缩放和观察历史。示例假定本仓库与 `amp` 处于同一级目录，AMP 环境中已安装 `onnx` 和 `onnxruntime`。

```bash
../amp/.venv/bin/python src/ec_controller/scripts/export_amp.py \
  --training-root ../amp \
  --checkpoint /path/to/amp-run/model_35000.pt \
  --output-dir /path/to/bundles/hunter130s/amp
```

已有 GenCoord `rep_state` 检查点时，用 [export_gencoord.py](src/ec_controller/scripts/export_gencoord.py) 读取同次训练的 `actor.pt`、同目录的 `world_model.pt` 和本地 W&B 运行文件，生成 `mimic.yaml`、`mimic.onnx` 和 `motion.csv`。

```bash
../supermimic/.venv/bin/python src/ec_controller/scripts/export_gencoord.py \
  --supermimic-root ../supermimic --training-assets src/ec_description/robots \
  --robot hunter130_25dof --checkpoint /path/to/supermimic-run/actor.pt \
  --wandb-file /path/to/run.wandb \
  --motion ../hunter_motion/lafan1_npz/hunter130_25dof/dance1_subject1.npz \
  --output-dir /path/to/bundles/hunter130_25dof/mimic
```

使用 `--runner.actor-obs proprio` 训练时，导入训练导出的 `policy_motion.onnx` 和对应机型的 50 Hz 参考动作 NPZ。导入器对照训练任务和 ONNX 元数据。`--representation` 支持 `GenCoord` 和 `MaxCoord`。

```bash
../supermimic/.venv/bin/python src/ec_controller/scripts/import_supermimic.py \
  --supermimic-root ../supermimic --robot hunter130s \
  --policy /path/to/supermimic-run/policy_motion.onnx \
  --motion ../hunter_motion/lafan1_npz/hunter130s/walk1_subject1.npz \
  --output-dir /path/to/bundles/hunter130s/mimic
```

将导出目录放到机器人电脑上。启动时默认加载 [随仓库安装的训练资产](src/ec_description/robots)。`training_assets` 可覆盖为 AMP 的 `src/assets/robots` 或 mjlab 的 `src/mjlab/asset_zoo/robots`。`hardware` 指向对应实机的电机映射 JSON，关节集合必须与训练机型一致。JSON 可通过顶层 `imu` 设置 `imu_idx`、`bus_idx`、`slave_idx`、`interface_name` 和 `mount_roll_deg`（省略时为 0°）。

```bash
source install/setup.bash
ros2 launch ec_controller real.launch.py \
  robot:=hunter130s namespace:=hunter130s_01 \
  hardware:=/path/to/hunter130s/control.json \
  amp_config:=/path/to/bundles/hunter130s/amp/amp.yaml \
  mimic_config:=/path/to/bundles/hunter130s/mimic/mimic.yaml
```

`amp.yaml` 与 `amp.onnx` 放在同一个目录。使用随附的策略时，省略 `amp_config` 和 `mimic_config`。只加载自定义 AMP 时，指定 `amp_config` 并省略 `mimic_config`。部署多台机器人时，分别启动并为每台指定不同的 `namespace`、自身的硬件映射和网卡。控制器服务、遥控器话题、机器人描述和 TF 帧按命名空间隔离。命名空间下的控制器状态可用 `ros2 control list_controllers -c /hunter130s_01/controller_manager` 查询。当前 CH7 Quest 桥接协议用于随附的 Hunter130 25DoF Mimic 策略。

### 启动遥控器

默认使用本机 iBUS 接收机的固定设备路径 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`（当前对应 `/dev/ttyUSB0`），波特率为 `115200`。使用固定路径可避免串口编号变化影响启动。

```bash
source install/setup.bash
ros2 run ec_radio radio_node
```

更换接收机或串口时，可用 `ros2 run ec_radio radio_node --ros-args -p serial_port:=/dev/ttyUSB1 -p baud_rate:=115200` 覆盖默认值。

使用命名空间启动机器人时，给遥控器节点传入相同的命名空间，例如在 `--ros-args` 后添加 `-r __ns:=/hunter130s_01`。

首次启动完成、尚未切换模式时，`joint_state_broadcaster` 和 `default_controller` 应显示 `active`，其他已加载的控制器应显示 `inactive`。

## 遥控器操作

每次只选一个模式通道。从 Default 依次切到 **CH4 站姿 → CH5 行走**。在 CH5 将摇杆回中、站稳后，再选 **CH6 跳舞** 或 **CH7 跟随**。

| 通道              | 模式                | 操作                                                                                                                          |
| ----------------- | ------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| CH4–CH7 全部松开 | Default 阻尼        | 从任一模式直接回到阻尼，平滑回站期间也可使用。                                                                                |
| CH4               | Stand 站姿          | 保持静态准备姿态，此时机体需要外部支撑。                                                                                      |
| CH5               | AMP Walk 平衡与行走 | CH2 控制前后，CH3 控制左右，CH0 控制转向。摇杆回中后保持平衡站立。                                                            |
| CH6               | Mimic 跳舞          | 默认播放一次训练动作 [dance1_subject1](src/ec_controller/config/policy/hunter130_25dof/motion.csv)，结束后站立。要重播，先切回 CH5，待 AMP Walk 接管后再选 CH6。 |
| CH7               | Quest 实时跟随      | 跟随外部 Quest 桥接程序的动作。暂停跟踪后仍在 Quest 模式。                                                                    |

**退出跳舞或跟随**时，选 CH5 并保持，等 AMP Walk 接管后再切换模式。

**使用 Quest** 时，桥接电脑和机器人需同步时钟并使用相同的 `ROS_DOMAIN_ID`。桥接程序向 `/quest/reference` 发布参考动作。松开双侧握键，站直后按 A 校准，再握住双侧握键。用 `ros2 topic echo /quest/state` 确认状态为 `tracking` 后开始动作。

## 更换舞曲与调整策略

临时更换 CH6 动作时，在终端 1 使用下面的启动命令，传入与 Mimic 关节顺序一致的 50 Hz 动作 CSV。默认动作由所选 [mimic.yaml](src/ec_controller/config/policy/hunter130_25dof/mimic.yaml) 的 `mimic_controller.ros__parameters.motion_path` 指定。

```bash
ros2 launch ec_controller real.launch.py motion:="/绝对路径/动作.csv"
```

策略包内的动作相对路径以策略 YAML 所在目录为基准。

| 配置文件                                                     | 用途                                                                                                                                 |
| ------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------ |
| [controllers.yaml](src/ec_controller/config/controllers.yaml) | 控制器注册、更新频率、初始模式和模式切换表。                                                                                         |
| [default.yaml](src/ec_controller/config/policy/default.yaml)  | Default 的关节目标位置和阻尼增益。                                                                                                   |
| [stand.yaml](src/ec_controller/config/policy/stand.yaml)      | Stand 的准备姿态和 PD 增益。                                                                                                         |
| [amp.yaml](src/ec_controller/config/policy/hunter130_25dof/amp.yaml) | `walk_controller` 加载 AMP 策略包。`amp_model` 保存训练策略频率、历史帧数和关节参数，Stand 姿态和 PD 增益也由此读取。 |
| [mimic.yaml](src/ec_controller/config/policy/hunter130_25dof/mimic.yaml) | `mimic_controller` 加载 GenCoord 策略和参考动作。Quest 从 [Quest 策略配置](src/ec_controller/config/policy/mimic.yaml) 加载实时跟随模型。 |

使用随仓库提供的关节插件时，Mimic 和 Quest 的 `activation_duration` 均保持为 `0.0`。外部 Quest 桥接程序从 `mimic.yaml` 的 `mimic_model.ros__parameters` 读取模型参数。

## 硬件插件离线测试（可选）

关节和 IMU 插件提供离线测试，可在连接机器人前运行。

```bash
sudo apt install -y ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ec_joint_hardware ec_imu_hardware --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select ec_joint_hardware ec_imu_hardware --return-code-on-test-failure
colcon test-result --verbose
```
