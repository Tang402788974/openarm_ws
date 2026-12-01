# OpenArm ROS 2：右臂单臂

本文说明本仓库的 OpenArm v2.0 右臂配置。ROS 2 Jazzy 安装、依赖安装和工作区构建步骤见仓库根目录 [`README.md`](../../README.md)。OpenArm 与传感器数据采集是独立仓库；如需使用传感器工具，请另行克隆传感器仓库并按其 README 配置。

以下命令均在 `openarm_ws` 仓库根目录运行，并先加载 ROS 和本工作区环境：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 右臂配置

- `src/openarm_description/assets/robot/openarm_v2.0/config/robot_presets/right_arm.yaml`：启用右臂，禁用左臂和夹爪。
- `src/openarm_description/assets/robot/openarm_v2.0/urdf/openarm_v20_right_arm.urdf.xacro`：使用 `right_arm` preset，配置右臂 CAN 接口和 CAN-FD，并将夹爪设为 `none`。
- `src/openarm_ros2/openarm_bringup/launch/openarm.right_arm.launch.py`：启动右臂状态发布、ros2_control、控制器和 RViz。
- `src/openarm_ros2/openarm_bringup/config/controllers/openarm_right_arm_controllers.yaml`：配置右臂 7 个关节的轨迹控制器。
- `src/openarm_ros2/openarm_bimanual_moveit_config/config/openarm_v2.0/`：包含右臂 SRDF、运动学和 RViz 配置。

## 仿真

该 launch 文件默认 `use_fake_hardware:=false`，即连接真机。仿真时必须显式启用假硬件：

```bash
ros2 launch openarm_bringup openarm.right_arm.launch.py use_fake_hardware:=true \
  action_model_file:=/path/to/action_model.json
```

提供 `action_model_file` 后，launch 会按 T01、T02、T03 顺序播放动作模板。`use_fake_hardware:=true` 时驱动假硬件，RViz 显示仿真关节状态；`use_fake_hardware:=false` 时驱动真机，RViz 跟随电机反馈。动作模型必须包含弧度单位、J1–J7 顺序以及三个动作模板。传感器项目的 `gen_action_model` 可生成该文件；具体转换步骤见传感器仓库的 `src/sensor_ws/README.md`。由传感器数据生成的模型在完成坐标映射和机械限位验证前仅用于仿真，不要用于驱动真机。

## 真机

真机启动前先根据 CAN 适配器和电机要求确认接口、波特率、CAN-FD 参数及急停措施。当前示例使用 `can0`、CAN-FD：

### 安装 OpenArm CAN 工具

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository -y ppa:openarm/main
sudo apt update
sudo apt install -y \
  can-utils \
  iproute2 \
  libopenarm-can-dev \
  openarm-can-utils
```

`openarm-can-utils` 提供 `openarm-can-cli`；`can-utils` 提供 `candump`、`cansend` 等通用工具。

```bash
openarm-can-cli -i can0 discover
```

```bash
ros2 launch openarm_bringup openarm.right_arm.launch.py \
  use_fake_hardware:=false can_interface:=can0 can_fd:=true \
  action_model_file:=/path/to/validated_action_model.json
```

### CAN-FD 网卡配置示例

以下参数适用于 DM-USB2CANFD 示例配置：仲裁段 1 Mbit/s、数据段 5 Mbit/s、采样点 0.75、`dsjw` 为 2。请先确认适配器和电机支持这些参数，再执行：

```bash
# 先关闭 can0
sudo ip link set can0 down

# 设置 CAN FD 参数
sudo ip link set can0 type can \
  bitrate 1000000 \
  sample-point 0.75 \
  dbitrate 5000000 \
  dsample-point 0.75 \
  dsjw 2 \
  fd on \
  restart-ms 0

# 启用 can0
sudo ip link set can0 up

# 扫描总线上所有 OpenArm 电机（确认通信正常）
openarm-can-cli -i can0 discover
```

参数说明：`sample-point 0.75` 和 `dsample-point 0.75` 分别设置仲裁段和数据段的采样点；`dsjw 2` 设置数据段同步跳转宽度；`restart-ms 0` 禁止总线异常后自动重启。只有确认适配器和电机支持 1 Mbit/s / 5 Mbit/s CAN-FD 配置后再使用。

首次连接或调整控制参数时，请卸除机械臂负载、保持急停可触达，并先验证电机顺序、运动方向和限位；确认无误后再进行动作测试。
