# OpenArm ROS 2 Workspace

该仓库整合 OpenArm 的 CAN、机器人描述、控制和 ROS 2 bringup 代码。各组件在本仓库中按普通目录管理，克隆后不需要初始化子模块。构建前需先安装 ROS 2 Jazzy；本仓库和传感器数据采集项目是两个独立仓库，传感器项目需单独克隆并按其根目录 README 配置。

## 构建

在仓库根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

右臂单臂的配置、仿真和真机启动说明见 [`src/openarm_ros2/README.md`](src/openarm_ros2/README.md)。连接真实机械臂前，请先确认 CAN 接口、控制器配置和急停措施。

## 七关节零位标定

校零程序会驱动右臂关节逐个寻找机械限位。执行前确认机械臂运动范围内没有障碍物，急停可触达，并关闭正在使用 `can0` 的真机 ROS 2 bringup。确认七个电机已上电，且 `can0` 已按适配器要求配置为 CAN-FD 后，在本仓库根目录执行：

```bash
/usr/local/bin/openarm-can-zero-position-calibration-7motor \
  --canport can0 \
  --arm-side right_arm \
  --robot-version v2
```

- 安装后的可执行程序：`/usr/local/bin/openarm-can-zero-position-calibration-7motor`
- 程序源码：[`src/openarm_can/setup/openarm-can-zero-position-calibration-7motor`](src/openarm_can/setup/openarm-can-zero-position-calibration-7motor)
- V2 机器人关节限位文件：[`src/openarm_description/assets/robot/openarm_v2.0/config/arm/joint/joint_limits.yaml`](src/openarm_description/assets/robot/openarm_v2.0/config/arm/joint/joint_limits.yaml)

