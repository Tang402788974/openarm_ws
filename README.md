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
