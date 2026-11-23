# OpenArm ROS 2 Workspace

该仓库整合 OpenArm 的 CAN、机器人描述、控制和 ROS 2 bringup 代码。各组件在本仓库中按普通目录管理，克隆后不需要初始化子模块。

## 构建

在仓库根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`src/openarm_ros2/openarm_bringup/README.md` 和各组件自己的文档包含进一步的运行说明。连接真实机械臂前，请先确认 CAN 接口、控制器配置和急停措施。

本仓库不会自动跟踪组件的 GitHub 上游；需要同步上游更新时，请按组件目录分别检查和合并变更。
