# OpenArm 姿态示教

默认 `execution_mode=preview`：订阅姿态后只发布 `/human/arm_points_base`、`/openarm_pose_teaching/joint_target` 和状态，不向控制器发送 action。当前 Astra 相机未完成标定，必须保持 preview。

## 构建

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lylaff/openarm_ws
colcon build --packages-select openarm_pose_teaching --symlink-install
source install/local_setup.bash
```

## 离线回放

将 Windows 原始 `frames.jsonl` 转换为 preview JSONL：

```bash
cd /home/lylaff/mediapipe_ws
PYTHONPATH=window:src python3 -m teaching_cli convert \
  window/trajectory2_20261021_111532_996027/frames.jsonl \
  converted/trajectory2_preview.jsonl
```

运行 Ubuntu 离线预览：

```bash
source /opt/ros/jazzy/setup.bash
source /home/lylaff/openarm_ws/install/local_setup.bash
ros2 run openarm_pose_teaching pose_teaching_node --ros-args \
  -p input_mode:=file \
  -p input_path:=/home/lylaff/mediapipe_ws/converted/trajectory2_preview.jsonl \
  -p execution_mode:=preview
```

观察 ROS 输出：

```bash
ros2 topic echo /human/arm_points_base
ros2 topic echo /openarm_pose_teaching/joint_target
ros2 topic echo /openarm_pose_teaching/status
```

## Windows 实时预览

Ubuntu 先启动 TCP 接收节点，`WINDOWS_IP` 替换为 Windows 局域网地址：

```bash
ros2 run openarm_pose_teaching pose_teaching_node --ros-args \
  -p input_mode:=tcp -p tcp_host:=WINDOWS_IP -p tcp_port:=8767 \
  -p execution_mode:=preview
```

Windows 项目根目录运行：

```bat
start_pose.cmd --session-label live --action-id stand --tcp-host 0.0.0.0 --tcp-port 8767
```

所有当前 Windows 帧都带 `metric_source=normalized_landmarks` 和 `control_allowed=false`。normalized `z` 不是深度，生成的 base 点只是预览映射，不能当作米制实机目标。

## 运动安全

- `fake` 模式已禁用：ROS fake controller 和真实 controller 使用相同 action 名称，节点无法可靠区分，误设时可能驱动真实机械臂。
- 只有显式设置 `execution_mode=live`，TCP 帧通过共享 HMAC 验证且带 `metric_source=astra_depth`、`control_allowed=true`、递增序号，同时关节状态、IK 和限位检查通过，才会发送控制器 action。
- 当前 Windows 采集端不产生上述实机授权帧；标定/深度接入前不要启用 `live`。
