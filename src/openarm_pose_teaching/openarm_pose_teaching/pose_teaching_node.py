"""OpenArm 右臂姿态示教 ROS2 节点。"""

from pathlib import Path
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseArray, Pose
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .pose_source import FilePoseSource, TcpPoseSource, is_frame_stale
from .retarget_math import SerialChain, retarget_arm_points, solve_position_targets
from .trajectory import build_joint_trajectory, limit_joint_step


JOINT_NAMES = tuple(f"openarm_right_joint{i}" for i in range(1, 8))


class PoseTeachingNode(Node):
    """接收人体点、求右臂 IK，并按安全条件发布或发送轨迹。"""

    def __init__(self):
        super().__init__("openarm_pose_teaching")
        self._declare_parameters()
        self._source = self._create_source()
        self._chain = SerialChain.from_urdf_file(
            self.get_parameter("urdf_path").value,
            self.get_parameter("base_link").value,
            self.get_parameter("tip_link").value,
        )
        self._elbow_link = self.get_parameter("elbow_link").value
        if self._elbow_link not in {joint.child for joint in self._chain.joints}:
            raise ValueError(f"elbow_link 不在 URDF 链中：{self._elbow_link}")
        self._robot_shoulder = self._chain.shoulder_position()
        self._current_joints = np.zeros(len(JOINT_NAMES), dtype=float)
        self._last_target = self._current_joints.copy()
        self._last_frame_time = 0.0
        self._goal_handle = None
        self._goal_pending = False
        self._last_warn_time = 0.0

        self._pose_pub = self.create_publisher(PoseArray, "/human/arm_points_base", 10)
        self._joint_pub = self.create_publisher(JointState, "/openarm_pose_teaching/joint_target", 10)
        self._status_pub = self.create_publisher(String, "/openarm_pose_teaching/status", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        self._action_client = ActionClient(
            self, FollowJointTrajectory, "/right_joint_trajectory_controller/follow_joint_trajectory"
        )
        self._timer = self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self.get_logger().info(
            f"Pose teaching ready: source={self.get_parameter('input_mode').value}, "
            f"live={self.get_parameter('live').value}, joints={self._chain.joint_names}"
        )

    def _declare_parameters(self):
        """声明所有运行参数，避免把路径和安全门写死在节点中。"""
        package_root = Path(__file__).resolve().parents[2]
        candidates = (
            package_root / "openarm_description" / "config" / "openarm_v20_right_arm.urdf",
            package_root / "src" / "openarm_description" / "config" / "openarm_v20_right_arm.urdf",
        )
        default_urdf = next((path for path in candidates if path.is_file()), candidates[0])
        self.declare_parameter("input_mode", "file")
        self.declare_parameter("input_path", "")
        self.declare_parameter("tcp_host", "127.0.0.1")
        self.declare_parameter("tcp_port", 8767)
        self.declare_parameter("urdf_path", str(default_urdf.resolve()))
        self.declare_parameter("base_link", "openarm_right_base_link")
        self.declare_parameter("elbow_link", "openarm_right_link3")
        self.declare_parameter("tip_link", "openarm_right_link7")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("max_joint_delta", 0.08)
        self.declare_parameter("trajectory_duration", 0.25)
        self.declare_parameter("stale_timeout", 0.5)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("live", False)

    def _create_source(self):
        """根据参数创建离线文件或 TCP 输入。"""
        mode = self.get_parameter("input_mode").value
        if mode == "file":
            path = self.get_parameter("input_path").value
            if not path:
                raise ValueError("input_mode=file 时必须设置 input_path")
            return FilePoseSource(path)
        if mode == "tcp":
            return TcpPoseSource(
                self.get_parameter("tcp_host").value,
                self.get_parameter("tcp_port").value,
            )
        raise ValueError(f"不支持的 input_mode：{mode}")

    def _on_joint_state(self, message):
        """按关节名读取当前状态，避免依赖消息中的数组顺序。"""
        positions = dict(zip(message.name, message.position))
        values = [positions.get(name, self._current_joints[index]) for index, name in enumerate(JOINT_NAMES)]
        values = np.asarray(values, dtype=float)
        if np.isfinite(values).all():
            self._current_joints = np.clip(values, self._chain.lower_limits, self._chain.upper_limits)

    def _tick(self):
        """处理一帧姿态并在安全条件满足时更新目标。"""
        try:
            frame = self._source.next_frame()
        except ConnectionError as error:
            self._publish_status(f"STOP tcp_disconnected: {error}")
            self._timer.cancel()
            return
        if frame is None:
            if self._last_frame_time and is_frame_stale(
                self._last_frame_time,
                time.monotonic(),
                float(self.get_parameter("stale_timeout").value),
            ):
                self._publish_status("HOLD stale_input")
            return
        self._last_frame_time = time.monotonic()
        points = {name: np.asarray(value, dtype=float) for name, value in frame.points.items()}
        self._publish_pose(points)
        try:
            targets = retarget_arm_points(
                points,
                self._robot_shoulder,
                float(self.get_parameter("scale").value),
            )
            ik = solve_position_targets(
                self._chain,
                [(self._elbow_link, targets["elbow"]), (self._chain.joints[-1].child, targets["wrist"])],
                self._current_joints,
                position_tolerance=0.008,
            )
        except (ValueError, np.linalg.LinAlgError) as error:
            self._publish_status(f"STOP invalid_target: {error}")
            return
        if not ik.converged:
            self._publish_status(f"HOLD ik_not_converged error={ik.position_error_m:.4f}m")
            return
        target = limit_joint_step(
            self._current_joints,
            ik.joints,
            float(self.get_parameter("max_joint_delta").value),
        )
        self._last_target = target
        self._publish_joint_target(target)
        self._publish_status(
            f"OK seq={frame.sequence} ik_error={ik.position_error_m:.4f}m live={self.get_parameter('live').value}"
        )
        if self.get_parameter("live").value and not frame.control_allowed:
            self._publish_status(
                f"HOLD live_blocked metric_source={frame.metric_source}; "
                "需要 Astra 深度米制坐标和 control_allowed=true"
            )
            return
        if self.get_parameter("live").value:
            self._send_live_goal(target)

    def _publish_pose(self, points):
        """把人体三点发布到 OpenArm 基座坐标系。"""
        message = PoseArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.get_parameter("base_link").value
        for name in ("shoulder", "elbow", "wrist"):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = points[name].tolist()
            pose.orientation.w = 1.0
            message.poses.append(pose)
        self._pose_pub.publish(message)

    def _publish_joint_target(self, target):
        """发布当前解算目标，供 RViz 或调试工具观察。"""
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = target.tolist()
        self._joint_pub.publish(message)

    def _publish_status(self, text):
        """发布状态并降低重复警告噪声。"""
        message = String()
        message.data = text
        self._status_pub.publish(message)
        now = time.monotonic()
        if text.startswith("STOP") and now - self._last_warn_time > 1.0:
            self.get_logger().warn(text)
            self._last_warn_time = now

    def _send_live_goal(self, target):
        """在 action 服务可用且没有并发发送时发送一条短轨迹。"""
        if self._goal_pending or not self._action_client.server_is_ready():
            return
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        trajectory = build_joint_trajectory(
            JOINT_NAMES,
            self._current_joints,
            target,
            float(self.get_parameter("trajectory_duration").value),
        )
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        self._goal_pending = True
        future = self._action_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        """保存 action handle；被拒绝时保持当前状态。"""
        self._goal_pending = False
        try:
            handle = future.result()
        except Exception as error:
            self._publish_status(f"STOP action_error: {error}")
            return
        if handle.accepted:
            self._goal_handle = handle
        else:
            self._publish_status("STOP action_rejected")

    def destroy_node(self):
        """释放输入源和 ROS 资源。"""
        try:
            self._source.close()
        finally:
            super().destroy_node()


def main(args=None):
    """启动节点并将异常转换成可读日志。"""
    rclpy.init(args=args)
    node = None
    try:
        node = PoseTeachingNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
