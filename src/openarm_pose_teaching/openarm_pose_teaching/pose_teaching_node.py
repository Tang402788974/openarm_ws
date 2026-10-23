"""OpenArm 右臂姿态示教 ROS2 节点。"""

from pathlib import Path
import os
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListHardwareComponents
from geometry_msgs.msg import PoseArray, Pose
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .pose_source import (
    FilePoseSource,
    TcpPoseSource,
    is_frame_stale,
    is_execution_hardware_allowed,
    is_live_frame_allowed,
    should_report_cancel_rejected,
    validate_execution_config,
)
from .retarget_math import SerialChain, retarget_arm_points, solve_arm_targets
from .trajectory import build_joint_trajectory, extract_joint_positions, limit_joint_step


JOINT_NAMES = tuple(f"openarm_right_joint{i}" for i in range(1, 8))


def default_urdf_path():
    """Find the checked-out OpenArm URDF when the Python package is installed."""
    filename = "openarm_v20_right_arm.urdf"
    candidates = []
    configured = os.environ.get("OPENARM_URDF_PATH")
    if configured:
        candidates.append(Path(configured))
    candidates.extend([
        Path("/home/lylaff/openarm_ws/src/openarm_description/config") / filename,
        Path(__file__).resolve().parents[2] / "openarm_description" / "config" / filename,
        Path(__file__).resolve().parents[4] / "src" / "openarm_description" / "config" / filename,
    ])
    for path in candidates:
        if path.is_file():
            return str(path.resolve())
    return str(candidates[0] if candidates else Path(filename))


class PoseTeachingNode(Node):
    """接收人体点、求右臂 IK，并按安全条件发布或发送轨迹。"""

    def __init__(self):
        super().__init__("openarm_pose_teaching")
        self._declare_parameters()
        self._execution_mode = self._resolve_execution_mode()
        if float(self.get_parameter("scale").value) != 1.0:
            raise ValueError("按机械臂骨长重定向时 scale 必须为 1.0")
        validate_execution_config(
            self._execution_mode,
            self.get_parameter("input_mode").value,
            self.get_parameter("auth_secret").value,
        )
        self._source = self._create_source()
        self._chain = SerialChain.from_urdf_file(
            self.get_parameter("urdf_path").value,
            self.get_parameter("base_link").value,
            self.get_parameter("tip_link").value,
        )
        self._elbow_link = self.get_parameter("elbow_link").value
        if self._elbow_link not in {joint.child for joint in self._chain.joints}:
            raise ValueError(f"elbow_link 不在 URDF 链中：{self._elbow_link}")
        neutral = self._chain.forward_points(np.zeros(len(JOINT_NAMES)))
        self._robot_shoulder = neutral[self.get_parameter("shoulder_link").value]
        self._segment_lengths = (
            np.linalg.norm(neutral[self._elbow_link] - self._robot_shoulder),
            np.linalg.norm(neutral[self._chain.joints[-1].child] - neutral[self._elbow_link]),
        )
        self._current_joints = np.zeros(len(JOINT_NAMES), dtype=float)
        self._joint_state_ready = False
        self._last_joint_state_time = 0.0
        self._last_target = self._current_joints.copy()
        self._last_frame_time = 0.0
        self._last_live_sequence = None
        self._input_stale = False
        self._goal_handle = None
        self._goal_result_future = None
        self._goal_pending = False
        self._cancel_pending = False
        self._cancel_reason = None
        self._queued_target = None
        self._last_warn_time = 0.0
        self._hardware_check_pending = False
        self._hardware_allowed = self._execution_mode == "preview"

        self._pose_pub = self.create_publisher(PoseArray, "/human/arm_points_base", 10)
        self._joint_pub = self.create_publisher(JointState, "/openarm_pose_teaching/joint_target", 10)
        self._status_pub = self.create_publisher(String, "/openarm_pose_teaching/status", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        self._action_client = ActionClient(
            self, FollowJointTrajectory, "/right_joint_trajectory_controller/follow_joint_trajectory"
        )
        self._hardware_client = self.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self._timer = self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self.get_logger().info(
            f"Pose teaching ready: source={self.get_parameter('input_mode').value}, "
            f"mode={self._execution_mode}, joints={self._chain.joint_names}"
        )

    def _declare_parameters(self):
        """声明所有运行参数，避免把路径和安全门写死在节点中。"""
        default_urdf = Path(default_urdf_path())
        self.declare_parameter("input_mode", "file")
        self.declare_parameter("input_path", "")
        self.declare_parameter("tcp_host", "127.0.0.1")
        self.declare_parameter("tcp_port", 8767)
        self.declare_parameter("urdf_path", str(default_urdf.resolve()))
        self.declare_parameter("base_link", "openarm_right_base_link")
        self.declare_parameter("shoulder_link", "openarm_right_link2")
        self.declare_parameter("elbow_link", "openarm_right_link4")
        self.declare_parameter("tip_link", "openarm_right_link7")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("max_joint_delta", 0.08)
        self.declare_parameter("trajectory_duration", 0.25)
        self.declare_parameter("stale_timeout", 0.5)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("execution_mode", "preview")
        self.declare_parameter("live", False)
        self.declare_parameter("auth_secret", os.environ.get("OPENARM_POSE_AUTH_SECRET", ""))

    def _resolve_execution_mode(self):
        """兼容旧 live 参数，同时让新模式保持单一执行路径。"""
        mode = self.get_parameter("execution_mode").value
        legacy_live = bool(self.get_parameter("live").value)
        if legacy_live and mode not in {"preview", "live"}:
            raise ValueError("live=true 不能与 simulation 同时使用")
        return "live" if legacy_live else mode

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
                auth_secret=self.get_parameter("auth_secret").value or None,
                require_auth=self._execution_mode == "live",
            )
        raise ValueError(f"不支持的 input_mode：{mode}")

    def _on_joint_state(self, message):
        """按关节名读取当前状态，避免依赖消息中的数组顺序。"""
        values = extract_joint_positions(JOINT_NAMES, message.name, message.position)
        if values is not None:
            within_limits = np.all(values >= self._chain.lower_limits) and np.all(
                values <= self._chain.upper_limits
            )
            if within_limits:
                self._current_joints = values
                self._joint_state_ready = True
                self._last_joint_state_time = time.monotonic()
            else:
                self._joint_state_ready = False

    def _tick(self):
        """处理一帧姿态并在安全条件满足时更新目标。"""
        execution_mode = self._execution_mode
        if execution_mode in {"simulation", "live"} and self.get_node_names().count("controller_manager") != 1:
            self._hardware_allowed = False
            self._cancel_active_goal("ambiguous_controller_manager")
            self._publish_status("HOLD ambiguous_controller_manager")
            return
        if execution_mode in {"simulation", "live"} and not self._hardware_allowed:
            self._check_hardware()
            self._publish_status("HOLD hardware_not_verified")
            return
        try:
            frame = self._source.next_frame()
        except ConnectionError as error:
            self._publish_status(f"STOP tcp_disconnected: {error}")
            self._input_stale = True
            self._cancel_active_goal("disconnected")
            self._timer.cancel()
            return
        if frame is None:
            if self._last_frame_time and is_frame_stale(
                self._last_frame_time,
                time.monotonic(),
                float(self.get_parameter("stale_timeout").value),
            ):
                self._input_stale = True
                self._cancel_active_goal("stale")
                self._publish_status("HOLD stale_input")
            return
        self._last_frame_time = time.monotonic()
        self._input_stale = False
        if execution_mode == "live":
            if not is_live_frame_allowed(frame, self._last_live_sequence):
                self._cancel_active_goal("live_frame_blocked")
                self._publish_status(
                    f"HOLD live_blocked seq={frame.sequence} metric_source={frame.metric_source}; "
                    "需要新序号、Astra 深度米制坐标、control_allowed=true 和有效签名"
                )
                return
            self._last_live_sequence = frame.sequence
        points = {name: np.asarray(value, dtype=float) for name, value in frame.points.items()}
        self._publish_pose(points)
        if execution_mode in {"simulation", "live"}:
            joint_state_age = time.monotonic() - self._last_joint_state_time
            if not self._joint_state_ready or joint_state_age > float(
                self.get_parameter("stale_timeout").value
            ):
                reason = "joint_state_stale" if self._joint_state_ready else "joint_state_not_ready"
                self._joint_state_ready = False
                self._cancel_active_goal(reason)
                self._publish_status(f"HOLD {reason}")
                return
        try:
            targets = retarget_arm_points(
                points,
                self._robot_shoulder,
                float(self.get_parameter("scale").value),
                segment_lengths=self._segment_lengths,
            )
            ik = solve_arm_targets(
                self._chain,
                [(self._elbow_link, targets["elbow"]), (self._chain.joints[-1].child, targets["wrist"])],
                self._current_joints,
                position_tolerance=0.008,
            )
        except (ValueError, np.linalg.LinAlgError) as error:
            self._cancel_active_goal("invalid_target")
            self._publish_status(f"STOP invalid_target: {error}")
            return
        if not ik.converged:
            self._cancel_active_goal("ik_not_converged")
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
            f"OK seq={frame.sequence} ik_error={ik.position_error_m:.4f}m mode={execution_mode}"
        )
        if execution_mode in {"simulation", "live"}:
            self._send_execution_goal(target)

    def _check_hardware(self):
        """Require the controller manager plugin that matches the selected mode."""
        if self._hardware_check_pending or not self._hardware_client.service_is_ready():
            return
        self._hardware_check_pending = True
        future = self._hardware_client.call_async(ListHardwareComponents.Request())
        future.add_done_callback(self._on_hardware_check)

    def _on_hardware_check(self, future):
        self._hardware_check_pending = False
        try:
            response = future.result()
            plugins = [component.plugin_name for component in response.component]
        except Exception as error:
            self._publish_status(f"STOP hardware_check_error: {error}")
            return
        if not plugins:
            return
        self._hardware_allowed = is_execution_hardware_allowed(self._execution_mode, plugins)
        if not self._hardware_allowed:
            self._publish_status(
                f"STOP hardware_mismatch mode={self._execution_mode} plugins={plugins}"
            )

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

    def _send_execution_goal(self, target):
        """发送单个短 action；活动期间只保留最新目标。"""
        if self._goal_pending or self._goal_handle is not None or self._cancel_pending:
            self._queued_target = target.copy()
            return
        if not self._action_client.server_is_ready():
            self._publish_status("HOLD trajectory_action_unavailable")
            return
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
            self._goal_result_future = handle.get_result_async()
            self._goal_result_future.add_done_callback(
                lambda result_future: self._on_goal_result(result_future, handle)
            )
            if self._cancel_reason is not None:
                self._request_goal_cancel()
        else:
            self._cancel_reason = None
            self._cancel_pending = False
            self._publish_status("STOP action_rejected")

    def _cancel_active_goal(self, reason):
        """清除排队目标，并异步取消当前或正在确认的 action。"""
        self._queued_target = None
        if self._goal_pending:
            self._cancel_reason = reason
            self._cancel_pending = True
        elif self._goal_handle is not None:
            self._cancel_reason = reason
            self._cancel_pending = True
            self._request_goal_cancel()

    def _request_goal_cancel(self):
        if self._goal_handle is None:
            return
        result_future = self._goal_result_future
        future = self._goal_handle.cancel_goal_async()
        future.add_done_callback(lambda response: self._on_cancel_response(response, result_future))

    def _on_cancel_response(self, future, result_future):
        try:
            response = future.result()
        except Exception as error:
            self._publish_status(f"STOP action_cancel_error: {error}")
            return
        result_done = result_future is not None and result_future.done()
        if should_report_cancel_rejected(response.goals_canceling, result_done):
            self._publish_status("STOP action_cancel_rejected")

    def _on_goal_result(self, future, handle):
        if self._goal_handle is not handle:
            return
        succeeded = False
        try:
            response = future.result()
            succeeded = (
                response.status == GoalStatus.STATUS_SUCCEEDED
                and response.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
            )
        except Exception as error:
            self._publish_status(f"STOP action_result_error: {error}")
        self._goal_handle = None
        self._goal_result_future = None
        self._cancel_pending = False
        self._cancel_reason = None
        target = self._queued_target
        self._queued_target = None
        if (
            target is not None
            and succeeded
            and not self._input_stale
            and self._joint_state_ready
            and self._execution_mode in {"simulation", "live"}
        ):
            self._send_execution_goal(target)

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
