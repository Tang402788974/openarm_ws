"""OpenArm 右臂 JointTrajectory 消息构造和单帧限幅。"""

import numpy as np
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def limit_joint_step(current, target, max_delta):
    """限制一帧中每个关节的最大变化量。"""
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    max_delta = float(max_delta)
    if current.shape != target.shape or not np.isfinite(current).all() or not np.isfinite(target).all():
        raise ValueError("current 和 target 必须是相同形状的有限数组")
    if not np.isfinite(max_delta) or max_delta <= 0:
        raise ValueError("max_delta 必须是正数")
    return current + np.clip(target - current, -max_delta, max_delta)


def extract_joint_positions(required_names, names, positions):
    """按名字提取完整、有限的关节状态；不完整时返回 None。"""
    values = dict(zip(names, positions))
    if any(name not in values for name in required_names):
        return None
    result = np.asarray([values[name] for name in required_names], dtype=float)
    return result if np.isfinite(result).all() else None


def _duration(seconds):
    """把浮点秒转换成 ROS Duration 字段。"""
    seconds = float(seconds)
    if not np.isfinite(seconds) or seconds <= 0:
        raise ValueError("duration_seconds 必须是正数")
    whole = int(seconds)
    nanosec = int(round((seconds - whole) * 1_000_000_000))
    if nanosec >= 1_000_000_000:
        whole += 1
        nanosec -= 1_000_000_000
    return whole, nanosec


def build_joint_trajectory(joint_names, current, target, duration_seconds):
    """构造从当前状态到目标状态的两点轨迹。"""
    joint_names = list(joint_names)
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    if current.shape != (len(joint_names),) or target.shape != current.shape:
        raise ValueError("关节数组长度与 joint_names 不一致")
    if not np.isfinite(current).all() or not np.isfinite(target).all():
        raise ValueError("关节数组必须是有限数值")
    sec, nanosec = _duration(duration_seconds)
    message = JointTrajectory()
    message.joint_names = joint_names
    first = JointTrajectoryPoint()
    first.positions = current.tolist()
    second = JointTrajectoryPoint()
    second.positions = target.tolist()
    second.time_from_start.sec = sec
    second.time_from_start.nanosec = nanosec
    message.points = [first, second]
    return message
