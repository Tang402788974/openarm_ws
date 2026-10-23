"""OpenArm 右臂的 URDF 正运动学、姿态重定向和数值 IK。"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from urdf_parser_py.urdf import URDF


def _rpy_matrix(rpy):
    """把 URDF 的 roll、pitch、yaw 转成旋转矩阵。"""
    roll, pitch, yaw = np.asarray(rpy or [0.0, 0.0, 0.0], dtype=float)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _axis_angle(axis, angle):
    """把单位旋转轴和角度转成旋转矩阵。"""
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-12:
        raise ValueError("关节旋转轴不能为零")
    x, y, z = axis / norm
    c, s = np.cos(angle), np.sin(angle)
    one_minus_c = 1.0 - c
    return np.array([
        [c + x * x * one_minus_c, x * y * one_minus_c - z * s, x * z * one_minus_c + y * s],
        [y * x * one_minus_c + z * s, c + y * y * one_minus_c, y * z * one_minus_c - x * s],
        [z * x * one_minus_c - y * s, z * y * one_minus_c + x * s, c + z * z * one_minus_c],
    ])


def _transform(xyz, rpy):
    """构造一个 URDF origin 的齐次矩阵。"""
    result = np.eye(4, dtype=float)
    result[:3, :3] = _rpy_matrix(rpy)
    result[:3, 3] = np.asarray(xyz or [0.0, 0.0, 0.0], dtype=float)
    return result


@dataclass(frozen=True)
class ChainJoint:
    """一条串联链中的 URDF 关节。"""

    name: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    active: bool
    lower: float
    upper: float


class SerialChain:
    """只保留 base 到 tip 路径的串联关节链。"""

    def __init__(self, joints):
        self.joints = tuple(joints)
        self.active_joints = tuple(joint for joint in self.joints if joint.active)
        self.joint_names = tuple(joint.name for joint in self.active_joints)
        self.lower_limits = np.array([joint.lower for joint in self.active_joints], dtype=float)
        self.upper_limits = np.array([joint.upper for joint in self.active_joints], dtype=float)
        self._active_index = {
            id(joint): index for index, joint in enumerate(self.active_joints)
        }

    @classmethod
    def from_urdf_file(cls, path: str | Path, base_link: str, tip_link: str):
        """从 URDF 文件中沿 parent-child 关系提取一条链。"""
        robot = URDF.from_xml_file(str(path))
        by_parent = {}
        for joint in robot.joints:
            by_parent.setdefault(joint.parent, []).append(joint)

        extracted = []
        current = base_link
        visited = set()
        while current != tip_link:
            candidates = by_parent.get(current, [])
            if len(candidates) != 1:
                raise ValueError(
                    f"从 {current} 到 {tip_link} 需要唯一子关节，实际找到 {len(candidates)} 个"
                )
            joint = candidates[0]
            if joint.name in visited:
                raise ValueError("URDF 关节链存在循环")
            visited.add(joint.name)
            limit = joint.limit
            lower = float(limit.lower) if limit and limit.lower is not None else -np.pi
            upper = float(limit.upper) if limit and limit.upper is not None else np.pi
            extracted.append(ChainJoint(
                name=joint.name,
                child=joint.child,
                origin=_transform(
                    getattr(joint.origin, "xyz", None),
                    getattr(joint.origin, "rpy", None),
                ),
                axis=np.asarray(joint.axis or [0.0, 0.0, 1.0], dtype=float),
                active=joint.type in {"revolute", "continuous"},
                lower=lower,
                upper=upper,
            ))
            current = joint.child
        return cls(extracted)

    def forward(self, joints):
        """计算 tip 在 base 坐标系中的位置和旋转。"""
        positions = self.forward_points(joints)
        transform = self._forward_transforms(joints)[-1]
        return positions[self.joints[-1].child], transform[:3, :3]

    def forward_points(self, joints):
        """返回路径上每个 child link 原点在 base 坐标系中的位置。"""
        transforms = self._forward_transforms(joints)
        return {
            joint.child: transform[:3, 3].copy()
            for joint, transform in zip(self.joints, transforms)
        }

    def shoulder_position(self):
        """返回第一只活动关节原点，作为人体肩部的机器人锚点。"""
        transform = np.eye(4, dtype=float)
        for joint in self.joints:
            transform = transform @ joint.origin
            if joint.active:
                return transform[:3, 3].copy()
        return transform[:3, 3].copy()

    def position_jacobian(self, joints, link_names):
        """返回指定 link 原点位置对活动关节的解析 Jacobian。"""
        values = np.asarray(joints, dtype=float)
        if values.shape != (len(self.active_joints),) or not np.isfinite(values).all():
            raise ValueError(f"joints 必须是 {len(self.active_joints)} 个有限数值")
        names = tuple(link_names)
        transforms = self._forward_transforms(values)
        positions = {
            joint.child: transform[:3, 3]
            for joint, transform in zip(self.joints, transforms)
        }
        if any(name not in positions for name in names):
            raise ValueError("link_names 中存在不在串联链里的 link")

        joint_positions = []
        joint_axes = []
        transform = np.eye(4, dtype=float)
        active_index = 0
        for joint in self.joints:
            transform = transform @ joint.origin
            if joint.active:
                joint_positions.append(transform[:3, 3].copy())
                axis = transform[:3, :3] @ (joint.axis / np.linalg.norm(joint.axis))
                joint_axes.append(axis)
                rotation = np.eye(4, dtype=float)
                rotation[:3, :3] = _axis_angle(joint.axis, values[active_index])
                transform = transform @ rotation
                active_index += 1

        jacobian = np.zeros((3 * len(names), len(self.active_joints)), dtype=float)
        joint_child_positions = {joint.child: index for index, joint in enumerate(self.joints)}
        for row, name in enumerate(names):
            target = positions[name]
            target_joint_position = joint_child_positions[name]
            for index, (joint_position, joint_axis) in enumerate(zip(joint_positions, joint_axes)):
                active_joint = self.active_joints[index]
                active_joint_position = joint_child_positions[active_joint.child]
                if active_joint_position > target_joint_position:
                    continue
                jacobian[row * 3 : row * 3 + 3, index] = np.cross(
                    joint_axis,
                    target - joint_position,
                )
        return jacobian

    def _forward_transforms(self, joints):
        """按 URDF 顺序计算每个 child link 的齐次变换。"""
        values = np.asarray(joints, dtype=float)
        if values.shape != (len(self.active_joints),) or not np.isfinite(values).all():
            raise ValueError(f"joints 必须是 {len(self.active_joints)} 个有限数值")
        transform = np.eye(4, dtype=float)
        result = []
        active_index = 0
        for joint in self.joints:
            transform = transform @ joint.origin
            if joint.active:
                rotation = np.eye(4, dtype=float)
                rotation[:3, :3] = _axis_angle(joint.axis, values[active_index])
                transform = transform @ rotation
                active_index += 1
            result.append(transform.copy())
        return result


@dataclass(frozen=True)
class IKResult:
    """数值 IK 的输出和诊断信息。"""

    joints: np.ndarray
    converged: bool
    iterations: int
    position_error_m: float


def _target_vector(chain, joints, targets):
    """按 link 名称拼接多个目标点和当前点。"""
    points = chain.forward_points(joints)
    current = np.concatenate([points[name] for name, _ in targets])
    target = np.concatenate([np.asarray(value, dtype=float) for _, value in targets])
    return current, target


def solve_position_targets(
    chain: SerialChain,
    targets,
    initial_joints,
    *,
    max_iterations=80,
    damping=0.04,
    step_size=0.7,
    position_tolerance=1e-4,
    max_joint_step=0.12,
):
    """用阻尼最小二乘法同时逼近一个或多个 link 的位置。"""
    joints = np.asarray(initial_joints, dtype=float).copy()
    if joints.shape != (len(chain.active_joints),):
        raise ValueError("initial_joints 维度与关节链不一致")
    targets = [(name, np.asarray(value, dtype=float)) for name, value in targets]
    if not targets or any(value.shape != (3,) or not np.isfinite(value).all() for _, value in targets):
        raise ValueError("targets 必须包含有限的三维目标点")

    error_norm = np.inf
    for iteration in range(1, max_iterations + 1):
        current, target = _target_vector(chain, joints, targets)
        error = target - current
        error_norm = float(np.linalg.norm(error))
        if error_norm <= position_tolerance:
            return IKResult(joints, True, iteration - 1, error_norm)

        jacobian = chain.position_jacobian(joints, [name for name, _ in targets])

        regularized = jacobian @ jacobian.T + (damping * damping) * np.eye(len(error))
        delta_joints = jacobian.T @ np.linalg.solve(regularized, error)
        delta_joints *= step_size
        delta_norm = np.linalg.norm(delta_joints)
        if delta_norm > max_joint_step:
            delta_joints *= max_joint_step / delta_norm
        joints = np.clip(joints + delta_joints, chain.lower_limits, chain.upper_limits)

    return IKResult(joints, error_norm <= position_tolerance, max_iterations, error_norm)


def solve_position_ik(chain, target_position, initial_joints, **kwargs):
    """求 tip 位置 IK，保留简单 API 供离线测试和节点调用。"""
    return solve_position_targets(
        chain,
        [(chain.joints[-1].child, np.asarray(target_position, dtype=float))],
        initial_joints,
        **kwargs,
    )


def retarget_arm_points(points, robot_shoulder, scale=1.0, *, segment_lengths=None):
    """以机器人肩部为锚点，按人体姿态方向生成肘部和腕部目标。"""
    shoulder = np.asarray(points["shoulder"], dtype=float)
    elbow = np.asarray(points["elbow"], dtype=float)
    wrist = np.asarray(points["wrist"], dtype=float)
    anchor = np.asarray(robot_shoulder, dtype=float)
    if not all(value.shape == (3,) and np.isfinite(value).all() for value in (shoulder, elbow, wrist, anchor)):
        raise ValueError("姿态点必须是有限三维坐标")
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("scale 必须是正数")
    if segment_lengths is not None:
        if scale != 1.0:
            raise ValueError("按机械臂骨长重定向时 scale 必须为 1.0")
        lengths = np.asarray(segment_lengths, dtype=float)
        if lengths.shape != (2,) or not np.isfinite(lengths).all() or np.any(lengths <= 0):
            raise ValueError("segment_lengths 必须是两个正数")
        upper, lower = elbow - shoulder, wrist - elbow
        norms = np.array([np.linalg.norm(upper), np.linalg.norm(lower)])
        if np.any(norms < 1e-8):
            raise ValueError("人体臂段不能为零长度")
        elbow = shoulder + upper * lengths[0] / norms[0]
        wrist = elbow + lower * lengths[1] / norms[1]
    return {
        "elbow": anchor + scale * (elbow - shoulder),
        "wrist": anchor + scale * (wrist - shoulder),
    }


def solve_arm_targets(chain, targets, initial_joints, **kwargs):
    """Try the measured pose first; escape OpenArm's straight-arm singularity."""
    best = solve_position_targets(chain, targets, initial_joints, **kwargs)
    if best.converged or len(chain.active_joints) != 7:
        return best
    for twist in (-1.4, 1.4):
        seed = np.asarray(initial_joints, dtype=float).copy()
        seed[:4] = [.2, .2, twist, .5]
        seed = np.clip(seed, chain.lower_limits, chain.upper_limits)
        result = solve_position_targets(chain, targets, seed, **kwargs)
        if result.position_error_m < best.position_error_m:
            best = result
        if best.converged:
            break
    return best
