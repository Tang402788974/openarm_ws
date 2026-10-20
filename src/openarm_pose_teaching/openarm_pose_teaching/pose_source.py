"""从 JSONL 文件或 TCP 获取 OpenArm 基座坐标系中的人体点。"""

from dataclasses import dataclass
import json
import selectors
import socket
import time

import numpy as np


REQUIRED_POINTS = ("shoulder", "elbow", "wrist")


@dataclass(frozen=True)
class PoseFrame:
    """一帧已经完成坐标转换的右臂姿态。"""

    sequence: int
    points: dict[str, list[float]]
    captured_time: float
    metric_source: str
    control_allowed: bool


def _validate_points(points):
    """验证三个点都是有限的米制三维坐标。"""
    if not isinstance(points, dict):
        raise ValueError("帧缺少 points_base_m")
    result = {}
    for name in REQUIRED_POINTS:
        if name not in points:
            raise ValueError(f"points_base_m 缺少 {name}")
        value = np.asarray(points[name], dtype=float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError(f"points_base_m.{name} 必须是 3 个有限数值")
        result[name] = value.tolist()
    return result


def parse_pose_frame(line):
    """解析一行 JSON；会跳过 session_meta，拒绝无效控制帧。"""
    if isinstance(line, bytes):
        line = line.decode("utf-8")
    data = json.loads(line)
    if data.get("type") in {"session_meta", "metadata"}:
        return None
    if data.get("type") not in {None, "pose_frame"}:
        raise ValueError(f"不支持的消息类型：{data.get('type')}")
    if data.get("tracking_valid") is not True:
        raise ValueError("tracking_valid 必须为 true")
    sequence = int(data.get("seq", 0))
    if sequence < 0:
        raise ValueError("seq 不能为负数")
    return PoseFrame(
        sequence=sequence,
        points=_validate_points(data.get("points_base_m")),
        captured_time=float(data.get("ts", time.time())),
        metric_source=str(data.get("metric_source", "unknown")),
        control_allowed=bool(data.get("control_allowed", False)),
    )


def is_frame_stale(last_received, now, timeout):
    """按 Linux 接收时钟判断姿态输入是否超时。"""
    last_received = float(last_received)
    now = float(now)
    timeout = float(timeout)
    if not np.isfinite([last_received, now, timeout]).all() or timeout <= 0:
        raise ValueError("时间参数必须是有限数值且 timeout 为正")
    return now - last_received > timeout


class FilePoseSource:
    """逐行读取离线姿态文件，遇到无效帧时跳过并继续。"""

    def __init__(self, path):
        self.path = str(path)
        self._file = open(self.path, "r", encoding="utf-8")

    def next_frame(self):
        """读取下一条有效姿态；文件结束时返回 None。"""
        for line in self._file:
            if not line.strip():
                continue
            try:
                frame = parse_pose_frame(line)
            except (ValueError, json.JSONDecodeError):
                continue
            if frame is not None:
                return frame
        return None

    def close(self):
        """关闭文件句柄。"""
        self._file.close()


class TcpPoseSource:
    """以非阻塞方式接收 Windows 端发送的 UTF-8 JSONL。"""

    def __init__(self, host, port, connect_timeout=5.0):
        self._socket = socket.create_connection((host, int(port)), timeout=connect_timeout)
        self._socket.setblocking(False)
        self._selector = selectors.DefaultSelector()
        self._selector.register(self._socket, selectors.EVENT_READ)
        self._buffer = b""

    def next_frame(self):
        """尽量取出当前缓冲区中的最新有效帧，不阻塞控制循环。"""
        latest = None
        if self._selector.select(timeout=0):
            try:
                chunk = self._socket.recv(65536)
            except BlockingIOError:
                chunk = b""
            if not chunk:
                raise ConnectionError("TCP 姿态发送端已断开")
            self._buffer += chunk
        while b"\n" in self._buffer:
            raw, self._buffer = self._buffer.split(b"\n", 1)
            if not raw:
                continue
            try:
                frame = parse_pose_frame(raw)
            except (ValueError, json.JSONDecodeError):
                continue
            if frame is not None:
                latest = frame
        return latest

    def close(self):
        """解除 selector 并关闭 TCP 连接。"""
        self._selector.close()
        self._socket.close()
