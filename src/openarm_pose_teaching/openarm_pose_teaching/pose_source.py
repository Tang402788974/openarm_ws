"""从 JSONL 文件或 TCP 获取 OpenArm 基座坐标系中的人体点。"""

from dataclasses import dataclass
import hashlib
import hmac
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
    authenticated: bool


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


def _canonical_frame(data):
    """生成 HMAC 使用的稳定 JSON 字节串。"""
    unsigned = {key: value for key, value in data.items() if key != "auth"}
    return json.dumps(
        unsigned,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def sign_frame(frame, secret):
    """用共享密钥给一帧加 HMAC，不修改调用方字典。"""
    if not secret:
        raise ValueError("签名需要非空 auth_secret")
    signed = dict(frame)
    digest = hmac.new(str(secret).encode("utf-8"), _canonical_frame(signed), hashlib.sha256)
    signed["auth"] = {
        "algorithm": "hmac-sha256",
        "signature": digest.hexdigest(),
    }
    return signed


def _verify_frame(data, secret):
    """验证帧 HMAC，避免普通 JSON 字段伪造实机权限。"""
    if not secret or not isinstance(data.get("auth"), dict):
        return False
    auth = data["auth"]
    if auth.get("algorithm") != "hmac-sha256" or not isinstance(auth.get("signature"), str):
        return False
    expected = hmac.new(
        str(secret).encode("utf-8"),
        _canonical_frame(data),
        hashlib.sha256,
    ).hexdigest()
    return hmac.compare_digest(auth["signature"], expected)


def parse_pose_frame(line, *, auth_secret=None, require_auth=False):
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
    try:
        sequence = int(data["seq"])
        captured_time = float(data.get("ts", time.time()))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("帧必须包含有限的 seq 和 ts") from error
    if sequence < 0 or not np.isfinite(captured_time):
        raise ValueError("seq 不能为负数，ts 必须是有限数值")
    control_allowed = data.get("control_allowed", False)
    if not isinstance(control_allowed, bool):
        raise ValueError("control_allowed 必须是 JSON 布尔值")
    authenticated = _verify_frame(data, auth_secret)
    if require_auth and not authenticated:
        raise ValueError("帧认证失败")
    return PoseFrame(
        sequence=sequence,
        points=_validate_points(data.get("points_base_m")),
        captured_time=captured_time,
        metric_source=str(data.get("metric_source", "unknown")),
        control_allowed=control_allowed,
        authenticated=authenticated,
    )


def is_frame_stale(last_received, now, timeout):
    """按 Linux 接收时钟判断姿态输入是否超时。"""
    last_received = float(last_received)
    now = float(now)
    timeout = float(timeout)
    if not np.isfinite([last_received, now, timeout]).all() or timeout <= 0:
        raise ValueError("时间参数必须是有限数值且 timeout 为正")
    return now - last_received > timeout


def validate_execution_config(execution_mode, input_mode, auth_secret):
    """拒绝不满足输入和认证要求的执行模式。"""
    if execution_mode not in {"preview", "simulation", "live"}:
        raise ValueError("execution_mode 必须是 preview、simulation 或 live")
    if execution_mode == "live":
        if input_mode != "tcp":
            raise ValueError("live 执行模式只允许 TCP 输入")
        if not auth_secret:
            raise ValueError("live 执行模式必须设置 auth_secret")


def is_execution_hardware_allowed(execution_mode, plugin_names):
    """Permit motion only when the controller manager reports the matching hardware."""
    expected = {
        "simulation": "mock_components/GenericSystem",
        "live": "openarm_hardware/OpenArmHW",
    }.get(execution_mode)
    return expected is None or (bool(plugin_names) and all(name == expected for name in plugin_names))


def is_live_frame_allowed(frame, last_sequence=None):
    """只有真实 Astra 深度米制帧才允许进入实机 action。"""
    return (
        frame.metric_source == "astra_depth"
        and frame.control_allowed is True
        and frame.authenticated is True
        and (last_sequence is None or frame.sequence > last_sequence)
    )


def should_cancel_goal(reason):
    """判断输入状态是否要求取消当前轨迹目标。"""
    return reason in {"stale", "disconnected"}


def should_report_cancel_rejected(goals_canceling, result_done):
    """A completed action can reject a late cancel request without an error."""
    return not goals_canceling and not result_done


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

    def __init__(self, host, port, *, auth_secret=None, require_auth=False, connect_timeout=5.0):
        self._socket = socket.create_connection((host, int(port)), timeout=connect_timeout)
        self._socket.setblocking(False)
        self._selector = selectors.DefaultSelector()
        self._selector.register(self._socket, selectors.EVENT_READ)
        self._buffer = b""
        self._auth_secret = auth_secret
        self._require_auth = bool(require_auth)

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
                frame = parse_pose_frame(
                    raw,
                    auth_secret=self._auth_secret,
                    require_auth=self._require_auth,
                )
            except (ValueError, json.JSONDecodeError):
                continue
            if frame is not None:
                latest = frame
        return latest

    def close(self):
        """解除 selector 并关闭 TCP 连接。"""
        self._selector.close()
        self._socket.close()
