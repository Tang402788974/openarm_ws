import json

import pytest

from openarm_pose_teaching.pose_source import (
    FilePoseSource,
    is_live_frame_allowed,
    parse_pose_frame,
    sign_frame,
    validate_execution_config,
)


def preview_frame(seq=1):
    return {
        "type": "pose_frame",
        "seq": seq,
        "ts": 100.0,
        "tracking_valid": True,
        "metric_source": "normalized_landmarks",
        "control_allowed": False,
        "points_base_m": {
            "shoulder": [0.0, -0.0625, 0.5],
            "elbow": [0.0, -0.25, 0.35],
            "wrist": [0.15, -0.4, 0.25],
        },
    }


def test_file_source_consumes_windows_preview_jsonl(tmp_path):
    path = tmp_path / "preview.jsonl"
    path.write_text(
        json.dumps({"type": "session_meta"}) + "\n"
        + json.dumps(preview_frame()) + "\n"
        + json.dumps({"type": "metadata"}) + "\n",
        encoding="utf-8",
    )
    source = FilePoseSource(path)

    frame = source.next_frame()

    assert frame.sequence == 1
    assert frame.metric_source == "normalized_landmarks"
    assert frame.control_allowed is False
    assert source.next_frame() is None


def test_windows_preview_frame_cannot_enable_live_control():
    frame = parse_pose_frame(json.dumps(preview_frame()), auth_secret="secret")

    assert is_live_frame_allowed(frame) is False


def test_live_requires_authenticated_astra_depth_frame():
    data = preview_frame()
    data["metric_source"] = "astra_depth"
    data["control_allowed"] = True
    signed = sign_frame(data, "secret")
    frame = parse_pose_frame(json.dumps(signed), auth_secret="secret", require_auth=True)

    assert is_live_frame_allowed(frame) is True


def test_live_rejects_unsigned_or_unauthorized_frames():
    data = preview_frame()
    data["metric_source"] = "astra_depth"
    data["control_allowed"] = True

    with pytest.raises(ValueError, match="帧认证失败"):
        parse_pose_frame(json.dumps(data), auth_secret="secret", require_auth=True)

    with pytest.raises(ValueError, match="帧认证失败"):
        parse_pose_frame(
            json.dumps(sign_frame(data, "other")),
            auth_secret="secret",
            require_auth=True,
        )


def test_fake_execution_mode_is_rejected_to_prevent_real_controller_motion():
    with pytest.raises(ValueError, match="preview、simulation 或 live"):
        validate_execution_config("fake", "file", None)


@pytest.mark.parametrize("input_mode", ["file", "tcp"])
def test_preview_execution_mode_allows_offline_and_live_stream_preview(input_mode):
    validate_execution_config("preview", input_mode, None)
