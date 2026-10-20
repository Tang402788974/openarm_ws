import json

import pytest

from openarm_pose_teaching.pose_source import (
    FilePoseSource,
    is_frame_stale,
    parse_pose_frame,
)


def metric_frame(seq=1):
    return {
        "type": "pose_frame",
        "seq": seq,
        "tracking_valid": True,
        "metric_source": "astra_depth",
        "control_allowed": True,
        "points_base_m": {
            "shoulder": [0.0, -0.06, 0.5],
            "elbow": [0.0, -0.25, 0.35],
            "wrist": [0.15, -0.4, 0.25],
        },
    }


def test_parse_pose_frame_accepts_metric_points():
    data = metric_frame()
    frame = parse_pose_frame(json.dumps(data))

    assert frame.sequence == 1
    assert frame.points["wrist"] == [0.15, -0.4, 0.25]
    assert frame.control_allowed is True
    assert frame.metric_source == "astra_depth"


def test_parse_pose_frame_rejects_invalid_tracking():
    data = metric_frame()
    data["tracking_valid"] = False

    with pytest.raises(ValueError, match="tracking_valid"):
        parse_pose_frame(json.dumps(data))


def test_file_source_skips_metadata_and_reads_frames(tmp_path):
    path = tmp_path / "frames.jsonl"
    path.write_text(
        json.dumps({"type": "session_meta"}) + "\n"
        + json.dumps(metric_frame(8)) + "\n",
        encoding="utf-8",
    )
    source = FilePoseSource(path)

    frame = source.next_frame()

    assert frame.sequence == 8
    assert source.next_frame() is None


def test_is_frame_stale_uses_receiver_clock():
    assert is_frame_stale(last_received=10.0, now=10.49, timeout=0.5) is False
    assert is_frame_stale(last_received=10.0, now=10.51, timeout=0.5) is True
