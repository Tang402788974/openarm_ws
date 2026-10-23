"""生成由 OpenArm URDF 正运动学保证可达的离线示教帧。"""

import argparse
import json
from pathlib import Path

import numpy as np

from .retarget_math import SerialChain


def main():
    """生成一个短的可达右臂姿态 JSONL 文件。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--frames", type=int, default=120)
    args = parser.parse_args()
    chain = SerialChain.from_urdf_file(args.urdf, "openarm_right_base_link", "openarm_right_link7")
    output = Path(args.output)
    with output.open("w", encoding="utf-8") as stream:
        for sequence in range(1, args.frames + 1):
            phase = sequence / max(args.frames, 1) * 2.0 * np.pi
            joints = np.array([
                0.15 * np.sin(phase),
                0.45 + 0.08 * np.sin(phase + 0.4),
                0.15 * np.sin(phase + 0.8),
                0.70 + 0.08 * np.sin(phase + 1.0),
                0.10 * np.sin(phase + 1.3),
                0.08 * np.sin(phase + 1.6),
                0.12 * np.sin(phase + 1.9),
            ])
            points = chain.forward_points(joints)
            frame = {
                "type": "pose_frame",
                "seq": sequence,
                "tracking_valid": True,
                "metric_source": "urdf_fk_demo",
                "control_allowed": False,
                "points_base_m": {
                    "shoulder": chain.shoulder_position().round(6).tolist(),
                    "elbow": points["openarm_right_link3"].round(6).tolist(),
                    "wrist": points["openarm_right_link7"].round(6).tolist(),
                },
            }
            stream.write(json.dumps(frame) + "\n")
    print(output)


if __name__ == "__main__":
    main()
