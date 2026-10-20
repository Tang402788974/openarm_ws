import numpy as np

from openarm_pose_teaching.trajectory import build_joint_trajectory, limit_joint_step


JOINTS = [f"openarm_right_joint{i}" for i in range(1, 8)]


def test_limit_joint_step_clamps_each_joint_delta():
    current = np.zeros(3)
    target = np.array([0.2, -0.1, 0.03])

    result = limit_joint_step(current, target, 0.05)

    np.testing.assert_allclose(result, [0.05, -0.05, 0.03])


def test_build_joint_trajectory_has_current_and_target_points():
    current = np.zeros(7)
    target = np.arange(7, dtype=float) / 10.0

    message = build_joint_trajectory(JOINTS, current, target, 0.25)

    assert list(message.joint_names) == JOINTS
    assert len(message.points) == 2
    assert list(message.points[0].positions) == [0.0] * 7
    assert list(message.points[1].positions) == list(target)
    assert message.points[1].time_from_start.nanosec == 250000000
