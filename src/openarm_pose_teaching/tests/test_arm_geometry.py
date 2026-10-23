import numpy as np
import pytest

from openarm_pose_teaching.pose_teaching_node import default_urdf_path
from openarm_pose_teaching import retarget_math as math


def chain():
    return math.SerialChain.from_urdf_file(default_urdf_path(), "openarm_right_base_link", "openarm_right_link7")


def test_retarget_normalizes_each_bone_to_robot_lengths():
    points = {"shoulder": [1., 2., 3.], "elbow": [1., 2., 2.], "wrist": [2., 2., 2.]}
    targets = math.retarget_arm_points(points, [0., -.1225, 0.], segment_lengths=(.22, .216))
    np.testing.assert_allclose(targets["elbow"], [0., -.1225, -.22])
    np.testing.assert_allclose(targets["wrist"], [.216, -.1225, -.22])
    with pytest.raises(ValueError):
        math.retarget_arm_points({**points, "elbow": points["shoulder"]}, [0., 0., 0.], segment_lengths=(.22, .216))


def test_ik_escapes_straight_arm_singularity_within_joint_limits():
    arm = chain()
    # Independently known planar pose: upper arm down; forearm points +Y.
    targets = [("openarm_right_link4", [0., -.1225, -.22]),
               ("openarm_right_link7", [0., .0935, -.22])]
    result = math.solve_arm_targets(arm, targets, np.zeros(7), position_tolerance=.008)
    assert result.converged
    assert result.position_error_m <= .008
    assert np.all(result.joints >= arm.lower_limits)
    assert np.all(result.joints <= arm.upper_limits)


def test_robot_bone_lengths_cannot_be_rescaled_to_unreachable_lengths():
    points = {"shoulder": [0., 0., 0.], "elbow": [0., 0., -1.], "wrist": [1., 0., -1.]}
    with pytest.raises(ValueError, match="scale"):
        math.retarget_arm_points(points, [0., 0., 0.], scale=.8, segment_lengths=(.22, .216))
