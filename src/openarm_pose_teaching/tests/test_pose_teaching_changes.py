from pathlib import Path
from types import SimpleNamespace

import pytest

from openarm_pose_teaching.pose_source import (
    is_execution_hardware_allowed,
    should_report_cancel_rejected,
    validate_execution_config,
)
from openarm_pose_teaching.pose_teaching_node import default_urdf_path
from openarm_pose_teaching.pose_teaching_node import PoseTeachingNode


@pytest.mark.parametrize("result_done, expected", [(True, False), (False, True)])
def test_cancel_rejection_is_reported_only_while_action_is_active(result_done, expected):
    assert should_report_cancel_rejected([], result_done) is expected


@pytest.mark.parametrize("mode", ["simulation", "live"])
def test_mixed_or_empty_hardware_never_permits_motion(mode):
    assert not is_execution_hardware_allowed(mode, [])
    assert not is_execution_hardware_allowed(mode, [
        "mock_components/GenericSystem", "openarm_hardware/OpenArmHW",
    ])


@pytest.mark.parametrize("manager_names", [[], ["controller_manager", "controller_manager"]])
def test_ambiguous_controller_manager_cancels_before_reading_input(manager_names):
    statuses, cancellations = [], []
    node = SimpleNamespace(
        _execution_mode="simulation", _hardware_allowed=True,
        get_node_names=lambda: manager_names,
        _cancel_active_goal=cancellations.append,
        _publish_status=statuses.append,
    )
    PoseTeachingNode._tick(node)
    assert node._hardware_allowed is False
    assert cancellations == ["ambiguous_controller_manager"]
    assert statuses == ["HOLD ambiguous_controller_manager"]


def test_simulation_mode_allows_file_and_tcp_inputs():
    validate_execution_config("simulation", "file", None)
    validate_execution_config("simulation", "tcp", None)


def test_motion_requires_the_matching_simulated_or_real_hardware_plugin():
    assert is_execution_hardware_allowed("simulation", ["mock_components/GenericSystem"])
    assert not is_execution_hardware_allowed("simulation", ["openarm_hardware/OpenArmHW"])
    assert is_execution_hardware_allowed("live", ["openarm_hardware/OpenArmHW"])
    assert not is_execution_hardware_allowed("live", ["mock_components/GenericSystem"])


def test_default_urdf_path_resolves_to_the_checked_out_openarm_description():
    from pathlib import Path

    from openarm_pose_teaching.pose_teaching_node import default_urdf_path

    path = Path(default_urdf_path())
    assert path.is_file()
    assert path.name == "openarm_v20_right_arm.urdf"


def test_default_urdf_path_points_to_existing_openarm_description_file():
    path = Path(default_urdf_path())
    assert path.is_file()
    assert path.name == "openarm_v20_right_arm.urdf"
