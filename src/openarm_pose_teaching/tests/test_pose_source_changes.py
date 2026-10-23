from openarm_pose_teaching.pose_source import validate_execution_config


def test_simulation_mode_allows_file_and_tcp_inputs():
    validate_execution_config("simulation", "file", None)
    validate_execution_config("simulation", "tcp", None)
