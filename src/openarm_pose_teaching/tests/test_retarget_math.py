from pathlib import Path

import numpy as np

from openarm_pose_teaching.retarget_math import SerialChain, solve_position_ik


URDF = """\
<robot name="test_arm">
  <link name="base"/><link name="link1"/><link name="link2"/><link name="tip"/>
  <joint name="joint1" type="revolute">
    <parent link="base"/><child link="link1"/><origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="1" velocity="2"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/><origin xyz="1 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="-1.57" upper="1.57" effort="1" velocity="2"/>
  </joint>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="tip"/><origin xyz="1 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="-1.57" upper="1.57" effort="1" velocity="2"/>
  </joint>
</robot>
"""


def test_serial_chain_fk_uses_joint_origins_and_axes(tmp_path: Path):
    urdf_path = tmp_path / "arm.urdf"
    urdf_path.write_text(URDF, encoding="utf-8")
    chain = SerialChain.from_urdf_file(urdf_path, "base", "tip")

    position, _ = chain.forward(np.zeros(3))

    np.testing.assert_allclose(position, [2.0, 0.0, 0.0], atol=1e-8)


def test_position_ik_converges_to_fk_generated_target(tmp_path: Path):
    urdf_path = tmp_path / "arm.urdf"
    urdf_path.write_text(URDF, encoding="utf-8")
    chain = SerialChain.from_urdf_file(urdf_path, "base", "tip")
    expected = np.array([0.4, -0.7, 0.2])
    target, _ = chain.forward(expected)

    result = solve_position_ik(chain, target, np.zeros(3), max_iterations=160)

    assert result.converged
    assert result.position_error_m < 1e-4
    np.testing.assert_allclose(chain.forward(result.joints)[0], target, atol=1e-4)


def test_position_ik_respects_joint_limits(tmp_path: Path):
    urdf_path = tmp_path / "arm.urdf"
    urdf_path.write_text(URDF, encoding="utf-8")
    chain = SerialChain.from_urdf_file(urdf_path, "base", "tip")

    result = solve_position_ik(chain, [0.0, 2.0, 0.0], np.zeros(3), max_iterations=5)

    assert np.all(result.joints >= chain.lower_limits)
    assert np.all(result.joints <= chain.upper_limits)
