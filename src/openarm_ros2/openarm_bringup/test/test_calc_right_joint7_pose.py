import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))

from calc_right_joint7_pose import forward_kinematics


class RightJoint7PoseTest(unittest.TestCase):
    def test_given_joint_positions(self):
        position, quaternion = forward_kinematics(
            [
                1.2415121690699635,
                0.25463492790112063,
                -1.5619516289005873,
                1.1591134508278014,
                -0.0013351644159609322,
                0.78679331654841,
                -0.019264515144579164,
            ]
        )

        expected_position = (
            0.32836766604597467,
            -0.008125525716290688,
            -0.11036130271807218,
        )
        expected_quaternion = (
            -0.38156667715451598,
            -0.45273221237074956,
            0.59110898579932347,
            0.54775047391530685,
        )

        for actual, expected in zip(position, expected_position):
            self.assertAlmostEqual(actual, expected, places=12)
        for actual, expected in zip(quaternion, expected_quaternion):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_quaternion_is_normalized(self):
        _, quaternion = forward_kinematics([0.0] * 7)
        norm = sum(value * value for value in quaternion) ** 0.5
        self.assertAlmostEqual(norm, 1.0, places=12)


if __name__ == "__main__":
    unittest.main()
