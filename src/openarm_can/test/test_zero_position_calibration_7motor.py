"""Tests for the seven-motor arm zero-position calibration command."""

from importlib.machinery import SourceFileLoader
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch


SCRIPT = (
    Path(__file__).parents[1]
    / 'setup'
    / 'openarm-can-zero-position-calibration-7motor'
)
MODULE_NAME = 'zero_position_calibration_7motor'
LOADER = SourceFileLoader(MODULE_NAME, str(SCRIPT))
SPEC = importlib.util.spec_from_loader(MODULE_NAME, LOADER)
CALIBRATION = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CALIBRATION)


class ZeroPositionCalibration7MotorTest(unittest.TestCase):
    """Check arm-only setup and limit-search safety guards."""

    def test_registers_seven_arm_joints_and_no_gripper(self):
        """The procedure exposes exactly the seven right-arm joints."""
        self.assertEqual(
            [joint.name for joint in CALIBRATION.JointID],
            ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'J7'],
        )
        self.assertEqual(
            set(CALIBRATION.MECH_LIM_V2_RIGHT), set(CALIBRATION.JointID)
        )

    def test_initializes_only_the_seven_arm_motors(self):
        """The CAN setup does not register a gripper motor."""
        openarm = Mock()
        with patch.object(CALIBRATION.oa, 'OpenArm', return_value=openarm):
            result = CALIBRATION.connect_arm('can0')

        self.assertIs(result, openarm)
        openarm.init_arm_motors.assert_called_once()
        self.assertEqual(
            openarm.init_arm_motors.call_args.args[1], list(range(1, 8))
        )
        self.assertEqual(
            openarm.init_arm_motors.call_args.args[2], list(range(17, 24))
        )
        openarm.init_gripper_motor.assert_not_called()

    def test_rejects_a_missing_or_misidentified_arm_motor(self):
        """A bad Master ID aborts before limit-seeking motion."""
        openarm = Mock()
        arm = Mock()
        arm.get_motors.return_value = [
            Mock(get_param=Mock(return_value=17 + index)) for index in range(7)
        ]
        arm.get_motors.return_value[4].get_param.return_value = 99

        with self.assertRaisesRegex(RuntimeError, 'J5.*Master ID'):
            CALIBRATION.verify_arm_motors(openarm, arm)

        openarm.set_callback_mode_all.assert_called_with(
            CALIBRATION.oa.CallbackMode.PARAM
        )

    def test_switches_to_state_feedback_after_motor_ids_are_verified(self):
        """Use state feedback only after all motor IDs pass validation."""
        openarm = Mock()
        arm = Mock()
        arm.get_motors.return_value = [
            Mock(get_param=Mock(return_value=17 + index)) for index in range(7)
        ]

        CALIBRATION.verify_arm_motors(openarm, arm)

        openarm.set_callback_mode_all.assert_called_with(
            CALIBRATION.oa.CallbackMode.STATE
        )

    def test_retries_a_motor_id_response_that_was_missed_once(self):
        """Retry the read-only ID check if one broadcast response is lost."""
        openarm = Mock()
        arm = Mock()

        def motors_with_missing_j3():
            motors = [
                Mock(get_param=Mock(return_value=17 + index)) for index in range(7)
            ]
            motors[2].get_param.return_value = -1.0
            return motors

        def motors_with_all_ids():
            return [
                Mock(get_param=Mock(return_value=17 + index)) for index in range(7)
            ]

        arm.get_motors.side_effect = [motors_with_missing_j3(), motors_with_all_ids()]

        with patch.object(CALIBRATION.time, 'sleep'):
            CALIBRATION.verify_arm_motors(openarm, arm)

        self.assertEqual(openarm.query_param_all.call_count, 2)
        openarm.set_callback_mode_all.assert_called_with(
            CALIBRATION.oa.CallbackMode.STATE
        )

    def test_stops_search_when_mechanical_stop_is_not_detected(self):
        """A limit search without contact feedback must time out."""
        motor = Mock(get_position=Mock(return_value=0.0),
                     get_velocity=Mock(return_value=0.0),
                     get_torque=Mock(return_value=0.0))
        arm = Mock(get_motors=Mock(return_value=[motor] * 7))
        arm.mit_control_one = Mock()
        clock = [0.0]

        def advance_clock():
            clock[0] += 0.01
            return clock[0]

        with patch.object(CALIBRATION.time, 'monotonic', side_effect=advance_clock), \
             patch.object(CALIBRATION.time, 'sleep'):
            with self.assertRaisesRegex(TimeoutError, 'J1.*limit search timed out'):
                CALIBRATION.bump_to_limit(
                    Mock(recv_all=Mock()),
                    arm,
                    CALIBRATION.JointID.J1,
                    CALIBRATION.MECH_LIM_V2_RIGHT,
                    max_search_seconds=0.02,
                )

        self.assertLessEqual(arm.mit_control_one.call_count, 2)

    def test_search_is_bounded_by_remaining_joint_travel(self):
        """A joint at its endpoint gets only the configured margin."""
        upper_limit = CALIBRATION.MECH_LIM_V2_RIGHT[CALIBRATION.JointID.J5][1]
        motor = Mock(get_position=Mock(return_value=upper_limit),
                     get_velocity=Mock(return_value=0.0),
                     get_torque=Mock(return_value=0.0))
        arm = Mock(get_motors=Mock(return_value=[motor] * 7))
        arm.mit_control_one = Mock()
        clock = [0.0]

        def advance_clock():
            clock[0] += 0.0001
            return clock[0]

        with patch.object(CALIBRATION.time, 'monotonic', side_effect=advance_clock), \
             patch.object(CALIBRATION.time, 'sleep'):
            with self.assertRaisesRegex(TimeoutError, 'J5.*exceeded travel'):
                CALIBRATION.bump_to_limit(
                    Mock(recv_all=Mock()),
                    arm,
                    CALIBRATION.JointID.J5,
                    CALIBRATION.MECH_LIM_V2_RIGHT,
                )

        self.assertLessEqual(arm.mit_control_one.call_count, 26)


if __name__ == '__main__':
    unittest.main()
