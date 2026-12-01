import importlib.util
from pathlib import Path
import unittest

from launch import LaunchContext


LAUNCH_FILE = Path(__file__).parents[1] / 'launch' / 'openarm.right_arm.launch.py'
SPEC = importlib.util.spec_from_file_location('openarm_right_arm_launch', LAUNCH_FILE)
LAUNCH_MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH_MODULE)


class OpenArmRightArmLaunchTest(unittest.TestCase):
    def spawn_actions(self, use_fake_hardware, action_model_file):
        context = LaunchContext()
        context.launch_configurations.update(
            {
                'use_fake_hardware': use_fake_hardware,
                'action_model_file': action_model_file,
            }
        )
        return LAUNCH_MODULE.spawn_controller(context)

    def action_players(self, actions):
        return [
            action
            for action in actions
            if action.node_package == 'openarm_bringup'
            and action.node_executable == 'play_action_templates.py'
        ]

    def test_starts_action_player_for_fake_and_real_hardware(self):
        for use_fake_hardware in ('true', 'false'):
            with self.subTest(use_fake_hardware=use_fake_hardware):
                actions = self.spawn_actions(use_fake_hardware, '/tmp/action_model.json')
                players = self.action_players(actions)

                self.assertEqual(len(players), 1)

    def test_slows_only_real_hardware_action_playback(self):
        fake_actions = self.spawn_actions('true', '/tmp/action_model.json')
        real_actions = self.spawn_actions('false', '/tmp/action_model.json')
        fake_arguments = self.action_players(fake_actions)[0]._Node__arguments
        real_arguments = self.action_players(real_actions)[0]._Node__arguments

        self.assertNotIn('--playback-time-scale', fake_arguments)
        scale_index = real_arguments.index('--playback-time-scale')
        self.assertEqual(real_arguments[scale_index + 1], '15')

    def test_skips_action_player_without_a_model_file(self):
        for use_fake_hardware in ('true', 'false'):
            with self.subTest(use_fake_hardware=use_fake_hardware):
                actions = self.spawn_actions(use_fake_hardware, '')

                self.assertEqual(self.action_players(actions), [])


if __name__ == '__main__':
    unittest.main()
