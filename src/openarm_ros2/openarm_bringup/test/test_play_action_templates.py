import json
from pathlib import Path
import sys
import tempfile
import unittest


class PlayActionTemplatesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
        import play_action_templates

        cls.clip_positions = staticmethod(play_action_templates.clip_positions)
        cls.load_action_model = staticmethod(play_action_templates.load_action_model)
        cls.playback_time = staticmethod(
            getattr(play_action_templates, 'playback_time', None)
        )
        cls.point_time = staticmethod(play_action_templates.point_time)

    def write_model(self, templates):
        model = {
            'angle_unit': 'rad',
            'joint_order': [f'J{index}' for index in range(1, 8)],
            'templates': templates,
        }
        temporary_file = tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False)
        with temporary_file:
            json.dump(model, temporary_file)
        self.addCleanup(Path(temporary_file.name).unlink, missing_ok=True)
        return temporary_file.name

    def test_loads_the_three_themes_in_order_and_maps_right_arm_joints(self):
        templates = [
            {
                'theme_id': theme_id,
                'samples': [
                    {
                        'theme_id': theme_id,
                        'grid_time_us': 10000,
                        'prosthesis_joint_ref_rad': [float(theme_id)] * 7,
                    }
                ],
            }
            for theme_id in (3, 1, 2)
        ]

        joint_names, loaded_templates = self.load_action_model(self.write_model(templates))

        self.assertEqual(
            joint_names,
            [f'openarm_right_joint{index}' for index in range(1, 8)],
        )
        self.assertEqual([template['theme_id'] for template in loaded_templates], [1, 2, 3])
        self.assertEqual(loaded_templates[0]['samples'][0]['prosthesis_joint_ref_rad'], [1.0] * 7)

    def test_converts_microseconds_to_ros_duration_fields(self):
        self.assertEqual(self.point_time(6530123), (6, 530123000))

    def test_adds_a_one_second_ramp_before_each_template(self):
        self.assertIsNotNone(self.playback_time)
        self.assertEqual(self.playback_time(0), (1, 0))
        self.assertEqual(self.playback_time(6530123), (7, 530123000))

    def test_scales_template_duration_without_scaling_the_startup_ramp(self):
        self.assertEqual(self.playback_time(1000000, 15.0), (16, 0))

    def test_rejects_nonpositive_playback_time_scale(self):
        with self.assertRaisesRegex(ValueError, 'playback time scale'):
            self.playback_time(1000000, 0.0)

    def test_rejects_samples_with_wrong_joint_count(self):
        templates = [
            {
                'theme_id': theme_id,
                'samples': [
                    {
                        'theme_id': theme_id,
                        'grid_time_us': 0,
                        'prosthesis_joint_ref_rad': [0.0] * (6 if theme_id == 2 else 7),
                    }
                ],
            }
            for theme_id in (1, 2, 3)
        ]

        with self.assertRaisesRegex(ValueError, '7 joint positions'):
            self.load_action_model(self.write_model(templates))

    def test_rejects_boolean_joint_positions(self):
        templates = [
            {
                'theme_id': theme_id,
                'samples': [
                    {
                        'theme_id': theme_id,
                        'grid_time_us': 0,
                        'prosthesis_joint_ref_rad': [True] + [0.0] * 6,
                    }
                ],
            }
            for theme_id in (1, 2, 3)
        ]

        with self.assertRaisesRegex(ValueError, 'finite numbers'):
            self.load_action_model(self.write_model(templates))

    def test_clips_positions_to_right_arm_urdf_limits(self):
        positions = [-2.0, -1.0, 2.0, -1.0, 2.0, 1.135, -2.0]

        self.assertEqual(
            self.clip_positions(positions),
            [-1.3963, -0.17453, 1.5708, 0.0, 1.5708, 0.7854, -1.5708],
        )

    def test_keeps_positions_within_right_arm_urdf_limits(self):
        positions = [0.1, 0.2, -0.3, 0.4, -0.5, 0.6, -0.7]

        self.assertEqual(self.clip_positions(positions), positions)


if __name__ == '__main__':
    unittest.main()
