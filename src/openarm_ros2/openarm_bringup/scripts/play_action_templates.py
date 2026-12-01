#!/usr/bin/env python3

import argparse
import json
import math


THEME_IDS = (1, 2, 3)
JOINT_COUNT = 7
STARTUP_RAMP_US = 1_000_000
JOINT_LIMITS = (
    (-1.3963, 3.4907),
    (-0.17453, 3.3161),
    (-1.5708, 1.5708),
    (0.0, 2.4435),
    (-1.5708, 1.5708),
    (-0.7854, 0.7854),
    (-1.5708, 1.5708),
)


def point_time(grid_time_us):
    if not isinstance(grid_time_us, int) or isinstance(grid_time_us, bool) or grid_time_us < 0:
        raise ValueError('grid_time_us must be a non-negative integer')
    seconds, microseconds = divmod(grid_time_us, 1_000_000)
    return seconds, microseconds * 1000


def playback_time(grid_time_us, playback_time_scale=1.0):
    point_time(grid_time_us)
    if (
        isinstance(playback_time_scale, bool)
        or not isinstance(playback_time_scale, (int, float))
        or not math.isfinite(playback_time_scale)
        or playback_time_scale <= 0
    ):
        raise ValueError('playback time scale must be a positive finite number')
    scaled_grid_time_us = round(grid_time_us * playback_time_scale)
    return point_time(scaled_grid_time_us + STARTUP_RAMP_US)


def clip_positions(positions):
    return [
        min(upper, max(lower, value))
        for value, (lower, upper) in zip(positions, JOINT_LIMITS)
    ]


def load_action_model(path):
    with open(path, encoding='utf-8') as model_file:
        model = json.load(model_file)

    if model.get('angle_unit') != 'rad':
        raise ValueError("action model angle_unit must be 'rad'")
    if model.get('joint_order') != [f'J{index}' for index in range(1, JOINT_COUNT + 1)]:
        raise ValueError('action model joint_order must be J1 through J7')

    templates = sorted(model.get('templates', []), key=lambda template: template['theme_id'])
    if [template['theme_id'] for template in templates] != list(THEME_IDS):
        raise ValueError('action model must contain themes 1, 2, and 3 exactly once')

    for template in templates:
        previous_time = -1
        for sample in template.get('samples', []):
            if sample.get('theme_id') != template['theme_id']:
                raise ValueError('sample theme_id does not match its template')
            grid_time_us = sample.get('grid_time_us')
            point_time(grid_time_us)
            if grid_time_us <= previous_time:
                raise ValueError('template sample times must be strictly increasing')
            previous_time = grid_time_us

            positions = sample.get('prosthesis_joint_ref_rad')
            if not isinstance(positions, list) or len(positions) != JOINT_COUNT:
                raise ValueError(f'each sample must contain {JOINT_COUNT} joint positions')
            if any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                for value in positions
            ):
                raise ValueError('joint positions must be finite numbers')

        if not template.get('samples'):
            raise ValueError(f"theme {template['theme_id']} has no samples")

    joint_names = [f'openarm_right_joint{index}' for index in range(1, JOINT_COUNT + 1)]
    return joint_names, templates


def play_templates(
    joint_names,
    templates,
    ros_arguments,
    clip_to_urdf_limits,
    playback_time_scale,
):
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    class TemplatePlayer(Node):
        def __init__(self):
            super().__init__('action_template_player')
            self.action_client = ActionClient(
                self,
                FollowJointTrajectory,
                '/right_joint_trajectory_controller/follow_joint_trajectory',
            )

        def play(self):
            while rclpy.ok() and not self.action_client.wait_for_server(timeout_sec=2.0):
                self.get_logger().info('Waiting for right arm trajectory controller...')
            if not rclpy.ok():
                return

            for template in templates:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory = JointTrajectory()
                goal.trajectory.joint_names = joint_names
                clipped_counts = [0] * JOINT_COUNT
                for sample in template['samples']:
                    point = JointTrajectoryPoint()
                    positions = sample['prosthesis_joint_ref_rad']
                    if clip_to_urdf_limits:
                        point.positions = clip_positions(positions)
                        for index, (original, clipped) in enumerate(
                            zip(positions, point.positions)
                        ):
                            clipped_counts[index] += original != clipped
                    else:
                        point.positions = positions
                    point.time_from_start.sec, point.time_from_start.nanosec = playback_time(
                        sample['grid_time_us'], playback_time_scale
                    )
                    goal.trajectory.points.append(point)

                theme_id = template['theme_id']
                if any(clipped_counts):
                    clipped_joints = ', '.join(
                        f'J{index + 1}={count} samples'
                        for index, count in enumerate(clipped_counts)
                        if count
                    )
                    self.get_logger().warning(
                        f'Theme {theme_id}: clipped out-of-limit simulation values: '
                        f'{clipped_joints}'
                    )
                self.get_logger().info(f'Playing action template {theme_id}')
                goal_future = self.action_client.send_goal_async(goal)
                rclpy.spin_until_future_complete(self, goal_future)
                goal_handle = goal_future.result()
                if goal_handle is None or not goal_handle.accepted:
                    raise RuntimeError(f'controller rejected theme {theme_id}')

                result_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, result_future)
                wrapped_result = result_future.result()
                if wrapped_result is None or wrapped_result.result.error_code != 0:
                    error_code = (
                        'unknown' if wrapped_result is None else wrapped_result.result.error_code
                    )
                    raise RuntimeError(f'theme {theme_id} failed with error {error_code}')

                self.get_logger().info(f'Finished action template {theme_id}')

    rclpy.init(args=ros_arguments)
    player = TemplatePlayer()
    try:
        player.play()
    finally:
        player.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(
        description='Play action_model.json templates through the right arm controller'
    )
    parser.add_argument('action_model_file')
    parser.add_argument('--clip-to-urdf-limits', action='store_true')
    parser.add_argument('--playback-time-scale', type=float, default=1.0)
    arguments, ros_arguments = parser.parse_known_args()
    joint_names, templates = load_action_model(arguments.action_model_file)

    play_templates(
        joint_names,
        templates,
        ros_arguments,
        arguments.clip_to_urdf_limits,
        arguments.playback_time_scale,
    )


if __name__ == '__main__':
    main()
