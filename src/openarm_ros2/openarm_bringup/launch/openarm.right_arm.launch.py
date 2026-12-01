import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro


def generate_robot_description(
    context: LaunchContext,
    description_package,
    description_file,
    robot_preset,
    use_fake_hardware,
    can_interface,
    can_fd,
):
    package_name = context.perform_substitution(description_package)
    file_name = context.perform_substitution(description_file)

    xacro_path = os.path.join(
        get_package_share_directory(package_name),
        'assets',
        'robot',
        'openarm_v2.0',
        'urdf',
        file_name,
    )

    return xacro.process_file(
        xacro_path,
        mappings={
            'robot_preset': context.perform_substitution(robot_preset),
            'use_fake_hardware': context.perform_substitution(use_fake_hardware),
            'can_interface': context.perform_substitution(can_interface),
            'can_fd': context.perform_substitution(can_fd),
        },
    ).toprettyxml(indent='  ')


def start_nodes(
    context: LaunchContext,
    description_package,
    description_file,
    robot_preset,
    use_fake_hardware,
    can_interface,
    can_fd,
    controllers_file,
):
    robot_description = generate_robot_description(
        context,
        description_package,
        description_file,
        robot_preset,
        use_fake_hardware,
        can_interface,
        can_fd,
    )
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='both',
            parameters=[
                {'robot_description': robot_description},
                context.perform_substitution(controllers_file),
            ],
        ),
    ]


def spawn_controller(context: LaunchContext):
    actions = [
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[
                'joint_state_broadcaster',
                'right_joint_trajectory_controller',
                '--controller-manager',
                '/controller_manager',
            ],
        )
    ]

    action_model_file = context.perform_substitution(
        LaunchConfiguration('action_model_file')
    )
    if action_model_file:
        action_player_arguments = [action_model_file, '--clip-to-urdf-limits']
        use_fake_hardware = context.perform_substitution(
            LaunchConfiguration('use_fake_hardware')
        ).lower() in ('true', '1')
        if not use_fake_hardware:
            action_player_arguments.extend(['--playback-time-scale', '15'])

        actions.append(
            Node(
                package='openarm_bringup',
                executable='play_action_templates.py',
                name='action_template_player',
                output='screen',
                arguments=action_player_arguments,
            )
        )

    return actions


def generate_launch_description():
    description_package = LaunchConfiguration('description_package')
    description_file = LaunchConfiguration('description_file')

    robot_preset = LaunchConfiguration('robot_preset')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    can_interface = LaunchConfiguration('can_interface')
    can_fd = LaunchConfiguration('can_fd')

    controllers_file = PathJoinSubstitution(
        [
            FindPackageShare('openarm_bringup'),
            'config',
            'controllers',
            'openarm_right_arm_controllers.yaml',
        ]
    )

    rviz_config_file = PathJoinSubstitution(
        [
            FindPackageShare(description_package),
            'rviz',
            'arm_only.rviz',
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'description_package', default_value='openarm_description'
            ),
            DeclareLaunchArgument(
                'description_file', default_value='openarm_v20_right_arm.urdf.xacro'
            ),

            DeclareLaunchArgument('robot_preset', default_value='right_arm'),
            DeclareLaunchArgument('use_fake_hardware', default_value='true'),
            DeclareLaunchArgument('can_interface', default_value='can0'),
            DeclareLaunchArgument('can_fd', default_value='true'),

            DeclareLaunchArgument(
                'action_model_file',
                default_value='',
                description='Optional JSON file containing the action templates.',
            ),

            OpaqueFunction(
                function=start_nodes,
                args=[
                    description_package,
                    description_file,
                    robot_preset,
                    use_fake_hardware,
                    can_interface,
                    can_fd,
                    controllers_file,
                ],
            ),
            rviz_node,
            TimerAction(
                period=1.0,
                actions=[OpaqueFunction(function=spawn_controller)],
            ),
        ]
    )
