from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """启动姿态示教节点，默认使用离线文件且不控制真实硬件。"""
    return LaunchDescription([
        DeclareLaunchArgument("input_mode", default_value="file"),
        DeclareLaunchArgument("input_path", default_value=""),
        DeclareLaunchArgument("tcp_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("tcp_port", default_value="8767"),
        DeclareLaunchArgument("execution_mode", default_value="preview"),
        Node(
            package="openarm_pose_teaching",
            executable="pose_teaching_node",
            name="openarm_pose_teaching",
            output="screen",
            parameters=[{
                "input_mode": LaunchConfiguration("input_mode"),
                "input_path": LaunchConfiguration("input_path"),
                "tcp_host": LaunchConfiguration("tcp_host"),
                "tcp_port": LaunchConfiguration("tcp_port"),
                "execution_mode": LaunchConfiguration("execution_mode"),
            }],
        ),
    ])
