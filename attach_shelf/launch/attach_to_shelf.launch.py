import os
import launch
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('attach_shelf'),
        'rviz',
        'rviz_config.rviz'
    )

    # Nodes
    obstacle_arg = DeclareLaunchArgument(
        'obstacle',
        description='Distance to stop before an obstacle'
    )

    degrees_arg = DeclareLaunchArgument(
        'degrees',
        description='Degrees to turn to approach cart'
    )

    final_approach_arg = DeclareLaunchArgument(
        'final_approach',
        description='Wether to initial the final approach'
    )

    obstacle = LaunchConfiguration('obstacle')
    degrees = LaunchConfiguration('degrees')
    final_approach = LaunchConfiguration('final_approach')

    pre_approach_node = Node(
        package='attach_shelf',
        executable='pre_approach_v2_exe',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'obstacle': ParameterValue(obstacle, value_type=float),
            'degrees': ParameterValue(degrees, value_type=float),
            'final_approach': ParameterValue(final_approach, value_type=bool),
        }],
    )

    attach_service_node = Node(
        package='attach_shelf',
        executable='approach_s_server_exe',
        arguments=[],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return launch.LaunchDescription([
        rviz_node,
        pre_approach_node,
        attach_service_node,
        obstacle_arg,
        degrees_arg,
        final_approach_arg
    ])