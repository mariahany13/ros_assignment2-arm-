import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('arm_description')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gazebo.launch.py')))

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'arm.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    hardware = Node(
        package='arm_control',
        executable='hardware_bridge',
        parameters=[{'port': LaunchConfiguration('port')}],
        condition=IfCondition(LaunchConfiguration('hardware')),
        output='screen',
    )

    gui = Node(
        package='arm_control',
        executable='arm_gui',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='true'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        gazebo, rviz, hardware, gui,
    ])
