import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('arm_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    controllers_yaml = os.path.join(pkg, 'config', 'controllers.yaml')

    with open(os.path.join(pkg, 'urdf', 'arm.urdf'), 'r') as f:
        robot_description = f.read().replace('CONTROLLERS_YAML', controllers_yaml)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'arm'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller','--param-file',controllers_yaml],
        output='screen',
    )

    gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--param-file',
                   controllers_yaml],
        output='screen',
    )

    # Order: spawn robot -> joint_state_broadcaster -> arm_controller
    start_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster]))
    start_arm = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster,
                      on_exit=[arm_controller]))

    start_gripper = RegisterEventHandler(
        OnProcessExit(target_action=arm_controller,
                      on_exit=[gripper_controller]))

    return LaunchDescription([
        gz_sim, robot_state_publisher, spawn, bridge, start_jsb, start_arm, start_gripper])
