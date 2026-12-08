import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('lab3_robot_control')
    urdf_path = os.path.join(pkg_share, 'urdf', 'single_joint.urdf')
    controllers_path = os.path.join(pkg_share, 'config', 'controllers.yaml')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_path],
        remappings=[('~/robot_description', '/robot_description')],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    pos_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_position_controller'],
        output='screen',
    )

    # Завантажуємо другий контролер у стані inactive, щоб уникнути конфлікту ресурсів на старті
    traj_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller', '--inactive'],
        output='screen',
    )

    return LaunchDescription([
        robot_state_pub,
        control_node,
        jsb_spawner,
        pos_ctrl_spawner,
        traj_ctrl_spawner,
    ])