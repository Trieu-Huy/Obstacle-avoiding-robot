
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('ld14_driver')

    rviz_config = os.path.join(
        pkg_share, 'rviz', 'ld14.rviz'
    )

    urdf_file = os.path.join(
        pkg_share, 'urdf', 'robot.urdf'
    )

    with open(urdf_file, 'r') as file:
        robot_description = file.read()

    # Environment for RViz2 on Raspberry Pi 5
    set_env_qt = SetEnvironmentVariable(
        'QT_QPA_PLATFORM', 'xcb'
    )

    set_env_gl = SetEnvironmentVariable(
        'LIBGL_ALWAYS_SOFTWARE', '1'
    )

    # 1. LD14 LiDAR driver
    ld14_node = Node(
        package='ld14_driver',
        executable='ld14_node',
        name='ld14_node',
        output='screen'
    )

    # 2. Publish robot model and TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description
        }],
        output='screen'
    )

    # 3. Obstacle avoidance
    obstacle_avoidance = Node(
        package='ld14_driver',
        executable='obstacle_avoidance',
        name='obstacle_avoidance',
        output='screen'
    )

    # 4. Bridge cmd_vel to STM32
    cmd_vel_bridge = Node(
        package='ld14_driver',
        executable='cmd_vel_bridge',
        name='cmd_vel_bridge',
        parameters=[{'mode': 'lidar'}],
        output='screen'
    )

    # 5. RViz2
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        set_env_qt,
        set_env_gl,
        ld14_node,
        robot_state_publisher,
        obstacle_avoidance,
        cmd_vel_bridge,
        rviz2
    ])

