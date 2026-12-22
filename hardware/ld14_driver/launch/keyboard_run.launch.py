from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    cmd_vel_bridge = Node(
        package='ld14_driver',
        executable='cmd_vel_bridge',
        name='cmd_vel_bridge',
        parameters=[{'mode': 'key'}],
        output='screen'
    )

    teleop = ExecuteProcess(
        cmd=['xterm', '-e',
             'ros2 run teleop_twist_keyboard teleop_twist_keyboard'],
        output='screen'
    )

    return LaunchDescription([
        cmd_vel_bridge,
        teleop,
    ])
