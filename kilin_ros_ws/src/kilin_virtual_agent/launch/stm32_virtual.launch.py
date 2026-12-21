from launch import LaunchDescription
from launch.actions import Shutdown, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('kilin_ros2_bridge'), 'config', 'stm32.yaml'
    ])
    agent = Node(
        package='kilin_virtual_agent', executable='kilin_stm32_virtual_agent',
        output='screen', on_exit=[Shutdown(reason='Virtual agent exited')])
    bridge = Node(
        package='kilin_ros2_bridge', executable='kilin_stm32_bridge',
        parameters=[config, {'stm32_ip': '127.0.0.1', 'local_ip': '127.0.0.1',
                             'stm32_port': 46001}],
        output='screen', on_exit=[Shutdown(reason='STM32 bridge exited')])
    panel = Node(
        package='kilin_panel', executable='kilin_panel',
        output='screen', on_exit=[Shutdown(reason='Panel exited')])
    return LaunchDescription([
        agent, bridge, TimerAction(period=1.0, actions=[panel])
    ])
