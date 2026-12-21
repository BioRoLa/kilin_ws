from launch import LaunchDescription
from launch.actions import Shutdown, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('kilin_ros2_bridge'), 'config', 'stm32.yaml'
    ])
    bridge = Node(
        package='kilin_ros2_bridge',
        executable='kilin_stm32_bridge',
        name='kilin_stm32_bridge',
        parameters=[config],
        output='screen',
        emulate_tty=True,
        on_exit=[Shutdown(reason='STM32 bridge exited')],
    )
    panel = Node(
        package='kilin_panel',
        executable='kilin_panel',
        output='screen',
        emulate_tty=True,
        on_exit=[Shutdown(reason='Panel exited')],
    )
    return LaunchDescription([bridge, TimerAction(period=1.0, actions=[panel])])
