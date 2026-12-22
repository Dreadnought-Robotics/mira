# Localization task: control node + pole approacher + behaviour tree, all printing to this terminal.
# Start these separately first: make alt_master, make camera_zed, detection.launch.py
#
#   ros2 launch mira2_localization localization.launch.py
#   ros2 launch mira2_localization localization.launch.py approach_forward:=1560 centre_tol:=0.08
#
# Every line is prefixed with the process name, e.g. [pole_approacher.py-2].
# Ctrl+C stops all three; control_node then sends its safe stop (disarmed, all 1500).
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# the python scripts are not installed: run them from src/
# install/mira2_localization/share/mira2_localization -> workspace root is 4 levels up
WS = os.path.abspath(os.path.join(get_package_share_directory('mira2_localization'),
                                  '..', '..', '..', '..'))
CONTROL_NODE = os.path.join(WS, 'src', 'mira2_navigation', 'scripts', 'control_node.py')
POLE_APPROACHER = os.path.join(WS, 'src', 'mira2_localization', 'scripts', 'pole_approacher.py')


def generate_launch_description():
    approach_forward = LaunchConfiguration('approach_forward')
    centre_tol = LaunchConfiguration('centre_tol')

    return LaunchDescription([
        DeclareLaunchArgument('approach_forward', default_value='1550',
                              description='forward PWM while approaching a centred pole'),
        DeclareLaunchArgument('centre_tol', default_value='0.05',
                              description='counts as centred when |cx - 0.5| is below this'),

        # same control node as the navigation task (only publisher of /master/commands)
        ExecuteProcess(cmd=['python3', CONTROL_NODE],
                       output='screen', emulate_tty=True),

        ExecuteProcess(cmd=['python3', POLE_APPROACHER, '--ros-args',
                            '-p', ['approach_forward:=', approach_forward],
                            '-p', ['centre_tol:=', centre_tol]],
                       output='screen', emulate_tty=True),

        # the tree waits by itself until the control node is up
        Node(package='mira2_localization', executable='localization_bt',
             output='screen', emulate_tty=True),
    ])
