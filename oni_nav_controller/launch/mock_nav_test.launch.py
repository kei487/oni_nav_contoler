"""nav_controller.launch.py with mock sensors (no hardware).

Do not run this on the robot: mock_nav_inputs publishes fake /odom, /livox/imu,
/perception/bbox and /system/state. The controller subscribes to that state
instead of publishing its own.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('oni_nav_controller')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='chase',
            description='Mock /system/state: idle | chase | lost | stop',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'nav_controller.launch.py')),
            launch_arguments={'sim': 'false', 'use_external_system_state': 'true'}.items(),
        ),
        Node(
            package='oni_nav_controller',
            executable='mock_nav_inputs.py',
            name='mock_nav_inputs',
            output='screen',
            parameters=[{'mode': LaunchConfiguration('mode')}],
        ),
    ])
