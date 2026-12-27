"""The part of navigation/launch/nvblox_nav.launch.py that is left with USE_VSLAM=false USE_NVBLOX=false.

use_nvblox:=true selects nav2_nvblox.yaml, from which without_nvblox.py has removed the nvblox layers.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    share = get_package_share_directory('navigation')
    return LaunchDescription([
        DeclareLaunchArgument('use_nvblox', default_value='false'),
        DeclareLaunchArgument('planner', default_value='smac2d'),     # smac2d or navfn
        DeclareLaunchArgument('map_update_interval', default_value='1.0'),
        SetParameter(name='use_sim_time', value=True),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[os.path.join(share, 'config', 'filtering', 'ekf.yaml')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'lidar_nav.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
    ])
