import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():

    package_dir = get_package_share_directory('color_object_search')
    nav2_dir = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(
        package_dir, 'maps', 'current_simulation_map.yaml'
    )

    params_file = os.path.join(
        package_dir, 'config', 'nav2_params.yaml'
    )

    nav2_launch = os.path.join(
        nav2_dir, 'launch', 'bringup_launch.py'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='True',
            description='Use Gazebo simulation clock'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file,
                'autostart': 'True',
                'use_rviz': 'False'
            }.items()
        )
    ])
