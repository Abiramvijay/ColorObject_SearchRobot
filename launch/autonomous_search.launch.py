import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('color_object_search')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    auto_spawn_ball = LaunchConfiguration('auto_spawn_ball')
    spawn_seed = LaunchConfiguration('spawn_seed')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': gui,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    rviz_config = os.path.join(pkg_dir, 'rviz', 'color_object_search.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    color_search_node = Node(
        package='color_object_search',
        executable='color_search_node',
        name='color_search_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'auto_spawn_ball': auto_spawn_ball,
            'spawn_seed': spawn_seed,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch Gazebo GUI client',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'auto_spawn_ball',
            default_value='false',
            description=(
                'Automatically spawn a red ball at a random free location '
                '(false waits for user mouse placement)'
            ),
        ),
        DeclareLaunchArgument(
            'spawn_seed',
            default_value='-1',
            description='Random seed for ball spawning (-1 for random)',
        ),
        simulation,
        navigation,
        rviz_node,
        color_search_node,
    ])
