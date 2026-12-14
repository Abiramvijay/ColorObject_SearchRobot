import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    turtlebot_pkg = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
    project_pkg = get_package_share_directory('color_object_search')

    world = os.path.join(
        project_pkg,
        'worlds',
        'color_search_world.world'
    )

    launch_dir = os.path.join(turtlebot_pkg, 'launch')

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    gui = LaunchConfiguration('gui')

    # Ensure TurtleBot3 Burger with camera is always selected
    set_tb3_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger_cam')

    # Ensure custom red_ball model and Gazebo GUI mouse-spawner plugin are discoverable
    models_dir = os.path.join(project_pkg, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path_val = (
        f'{models_dir}{os.pathsep}{existing_model_path}'
        if existing_model_path
        else models_dir
    )
    set_gazebo_model_path = SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path_val)

    plugin_dirs = [os.path.join(get_package_prefix('color_object_search'), 'lib')]
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    if existing_plugin_path:
        plugin_dirs.append(existing_plugin_path)
    set_gazebo_plugin_path = SetEnvironmentVariable(
        'GAZEBO_PLUGIN_PATH', os.pathsep.join(plugin_dirs)
    )

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(gui)
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='-2.0',
            description='Initial robot X coordinate'
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='-0.5',
            description='Initial robot Y coordinate'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch Gazebo GUI client'
        ),
        set_tb3_model,
        set_gazebo_model_path,
        set_gazebo_plugin_path,
        gazebo_server,
        gazebo_client,
        robot_state_publisher,
        spawn_robot
    ])
