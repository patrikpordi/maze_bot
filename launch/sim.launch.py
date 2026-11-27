"""
Start the maze simulation:
  Gazebo (Harmonic) + maze world  ->  spawn maze_bot  ->  ros_gz_bridge  ->  robot_state_publisher
  optional: RViz, Foxglove bridge

  ros2 launch maze_bot sim.launch.py                      # Gazebo + RViz
  ros2 launch maze_bot sim.launch.py rviz:=false foxglove:=true
  ros2 launch maze_bot sim.launch.py headless:=true       # no Gazebo GUI (slow laptops)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('maze_bot')
    world = os.path.join(pkg, 'worlds', 'maze.sdf')

    rviz = LaunchConfiguration('rviz')
    foxglove = LaunchConfiguration('foxglove')
    headless = LaunchConfiguration('headless')

    # gz finds model://aruco_N through this path
    resource_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models'))

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            # -r: start running, -s: server only (no GUI)
            'gz_args': PythonExpression(["('-r -s ' if '", headless, "' == 'true' else '-r ') + '",
                                         world, "'"]),
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'maze_bot.urdf.xacro')]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'maze_bot',
                   '-x', '0.4', '-y', '0.6', '-z', '0.02', '-Y', '0.0'],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    rviz_node = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'config', 'maze_bot.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz))

    foxglove_node = Node(
        package='foxglove_bridge', executable='foxglove_bridge',
        parameters=[{'port': 8765, 'use_sim_time': True}],
        condition=IfCondition(foxglove))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Start foxglove_bridge on ws://localhost:8765'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its GUI'),
        resource_path, gz, rsp, spawn, bridge, rviz_node, foxglove_node,
    ])
