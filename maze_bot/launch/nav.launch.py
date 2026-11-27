"""
Nav2 for the maze. Start the simulation first (without its RViz - this file opens a Nav2 RViz):

  ros2 launch maze_bot sim.launch.py rviz:=false
  ros2 launch maze_bot nav.launch.py                 # localise on the known map (AMCL)
  ros2 launch maze_bot nav.launch.py slam:=true      # build the map while driving (slam_toolbox)

Then in RViz click "Nav2 Goal" and pick a point, or run

  ros2 run maze_bot nav_to_exit --ros-args -p use_sim_time:=true

With slam:=true the map starts empty and grows as the lidar sees walls. Nav2 only accepts goals
inside the map built so far, so explore with teleop or short Nav2 goals, then save the map:

  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$HOME/my_maze'}}"

Note: the SLAM map frame starts at the spawn point, not at the Gazebo origin.

Nav2 publishes /cmd_vel, so don't run teleop or the wall follower at the same time.

The map (maps/maze.yaml) is written by tools/generate_maze.py together with the world,
so it always matches the maze exactly. Map frame = Gazebo world frame.
The robot starts localised at the spawn pose (see amcl/initial_pose in config/nav2_params.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    pkg = get_package_share_directory('maze_bot')
    nav2 = get_package_share_directory('nav2_bringup')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            # nav2_bringup evaluates this as Python, so it needs 'True'/'False', not 'true'/'false'
            'slam': PythonExpression(["'", LaunchConfiguration('slam'), "'.lower() == 'true'"]),
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items())

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')),
        launch_arguments={
            'rviz_config': os.path.join(nav2, 'rviz', 'nav2_default_view.rviz'),
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'maze.yaml'),
                              description='Map yaml (ignored with slam:=true)'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='Nav2 parameters'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='Build the map with slam_toolbox instead of AMCL'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start the Nav2 RViz'),
        bringup, rviz,
    ])
