"""
Record a rosbag (MCAP format - opens in PlotJuggler with its MCAP loader).

  ros2 launch maze_bot record.launch.py                    # sensors, odom, tf, cmd_vel, debug topics
  ros2 launch maze_bot record.launch.py camera:=true       # + camera images (~14 MB/s!)
  ros2 launch maze_bot record.launch.py bag:=run1          # choose the output folder name
  ros2 launch maze_bot sim.launch.py record:=true          # start recording together with the sim

Stop with Ctrl-C. The bag is a folder (default: maze_bot_<date>_<time> in the current directory).
On Ctrl-C launch reports "process has died ... exit code 2": that is just how `ros2 bag` exits
after SIGINT - the bag is complete.

  ros2 bag info <bag>                      # what's inside
  ros2 bag play <bag>                      # replay (the recorded /clock is replayed too, so run
                                           #   nodes and RViz with use_sim_time:=true; no Gazebo needed)
  ros2 bag play <bag> --topics /scan /odom # replay only some topics
"""
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# What we record. Everything is small except the images.
TOPICS = [
    '/clock',
    '/tf', '/tf_static', '/robot_description', '/joint_states',
    '/odom', '/cmd_vel',
    '/scan', '/scan/points', '/imu',   # /scan/points: PlotJuggler's 3D view draws PointCloud2
    '/map', '/plan',                   # Nav2 (only there while nav.launch.py runs)
    '/wall_follower/front', '/wall_follower/left', '/wall_follower/error', '/wall_follower/state',
    '/aruco/markers',
]
CAMERA_TOPICS = ['/camera/image_raw', '/camera/camera_info', '/aruco/image']


def make_recorder(context):
    bag = LaunchConfiguration('bag').perform(context)
    if not bag:
        bag = datetime.now().strftime('maze_bot_%Y-%m-%d_%H-%M-%S')
    topics = list(TOPICS)
    if LaunchConfiguration('camera').perform(context).lower() == 'true':
        topics += CAMERA_TOPICS
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record',
             '--storage', 'mcap',
             '--use-sim-time',   # bag timestamps = Gazebo time, so pausing Gazebo leaves no gaps
             '--output', bag,
             '--topics', *topics],
        output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='',
                              description='Output folder (must not exist). '
                                          'Empty: maze_bot_<date>_<time>'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Also record camera images (large!)'),
        OpaqueFunction(function=make_recorder),
    ])
