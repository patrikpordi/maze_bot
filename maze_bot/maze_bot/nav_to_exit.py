#!/usr/bin/env python3
"""
Drive out of the maze with Nav2 (nav2_simple_commander).

  ros2 run maze_bot nav_to_exit --ros-args -p use_sim_time:=true
  ros2 run maze_bot nav_to_exit --ros-args -p use_sim_time:=true -p goal_x:=1.8 -p goal_y:=4.2

Needs the simulation and Nav2 running (sim.launch.py + nav.launch.py, not slam:=true:
with SLAM the map only covers what the robot has seen so far, and Nav2 rejects goals
outside it).

Compare with the wall follower: Nav2 *knows the map*, plans the shortest path with a global
planner and follows it with a local controller. The wall follower knows nothing and just
keeps its left hand on the wall.

The script first tells AMCL that the robot is at the spawn pose (start_x/start_y/start_yaw).
If you have already driven the robot somewhere else, restart the simulation first, or set the
start_* parameters to where the robot really is.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(nav: BasicNavigator, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()
    # map frame = Gazebo world frame; the exit is the opening in the east wall at y = 5.4
    for name, default in [('start_x', 0.4), ('start_y', 0.6), ('start_yaw', 0.0),
                          ('goal_x', 6.5), ('goal_y', 5.4), ('goal_yaw', 0.0)]:
        nav.declare_parameter(name, default)
    g = {k: nav.get_parameter(k).value for k in
         ('start_x', 'start_y', 'start_yaw', 'goal_x', 'goal_y', 'goal_yaw')}

    nav.setInitialPose(make_pose(nav, g['start_x'], g['start_y'], g['start_yaw']))
    nav.waitUntilNav2Active()  # waits for AMCL and the navigation stack

    goal = make_pose(nav, g['goal_x'], g['goal_y'], g['goal_yaw'])
    nav.info(f'Going to ({g["goal_x"]:.2f}, {g["goal_y"]:.2f}) in the map frame')
    nav.goToPose(goal)

    i = 0
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        i += 1
        if fb and i % 20 == 0:  # isTaskComplete() spins ~0.1 s -> print every ~2 s
            t = fb.navigation_time.sec
            nav.info(f'{fb.distance_remaining:5.2f} m to go, {t} s so far, '
                     f'{fb.number_of_recoveries} recoveries')

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        nav.info('Out of the maze!')
    elif result == TaskResult.CANCELED:
        nav.warn('Goal was canceled')
    else:
        nav.error('Goal failed - see the Nav2 terminal for the reason')

    nav.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
