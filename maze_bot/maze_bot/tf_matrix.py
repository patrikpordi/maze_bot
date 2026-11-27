#!/usr/bin/env python3
"""
Print the transform between two TF frames as a 4x4 homogeneous matrix.

  ros2 run maze_bot tf_matrix                                  # base_link -> camera_optical_link
  ros2 run maze_bot tf_matrix --ros-args -p parent:=odom -p child:=lidar_link

Compare with the URDF: camera_joint xyz="0.16 0 0.05", camera_optical_joint rpy="-pi/2 0 -pi/2".
The rotation block of base_link -> camera_optical_link should be

    [[ 0  0  1]      camera z (optical axis)  = robot x (forward)
     [-1  0  0]      camera x (image right)   = robot -y
     [ 0 -1  0]]     camera y (image down)    = robot -z

Also try composing by hand: T_a_c = T_a_b @ T_b_c  (try odom->base_link->camera_link).
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from maze_bot.aruco_tf import fmt, tf_to_T


def rpy_from_R(R):
    """ZYX Euler (roll, pitch, yaw) from a rotation matrix, in degrees."""
    pitch = math.asin(-max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.degrees([roll, pitch, yaw])


class TfMatrix(Node):
    def __init__(self):
        super().__init__('tf_matrix')
        self.declare_parameter('parent', 'base_link')
        self.declare_parameter('child', 'camera_optical_link')
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.create_timer(1.0, self.tick)

    def tick(self):
        p = self.get_parameter('parent').value
        c = self.get_parameter('child').value
        try:
            tf = self.buf.lookup_transform(p, c, Time())
        except TransformException as e:
            self.get_logger().info(f'waiting for {p} -> {c}: {e}')
            return
        T = tf_to_T(tf)
        r, pt, y = rpy_from_R(T[:3, :3])
        self.get_logger().info(
            f'\nT_{p}_{c} =\n{fmt(T)}\n'
            f'translation [m]: {fmt(T[:3, 3])}\n'
            f'roll/pitch/yaw [deg]: {r:.1f} {pt:.1f} {y:.1f}\n'
            f'inverse T_{c}_{p} =\n{fmt(np.linalg.inv(T))}')


def main():
    rclpy.init()
    node = TfMatrix()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
