#!/usr/bin/env python3
"""
Left-hand wall follower ("keep your left hand on the wall").

Reads /scan (sensor_msgs/LaserScan), publishes /cmd_vel (geometry_msgs/Twist).

Scan convention (REP-103): angle 0 = straight ahead (+x of the lidar),
positive angles = counter-clockwise, so +90 deg is the robot's LEFT.

Three-state machine, evaluated every scan:

    1. TURN_RIGHT  - something is in front (within +-20 deg): rotate right on the spot.
    2. FIND_WALL   - no wall on the left: drive a left arc to go around the
                     corner / into the left opening.
    3. FOLLOW_WALL - wall on the left: drive forward and use a P-controller to
                     hold `wall_dist` metres from it.

Priority is 1 > 2 > 3. That's the whole algorithm.

Debug topics for PlotJuggler:
    /wall_follower/front, /wall_follower/left, /wall_follower/error (std_msgs/Float32)
    /wall_follower/state (std_msgs/String)
"""
import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String


@dataclass
class Params:
    wall_dist: float = 0.45     # [m] desired distance to the left wall
    front_stop: float = 0.55    # [m] obstacle ahead closer than this -> turn right
    lost_dist: float = 0.90     # [m] left wall further than this -> "no wall", turn left
    forward_speed: float = 0.25  # [m/s]
    turn_speed: float = 0.9     # [rad/s] turning on the spot
    arc_speed: float = 0.18     # [m/s] forward speed while arcing left
    arc_turn: float = 0.45      # [rad/s] -> arc radius = arc_speed / arc_turn = 0.4 m
    kp: float = 2.0             # P gain on distance error
    max_turn: float = 0.9       # [rad/s] clamp for the P controller


def _clean(r, range_max):
    return r if (math.isfinite(r) and 0.0 < r < range_max) else float('inf')


def range_at(ranges, angle_min, angle_inc, deg, range_max=float('inf'), window=3):
    """Range at an angle (degrees, 0 = front, + = left), median of +-window beams.

    Assumes a full 360 deg scan: angles are wrapped modulo 2*pi onto the beam array.
    With a limited field-of-view lidar, angles outside the scan would silently map to
    the wrong beams - add a bounds check if you reuse this on such a sensor.
    """
    n = len(ranges)
    vals = []
    for d in range(-window, window + 1):
        a = math.radians(deg + d)
        # wrap into the scan's [angle_min, angle_min + 2pi) window
        i = int(round(((a - angle_min) % (2 * math.pi)) / angle_inc)) % n
        vals.append(_clean(ranges[i], range_max))
    vals.sort()
    return vals[len(vals) // 2]


def sector_min(ranges, angle_min, angle_inc, a_from_deg, a_to_deg, range_max=float('inf')):
    """Minimum valid range between two angles (degrees)."""
    return min(range_at(ranges, angle_min, angle_inc, d, range_max, window=0)
               for d in range(int(a_from_deg), int(a_to_deg) + 1))


THETA = math.radians(45)  # angle between the two "left" beams
LOOKAHEAD = 0.3           # [m] predict the wall distance this far ahead


def compute_cmd(ranges, angle_min, angle_inc, p: Params, range_max=float('inf')):
    """Pure function: scan in -> (v, w, state, debug dict) out. Easy to unit test.

    Wall geometry from two beams (b = 90 deg left, a = 45 deg front-left):

        alpha = atan2(a*cos(THETA) - b, a*sin(THETA))   # robot heading vs. wall
        D     = b * cos(alpha)                          # perpendicular distance now
        D_ahead = D + LOOKAHEAD * sin(alpha)            # distance a bit further on

    alpha < 0 means we are driving towards the wall.
    """
    front = sector_min(ranges, angle_min, angle_inc, -20, 20, range_max)
    b = range_at(ranges, angle_min, angle_inc, 90, range_max)
    a = range_at(ranges, angle_min, angle_inc, 45, range_max)

    D = D_ahead = b
    err = 0.0
    if front < p.front_stop:
        state, v, w = 'TURN_RIGHT', 0.0, -p.turn_speed
    elif b > p.lost_dist:
        state, v, w = 'FIND_WALL', p.arc_speed, p.arc_turn
    else:
        state = 'FOLLOW_WALL'
        if math.isfinite(a):
            alpha = math.atan2(a * math.cos(THETA) - b, a * math.sin(THETA))
            D = b * math.cos(alpha)
            D_ahead = D + LOOKAHEAD * math.sin(alpha)
        err = p.wall_dist - D_ahead              # > 0: too close to the wall
        w = max(-p.max_turn, min(p.max_turn, -p.kp * err))
        v = p.forward_speed * (1.0 - 0.5 * abs(w) / p.max_turn)  # slow down in curves
    return v, w, state, {'front': front, 'left': D, 'error': err}


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        defaults = Params()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.declare_parameter('enabled', True)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.dbg = {k: self.create_publisher(Float32, f'wall_follower/{k}', 10)
                    for k in ('front', 'left', 'error')}
        self.state_pub = self.create_publisher(String, 'wall_follower/state', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.last_state = None
        self.was_enabled = True
        self.get_logger().info('Wall follower ready - keeping my LEFT hand on the wall.')

    def params(self) -> Params:
        return Params(**{k: self.get_parameter(k).value for k in vars(Params())})

    def on_scan(self, msg: LaserScan):
        enabled = self.get_parameter('enabled').value
        if not enabled:
            if self.was_enabled:  # just paused: DiffDrive would keep the last command forever
                self.stop()
                self.last_state = None
                self.get_logger().info('Paused (enabled=false) - robot stopped.')
            self.was_enabled = False
            return
        self.was_enabled = True
        v, w, state, dbg = compute_cmd(msg.ranges, msg.angle_min, msg.angle_increment,
                                       self.params(), msg.range_max)
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

        for k, pub in self.dbg.items():
            pub.publish(Float32(data=float(min(dbg[k], 10.0))))
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f'{state:12s} front={dbg["front"]:.2f} left={dbg["left"]:.2f}')
            self.last_state = state

    def stop(self):
        self.cmd_pub.publish(Twist())
        self.state_pub.publish(String(data='STOPPED'))


def main():
    # Handle Ctrl-C ourselves so the context is still alive to send a final stop command
    # (Gazebo's DiffDrive keeps executing the last cmd_vel forever otherwise).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WallFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
            time.sleep(0.2)  # give DDS time to deliver the stop before the node is destroyed
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
