#!/usr/bin/env python3
"""
ArUco detector + transformation-matrix demo.

  ros2 run maze_bot aruco_tf

Subscribes:  /camera/image_raw, /camera/camera_info
Publishes:   TF  camera_optical_link -> aruco_<id>     (where the camera sees the marker)
             /aruco/image          annotated image (marker outline + xyz axes)
             /aruco/markers        visualization_msgs/MarkerArray in the `odom` frame

The point of the node is the chain of homogeneous transforms (4x4 matrices):

    T_odom_marker  =  T_odom_cam  @  T_cam_marker
         ^                ^               ^
     what we want      from TF        from solvePnP
     (marker in the    (URDF joints +  (camera sees the
      world frame)     wheel odometry)  marker)

Drive the robot around: T_odom_cam and T_cam_marker both change, but their
product - the marker's position in the world - stays (almost) constant.
"""
import math

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


# ---------------------------------------------------------------- matrix helpers
def quat_to_rot(x, y, z, w):
    """Unit quaternion -> 3x3 rotation matrix."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """3x3 rotation matrix -> unit quaternion (x, y, z, w)."""
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def make_T(R, t):
    """Build a 4x4 homogeneous transform from rotation R (3x3) and translation t (3,)."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).ravel()
    return T


def tf_to_T(tf: TransformStamped):
    tr, q = tf.transform.translation, tf.transform.rotation
    return make_T(quat_to_rot(q.x, q.y, q.z, q.w), [tr.x, tr.y, tr.z])


def fmt(T):
    return np.array2string(T, precision=3, suppress_small=True, floatmode='fixed')


# ------------------------------------------------------------- image helpers (no cv_bridge needed)
def img_to_bgr(msg: Image):
    buf = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding == 'mono8':
        img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'unsupported encoding {msg.encoding}')


def bgr_to_img(img, header):
    msg = Image()
    msg.header = header
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = img.tobytes()
    return msg


def make_detector(dictionary_id):
    """Works with OpenCV 4.6 (Ubuntu 24.04) and >= 4.7 (new ArucoDetector API)."""
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        det = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


# ------------------------------------------------------------------------ node
class ArucoTF(Node):
    def __init__(self):
        super().__init__('aruco_tf')
        self.declare_parameter('marker_size', 0.20)        # [m] black square side
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('print_matrices', True)
        self.declare_parameter('print_period', 2.0)        # [s]

        self.size = self.get_parameter('marker_size').value
        self.world = self.get_parameter('world_frame').value
        self.detect = make_detector(cv2.aruco.DICT_4X4_50)
        s = self.size / 2.0
        # marker corners in the marker frame (z out of the marker), order: TL, TR, BR, BL
        self.obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)

        self.K = self.D = None
        self.tf_buffer = Buffer()
        # spin_thread=True: /tf is received on its own thread, so the blocking lookup with a
        # timeout in on_image() can actually wait for a new transform instead of stalling.
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.tf_pub = TransformBroadcaster(self)
        self.img_pub = self.create_publisher(Image, 'aruco/image', 10)
        self.mk_pub = self.create_publisher(MarkerArray, 'aruco/markers', 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.last_print = self.get_clock().now()
        self.get_logger().info(f'Looking for DICT_4X4_50 markers, size {self.size} m')

    def on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)
            self.get_logger().info(f'Camera intrinsics K =\n{fmt(self.K)}')

    def on_image(self, msg: Image):
        if self.K is None:
            return
        img = img_to_bgr(msg)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detect(gray)
        cam_frame = msg.header.frame_id or 'camera_optical_link'

        markers = MarkerArray()
        do_print = (self.get_parameter('print_matrices').value and
                    (self.get_clock().now() - self.last_print).nanoseconds * 1e-9 >
                    self.get_parameter('print_period').value)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            for c, mid in zip(corners, ids.ravel()):
                ok, rvec, tvec = cv2.solvePnP(self.obj_pts, c.reshape(4, 2), self.K, self.D,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                cv2.drawFrameAxes(img, self.K, self.D, rvec, tvec, self.size * 0.5)
                R, _ = cv2.Rodrigues(rvec)
                T_cam_marker = make_T(R, tvec)

                # 1) publish camera -> marker as a TF frame
                self.publish_tf(msg.header.stamp, cam_frame, f'aruco_{mid}', T_cam_marker)

                # 2) chain it with TF: marker pose in the world (odom) frame
                try:
                    tf = self.tf_buffer.lookup_transform(self.world, cam_frame, Time.from_msg(msg.header.stamp),
                                                         timeout=Duration(seconds=0.05))
                except TransformException:
                    try:  # fall back to the latest available transform
                        tf = self.tf_buffer.lookup_transform(self.world, cam_frame, Time())
                    except TransformException as e:
                        self.get_logger().warn(f'TF {self.world}->{cam_frame} not available: {e}',
                                               throttle_duration_sec=2.0)
                        continue
                T_world_cam = tf_to_T(tf)
                T_world_marker = T_world_cam @ T_cam_marker
                markers.markers.append(self.make_marker(msg.header.stamp, int(mid), T_world_marker))

                p = T_world_marker[:3, 3]
                cv2.putText(img, f'id {mid}: {self.world} x={p[0]:.2f} y={p[1]:.2f} z={p[2]:.2f}',
                            (10, 25 + 25 * len(markers.markers)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 255, 255), 2)
                if do_print:
                    self.get_logger().info(
                        f'\n=== marker {mid} ===\n'
                        f'T_{self.world}_cam (from TF) =\n{fmt(T_world_cam)}\n'
                        f'T_cam_marker (from solvePnP) =\n{fmt(T_cam_marker)}\n'
                        f'T_{self.world}_marker = T_{self.world}_cam @ T_cam_marker =\n{fmt(T_world_marker)}\n'
                        f'-> marker {mid} at {self.world} ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}), '
                        f'distance to camera {np.linalg.norm(tvec):.2f} m')
                    self.last_print = self.get_clock().now()

        self.img_pub.publish(bgr_to_img(img, msg.header))
        if markers.markers:
            self.mk_pub.publish(markers)

    def publish_tf(self, stamp, parent, child, T):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, T[:3, 3])
        q = rot_to_quat(T[:3, :3])
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = map(float, q)
        self.tf_pub.sendTransform(t)

    def make_marker(self, stamp, mid, T):
        m = Marker()
        m.header.frame_id = self.world
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = 'aruco', mid, Marker.CUBE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, T[:3, 3])
        q = rot_to_quat(T[:3, :3])
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, q)
        m.scale.x = m.scale.y = self.size
        m.scale.z = 0.01
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.8
        m.lifetime.sec = 1
        return m


def main():
    rclpy.init()
    node = ArucoTF()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
