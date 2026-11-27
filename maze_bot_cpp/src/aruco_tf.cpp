// ArUco detector + transformation-matrix demo - C++ version.
//
//   ros2 run maze_bot_cpp aruco_tf --ros-args -p use_sim_time:=true
//
// Same behaviour, topics and parameters as maze_bot/maze_bot/aruco_tf.py.
//
// Subscribes:  /camera/image_raw, /camera/camera_info
// Publishes:   TF  camera_optical_link -> aruco_<id>     (where the camera sees the marker)
//              /aruco/image          annotated image (marker outline + xyz axes)
//              /aruco/markers        visualization_msgs/MarkerArray in the `odom` frame
//
// The point of the node is the chain of homogeneous transforms (4x4 matrices):
//
//     T_odom_marker  =  T_odom_cam  *  T_cam_marker
//          ^                ^               ^
//      what we want      from TF        from solvePnP
//      (marker in the    (URDF joints +  (camera sees the
//       world frame)     wheel odometry)  marker)
//
// Drive the robot around: T_odom_cam and T_cam_marker both change, but their
// product - the marker's position in the world - stays (almost) constant.

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/version.hpp>
#include <opencv2/imgproc.hpp>
// OpenCV 4.6 (Ubuntu 24.04) has the old contrib API, >= 4.7 the new ArucoDetector class.
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#define MAZE_BOT_NEW_ARUCO_API 1
#else
#include <opencv2/aruco.hpp>
#endif

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "maze_bot_cpp/matrix.hpp"

using geometry_msgs::msg::TransformStamped;
using maze_bot_cpp::fmt;
using maze_bot_cpp::make_T;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

// Hides the OpenCV 4.6 / >= 4.7 API difference.
class MarkerDetector
{
public:
  explicit MarkerDetector(int dictionary_id)
#ifdef MAZE_BOT_NEW_ARUCO_API
  : detector_(cv::aruco::getPredefinedDictionary(dictionary_id), cv::aruco::DetectorParameters())
  {}
#else
  : dictionary_(cv::aruco::getPredefinedDictionary(dictionary_id)),
    params_(cv::aruco::DetectorParameters::create())
  {}
#endif

  void detect(
    const cv::Mat & gray, std::vector<std::vector<cv::Point2f>> & corners, std::vector<int> & ids)
  {
#ifdef MAZE_BOT_NEW_ARUCO_API
    detector_.detectMarkers(gray, corners, ids);
#else
    cv::aruco::detectMarkers(gray, dictionary_, corners, ids, params_);
#endif
  }

private:
#ifdef MAZE_BOT_NEW_ARUCO_API
  cv::aruco::ArucoDetector detector_;
#else
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
#endif
};

class ArucoTF : public rclcpp::Node
{
public:
  ArucoTF()
  : Node("aruco_tf"), detector_(cv::aruco::DICT_4X4_50)
  {
    declare_parameter("marker_size", 0.20);  // [m] black square side
    declare_parameter("world_frame", "odom");
    declare_parameter("print_matrices", true);
    declare_parameter("print_period", 2.0);  // [s]

    size_ = get_parameter("marker_size").as_double();
    world_ = get_parameter("world_frame").as_string();
    const float s = static_cast<float>(size_ / 2.0);
    // marker corners in the marker frame (z out of the marker), order: TL, TR, BR, BL
    obj_pts_ = {{-s, s, 0}, {s, s, 0}, {s, -s, 0}, {-s, -s, 0}};

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // spin_thread = true: /tf is received on its own thread, so the blocking lookup with a
    // timeout in on_image() can actually wait for a new transform.
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    img_pub_ = create_publisher<Image>("aruco/image", 10);
    mk_pub_ = create_publisher<MarkerArray>("aruco/markers", 10);
    info_sub_ = create_subscription<CameraInfo>(
      "camera/camera_info", 10, [this](CameraInfo::ConstSharedPtr m) {on_info(*m);});
    img_sub_ = create_subscription<Image>(
      "camera/image_raw", rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m) {on_image(m);});
    last_print_ = now();
    RCLCPP_INFO(get_logger(), "Looking for DICT_4X4_50 markers, size %.2f m", size_);
  }

private:
  void on_info(const CameraInfo & msg)
  {
    if (!K_.empty()) {
      return;
    }
    K_ = cv::Mat(3, 3, CV_64F);
    for (int i = 0; i < 9; ++i) {
      K_.at<double>(i / 3, i % 3) = msg.k[i];
    }
    D_ = msg.d.empty() ? cv::Mat::zeros(1, 5, CV_64F) : cv::Mat(msg.d, true).reshape(1, 1);
    Eigen::Matrix3d K;
    for (int i = 0; i < 9; ++i) {
      K(i / 3, i % 3) = msg.k[i];
    }
    RCLCPP_INFO(get_logger(), "Camera intrinsics K =\n%s", fmt(K).c_str());
  }

  void on_image(const Image::ConstSharedPtr & msg)
  {
    if (K_.empty()) {
      return;
    }
    cv_bridge::CvImagePtr cv_img;
    try {
      cv_img = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
      return;
    }
    cv::Mat & img = cv_img->image;
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    detector_.detect(gray, corners, ids);
    const std::string cam_frame =
      msg->header.frame_id.empty() ? "camera_optical_link" : msg->header.frame_id;

    MarkerArray markers;
    const bool do_print = get_parameter("print_matrices").as_bool() &&
      (now() - last_print_).seconds() > get_parameter("print_period").as_double();

    if (!ids.empty()) {
      cv::aruco::drawDetectedMarkers(img, corners, ids);
    }
    for (size_t n = 0; n < ids.size(); ++n) {
      const int mid = ids[n];
      cv::Vec3d rvec, tvec;
      if (!cv::solvePnP(
          obj_pts_, corners[n], K_, D_, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE))
      {
        continue;
      }
      cv::drawFrameAxes(img, K_, D_, rvec, tvec, static_cast<float>(size_ * 0.5));
      cv::Mat R_cv;
      cv::Rodrigues(rvec, R_cv);
      Eigen::Matrix3d R;
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          R(r, c) = R_cv.at<double>(r, c);
        }
      }
      const Eigen::Matrix4d T_cam_marker = make_T(R, Eigen::Vector3d(tvec[0], tvec[1], tvec[2]));

      // 1) publish camera -> marker as a TF frame
      publish_tf(msg->header.stamp, cam_frame, "aruco_" + std::to_string(mid), T_cam_marker);

      // 2) chain it with TF: marker pose in the world (odom) frame
      TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(
          world_, cam_frame, rclcpp::Time(msg->header.stamp),
          rclcpp::Duration::from_seconds(0.05));
      } catch (const tf2::TransformException &) {
        try {  // fall back to the latest available transform
          tf = tf_buffer_->lookupTransform(world_, cam_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException & e) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "TF %s->%s not available: %s",
            world_.c_str(), cam_frame.c_str(), e.what());
          continue;
        }
      }
      const Eigen::Matrix4d T_world_cam = maze_bot_cpp::tf_to_T(tf);
      const Eigen::Matrix4d T_world_marker = T_world_cam * T_cam_marker;
      markers.markers.push_back(make_marker(msg->header.stamp, mid, T_world_marker));

      const Eigen::Vector3d p = T_world_marker.block<3, 1>(0, 3);
      char text[128];
      std::snprintf(
        text, sizeof(text), "id %d: %s x=%.2f y=%.2f z=%.2f", mid, world_.c_str(),
        p.x(), p.y(), p.z());
      cv::putText(
        img, text, cv::Point(10, 25 + 25 * static_cast<int>(markers.markers.size())),
        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);

      if (do_print) {
        const std::string w = world_;
        RCLCPP_INFO(
          get_logger(),
          "\n=== marker %d ===\n"
          "T_%s_cam (from TF) =\n%s\n"
          "T_cam_marker (from solvePnP) =\n%s\n"
          "T_%s_marker = T_%s_cam * T_cam_marker =\n%s\n"
          "-> marker %d at %s (%.3f, %.3f, %.3f), distance to camera %.2f m",
          mid, w.c_str(), fmt(T_world_cam).c_str(), fmt(T_cam_marker).c_str(),
          w.c_str(), w.c_str(), fmt(T_world_marker).c_str(),
          mid, w.c_str(), p.x(), p.y(), p.z(), cv::norm(tvec));
        last_print_ = now();
      }
    }

    img_pub_->publish(*cv_img->toImageMsg());
    if (!markers.markers.empty()) {
      mk_pub_->publish(markers);
    }
  }

  void publish_tf(
    const builtin_interfaces::msg::Time & stamp, const std::string & parent,
    const std::string & child, const Eigen::Matrix4d & T)
  {
    TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = T(0, 3);
    t.transform.translation.y = T(1, 3);
    t.transform.translation.z = T(2, 3);
    const auto q = maze_bot_cpp::rot_to_quat(T.block<3, 3>(0, 0));
    t.transform.rotation.x = q.x;
    t.transform.rotation.y = q.y;
    t.transform.rotation.z = q.z;
    t.transform.rotation.w = q.w;
    tf_pub_->sendTransform(t);
  }

  Marker make_marker(const builtin_interfaces::msg::Time & stamp, int mid, const Eigen::Matrix4d & T)
  {
    Marker m;
    m.header.frame_id = world_;
    m.header.stamp = stamp;
    m.ns = "aruco";
    m.id = mid;
    m.type = Marker::CUBE;
    m.action = Marker::ADD;
    m.pose.position.x = T(0, 3);
    m.pose.position.y = T(1, 3);
    m.pose.position.z = T(2, 3);
    const auto q = maze_bot_cpp::rot_to_quat(T.block<3, 3>(0, 0));
    m.pose.orientation.x = q.x;
    m.pose.orientation.y = q.y;
    m.pose.orientation.z = q.z;
    m.pose.orientation.w = q.w;
    m.scale.x = m.scale.y = size_;
    m.scale.z = 0.01;
    m.color.r = 0.1f;
    m.color.g = 0.9f;
    m.color.b = 0.2f;
    m.color.a = 0.8f;
    m.lifetime.sec = 1;
    return m;
  }

  double size_;
  std::string world_;
  MarkerDetector detector_;
  std::vector<cv::Point3f> obj_pts_;
  cv::Mat K_, D_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  rclcpp::Publisher<Image>::SharedPtr img_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr mk_pub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr img_sub_;
  rclcpp::Time last_print_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArucoTF>());
  rclcpp::shutdown();
  return 0;
}
