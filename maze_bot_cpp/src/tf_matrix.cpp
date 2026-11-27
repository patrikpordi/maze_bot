// Print the transform between two TF frames as a 4x4 homogeneous matrix - C++ version.
//
//   ros2 run maze_bot_cpp tf_matrix                                  # base_link -> camera_optical_link
//   ros2 run maze_bot_cpp tf_matrix --ros-args -p parent:=odom -p child:=lidar_link
//
// Same behaviour and parameters as maze_bot/maze_bot/tf_matrix.py.
//
// Compare with the URDF: camera_joint xyz="0.16 0 0.05", camera_optical_joint rpy="-pi/2 0 -pi/2".
// The rotation block of base_link -> camera_optical_link should be
//
//     [[ 0  0  1]      camera z (optical axis)  = robot x (forward)
//      [-1  0  0]      camera x (image right)   = robot -y
//      [ 0 -1  0]]     camera y (image down)    = robot -z
//
// Also try composing by hand: T_a_c = T_a_b * T_b_c  (try odom->base_link->camera_link).

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "maze_bot_cpp/matrix.hpp"

using maze_bot_cpp::fmt;

class TfMatrix : public rclcpp::Node
{
public:
  TfMatrix()
  : Node("tf_matrix")
  {
    declare_parameter("parent", "base_link");
    declare_parameter("child", "camera_optical_link");
    buf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buf_, this, true);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {tick();});
  }

private:
  void tick()
  {
    const std::string p = get_parameter("parent").as_string();
    const std::string c = get_parameter("child").as_string();
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = buf_->lookupTransform(p, c, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_INFO(get_logger(), "waiting for %s -> %s: %s", p.c_str(), c.c_str(), e.what());
      return;
    }
    const Eigen::Matrix4d T = maze_bot_cpp::tf_to_T(tf);
    const Eigen::Vector3d rpy = maze_bot_cpp::rpy_from_R(T.block<3, 3>(0, 0));
    RCLCPP_INFO(
      get_logger(),
      "\nT_%s_%s =\n%s\n"
      "translation [m]: %s\n"
      "roll/pitch/yaw [deg]: %.1f %.1f %.1f\n"
      "inverse T_%s_%s =\n%s",
      p.c_str(), c.c_str(), fmt(T).c_str(),
      fmt(T.block<3, 1>(0, 3)).c_str(),
      rpy.x(), rpy.y(), rpy.z(),
      c.c_str(), p.c_str(), fmt(T.inverse()).c_str());
  }

  std::unique_ptr<tf2_ros::Buffer> buf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfMatrix>());
  rclcpp::shutdown();
  return 0;
}
