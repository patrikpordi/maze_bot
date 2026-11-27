// Left-hand wall follower ("keep your left hand on the wall") - C++ version.
//
//   ros2 run maze_bot_cpp wall_follower --ros-args -p use_sim_time:=true
//
// Same behaviour, topics and parameters as maze_bot/maze_bot/wall_follower.py.
// The algorithm itself is in include/maze_bot_cpp/wall_follower_logic.hpp.
//
// Reads /scan (sensor_msgs/LaserScan), publishes /cmd_vel (geometry_msgs/Twist).
// Three-state machine, evaluated every scan (priority 1 > 2 > 3):
//
//     1. TURN_RIGHT  - something is in front (within +-20 deg): rotate right on the spot.
//     2. FIND_WALL   - no wall on the left: drive a left arc around the corner.
//     3. FOLLOW_WALL - wall on the left: drive forward, P-control `wall_dist` from it.
//
// Debug topics for PlotJuggler:
//     /wall_follower/front, /wall_follower/left, /wall_follower/error (std_msgs/Float32)
//     /wall_follower/state (std_msgs/String)

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

#include "maze_bot_cpp/wall_follower_logic.hpp"

using geometry_msgs::msg::Twist;
using maze_bot_cpp::Params;
using sensor_msgs::msg::LaserScan;
using std_msgs::msg::Float32;
using std_msgs::msg::String;

class WallFollower : public rclcpp::Node
{
public:
  WallFollower()
  : Node("wall_follower")
  {
    const Params d;
    declare_parameter("wall_dist", d.wall_dist);
    declare_parameter("front_stop", d.front_stop);
    declare_parameter("lost_dist", d.lost_dist);
    declare_parameter("forward_speed", d.forward_speed);
    declare_parameter("turn_speed", d.turn_speed);
    declare_parameter("arc_speed", d.arc_speed);
    declare_parameter("arc_turn", d.arc_turn);
    declare_parameter("kp", d.kp);
    declare_parameter("max_turn", d.max_turn);
    declare_parameter("enabled", true);

    cmd_pub_ = create_publisher<Twist>("cmd_vel", 10);
    front_pub_ = create_publisher<Float32>("wall_follower/front", 10);
    left_pub_ = create_publisher<Float32>("wall_follower/left", 10);
    error_pub_ = create_publisher<Float32>("wall_follower/error", 10);
    state_pub_ = create_publisher<String>("wall_follower/state", 10);
    scan_sub_ = create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr msg) {on_scan(*msg);});
    RCLCPP_INFO(get_logger(), "Wall follower ready - keeping my LEFT hand on the wall.");
  }

  void stop()
  {
    cmd_pub_->publish(Twist());
    state_pub_->publish(String().set__data("STOPPED"));
  }

private:
  Params params() const
  {
    Params p;
    p.wall_dist = get_parameter("wall_dist").as_double();
    p.front_stop = get_parameter("front_stop").as_double();
    p.lost_dist = get_parameter("lost_dist").as_double();
    p.forward_speed = get_parameter("forward_speed").as_double();
    p.turn_speed = get_parameter("turn_speed").as_double();
    p.arc_speed = get_parameter("arc_speed").as_double();
    p.arc_turn = get_parameter("arc_turn").as_double();
    p.kp = get_parameter("kp").as_double();
    p.max_turn = get_parameter("max_turn").as_double();
    return p;
  }

  void on_scan(const LaserScan & msg)
  {
    if (!get_parameter("enabled").as_bool()) {
      if (was_enabled_) {  // just paused: DiffDrive would keep the last command forever
        stop();
        last_state_.clear();
        RCLCPP_INFO(get_logger(), "Paused (enabled=false) - robot stopped.");
      }
      was_enabled_ = false;
      return;
    }
    was_enabled_ = true;

    const auto c = maze_bot_cpp::compute_cmd(
      msg.ranges, msg.angle_min, msg.angle_increment, params(), msg.range_max);

    Twist cmd;
    cmd.linear.x = c.v;
    cmd.angular.z = c.w;
    cmd_pub_->publish(cmd);

    auto f32 = [](double v) {return Float32().set__data(static_cast<float>(std::min(v, 10.0)));};
    front_pub_->publish(f32(c.front));
    left_pub_->publish(f32(c.left));
    error_pub_->publish(f32(c.error));
    state_pub_->publish(String().set__data(c.state));

    if (c.state != last_state_) {
      RCLCPP_INFO(
        get_logger(), "%-12s front=%.2f left=%.2f", c.state.c_str(), c.front, c.left);
      last_state_ = c.state;
    }
  }

  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<Float32>::SharedPtr front_pub_, left_pub_, error_pub_;
  rclcpp::Publisher<String>::SharedPtr state_pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  std::string last_state_;
  bool was_enabled_ = true;
};

// Handle Ctrl-C ourselves so the context is still alive to send a final stop command
// (Gazebo's DiffDrive keeps executing the last cmd_vel forever otherwise).
static std::atomic<bool> g_interrupted{false};
static void on_signal(int) {g_interrupted = true;}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  auto node = std::make_shared<WallFollower>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !g_interrupted) {
    exec.spin_once(std::chrono::milliseconds(100));
  }
  if (rclcpp::ok()) {
    node->stop();
    // give DDS time to deliver the stop before the node is destroyed
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  node.reset();
  rclcpp::shutdown();
  return 0;
}
