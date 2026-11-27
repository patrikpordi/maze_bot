// Left-hand wall follower: the algorithm, without any ROS.
// Line-by-line port of compute_cmd() in maze_bot/maze_bot/wall_follower.py.
//
// Scan convention (REP-103): angle 0 = straight ahead (+x of the lidar),
// positive angles = counter-clockwise, so +90 deg is the robot's LEFT.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace maze_bot_cpp
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct Params
{
  double wall_dist = 0.45;      // [m] desired distance to the left wall
  double front_stop = 0.55;     // [m] obstacle ahead closer than this -> turn right
  double lost_dist = 0.90;      // [m] left wall further than this -> "no wall", turn left
  double forward_speed = 0.25;  // [m/s]
  double turn_speed = 0.9;      // [rad/s] turning on the spot
  double arc_speed = 0.18;      // [m/s] forward speed while arcing left
  double arc_turn = 0.45;       // [rad/s] -> arc radius = arc_speed / arc_turn = 0.4 m
  double kp = 2.0;              // P gain on distance error
  double max_turn = 0.9;        // [rad/s] clamp for the P controller
};

struct Command
{
  double v = 0.0;      // [m/s]   linear.x
  double w = 0.0;      // [rad/s] angular.z
  std::string state;   // TURN_RIGHT / FIND_WALL / FOLLOW_WALL
  double front = kInf;  // debug values, same as the Python debug dict
  double left = kInf;
  double error = 0.0;
};

inline double deg2rad(double deg) {return deg * kPi / 180.0;}

// Invalid readings (NaN, <= 0, >= range_max) count as "nothing there".
inline double clean(double r, double range_max)
{
  return (std::isfinite(r) && r > 0.0 && r < range_max) ? r : kInf;
}

// Range at an angle (degrees, 0 = front, + = left), median of +-window beams.
//
// Assumes a full 360 deg scan: angles are wrapped modulo 2*pi onto the beam array.
// With a limited field-of-view lidar, angles outside the scan would silently map to
// the wrong beams - add a bounds check if you reuse this on such a sensor.
inline double range_at(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double deg,
  double range_max = kInf, int window = 3)
{
  const int n = static_cast<int>(ranges.size());
  if (n == 0) {
    return kInf;
  }
  std::vector<double> vals;
  for (int d = -window; d <= window; ++d) {
    const double a = deg2rad(deg + d);
    // wrap into the scan's [angle_min, angle_min + 2pi) window (fmod can be negative)
    double wrapped = std::fmod(a - angle_min, 2.0 * kPi);
    if (wrapped < 0.0) {
      wrapped += 2.0 * kPi;
    }
    const int i = static_cast<int>(std::lround(wrapped / angle_inc)) % n;
    vals.push_back(clean(ranges[i], range_max));
  }
  std::sort(vals.begin(), vals.end());
  return vals[vals.size() / 2];
}

// Minimum valid range between two angles (degrees).
inline double sector_min(
  const std::vector<float> & ranges, double angle_min, double angle_inc,
  int from_deg, int to_deg, double range_max = kInf)
{
  double m = kInf;
  for (int d = from_deg; d <= to_deg; ++d) {
    m = std::min(m, range_at(ranges, angle_min, angle_inc, d, range_max, 0));
  }
  return m;
}

constexpr double kTheta = 45.0 * kPi / 180.0;  // angle between the two "left" beams
constexpr double kLookahead = 0.3;             // [m] predict the wall distance this far ahead

// Pure function: scan in -> command out. Easy to unit test.
//
// Wall geometry from two beams (b = 90 deg left, a = 45 deg front-left):
//
//     alpha   = atan2(a*cos(THETA) - b, a*sin(THETA))   // robot heading vs. wall
//     D       = b * cos(alpha)                          // perpendicular distance now
//     D_ahead = D + LOOKAHEAD * sin(alpha)              // distance a bit further on
//
// alpha < 0 means we are driving towards the wall.
inline Command compute_cmd(
  const std::vector<float> & ranges, double angle_min, double angle_inc,
  const Params & p, double range_max = kInf)
{
  const double front = sector_min(ranges, angle_min, angle_inc, -20, 20, range_max);
  const double b = range_at(ranges, angle_min, angle_inc, 90, range_max);
  const double a = range_at(ranges, angle_min, angle_inc, 45, range_max);

  Command c;
  double D = b;
  double D_ahead = b;
  if (front < p.front_stop) {
    c.state = "TURN_RIGHT";
    c.v = 0.0;
    c.w = -p.turn_speed;
  } else if (b > p.lost_dist) {
    c.state = "FIND_WALL";
    c.v = p.arc_speed;
    c.w = p.arc_turn;
  } else {
    c.state = "FOLLOW_WALL";
    if (std::isfinite(a)) {
      const double alpha = std::atan2(a * std::cos(kTheta) - b, a * std::sin(kTheta));
      D = b * std::cos(alpha);
      D_ahead = D + kLookahead * std::sin(alpha);
    }
    c.error = p.wall_dist - D_ahead;  // > 0: too close to the wall
    c.w = std::clamp(-p.kp * c.error, -p.max_turn, p.max_turn);
    c.v = p.forward_speed * (1.0 - 0.5 * std::abs(c.w) / p.max_turn);  // slow down in curves
  }
  c.front = front;
  c.left = D;
  return c;
}

}  // namespace maze_bot_cpp
