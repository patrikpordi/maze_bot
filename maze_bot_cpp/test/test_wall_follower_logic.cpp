// Unit tests for the C++ wall-follower logic. The expected numbers were produced by the
// Python compute_cmd() (maze_bot/maze_bot/wall_follower.py) on the same synthetic scans,
// so these tests also check that the two versions agree.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "maze_bot_cpp/wall_follower_logic.hpp"

using maze_bot_cpp::compute_cmd;
using maze_bot_cpp::kInf;
using maze_bot_cpp::kPi;
using maze_bot_cpp::Params;

namespace
{

// Same as the Gazebo lidar in the URDF: 360 samples from -pi to pi.
constexpr int kN = 360;
constexpr double kAngleMin = -kPi;
const double kInc = 2.0 * kPi / (kN - 1);
constexpr double kRangeMax = 8.0;

// Synthetic scan: optional straight wall `left` m to the left (y = left) and `front` m ahead
// (x = front); the robot is rotated by yaw_deg (positive = turned towards the left wall).
std::vector<float> scan(double left = -1, double front = -1, double yaw_deg = 0)
{
  const double psi = yaw_deg * kPi / 180.0;
  std::vector<float> out;
  for (int i = 0; i < kN; ++i) {
    const double a = kAngleMin + i * kInc + psi;
    double r = kInf;
    if (left > 0 && std::sin(a) > 1e-9) {
      r = std::min(r, left / std::sin(a));
    }
    if (front > 0 && std::cos(a) > 1e-9) {
      r = std::min(r, front / std::cos(a));
    }
    out.push_back(static_cast<float>(r));
  }
  return out;
}

// float scans vs. Python doubles -> compare with a small tolerance
constexpr double kTol = 1e-5;

void expect_cmd(
  const std::vector<float> & ranges, const char * state, double v, double w,
  double front, double left, double err)
{
  const auto c = compute_cmd(ranges, kAngleMin, kInc, Params(), kRangeMax);
  EXPECT_EQ(c.state, state);
  EXPECT_NEAR(c.v, v, kTol);
  EXPECT_NEAR(c.w, w, kTol);
  if (std::isinf(front)) {EXPECT_TRUE(std::isinf(c.front));} else {EXPECT_NEAR(c.front, front, kTol);}
  if (std::isinf(left)) {EXPECT_TRUE(std::isinf(c.left));} else {EXPECT_NEAR(c.left, left, kTol);}
  EXPECT_NEAR(c.error, err, kTol);
}

}  // namespace

TEST(WallFollower, EmptyScanArcsLeft) {
  expect_cmd(scan(), "FIND_WALL", 0.18, 0.45, kInf, kInf, 0.0);
}

TEST(WallFollower, ParallelAtSetpointGoesStraight) {
  expect_cmd(
    scan(0.45), "FOLLOW_WALL", 0.24943381606030487, 0.004076524365804968,
    1.3444861862677449, 0.45020272695978364, -0.002038262182902484);
}

TEST(WallFollower, TooCloseTurnsRight) {
  expect_cmd(
    scan(0.30), "FOLLOW_WALL", 0.20888074625823366, -0.2960586269407176,
    0.8963241241784966, 0.30013515130652235, 0.1480293134703588);
}

TEST(WallFollower, HeadingTowardWallTurnsRight) {
  expect_cmd(
    scan(0.45, -1, 10), "FOLLOW_WALL", 0.2360710414673728, -0.10028850143491586,
    0.9123191303096776, 0.4501356240982485, 0.05014425071745793);
}

TEST(WallFollower, HeadingAwayTurnsLeft) {
  expect_cmd(
    scan(0.60, -1, -10), "FOLLOW_WALL", 0.19337449866121298, 0.40770360963926666,
    3.6148378227440343, 0.599726606934333, -0.20385180481963333);
}

TEST(WallFollower, ObstacleAheadTurnsRightOnTheSpot) {
  expect_cmd(scan(0.45, 0.40), "TURN_RIGHT", 0.0, -0.9, 0.4000153163295292, 0.4502111539648605, 0.0);
}

TEST(WallFollower, LostWallArcsLeft) {
  expect_cmd(scan(1.0), "FIND_WALL", 0.18, 0.45, 2.9877470805949886, 1.0004692310330232, 0.0);
}

TEST(WallFollower, EmptyRangesDoNotCrash) {
  const auto c = compute_cmd({}, kAngleMin, kInc, Params(), kRangeMax);
  EXPECT_EQ(c.state, "FIND_WALL");
}
