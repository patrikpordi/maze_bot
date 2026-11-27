// Unit tests for the hand-written transform helpers.

#include <gtest/gtest.h>

#include <cmath>

#include "maze_bot_cpp/matrix.hpp"

using namespace maze_bot_cpp;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = kPi / 2.0;

Eigen::Matrix3d rpy_to_R(double r, double p, double y)
{
  return (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();
}
}  // namespace

TEST(Matrix, QuaternionRoundTrip) {
  // covers all four branches of rot_to_quat (trace > 0 and each largest diagonal element)
  const double cases[][3] = {
    {0.1, 0.2, 0.3}, {3.0, 0.1, 0.1}, {0.1, 3.0, 0.2}, {0.2, 0.1, 3.0}, {-kHalfPi, 0, -kHalfPi}};
  for (const auto & c : cases) {
    const Eigen::Matrix3d R = rpy_to_R(c[0], c[1], c[2]);
    const Quat q = rot_to_quat(R);
    EXPECT_NEAR(std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w), 1.0, 1e-12);
    EXPECT_TRUE(quat_to_rot(q.x, q.y, q.z, q.w).isApprox(R, 1e-12));
  }
}

TEST(Matrix, OpticalFrameRotation) {
  // camera_optical_joint rpy="-pi/2 0 -pi/2" -> the matrix quoted in tf_matrix.cpp
  Eigen::Matrix3d expected;
  expected << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  EXPECT_TRUE(rpy_to_R(-kHalfPi, 0, -kHalfPi).isApprox(expected, 1e-12));
}

TEST(Matrix, RpyFromR) {
  const Eigen::Vector3d rpy = rpy_from_R(rpy_to_R(0.1, -0.2, 0.3)) * kPi / 180.0;
  EXPECT_NEAR(rpy.x(), 0.1, 1e-12);
  EXPECT_NEAR(rpy.y(), -0.2, 1e-12);
  EXPECT_NEAR(rpy.z(), 0.3, 1e-12);
}

TEST(Matrix, ChainAndInverse) {
  const Eigen::Matrix4d A = make_T(rpy_to_R(0, 0, 0.5), Eigen::Vector3d(1, 2, 0));
  const Eigen::Matrix4d B = make_T(rpy_to_R(0.3, 0, 0), Eigen::Vector3d(0.16, 0, 0.05));
  const Eigen::Matrix4d C = A * B;
  EXPECT_TRUE((C.inverse() * C).isApprox(Eigen::Matrix4d::Identity(), 1e-12));
  EXPECT_TRUE((A.inverse() * C).isApprox(B, 1e-12));
}

TEST(Matrix, TfToT) {
  geometry_msgs::msg::TransformStamped tf;
  tf.transform.translation.x = 0.16;
  tf.transform.translation.z = 0.05;
  tf.transform.rotation.w = 1.0;
  const Eigen::Matrix4d T = tf_to_T(tf);
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  EXPECT_TRUE(R.isIdentity());
  EXPECT_DOUBLE_EQ(T(0, 3), 0.16);
  EXPECT_DOUBLE_EQ(T(2, 3), 0.05);
}

TEST(Matrix, FmtLooksLikeNumpy) {
  Eigen::Matrix2d M;
  M << 0, 1, -1, -0.0001;
  EXPECT_EQ(fmt(M), "[[ 0.000  1.000]\n [-1.000  0.000]]");
  EXPECT_EQ(fmt(Eigen::Vector3d(0.16, 0, 0.05)), "[0.160 0.000 0.050]");
}
