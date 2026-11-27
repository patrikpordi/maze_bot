// 4x4 homogeneous-transform helpers (Eigen), port of the matrix helpers in
// maze_bot/maze_bot/aruco_tf.py and tf_matrix.py.
//
// Eigen and tf2 can do all of this for you (Eigen::Quaterniond, tf2::transformToEigen),
// but the conversions are written out by hand here on purpose, to match the Python
// version and to show what is going on.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace maze_bot_cpp
{

struct Quat
{
  double x, y, z, w;
};

// Unit quaternion -> 3x3 rotation matrix.
inline Eigen::Matrix3d quat_to_rot(double x, double y, double z, double w)
{
  Eigen::Matrix3d R;
  R << 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y);
  return R;
}

// 3x3 rotation matrix -> unit quaternion (x, y, z, w).
inline Quat rot_to_quat(const Eigen::Matrix3d & R)
{
  const double tr = R.trace();
  if (tr > 0) {
    const double s = 2.0 * std::sqrt(tr + 1.0);
    return {(R(2, 1) - R(1, 2)) / s, (R(0, 2) - R(2, 0)) / s, (R(1, 0) - R(0, 1)) / s, 0.25 * s};
  }
  int i = 0;
  R.diagonal().maxCoeff(&i);
  const int j = (i + 1) % 3, k = (i + 2) % 3;
  const double s = 2.0 * std::sqrt(1.0 + R(i, i) - R(j, j) - R(k, k));
  double q[4];
  q[i] = 0.25 * s;
  q[j] = (R(j, i) + R(i, j)) / s;
  q[k] = (R(k, i) + R(i, k)) / s;
  q[3] = (R(k, j) - R(j, k)) / s;
  return {q[0], q[1], q[2], q[3]};
}

// Build a 4x4 homogeneous transform from rotation R (3x3) and translation t (3).
inline Eigen::Matrix4d make_T(const Eigen::Matrix3d & R, const Eigen::Vector3d & t)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = t;
  return T;
}

inline Eigen::Matrix4d tf_to_T(const geometry_msgs::msg::TransformStamped & tf)
{
  const auto & tr = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  return make_T(quat_to_rot(q.x, q.y, q.z, q.w), Eigen::Vector3d(tr.x, tr.y, tr.z));
}

// ZYX Euler (roll, pitch, yaw) from a rotation matrix, in degrees.
inline Eigen::Vector3d rpy_from_R(const Eigen::Matrix3d & R)
{
  const double pitch = std::asin(-std::clamp(R(2, 0), -1.0, 1.0));
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Eigen::Vector3d(roll, pitch, yaw) * 180.0 / 3.14159265358979323846;
}

// numpy-style printing with 3 decimals, e.g.
//   [[ 0.000  0.000  1.000]
//    [-1.000  0.000  0.000]]
// A column vector is printed on one line, like a 1-D numpy array.
inline std::string fmt(const Eigen::MatrixXd & M_in)
{
  const Eigen::MatrixXd M = (M_in.cols() == 1) ? Eigen::MatrixXd(M_in.transpose()) : M_in;
  std::vector<std::string> cells;
  size_t width = 0;
  for (Eigen::Index r = 0; r < M.rows(); ++r) {
    for (Eigen::Index c = 0; c < M.cols(); ++c) {
      double v = M(r, c);
      if (std::abs(v) < 5e-4) {
        v = 0.0;  // no "-0.000"
      }
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.3f", v);
      cells.emplace_back(buf);
      width = std::max(width, cells.back().size());
    }
  }
  const bool vec = (M_in.cols() == 1);
  std::string out = vec ? "[" : "[";
  for (Eigen::Index r = 0; r < M.rows(); ++r) {
    if (!vec) {
      out += (r == 0 ? "[" : " [");
    }
    for (Eigen::Index c = 0; c < M.cols(); ++c) {
      const std::string & s = cells[r * M.cols() + c];
      out += std::string(width - s.size(), ' ') + s;
      if (c + 1 < M.cols()) {
        out += ' ';
      }
    }
    if (!vec) {
      out += (r + 1 < M.rows() ? "]\n" : "]");
    }
  }
  return out + "]";
}

}  // namespace maze_bot_cpp
