#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Geometry>

#include "params.hpp"

namespace utils {

struct LPF {
  double y = 0.0;
  double alpha = 1.0;
  bool initialized = false;

  explicit LPF(double convergence_time_sec = 0.0)
  {
    if (convergence_time_sec <= 0.0) 
    {
      alpha = 1.0;
      return;
    }

    const double sample_count = convergence_time_sec * static_cast<double>(params::RATE_HZ);
    alpha = 1.0 - std::pow(0.01, 1.0 / sample_count);
  }

  double update(double x)
  {
    if (!initialized) {
      y = x;
      initialized = true;
      return y;
    }

    y = alpha * x + (1.0 - alpha) * y;
    return y;
  }

  void reset(double x = 0.0)
  {
    y = x;
    initialized = true;
  }
};

inline Eigen::Vector3d ENU_to_NED(const Eigen::Vector3d &value)
{
  return {value.y(), value.x(), -value.z()};
}

inline Eigen::Quaterniond FLU_ENU_to_FRD_NED(const Eigen::Quaterniond &orientation)
{
  Eigen::Matrix3d enu_ned;
  enu_ned << 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0;
  const Eigen::DiagonalMatrix<double, 3> frd_flu(1.0, -1.0, -1.0);
  return Eigen::Quaterniond(enu_ned * orientation.toRotationMatrix() * frd_flu).normalized();
}

inline constexpr double angle_limit_to_radians(double limit)
{
  return limit == -1.0 ? std::numeric_limits<double>::infinity() : limit * M_PI / 180.0;
}

inline Eigen::Quaterniond RPY_to_quaternion(const Eigen::Vector3d &rpy)
{
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
}

inline Eigen::Vector3d quaternion_to_RPY(const Eigen::Quaterniond &orientation)
{
  const auto R = orientation.normalized().toRotationMatrix();
  return {std::atan2(R(2, 1), R(2, 2)), std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0))), std::atan2(R(1, 0), R(0, 0))};
}

inline Eigen::Vector3d RPY_delta(const Eigen::Vector3d &from, const Eigen::Vector3d &to)
{
  Eigen::Vector3d delta = to - from;
  delta.z() = std::remainder(delta.z(), 2.0 * M_PI);
  return delta;
}

inline Eigen::Vector3d RPY_rate_to_body_omega(const Eigen::Vector3d &rpy, const Eigen::Vector3d &rate)
{
  const double sr = std::sin(rpy.x()), cr = std::cos(rpy.x());
  const double sp = std::sin(rpy.y()), cp = std::cos(rpy.y());
  return {rate.x() - sp * rate.z(), cr * rate.y() + sr * cp * rate.z(), -sr * rate.y() + cr * cp * rate.z()};
}

inline Eigen::Vector3i voxel_cell(const Eigen::Vector3d &point, const Eigen::Vector3d &origin, double resolution)
{
  return ((point - origin) / resolution).array().floor().cast<int>();
}

inline int voxel_index(const Eigen::Vector3i &cell, const Eigen::Vector3i &size)
{
  if ((cell.array() < 0).any() || (cell.array() >= size.array()).any()) return -1;
  return (cell.z() * size.y() + cell.y()) * size.x() + cell.x();
}

// Lower bound for a grid with axis, face-diagonal and body-diagonal steps.
inline float grid_distance_26(int dx, int dy, int dz)
{
  std::array<int, 3> delta{std::abs(dx), std::abs(dy), std::abs(dz)};
  std::sort(delta.begin(), delta.end());
  return std::sqrt(3.0F) * delta[0] + std::sqrt(2.0F) * (delta[1] - delta[0]) + delta[2] - delta[1];
}

// Exact separable Euclidean distance transform on occupied voxel centers.
inline std::vector<float> euclidean_distance_transform(const std::vector<int8_t> &occupancy, const Eigen::Vector3i &size, double resolution)
{
  const float infinity = std::numeric_limits<float>::infinity();
  std::vector<float> squared(occupancy.size(), infinity);
  for (std::size_t i = 0; i < occupancy.size(); ++i)
    if (occupancy[i] == 100) squared[i] = 0.0F;

  const int max_length = size.maxCoeff();
  std::vector<int> sites(max_length);
  std::vector<float> line(max_length), breaks(max_length + 1);
  const Eigen::Vector3i stride(1, size.x(), size.x() * size.y());
  for (int axis = 0; axis < 3; ++axis) {
    const int jump = stride[axis], length = size[axis], block = jump * length;
    for (int first = 0; first < static_cast<int>(occupancy.size()); first += block) {
      for (int offset = 0; offset < jump; ++offset) {
        const int base = first + offset;
        int count = 0;
        for (int q = 0; q < length; ++q) {
          line[q] = squared[base + q * jump];
          if (!std::isfinite(line[q])) continue;
          float cut = -infinity;
          while (count > 0) {
            const int v = sites[count - 1];
            cut = (line[q] + q * q - line[v] - v * v) / (2.0F * (q - v));
            if (cut > breaks[count - 1]) break;
            --count;
          }
          sites[count] = q;
          breaks[count] = count == 0 ? -infinity : cut;
          ++count;
        }
        if (count == 0) continue;
        breaks[count] = infinity;
        int active = 0;
        for (int q = 0; q < length; ++q) {
          while (breaks[active + 1] < q) ++active;
          const int delta = q - sites[active];
          squared[base + q * jump] = line[sites[active]] + delta * delta;
        }
      }
    }
  }
  for (auto &distance : squared) distance = std::sqrt(distance) * resolution;
  return squared;
}

} // namespace utils
