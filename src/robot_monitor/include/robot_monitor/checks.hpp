#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_monitor
{

// 对一条消息检查后的结果
struct CheckResult
{
  bool has_stamp{false};                       // header.stamp 非 0 才算有时间戳
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  bool nonfinite{false};                       // 数据里有 NaN/inf（scan 不用这项）
  double valid_ratio{-1.0};                    // 有效点比例；-1 表示不适用
  uint64_t fingerprint{0};                     // 数据指纹，用来判断"数据是否和上一帧完全一样"
};

namespace detail
{

// FNV-1a 哈希：把一段内存变成一个 64 位数
inline uint64_t fnv1a(const void * data, size_t len, uint64_t h = 1469598103934665603ULL)
{
  const auto * p = static_cast<const unsigned char *>(data);
  for (size_t i = 0; i < len; ++i) {
    h ^= p[i];
    h *= 1099511628211ULL;
  }
  return h;
}

inline uint64_t hash_doubles(std::initializer_list<double> values)
{
  uint64_t h = 1469598103934665603ULL;
  for (double v : values) {
    h = fnv1a(&v, sizeof(v), h);
  }
  return h;
}

inline bool all_finite(std::initializer_list<double> values)
{
  for (double v : values) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}

inline void set_stamp(CheckResult & r, const builtin_interfaces::msg::Time & t)
{
  r.has_stamp = (t.sec != 0 || t.nanosec != 0);
  r.stamp = rclcpp::Time(t, RCL_ROS_TIME);
}

}  // namespace detail

// LaserScan：inf 本来就是"没回波"，是正常现象，所以不算 nonfinite，
// 只统计"有效点比例"（有限值且在 [range_min, range_max] 内）
inline CheckResult check(const sensor_msgs::msg::LaserScan & m)
{
  CheckResult r;
  detail::set_stamp(r, m.header.stamp);

  size_t valid = 0;
  for (float v : m.ranges) {
    if (std::isfinite(v) && v >= m.range_min && v <= m.range_max) {
      ++valid;
    }
  }
  r.valid_ratio = m.ranges.empty() ? 0.0 : static_cast<double>(valid) / m.ranges.size();
  r.fingerprint = detail::fnv1a(m.ranges.data(), m.ranges.size() * sizeof(float));
  return r;
}

// Odometry：位姿和速度里不能有 NaN/inf
inline CheckResult check(const nav_msgs::msg::Odometry & m)
{
  CheckResult r;
  detail::set_stamp(r, m.header.stamp);

  const auto & p = m.pose.pose.position;
  const auto & q = m.pose.pose.orientation;
  const auto & v = m.twist.twist.linear;
  const auto & w = m.twist.twist.angular;
  const std::initializer_list<double> values = {
    p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z};

  r.nonfinite = !detail::all_finite(values);
  r.fingerprint = detail::hash_doubles(values);
  return r;
}

// Imu：角速度和线加速度不能有 NaN/inf
// （orientation 不检查，很多 IMU 不提供姿态，会填 0 或 covariance[0] = -1）
inline CheckResult check(const sensor_msgs::msg::Imu & m)
{
  CheckResult r;
  detail::set_stamp(r, m.header.stamp);

  const auto & w = m.angular_velocity;
  const auto & a = m.linear_acceleration;
  const std::initializer_list<double> values = {w.x, w.y, w.z, a.x, a.y, a.z};

  r.nonfinite = !detail::all_finite(values);
  r.fingerprint = detail::hash_doubles(values);
  return r;
}

}  // namespace robot_monitor