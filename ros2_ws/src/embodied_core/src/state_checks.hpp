#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace embodied
{
using Joints = sensor_msgs::msg::JointState;
using Odom = nav_msgs::msg::Odometry;

// stamp 与 raw 是源时间，收到和接受的时刻只供本进程算单调时长。
struct Sample
{
  std::optional<double> stamp, raw, received, accepted;
  std::string reason, last_rejection;

  bool check(double source, double now, double wall, double age, double tolerance);
  void reject(const std::string & why);
  void accept();
  bool valid(double now, double age) const;
};

struct Axis : Sample
{
  Axis() = default;
  Axis(std::string kind, double lo, double hi, std::string leader = "")
  : group(std::move(kind)), lower(lo), upper(hi), mimic(std::move(leader)) {}

  std::string group;
  double lower{}, upper{};
  std::string mimic;
  double position{}, excess{};
  std::optional<double> velocity, effort;
};

struct Snapshot
{
  double joint_age{0.5}, odom_age{0.5}, future{0.05};
  double tolerance_rad{0.001}, tolerance_m{0.0001};
  std::map<std::string, Axis> axes;
  Sample base;
  Odom odom;
  std::string structure_error;
  std::optional<double> joint_received;
  // 对外保留独立轴齐全的单次原始采样。分批消息仍供逐轴诊断使用。
  Joints complete;
  bool latest_complete{false};

  bool complete_valid(double now) const;
  void joints(const Joints & msg, double now, double wall);
  void odometry(const Odom & msg, double now, double wall);
  void reset();
};

double seconds(const builtin_interfaces::msg::Time & stamp);
}  // namespace embodied
