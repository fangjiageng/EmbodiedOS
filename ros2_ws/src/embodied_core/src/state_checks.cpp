#include "state_checks.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace embodied
{
double seconds(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec + stamp.nanosec * 1e-9;
}

void Sample::reject(const std::string & why)
{
  reason = why;
  last_rejection = why;
}

bool Sample::check(double source, double now, double wall, double age, double tolerance)
{
  raw = source;
  received = wall;
  if (source <= 0 || now <= 0) {
    reject("zero_stamp");
  } else if (source > now + tolerance) {
    reject("future");
  } else if (stamp && source == *stamp) {
    reject("duplicate");
  } else if (stamp && source < *stamp) {
    reject("out_of_order");
  } else if (now - source > age) {
    reject("too_old");
  } else {
    return true;
  }
  return false;
}

void Sample::accept()
{
  stamp = raw;
  accepted = received;
  reason.clear();
}

bool Sample::valid(double now, double age) const
{
  return stamp && now - *stamp <= age && (reason.empty() || reason == "duplicate");
}

void Snapshot::reset()
{
  // 保留模型与阈值，绝不把回退前的采样时间用作新周期的下界。
  for (auto & [name, axis] : axes) {
    axis = Axis{axis.group, axis.lower, axis.upper, axis.mimic};
  }
  base = {};
  odom = Odom{};
  structure_error.clear();
  joint_received.reset();
  complete = Joints{};
  latest_complete = false;
}

bool Snapshot::complete_valid(double now) const
{
  return latest_complete && now - seconds(complete.header.stamp) <= joint_age;
}

void Snapshot::joints(const Joints & msg, double now, double wall)
{
  joint_received = wall;
  latest_complete = false;
  const auto n = msg.name.size();
  // 先完整验证结构，随后才按名称更新。缺失成员沿用自己的时间戳。
  structure_error.clear();
  if (!n || msg.position.size() != n) {
    structure_error = "name/position length";
  } else if (!msg.velocity.empty() && msg.velocity.size() != n) {
    structure_error = "velocity length";
  } else if (!msg.effort.empty() && msg.effort.size() != n) {
    structure_error = "effort length";
  }
  std::set<std::string> seen;
  for (const auto & name : msg.name) {
    if (name.empty() || !axes.count(name)) {
      structure_error = "empty/unknown name " + name;
    } else if (!seen.insert(name).second) {
      structure_error = "duplicate name " + name;
    }
  }
  if (!structure_error.empty()) {
    return;
  }
  const double t = seconds(msg.header.stamp);
  for (size_t i = 0; i < n; ++i) {
    auto & a = axes.at(msg.name[i]);
    if (!a.check(t, now, wall, joint_age, future)) {
      continue;
    }
    const double q = msg.position[i];
    if (!std::isfinite(q)) {
      a.reject("position_nonfinite");
      continue;
    }
    if (a.group != "wheels") {
      a.excess = std::max({0., q - a.upper, a.lower - q});
      if (a.excess > (a.group == "arm" ? tolerance_rad : tolerance_m)) {
        a.reject("position_limit");
        continue;
      }
    }
    // 广播器未配置的 effort 可能整列为 NaN。可选字段不可用时清空其旧值。
    auto field = [i](const auto & values) -> std::optional<double> {
        if (values.empty() || !std::isfinite(values[i])) {
          return std::nullopt;
        }
        return values[i];
      };
    a.position = q;
    a.velocity = field(msg.velocity);
    a.effort = field(msg.effort);
    a.accept();
  }
  // 不能以部分关节的新时间戳覆盖其他关节。重复包不覆盖已验证的原始值。
  const bool replay = !complete.name.empty() && seconds(complete.header.stamp) == t;
  const bool full = std::all_of(axes.begin(), axes.end(), [&](const auto & pair) {
      const auto & a = pair.second;
      // 分批帧后同时间戳的整帧，可能有未重新校验的重复轴。仅可沿用已存整帧。
      return !a.mimic.empty() || (seen.count(pair.first) && a.stamp == t &&
             (a.reason.empty() || replay) && a.valid(now, joint_age));
    });
  if (full && !axes.empty()) {
    if (t > seconds(complete.header.stamp)) {
      complete = msg;
    }
    latest_complete = seconds(complete.header.stamp) == t;
  }
}

void Snapshot::odometry(const Odom & msg, double now, double wall)
{
  if (!base.check(seconds(msg.header.stamp), now, wall, odom_age, future)) {
    return;
  }
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const auto & v = msg.twist.twist.linear;
  const auto & w = msg.twist.twist.angular;
  const auto finite = [](const auto & x) {
      return std::isfinite(x.x) && std::isfinite(x.y) && std::isfinite(x.z);
    };
  constexpr double norm_tolerance = 0.01;
  if (msg.header.frame_id != "odom" || msg.child_frame_id != "base_footprint") {
    base.reject("frame_mismatch");
  } else if (!finite(p)) {
    base.reject("position_nonfinite");
  } else if (!finite(v) || !finite(w)) {
    base.reject("twist_nonfinite");
  } else if (!finite(q) || !std::isfinite(q.w) ||
    std::abs(std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) - 1.) > norm_tolerance)
  {
    base.reject("quaternion_invalid");
  } else {
    odom = msg;
    base.accept();
  }
}
}  // namespace embodied
