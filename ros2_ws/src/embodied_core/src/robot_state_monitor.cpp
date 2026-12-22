#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "embodied_interfaces/msg/robot_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/string.hpp"
#include "urdf/model.h"
#include "state_checks.hpp"

namespace embodied
{
using Array = diagnostic_msgs::msg::DiagnosticArray;
using Observation = embodied_interfaces::msg::RobotState;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Clock = rosgraph_msgs::msg::Clock;
using Text = std_msgs::msg::String;
using Steady = std::chrono::steady_clock;

double monotonic()
{
  return std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
}

Status item(const std::string & name, uint8_t level = Status::OK, std::string reason = "ok")
{
  Status s;
  s.name = "embodiedos/" + name;
  s.hardware_id = "embodied_bot";
  s.level = level;
  s.message = std::move(reason);
  return s;
}

void put(Status & s, const std::string & key, const std::string & value)
{
  auto & kv = s.values.emplace_back();
  kv.key = key;
  kv.value = value;
}

void put(Status & s, const std::string & key, std::optional<double> value)
{
  put(s, key, value ? std::to_string(*value) : "unavailable");
}

void append(std::string & list, const std::string & value)
{
  if (!list.empty()) {
    list += ",";
  }
  list += value;
}

class Monitor : public rclcpp::Node
{
public:
  Monitor() : Node("robot_state_monitor")
  {
    rcl_interfaces::msg::ParameterDescriptor ro;
    ro.read_only = true;
    const auto mode = declare_parameter<std::string>("mode", "controlled", ro);
    if (mode != "controlled" && mode != "passive") {
      throw std::invalid_argument("mode must be controlled or passive");
    }
    controlled_ = mode == "controlled";
    joints_ = declare_parameter<bool>("bridge_joint_states", true, ro) || controlled_;
    const auto number = [this, &ro](const char * name, double initial, double upper) {
        const double x = declare_parameter<double>(name, initial, ro);
        if (!(x > 0 && x <= upper)) {
          throw std::invalid_argument(std::string(name) + " must be in (0, " +
                  std::to_string(upper) + "]");
        }
        return x;
      };
    const double hz = number("component_hz", 5., 50.);
    state_.joint_age = number("joint_age_s", 0.5, 10.);
    state_.odom_age = number("odom_age_s", 0.5, 10.);
    state_.future = number("future_s", 0.05, 0.5);
    state_.tolerance_rad = number("limit_rad", 0.001, 0.1);
    state_.tolerance_m = number("limit_m", 0.0001, 0.005);
    warmup_ = number("warmup_s", 5., 60.);
    const auto skew = declare_parameter<double>("max_skew_s", 0.1);
    if (!allowed(skew)) {
      throw std::invalid_argument("max_skew_s must be positive and within both ages");
    }
    // 参数服务先校验再提交。定时器读取已提交值，失败的请求不会改变判断。
    validation_ = add_on_set_parameters_callback([this](const auto & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "use_sim_time" ||
            (p.get_name() == "max_skew_s" &&
            (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE || !allowed(p.as_double()))))
          {
            result.successful = false;
            result.reason = "restart for clock changes; 0 < max_skew_s <= min(joint_age_s, odom_age_s)";
          }
        }
        return result;
      });

    sim_ = get_parameter("use_sim_time").as_bool();
    if (sim_) {
      clock_ = create_subscription<Clock>("/clock", rclcpp::ClockQoS(), [this](const Clock & msg) {
          const auto t = seconds(msg.clock);
          if (t < sim_time_) {
            state_.reset();
            started_ = monotonic();
            RCLCPP_WARN(get_logger(), "时钟回退，清空上一周期状态");
          }
          sim_time_ = t;
        });
    }
    if (joints_) {
      model_ = create_subscription<Text>("/robot_description",
          rclcpp::QoS(1).transient_local().reliable(),
          [this](const Text & msg) {load(msg.data);});
      joint_ = create_subscription<Joints>("/joint_states", rclcpp::SensorDataQoS(),
          [this](const Joints & msg) {
            if (time_s() > 0 && !state_.axes.empty()) {
              state_.joints(msg, time_s(), monotonic());
            }
          });
    }
    if (controlled_) {
      odom_ = create_subscription<Odom>("/odom", rclcpp::SensorDataQoS(),
          [this](const Odom & msg) {
            if (time_s() > 0) {
              state_.odometry(msg, time_s(), monotonic());
            }
          });
    }
    publisher_ = create_publisher<Array>("/embodiedos/monitoring/components", 5);
    timer_ = create_wall_timer(std::chrono::duration<double>(1. / hz), [this]() {publish();});
    observations_ = create_publisher<Observation>("/embodiedos/monitoring/observation", 3);
    // 独立于低频诊断，给应用提供足够的连续样本验证停稳。
    observation_timer_ = create_wall_timer(std::chrono::milliseconds(40), [this]() {observe();});
  }

private:
  bool allowed(double skew) const
  {
    return skew > 0 && skew <= std::min(state_.joint_age, state_.odom_age);
  }

  double time_s() const {return sim_ ? sim_time_ : now().seconds();}

  void load(const std::string & xml)
  {
    // 只从当前 robot_description 取得机械参数。固定关节没有独立反馈。
    urdf::Model model;
    state_.reset();
    state_.axes.clear();
    if (!model.initString(xml)) {
      model_error_ = "invalid_urdf";
      return;
    }
    model_error_.clear();
    for (const auto & [name, j] : model.joints_) {
      if (j->type == urdf::Joint::CONTINUOUS) {
        state_.axes[name].group = "wheels";
      } else if (j->type == urdf::Joint::REVOLUTE || j->type == urdf::Joint::PRISMATIC) {
        if (!j->limits) {
          model_error_ = "missing_limits:" + name;
          state_.axes.clear();
          return;
        }
        state_.axes[name] = Axis{j->type == urdf::Joint::REVOLUTE ? "arm" : "gripper",
          j->limits->lower, j->limits->upper, j->mimic ? j->mimic->joint_name : ""};
      }
    }
    if (state_.axes.empty()) {
      model_error_ = "no_movable_joints";
    }
  }

  Status group(const Snapshot & snap, const std::string & name, double t, double wall,
    std::optional<double> & earliest, double & latest) const
  {
    if (!joints_) {
      return item(name, Status::OK, "disabled");
    }
    if (snap.axes.empty()) {
      return item(name, model_error_.empty() ? Status::STALE : Status::ERROR,
        model_error_.empty() ? "waiting_urdf" : model_error_);
    }
    auto s = item(name);
    size_t required = 0, fresh = 0;
    double max_error = 0., speed = 0.;
    std::optional<double> oldest, accepted;
    std::string missing, stale, invalid, velocity, effort, rejected;
    bool duplicate = false;
    for (const auto & [key, a] : snap.axes) {
      if (a.group != name) {
        continue;
      }
      if (!a.mimic.empty()) {
        // 从动指的可选读数不作为独立驱动器心跳，TF 推导值也不算物理证据。
        put(s, "mimic", key + "<-" + a.mimic);
        put(s, "mimic_position_m", a.valid(t, snap.joint_age) ?
          std::optional<double>(a.position) : std::nullopt);
        continue;
      }
      ++required;
      max_error = std::max(max_error, a.excess);
      if (a.stamp) {
        oldest = std::min(oldest.value_or(*a.stamp), *a.stamp);
        accepted = std::min(accepted.value_or(*a.accepted), *a.accepted);
        earliest = std::min(earliest.value_or(*a.stamp), *a.stamp);
        latest = std::max(latest, *a.stamp);
      }
      if (!a.last_rejection.empty()) {
        append(rejected, key + ":" + a.last_rejection);
      }
      if (!a.reason.empty() && a.reason != "duplicate" && a.reason != "too_old") {
        append(invalid, key + ":" + a.reason);
      } else if (!a.stamp) {
        append(missing, key);
      } else if (!a.valid(t, snap.joint_age)) {
        append(stale, key);
        duplicate |= a.reason == "duplicate" && wall - *a.received < snap.joint_age;
      } else {
        ++fresh;
        if (!a.velocity) {append(velocity, key);}
        if (!a.effort) {append(effort, key);}
        if (name == "wheels") {
          speed = std::max(speed, std::abs(a.velocity.value_or(0.)));
          put(s, key + ".rad_s", a.velocity);
        } else {
          put(s, key + (name == "arm" ? ".rad" : ".m"), a.position);
        }
      }
    }
    put(s, "source", joint_->get_topic_name());
    put(s, "required", std::to_string(required));
    put(s, "fresh", std::to_string(fresh));
    put(s, "missing", missing);
    put(s, "stale", stale);
    put(s, "invalid", invalid);
    put(s, "last_rejection", rejected);
    put(s, "velocity_unavailable", velocity);
    put(s, "effort_unavailable", effort);
    put(s, "last_valid_s", oldest);
    if (oldest) {
      put(s, "age_s", t - *oldest);
      put(s, "since_valid_wall_s", wall - *accepted);
    }
    if (snap.joint_received) {put(s, "since_rx_wall_s", wall - *snap.joint_received);}
    if (name == "wheels") {
      put(s, "max_abs_rad_s", velocity.empty() && fresh == required && required ?
        std::optional<double>(speed) : std::nullopt);
    } else {
      put(s, name == "arm" ? "max_limit_error_rad" : "max_limit_error_m", max_error);
    }
    if (!snap.structure_error.empty() || !invalid.empty() || !required) {
      s.level = Status::ERROR;
      s.message = !required ? "missing_group" :
        (snap.structure_error.empty() ? "invalid" : snap.structure_error);
    } else if (fresh < required) {
      s.level = Status::STALE;
      s.message = duplicate ? "stamp_stuck" : (missing.empty() ? "stale" : "missing");
    }
    return s;
  }

  Status base(const Snapshot & snap, double t, double wall) const
  {
    if (!controlled_) {return item("base", Status::OK, "not_applicable");}
    const auto & b = snap.base;
    auto s = item("base");
    put(s, "source", odom_->get_topic_name());
    put(s, "last_valid_s", b.stamp);
    put(s, "raw_stamp_s", b.raw);
    put(s, "last_rejection", b.last_rejection);
    if (b.received) {put(s, "since_rx_wall_s", wall - *b.received);}
    if (b.stamp) {
      put(s, "age_s", t - *b.stamp);
      put(s, "since_valid_wall_s", wall - *b.accepted);
    }
    if (!b.valid(t, snap.odom_age)) {
      if (!b.reason.empty() && b.reason != "duplicate" && b.reason != "too_old") {
        s.level = Status::ERROR;
        s.message = b.reason;
      } else {
        s.level = Status::STALE;
        s.message = b.reason == "duplicate" && wall - *b.received < snap.odom_age ?
          "stamp_stuck" : (b.stamp ? "stale" : "missing");
      }
      put(s, "motion", "unknown");
      return s;
    }
    const auto & pose = snap.odom.pose.pose;
    const auto & q = pose.orientation;
    const auto & twist = snap.odom.twist.twist;
    const double v = twist.linear.x, w = twist.angular.z;
    constexpr double linear_noise_m_s = 0.01, angular_noise_rad_s = 0.02;
    put(s, "x_m", pose.position.x);
    put(s, "y_m", pose.position.y);
    put(s, "yaw_rad", std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)));
    put(s, "linear_m_s", v);
    put(s, "angular_rad_s", w);
    put(s, "motion", std::abs(v) > linear_noise_m_s ||
      std::abs(w) > angular_noise_rad_s ? "moving" : "stationary");
    return s;
  }

  void observe()
  {
    if (!observations_->get_subscription_count()) {return;}
    // 与反馈回调共用单线程执行器。沿用相同的有效期和在线同步阈值。
    const auto t = time_s();
    const auto stamp = [](double value) {
        return rclcpp::Time(static_cast<int64_t>(value * 1e9));
      };
    Observation out;
    out.header.stamp = stamp(t);
    out.joints = state_.complete;
    out.odometry = state_.odom;
    const double j = seconds(out.joints.header.stamp), o = seconds(out.odometry.header.stamp);
    if (j > 0.) {out.joints_valid_until = stamp(j + state_.joint_age);}
    if (o > 0.) {out.odom_valid_until = stamp(o + state_.odom_age);}
    out.joints_valid = joints_ && joint_->get_publisher_count() == 1 && state_.complete_valid(t);
    out.odom_valid = controlled_ && odom_->get_publisher_count() == 1 &&
      state_.base.valid(t, state_.odom_age);
    out.time_consistent = out.joints_valid && out.odom_valid &&
      std::abs(j - o) <= get_parameter("max_skew_s").as_double();
    observations_->publish(out);
  }

  void publish()
  {
    // 单线程执行器下复制时没有并发写入。快照仅代表此刻可见的各路最近值。
    const Snapshot snap = state_;
    const double t = time_s(), wall = monotonic();
    Array out;
    out.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
    std::optional<double> earliest;
    double latest = 0.;
    bool valid = true;
    for (const auto & name : {"wheels", "arm", "gripper"}) {
      out.status.push_back(group(snap, name, t, wall, earliest, latest));
      valid &= out.status.back().level == Status::OK;
    }
    out.status.push_back(base(snap, t, wall));
    auto sync = item("snapshot", Status::OK, "not_applicable");
    if (controlled_) {
      sync = item("snapshot", Status::WARN, "incomplete");
      if (valid && out.status.back().level == Status::OK && earliest) {
        const auto skew = std::max(std::abs(*snap.base.stamp - *earliest),
            std::abs(*snap.base.stamp - latest));
        sync = skew > get_parameter("max_skew_s").as_double() ?
          item("snapshot", Status::WARN, "unsynced") : item("snapshot");
        put(sync, "skew_s", skew);
      }
    }
    out.status.push_back(sync);
    if ((joints_ && joint_->get_publisher_count() > 1) ||
      (controlled_ && odom_->get_publisher_count() > 1))
    {
      out.status.back() = item("snapshot", Status::ERROR, "multiple_publishers");
    }
    for (auto & s : out.status) {
      if (wall - started_ < warmup_ && s.level == Status::STALE && s.message != "stale") {
        s.level = Status::WARN;
        s.message = "warming:" + s.message;
      }
      put(s, "reason", s.message);
    }
    publisher_->publish(out);
  }

  bool controlled_, joints_, sim_;
  double started_{monotonic()}, sim_time_{}, warmup_{};
  std::string model_error_;
  Snapshot state_;
  rclcpp::Subscription<Text>::SharedPtr model_;
  rclcpp::Subscription<Joints>::SharedPtr joint_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Clock>::SharedPtr clock_;
  rclcpp::Publisher<Array>::SharedPtr publisher_;
  rclcpp::Publisher<Observation>::SharedPtr observations_;
  rclcpp::TimerBase::SharedPtr observation_timer_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validation_;
};
}  // namespace embodied

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<embodied::Monitor>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("robot_state_monitor"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
