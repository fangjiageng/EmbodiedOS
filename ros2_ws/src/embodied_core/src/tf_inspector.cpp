#include <chrono>
#include <cmath>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

using namespace std::chrono_literals;

class TfInspector : public rclcpp::Node
{
public:
  TfInspector()
  : Node("tf_inspector_cpp"), buffer_(get_clock()), listener_(buffer_, this, true)
  {
    // Listener 的独立执行线程只处理 TF 订阅，主线程的定时查询可以有限等待。
    rcl_interfaces::msg::ParameterDescriptor config;
    config.read_only = true;
    source_ = declare_parameter<std::string>("source_frame", "tool0", config);
    target_ = declare_parameter<std::string>("target_frame", "base_link", config);
    const std::regex frame("[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*");
    if (!std::regex_match(source_, frame) || !std::regex_match(target_, frame)) {
      throw std::invalid_argument("invalid frame ID: " + source_ + " -> " + target_);
    }
    const auto hz = declare_parameter<double>("query_frequency", 1.0, config);
    timeout_ = declare_parameter<double>("lookup_timeout", 0.5, config);
    max_age_ = declare_parameter<double>("max_age", 1.0, config);
    latest_ = declare_parameter<bool>("query_latest", true, config);
    if (!(hz >= 0.01 && hz <= 100.0)) {
      throw std::invalid_argument("query_frequency must be in [0.01, 100] Hz");
    }
    if (!(timeout_ >= 0.0 && timeout_ <= 5.0)) {
      throw std::invalid_argument("lookup_timeout must be in [0, 5] s");
    }
    if (!std::isfinite(max_age_) || max_age_ <= 0) {
      throw std::invalid_argument("max_age must be positive and finite (s)");
    }
    timer_ = create_timer(std::chrono::duration<double>(1.0 / hz), [this]() {inspect();});
  }

private:
  void inspect()
  {
    const auto clock_time = now();
    if (clock_time.nanoseconds() == 0) {
      return;  // 尚无仿真时钟时不能把“现在”误当成最新查询。
    }
    // TF2 的零时刻取链上最新公共时间，其他时刻沿用 ROS Clock 的纳秒值。
    const auto when = latest_ ? tf2::TimePointZero : tf2_ros::fromRclcpp(clock_time);
    // 仿真暂停时 ROS Clock 也会停。单调时钟限定等待，退出时最多再睡一个轮询周期。
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_);
    std::string reason;  // 接收轮询诊断，仅在最终失败后通过节流日志报告。
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline &&
      !buffer_.canTransform(target_, source_, when, &reason))
    {
      std::this_thread::sleep_for(10ms);
    }
    if (!rclcpp::ok()) {
      return;
    }
    try {
      if (source_ == target_ && !buffer_._frameExists(source_)) {
        throw tf2::LookupException("unconfirmed identity frame");
      }
      // T_target_source 将源系的数据变换到目标系。失败时保留 TF2 原始诊断。
      const geometry_msgs::msg::TransformStamped tf =
        buffer_.lookupTransform(target_, source_, when);
      const auto & stamp = tf.header.stamp;
      const rclcpp::Time effective(stamp);
      if (latest_ && effective.nanoseconds() != 0) {
        const auto age = (now() - effective).seconds();
        if (std::abs(age) > max_age_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "%s -> %s invalid latest TF age %.3f s",
            source_.c_str(), target_.c_str(), age);
          return;
        }
      }
      const auto & t = tf.transform.translation;
      const auto & q = tf.transform.rotation;
      // 保留 xyzw 四元数，固定轴 RPY 只用于阅读，奇异姿态下角度不唯一。
      double roll, pitch, yaw;
      tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
      RCLCPP_INFO(
        get_logger(), "%s -> %s stamp=%d.%09u xyz=(%.9f,%.9f,%.9f) "
        "xyzw=(%.9f,%.9f,%.9f,%.9f) rpy=(%.6f,%.6f,%.6f)",
        source_.c_str(), target_.c_str(), stamp.sec, stamp.nanosec,
        t.x, t.y, t.z, q.x, q.y, q.z, q.w, roll, pitch, yaw);
    } catch (const tf2::TransformException & error) {
      // 启动发现、树不连通、时间外推均可恢复，节流后等下一次定时器重试。
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s -> %s lookup failed timeout=%gs %s",
        source_.c_str(), target_.c_str(), timeout_, error.what());
    }
  }

  // 成员逆序析构。先释放定时器，再让 Listener 停止并回收线程，最后销毁历史缓存。
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string source_, target_;
  double timeout_, max_age_;
  bool latest_;
};

int main(int argc, char ** argv)
{
  int status = 0;
  try {
    rclcpp::init(argc, argv);
    // spin 持有节点共享指针，由主 Executor 调度时钟和定时器，直到收到关闭信号。
    rclcpp::spin(std::make_shared<TfInspector>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("tf_inspector_cpp"), "%s", error.what());
    status = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
