#include <cinttypes>
#include <cstdint>
#include <exception>
#include <memory>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int64.hpp"

#include "heartbeat_period.hpp"

class HeartbeatPublisher : public rclcpp::Node
{
public:
  // Node 是 ROS 图中的通信单元，统一管理参数、日志和发布端。
  HeartbeatPublisher() : Node("heartbeat_publisher")
  {
    // 声明参数时读取命令行的覆盖值。定时器只在启动时创建，因此参数设为只读。
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Heartbeat frequency in Hz at startup";
    const auto hz = declare_parameter<double>("frequency_hz", 1.0, descriptor);
    const auto period = embodied_core::heartbeat_period(hz);

    // 将消息类型绑定到话题。QoS 保留最近 10 条，默认可靠传输、无历史回放。
    publisher_ = create_publisher<std_msgs::msg::UInt64>(
      "/embodiedos/dev/heartbeat", rclcpp::QoS(10));
    // 定时器到期后由 spin 所在的执行器调度回调，无需自己写循环或 sleep。
    timer_ = create_wall_timer(period, [this]() {
        std_msgs::msg::UInt64 message;
        message.data = ++sequence_;
        publisher_->publish(message);
        RCLCPP_DEBUG(get_logger(), "Published sequence=%" PRIu64, message.data);
      });
    RCLCPP_INFO(get_logger(), "Publishing on %s at %g Hz", publisher_->get_topic_name(), hz);
  }

private:
  // 成员智能指针让通信对象活到节点销毁，逆序析构时先释放定时器。
  std::uint64_t sequence_{0};
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  int status = 0;
  try {
    // init 创建通信上下文并解析 ROS 参数，spin 持有节点并处理事件直到退出。
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HeartbeatPublisher>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("heartbeat_publisher"), "%s", error.what());
    status = 1;
  }
  // shutdown 关闭上下文，Ctrl+C 的信号处理器可能已完成这一步。
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
