#pragma once

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace embodied_core
{
// 仅供节点和单元测试共用。转换前检查范围，避免零周期忙轮询或整数溢出。
inline std::chrono::nanoseconds heartbeat_period(double frequency_hz)
{
  using Nanoseconds = std::chrono::nanoseconds;
  if (!std::isfinite(frequency_hz) || frequency_hz <= 0.0) {
    throw std::invalid_argument("frequency_hz must be finite and positive");
  }
  const double period_ns = 1e9 / frequency_hz;
  if (period_ns < 1.0 || period_ns >= static_cast<double>(Nanoseconds::max().count())) {
    throw std::invalid_argument("frequency_hz is outside the timer range");
  }
  return Nanoseconds{static_cast<Nanoseconds::rep>(period_ns)};
}
}  // namespace embodied_core
