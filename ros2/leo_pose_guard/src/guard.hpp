#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>

namespace leo
{
class Guard
{
public:
  using Clock = std::chrono::steady_clock;
  using Pose = geometry_msgs::msg::PoseStamped;

  Guard(const std::string & frame, double max_step_m, double timeout_s)
  : frame_(frame), limit_(max_step_m), timeout_(timeout_s)
  {
    if (frame.empty() || !std::isfinite(max_step_m) || max_step_m <= 0 ||
      !std::isfinite(timeout_s) || timeout_s <= 0)
    {
      throw std::invalid_argument("Expected a frame and finite, positive limits");
    }
  }

  std::string observe(const Pose & msg, Clock::time_point now)
  {
    if (msg.header.frame_id != frame_) {
      return "FRAME_MISMATCH";
    }
    const auto & t = msg.header.stamp;
    const auto stamp = int64_t{t.sec} * 1000000000 + t.nanosec;
    if (t.nanosec >= 1000000000 || stamp < 0 || (last_stamp_ && stamp <= *last_stamp_)) {
      return "INVALID_TIME";
    }

    const auto & p = msg.pose.position;
    const auto & q = msg.pose.orientation;
    const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(norm2) || std::abs(norm2 - 1.0) > 1e-3)
    {
      return "INVALID_POSE";
    }

    // Report adjacent samples. A jump still becomes the next reference.
    const bool jump = previous_ && now - received_ < timeout_ &&
      std::hypot(p.x - previous_->x, p.y - previous_->y, p.z - previous_->z) > limit_;
    previous_ = p;
    last_stamp_ = stamp;
    received_ = now;
    return jump ? "JUMP" : "OK";
  }

  bool check_timeout(Clock::time_point now)
  {
    if (!previous_ || now - received_ < timeout_) {
      return false;
    }
    previous_.reset();
    last_stamp_.reset();
    return true;
  }

private:
  std::string frame_;
  double limit_;
  std::chrono::duration<double> timeout_;
  Clock::time_point received_;
  std::optional<int64_t> last_stamp_;
  std::optional<geometry_msgs::msg::Point> previous_;
};
}  // namespace leo
