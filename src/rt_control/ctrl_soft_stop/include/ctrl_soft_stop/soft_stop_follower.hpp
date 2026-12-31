#ifndef CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_
#define CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_

#include <atomic>
#include <cstdint>
#include <functional>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rt_control_interfaces/msg/soft_stop_command.hpp"
#include "rt_control_interfaces/msg/soft_stop_report.hpp"

namespace ctrl_soft_stop
{

inline constexpr const char * kCommandTopic = "/rt/soft_stop/command";
inline constexpr const char * kReportTopic = "/rt/soft_stop/report";

// A motion controller's side of the soft stop: receives the latch and reports the hold. The
// controller owns its braking profile and its command admission; this class owns neither.
class SoftStopFollower final
{
public:
  using Command = rt_control_interfaces::msg::SoftStopCommand;
  using Report = rt_control_interfaces::msg::SoftStopReport;
  // Non-RT, once per change. Latching: called after latchedGeneration() is visible. Releasing:
  // called before it clears, so nothing admitted by the callback can move early.
  using Changed = std::function<void(bool latched)>;

  // Create in on_configure. `group` serializes the callback with the controller's own command
  // callbacks; null uses the node's default group.
  explicit SoftStopFollower(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, Changed changed = {},
    const rclcpp::CallbackGroup::SharedPtr & group = nullptr);

  // RT: 0 while released. Read once at the start of the cycle.
  [[nodiscard]] std::uint64_t latchedGeneration() const noexcept
  {
    return latched_generation_.load(std::memory_order_acquire);
  }
  // RT: every cycle, with the generation read at its start and whether its output is at rest.
  void confirm(std::uint64_t generation, bool at_rest) noexcept
  {
    held_generation_.store(at_rest ? generation : 0U, std::memory_order_relaxed);
    cycles_.fetch_add(1U, std::memory_order_release);
  }

private:
  void receive(const Command & command);
  void report();

  Changed changed_;
  std::uint64_t generation_{0U};
  std::uint64_t reported_cycles_{0U};
  std::atomic<std::uint64_t> latched_generation_{0U};
  std::atomic<std::uint64_t> held_generation_{0U};
  std::atomic<std::uint64_t> cycles_{0U};
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
  rclcpp::Publisher<Report>::SharedPtr publisher_;
  Report message_;
  rclcpp::Subscription<Command>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ctrl_soft_stop

#endif  // CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_
