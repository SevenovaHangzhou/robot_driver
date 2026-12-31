#ifndef CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_
#define CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_

#include <atomic>
#include <cstdint>
#include <functional>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rt_control_interfaces/msg/soft_stop_command.hpp"

namespace ctrl_soft_stop
{

inline constexpr const char * kCommandTopic = "/rt/soft_stop/command";

// A motion controller's side of the soft stop: receives the latch. The controller owns
// its braking profile and its command admission; this class owns neither.
class SoftStopFollower final
{
public:
  using Command = rt_control_interfaces::msg::SoftStopCommand;
  // Non-RT, once per change. Latching: called after latched() is visible. Releasing:
  // called before it clears, so nothing admitted by the callback can move early.
  using Changed = std::function<void(bool latched)>;

  // Create in on_configure. `group` serializes the callback with the controller's own command
  // callbacks; null uses the node's default group.
  explicit SoftStopFollower(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, Changed changed = {},
    const rclcpp::CallbackGroup::SharedPtr & group = nullptr);

  // Any thread, RT included.
  [[nodiscard]] bool latched() const noexcept { return latched_.load(std::memory_order_acquire); }

private:
  void receive(const Command & command);

  Changed changed_;
  std::uint64_t generation_{0U};
  std::atomic_bool latched_{false};
  rclcpp::Subscription<Command>::SharedPtr subscription_;
};

}  // namespace ctrl_soft_stop

#endif  // CTRL_SOFT_STOP__SOFT_STOP_FOLLOWER_HPP_
