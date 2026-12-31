#include "ctrl_soft_stop/soft_stop_follower.hpp"

#include <utility>

#include "rclcpp/qos.hpp"

namespace ctrl_soft_stop
{

SoftStopFollower::SoftStopFollower(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, Changed changed,
  const rclcpp::CallbackGroup::SharedPtr & group)
: changed_(std::move(changed))
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  // Latched: a controller configured after the stop still receives it.
  subscription_ = node->create_subscription<Command>(
    kCommandTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](Command::ConstSharedPtr command) { receive(*command); }, options);
}

void SoftStopFollower::receive(const Command & command)
{
  if (command.generation == generation_) {
    return;
  }
  generation_ = command.generation;
  // A release followed at once by a new latch may arrive as the latch alone: the controller still
  // gets both changes, and its realtime loop never sees the latch open.
  if (latched() && changed_) {
    changed_(false);
  }
  latched_.store(command.latched, std::memory_order_release);
  if (command.latched && changed_) {
    changed_(true);
  }
}

}  // namespace ctrl_soft_stop
