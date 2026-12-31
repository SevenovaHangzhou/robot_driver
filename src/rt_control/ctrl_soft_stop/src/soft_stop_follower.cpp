#include "ctrl_soft_stop/soft_stop_follower.hpp"

#include <chrono>
#include <utility>

#include "rclcpp/qos.hpp"

namespace ctrl_soft_stop
{

SoftStopFollower::SoftStopFollower(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, Changed changed,
  const rclcpp::CallbackGroup::SharedPtr & group)
: changed_(std::move(changed))
{
  message_.controller = node->get_name();
  publisher_ = node->create_publisher<Report>(kReportTopic, rclcpp::QoS(10).reliable());
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  // Latched: a controller configured after the stop still receives it.
  subscription_ = node->create_subscription<Command>(
    kCommandTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](Command::ConstSharedPtr command) { receive(*command); }, options);
  timer_ = node->create_wall_timer(
    std::chrono::milliseconds(20), [this]() { report(); }, group);
}

void SoftStopFollower::receive(const Command & command)
{
  if (command.generation == generation_) {
    return;
  }
  const bool was_latched = latchedGeneration() != 0U;
  generation_ = command.generation;
  // A release followed at once by a new latch may arrive as the latch alone: the controller still
  // gets both changes, and its realtime loop never sees the latch open.
  if (was_latched && changed_) {
    changed_(false);
  }
  latched_generation_.store(command.latched ? command.generation : 0U, std::memory_order_release);
  if (command.latched && changed_) {
    changed_(true);
  }
}

void SoftStopFollower::report()
{
  const auto cycles = cycles_.load(std::memory_order_acquire);
  const auto latched = latchedGeneration();
  // No realtime cycle since the last report: the controller is not running and confirms nothing.
  if (latched == 0U || cycles == reported_cycles_) {
    return;
  }
  reported_cycles_ = cycles;
  message_.generation = latched;
  message_.held = held_generation_.load(std::memory_order_relaxed) == latched;
  publisher_->publish(message_);
}

}  // namespace ctrl_soft_stop
