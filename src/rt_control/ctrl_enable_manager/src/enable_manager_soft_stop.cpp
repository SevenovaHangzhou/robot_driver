// Soft stop (non-realtime): one latch over every motion group. The motion controllers brake and
// hold on their own; this file distributes the latch and allows its release once the measured
// positions are at rest. The drives stay enabled. The physical emergency stop and the fault paths
// do not depend on it.
#include "ctrl_enable_manager/enable_manager_controller.hpp"

#include <chrono>
#include <string>

#include "hw_semantic_components/feedback_age.hpp"
#include "rclcpp/qos.hpp"

namespace ctrl_enable_manager
{
namespace
{
constexpr std::chrono::milliseconds kEvaluationPeriod{20};
}  // namespace

void EnableManagerController::configureSoftStop()
{
  soft_stop_timer_.reset();
  soft_stop_latched_.store(false, std::memory_order_release);
  soft_stop_message_ = SoftStopMessage{};
  soft_stop_message_.generation = 1U;
  for (std::size_t index = 0U; index < motion_group_count_; ++index) {
    if (!motion_groups_[index].joint_names.empty()) {
      soft_stop_message_.groups.push_back(motion_groups_[index].name);
    }
  }

  // Everything below runs in one group, apart from the enable, disable and mode services.
  using Trigger = std_srvs::srv::Trigger;
  soft_stop_group_ =
    get_node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  soft_stop_command_publisher_ =
    get_node()->create_publisher<SoftStopCommand>("/rt/soft_stop/command", latched_qos);
  soft_stop_state_publisher_ =
    get_node()->create_publisher<SoftStopMessage>("/rt/soft_stop/state", latched_qos);
  soft_stop_service_ = get_node()->create_service<Trigger>(
    "/rt/soft_stop",
    [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      handleSoftStop(*response);
    },
    rmw_qos_profile_services_default, soft_stop_group_);
  soft_stop_release_service_ = get_node()->create_service<Trigger>(
    "/rt/soft_stop/release",
    [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      handleSoftStopRelease(*response);
    },
    rmw_qos_profile_services_default, soft_stop_group_);
  soft_stop_timer_ = get_node()->create_wall_timer(
    kEvaluationPeriod, [this]() { updateSoftStop(); }, soft_stop_group_);
  setSoftStop(false);
}

void EnableManagerController::setSoftStop(bool latched)
{
  soft_stop_latched_.store(latched, std::memory_order_release);
  ++soft_stop_message_.generation;
  soft_stop_message_.state = latched ? SoftStopMessage::STOPPING : SoftStopMessage::NORMAL;
  soft_stop_message_.waiting.clear();
  // The standstill is measured anew after every latch.
  for (std::size_t index = 0U; index < motion_group_count_; ++index) {
    motion_groups_[index].soft_stop_window = ActualSample{};
    motion_groups_[index].soft_stop_still = false;
  }
  SoftStopCommand command;
  command.generation = soft_stop_message_.generation;
  command.latched = latched;
  soft_stop_command_publisher_->publish(command);
  publishSoftStopState();
}

void EnableManagerController::handleSoftStop(std_srvs::srv::Trigger::Response & response)
{
  if (soft_stop_message_.groups.empty()) {
    response.message = "no motion group is configured";
    return;
  }
  if (!soft_stop_latched_.load(std::memory_order_acquire)) {
    setSoftStop(true);
    RCLCPP_WARN(get_node()->get_logger(), "SOFT_STOP latched");
  }
  response.success = true;
  response.message = "latched; release after every group is at rest";
}

void EnableManagerController::handleSoftStopRelease(std_srvs::srv::Trigger::Response & response)
{
  if (!soft_stop_latched_.load(std::memory_order_acquire)) {
    response.success = true;
    response.message = "not latched";
    return;
  }
  updateSoftStop();
  if (soft_stop_message_.state != SoftStopMessage::HELD) {
    response.message = "not at rest";
    for (const auto & waiting : soft_stop_message_.waiting) {
      response.message += "; " + waiting;
    }
    return;
  }
  setSoftStop(false);
  RCLCPP_WARN(get_node()->get_logger(), "SOFT_STOP released");
  response.success = true;
  response.message = "released; earlier commands stay invalid, start a new trajectory";
}

const char * EnableManagerController::softStopGroupMoving(MotionGroup & group)
{
  const auto now_ns = steadyNowNs();
  ActualSample current;
  if (
    !active_.load(std::memory_order_acquire) || !readActualSample(group, current) ||
    now_ns < current.steady_time_ns ||
    now_ns - current.steady_time_ns > group.source_state_max_age_ns ||
    !hw_semantic_components::feedback_fresh(current.feedback_age_ms, group.feedback_age_limit_ms)) {
    group.soft_stop_window = ActualSample{};
    group.soft_stop_still = false;
    return "position feedback stale";
  }
  // The mode switch's standstill criterion over consecutive windows, so a later movement clears
  // it.
  if (group.soft_stop_window.sequence == 0U) {
    group.soft_stop_window = current;
  } else if (
    current.sequence - group.soft_stop_window.sequence >= group.stable_interval_count &&
    current.steady_time_ns > group.soft_stop_window.steady_time_ns) {
    group.soft_stop_still = stableActualInterval(group, group.soft_stop_window, current);
    group.soft_stop_window = current;
  }
  return group.soft_stop_still ? nullptr : "joints moving";
}

void EnableManagerController::updateSoftStop()
{
  const auto before = soft_stop_message_.state;
  if (soft_stop_latched_.load(std::memory_order_acquire)) {
    soft_stop_message_.waiting.clear();
    for (std::size_t index = 0U; index < motion_group_count_; ++index) {
      auto & group = motion_groups_[index];
      const char * moving = group.joint_names.empty() ? nullptr : softStopGroupMoving(group);
      if (moving != nullptr) {
        soft_stop_message_.waiting.push_back(group.name + ": " + moving);
      }
    }
    soft_stop_message_.state =
      soft_stop_message_.waiting.empty() ? SoftStopMessage::HELD : SoftStopMessage::STOPPING;
  }
  // Every 100 ms, and at once on a change.
  if (++soft_stop_state_ticks_ >= 5U || soft_stop_message_.state != before) {
    publishSoftStopState();
  }
}

void EnableManagerController::publishSoftStopState()
{
  soft_stop_state_ticks_ = 0U;
  soft_stop_message_.stamp = get_node()->now();
  soft_stop_state_publisher_->publish(soft_stop_message_);
}

}  // namespace ctrl_enable_manager
