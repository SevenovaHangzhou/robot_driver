// Soft stop (non-realtime): one latch over every motion group. The motion controllers brake and
// hold on their own; this file only distributes the latch, collects their reports, confirms the
// standstill from the measured positions and decides whether the latch may be released. The
// drives stay enabled. The physical emergency stop and the fault paths do not depend on it.
#include "ctrl_enable_manager/enable_manager_controller.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>

#include "hw_semantic_components/feedback_age.hpp"
#include "rclcpp/qos.hpp"

namespace ctrl_enable_manager
{
namespace
{
constexpr std::chrono::milliseconds kEvaluationPeriod{20};
// Controllers report every 20 ms while they run.
constexpr std::uint64_t kReportMaxAgeNs = 100000000U;

std::string join(const std::vector<std::string> & values)
{
  std::string text;
  for (const auto & value : values) {
    text += (text.empty() ? "" : "; ") + value;
  }
  return text;
}
}  // namespace

bool EnableManagerController::configureSoftStop()
{
  const auto timeout_ms = get_node()->get_parameter("soft_stop_confirm_timeout_ms").as_int();
  if (timeout_ms <= 0 || timeout_ms > 60000) {
    RCLCPP_ERROR(get_node()->get_logger(), "soft_stop_confirm_timeout_ms must be in 1..60000");
    return false;
  }
  soft_stop_timer_.reset();
  soft_stop_service_.reset();
  soft_stop_release_service_.reset();
  soft_stop_report_subscription_.reset();
  soft_stop_reports_.clear();
  soft_stop_core_.configure(static_cast<std::uint64_t>(timeout_ms) * 1000000U);
  soft_stop_message_ = SoftStopMessage{};
  for (std::size_t index = 0U; index < motion_group_count_; ++index) {
    if (!motion_groups_[index].joint_names.empty()) {
      soft_stop_message_.groups.push_back(motion_groups_[index].name);
    }
  }

  // Everything below runs in one group, apart from the enable, disable and mode services.
  soft_stop_group_ =
    get_node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
  soft_stop_command_publisher_ =
    get_node()->create_publisher<SoftStopCommand>("/rt/soft_stop/command", latched_qos);
  soft_stop_state_publisher_ =
    get_node()->create_publisher<SoftStopMessage>("/rt/soft_stop/state", latched_qos);
  rclcpp::SubscriptionOptions options;
  options.callback_group = soft_stop_group_;
  soft_stop_report_subscription_ = get_node()->create_subscription<SoftStopReport>(
    "/rt/soft_stop/report", rclcpp::QoS(10).reliable(),
    [this](SoftStopReport::ConstSharedPtr report) {
      soft_stop_reports_[report->controller] = {report->generation, report->held, steadyNowNs()};
    },
    options);
  soft_stop_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
    "/rt/soft_stop",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) { handleSoftStop(*response); },
    rmw_qos_profile_services_default, soft_stop_group_);
  soft_stop_release_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
    "/rt/soft_stop/release",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      handleSoftStopRelease(*response);
    },
    rmw_qos_profile_services_default, soft_stop_group_);
  soft_stop_timer_ = get_node()->create_wall_timer(
    kEvaluationPeriod, [this]() { updateSoftStop(); }, soft_stop_group_);
  publishSoftStopCommand();
  publishSoftStopState();
  return true;
}

void EnableManagerController::handleSoftStop(std_srvs::srv::Trigger::Response & response)
{
  if (soft_stop_message_.groups.empty()) {
    response.message = "no motion group is configured";
    return;
  }
  if (soft_stop_core_.request(steadyNowNs())) {
    publishSoftStopCommand();
    for (std::size_t index = 0U; index < motion_group_count_; ++index) {
      motion_groups_[index].soft_stop_window = ActualSample{};
      motion_groups_[index].soft_stop_still = false;
    }
    publishSoftStopState();
    RCLCPP_WARN(
      get_node()->get_logger(), "SOFT_STOP latched generation=%lu groups=%s",
      static_cast<unsigned long>(soft_stop_core_.generation()),
      join(soft_stop_message_.groups).c_str());
  }
  response.success = true;
  response.message = "latched; release after every group is held";
}

void EnableManagerController::handleSoftStopRelease(std_srvs::srv::Trigger::Response & response)
{
  if (!soft_stop_core_.latched()) {
    response.success = true;
    response.message = "not latched";
    return;
  }
  updateSoftStop();
  if (!soft_stop_core_.release()) {
    response.message = "not confirmed at rest: " + join(soft_stop_message_.waiting);
    RCLCPP_WARN(
      get_node()->get_logger(), "SOFT_STOP release rejected: %s", response.message.c_str());
    return;
  }
  publishSoftStopCommand();
  publishSoftStopState();
  RCLCPP_WARN(
    get_node()->get_logger(), "SOFT_STOP released generation=%lu",
    static_cast<unsigned long>(soft_stop_core_.generation()));
  response.success = true;
  response.message = "released; earlier commands stay invalid, start a new trajectory";
}

const char * EnableManagerController::softStopGroupPending(MotionGroup & group)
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
  // it. The first window starts after the latch.
  if (group.soft_stop_window.sequence == 0U) {
    group.soft_stop_window = current;
  } else if (
    current.sequence - group.soft_stop_window.sequence >= group.stable_interval_count &&
    current.steady_time_ns > group.soft_stop_window.steady_time_ns) {
    group.soft_stop_still = stableActualInterval(group, group.soft_stop_window, current);
    group.soft_stop_window = current;
  }

  const auto phase = phase_.load(std::memory_order_acquire);
  if (phase == Phase::kEnabled) {
    const auto mode = group.mode_switching ? group.current_mode.load(std::memory_order_acquire)
                                           : group.default_mode;
    const auto controller = std::find_if(
      group.controllers.begin(), group.controllers.end(),
      [&](const auto & name) { return controllerRunsInMode(group, name, mode); });
    if (controller == group.controllers.end()) {
      return "no active controller";
    }
    const auto report = soft_stop_reports_.find(*controller);
    if (
      report == soft_stop_reports_.end() ||
      report->second.generation != soft_stop_core_.generation() ||
      now_ns - report->second.received_ns > kReportMaxAgeNs) {
      return "controller does not answer";
    }
    if (!report->second.held) {
      return "braking";
    }
  } else if (phase != Phase::kIdle) {
    // Enabling, disabling or failed. Once disabled (kIdle) no controller can move the group.
    return "enable state changing or failed";
  }
  return group.soft_stop_still ? nullptr : "joints moving";
}

void EnableManagerController::updateSoftStop()
{
  if (soft_stop_core_.latched()) {
    const auto before = soft_stop_core_.state();
    soft_stop_message_.waiting.clear();
    for (std::size_t index = 0U; index < motion_group_count_; ++index) {
      auto & group = motion_groups_[index];
      if (group.joint_names.empty()) {
        continue;
      }
      if (const char * pending = softStopGroupPending(group)) {
        soft_stop_message_.waiting.push_back(group.name + ": " + pending);
      }
    }
    soft_stop_core_.evaluate(soft_stop_message_.waiting.empty(), steadyNowNs());
    const auto state = soft_stop_core_.state();
    if (state != before) {
      publishSoftStopState();
      if (state == SoftStopState::kHeld) {
        RCLCPP_WARN(get_node()->get_logger(), "SOFT_STOP held: every group is at rest");
      } else {
        RCLCPP_ERROR(
          get_node()->get_logger(), "SOFT_STOP unconfirmed: %s",
          join(soft_stop_message_.waiting).c_str());
      }
      return;
    }
  }
  if (++soft_stop_state_ticks_ >= 5U) {
    publishSoftStopState();
  }
}

void EnableManagerController::publishSoftStopCommand()
{
  SoftStopCommand command;
  command.generation = soft_stop_core_.generation();
  command.latched = soft_stop_core_.latched();
  soft_stop_command_publisher_->publish(command);
}

void EnableManagerController::publishSoftStopState()
{
  soft_stop_state_ticks_ = 0U;
  if (!soft_stop_core_.latched()) {
    soft_stop_message_.waiting.clear();
  }
  soft_stop_message_.stamp = get_node()->now();
  soft_stop_message_.state = static_cast<std::uint8_t>(soft_stop_core_.state());
  soft_stop_message_.generation = soft_stop_core_.generation();
  soft_stop_state_publisher_->publish(soft_stop_message_);
}

}  // namespace ctrl_enable_manager
