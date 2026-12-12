#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <vector>

#include "rclcpp/subscription_options.hpp"
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_rolling_trajectory
{

namespace
{

constexpr std::uint64_t kNanosecondsPerMillisecond = 1'000'000U;

// Every value comes from the composed artifact (motion policy and robot model); a missing one
// leaves its sentinel here and is rejected at configure.
constexpr std::array<std::string_view, 32> kManagedParameterNames = {
  "joints",
  "joint_position_lower",
  "joint_position_upper",
  "joint_velocity_limits",
  "joint_acceleration_limits",
  "position_margin",
  "position_margins",
  "buffer_capacity",
  "max_horizon_ms",
  "update_timeout_ms",
  "replace_lead_ms",
  "state_publish_period_ms",
  "nominal_controller_period_ms",
  "maximum_controller_period_ms",
  "feedback_age_limit_ms",
  "feedback_age_state_interface",
  "takeover_tolerances",
  "splice_position_tolerances",
  "splice_velocity_tolerances",
  "queued_source_enabled",
  "queued_source_async",
  "queued_source_capacity",
  "queued_source_high_water",
  "queued_source_samples_per_cycle",
  "queued_source_work_units_per_cycle",
  "queued_source_input_point_capacity",
  "queued_source_worker_period_us",
  "queued_source_ready_guard_ms",
  "stop_deceleration",
  "stop_jerk",
  "stop_groups",
  "low_water_guard_ms"};

bool isManagedParameter(std::string_view name) noexcept
{
  return std::find(kManagedParameterNames.begin(), kManagedParameterNames.end(), name) !=
         kManagedParameterNames.end();
}

bool millisecondsToNanoseconds(std::int64_t milliseconds, std::uint64_t & nanoseconds) noexcept
{
  if (milliseconds <= 0) {
    return false;
  }
  const auto value = static_cast<std::uint64_t>(milliseconds);
  if (value > std::numeric_limits<std::uint64_t>::max() / kNanosecondsPerMillisecond) {
    return false;
  }
  nanoseconds = value * kNanosecondsPerMillisecond;
  return true;
}

}  // namespace

controller_interface::CallbackReturn RollingTrajectoryController::on_init()
{
  auto_declare<std::vector<std::string>>("joints", {});
  for (const char * name :
       {"joint_position_lower", "joint_position_upper", "joint_velocity_limits",
        "joint_acceleration_limits", "takeover_tolerances", "splice_position_tolerances",
        "splice_velocity_tolerances", "position_margins", "stop_deceleration", "stop_jerk"}) {
    auto_declare<std::vector<double>>(name, {});
  }
  auto_declare<std::vector<std::string>>("stop_groups", {});
  for (const char * name :
       {"max_horizon_ms", "update_timeout_ms", "replace_lead_ms", "state_publish_period_ms",
        "nominal_controller_period_ms", "maximum_controller_period_ms",
        "one_cycle_detection_guard_ms", "stop_time_growth_guard_ms",
        "non_rt_to_rt_visibility_guard_ms", "period_quantization_guard_ms", "low_water_guard_ms"}) {
    auto_declare<std::int64_t>(name, 0);
  }
  auto_declare<std::int64_t>("buffer_capacity", -1);
  auto_declare<bool>("queued_source_enabled", false);
  auto_declare<bool>("queued_source_async", true);
  for (const char * name :
       {"queued_source_capacity", "queued_source_high_water", "queued_source_samples_per_cycle",
        "queued_source_work_units_per_cycle", "queued_source_input_point_capacity",
        "queued_source_worker_period_us", "queued_source_ready_guard_ms"}) {
    auto_declare<std::int64_t>(name, 0);
  }
  auto_declare<double>("position_margin", -1.0);
  auto_declare<double>("feedback_age_limit_ms", 0.0);
  auto_declare<std::string>("feedback_age_state_interface", kFeedbackAgeInterface);
  parameters_frozen_.store(false, std::memory_order_relaxed);
  parameter_callback_handle_ = get_node()->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      if (!parameters_frozen_.load(std::memory_order_acquire)) {
        return result;
      }
      for (const auto & parameter : parameters) {
        if (isManagedParameter(parameter.get_name())) {
          result.successful = false;
          result.reason = "rolling runtime parameters are frozen after configure";
          break;
        }
      }
      return result;
    });
  return controller_interface::CallbackReturn::SUCCESS;
}

bool RollingTrajectoryController::loadRuntimeConfiguration(std::string & error)
{
  RuntimeConfiguration candidate;
  if (!parseJointNames(
        get_node()->get_parameter("joints").as_string_array(), candidate.joints, error)) {
    return false;
  }
  BatchMessage::_points_type::value_type wire_point;
  static_assert(
    std::tuple_size_v<decltype(wire_point.positions)> == kAxisCount,
    "Rolling requires the fixed 15-axis public interface");
  static_assert(
    std::tuple_size_v<decltype(wire_point.velocities)> == kAxisCount,
    "Rolling requires the fixed 15-axis public interface");
  static_assert(
    std::is_same_v<
      BatchMessage::_points_type,
      std::vector<
        BatchMessage::_points_type::value_type, BatchMessage::_points_type::allocator_type>>,
    "Rolling requires the unbounded public points sequence");
  const std::int64_t capacity = get_node()->get_parameter("buffer_capacity").as_int();
  if (
    capacity < 0 || capacity == 1 ||
    static_cast<std::uint64_t>(capacity) >
      static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
    error = "buffer_capacity must be 0 (no point limit) or a representable count of at least 2";
    return false;
  }
  candidate.buffer_capacity = static_cast<std::size_t>(capacity);

  const auto read_duration = [this, &error](const char * name, std::uint64_t & destination) {
    if (!millisecondsToNanoseconds(get_node()->get_parameter(name).as_int(), destination)) {
      error = std::string(name) + " must be a positive, representable integer millisecond value";
      return false;
    }
    return true;
  };
  if (
    !read_duration("max_horizon_ms", candidate.max_horizon_ns) ||
    !read_duration("update_timeout_ms", candidate.update_timeout_ns) ||
    !read_duration("replace_lead_ms", candidate.replace_lead_ns) ||
    !read_duration("state_publish_period_ms", candidate.state_publish_period_ns) ||
    !read_duration("nominal_controller_period_ms", candidate.nominal_controller_period_ns) ||
    !read_duration("maximum_controller_period_ms", candidate.maximum_controller_period_ns) ||
    !read_duration("low_water_guard_ms", candidate.low_water_guard_ns)) {
    return false;
  }
  if (
    candidate.maximum_controller_period_ns < candidate.nominal_controller_period_ns ||
    candidate.update_timeout_ns < candidate.maximum_controller_period_ns ||
    candidate.replace_lead_ns > candidate.max_horizon_ns) {
    error = "controller periods, update timeout, replace lead, and horizon are inconsistent";
    return false;
  }

  candidate.feedback_age_limit_ms = get_node()->get_parameter("feedback_age_limit_ms").as_double();
  if (!std::isfinite(candidate.feedback_age_limit_ms) || candidate.feedback_age_limit_ms <= 0.0) {
    error = "feedback_age_limit_ms must be finite and positive";
    return false;
  }
  candidate.feedback_age_state_interface =
    get_node()->get_parameter("feedback_age_state_interface").as_string();
  if (candidate.feedback_age_state_interface.empty()) {
    error = "feedback_age_state_interface must not be empty";
    return false;
  }

  const auto read_axis_values = [this, &error](
                                  const char * name, std::array<double, kAxisCount> & destination) {
    const std::vector<double> values = get_node()->get_parameter(name).as_double_array();
    if (values.size() != kAxisCount) {
      error = std::string(name) + " must contain exactly 15 values in protocol axis order";
      return false;
    }
    std::copy(values.begin(), values.end(), destination.begin());
    return true;
  };
  if (
    !read_axis_values("takeover_tolerances", candidate.takeover_tolerances) ||
    !read_axis_values("splice_position_tolerances", candidate.splice_position_tolerances) ||
    !read_axis_values("splice_velocity_tolerances", candidate.splice_velocity_tolerances)) {
    return false;
  }

  candidate.queued_source_enabled = get_node()->get_parameter("queued_source_enabled").as_bool();
  candidate.queued_source_async = get_node()->get_parameter("queued_source_async").as_bool();
  if (candidate.queued_source_enabled) {
    const auto read_count = [this, &error](const char * name, std::size_t & value) {
      const auto configured = get_node()->get_parameter(name).as_int();
      if (
        configured <= 0 || static_cast<std::uint64_t>(configured) >
                             static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
        error = std::string(name) + " must be a positive representable count";
        return false;
      }
      value = static_cast<std::size_t>(configured);
      return true;
    };
    if (
      !read_count("queued_source_capacity", candidate.queued_source_capacity) ||
      !read_count("queued_source_high_water", candidate.queued_source_high_water) ||
      !read_count("queued_source_samples_per_cycle", candidate.queued_source_samples_per_cycle) ||
      !read_count(
        "queued_source_work_units_per_cycle", candidate.queued_source_work_units_per_cycle) ||
      !read_count(
        "queued_source_input_point_capacity", candidate.queued_source_input_point_capacity) ||
      !read_duration("queued_source_ready_guard_ms", candidate.queued_source_ready_guard_ns)) {
      return false;
    }
    const auto period_us = get_node()->get_parameter("queued_source_worker_period_us").as_int();
    if (
      period_us <= 0 ||
      static_cast<std::uint64_t>(period_us) >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) / 1000U) {
      error = "queued_source_worker_period_us must be a positive representable duration";
      return false;
    }
    candidate.queued_source_worker_period_ns = static_cast<std::uint64_t>(period_us) * 1000U;
    if (
      candidate.queued_source_input_point_capacity < 2U ||
      candidate.queued_source_high_water > candidate.queued_source_capacity ||
      candidate.queued_source_work_units_per_cycle < 2U ||
      candidate.queued_source_ready_guard_ns < candidate.maximum_controller_period_ns ||
      candidate.queued_source_worker_period_ns > candidate.queued_source_ready_guard_ns ||
      candidate.queued_source_ready_guard_ns > candidate.max_horizon_ns) {
      error = "queued source capacity, budgets, period and ready guard are inconsistent";
      return false;
    }
  }

  // Limits of the robot model; the brake decelerates at the acceleration limit (user 2026-11-05).
  std::array<double, kAxisCount> lower{};
  std::array<double, kAxisCount> upper{};
  std::array<double, kAxisCount> velocity{};
  std::array<double, kAxisCount> acceleration{};
  if (
    !read_axis_values("joint_position_lower", lower) ||
    !read_axis_values("joint_position_upper", upper) ||
    !read_axis_values("joint_velocity_limits", velocity) ||
    !read_axis_values("joint_acceleration_limits", acceleration)) {
    return false;
  }
  if (
    !read_axis_values("stop_deceleration", candidate.stop_deceleration) ||
    !read_axis_values("stop_jerk", candidate.stop_jerk)) {
    return false;
  }
  const std::vector<std::string> stop_groups =
    get_node()->get_parameter("stop_groups").as_string_array();
  if (stop_groups.size() != kAxisCount) {
    error = "stop_groups must contain exactly 15 entries";
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (stop_groups[axis] == "arms") {
      candidate.stop_lift[axis] = false;
    } else if (stop_groups[axis] == "lift") {
      candidate.stop_lift[axis] = true;
    } else {
      error = "stop_groups entries must be arms or lift";
      return false;
    }
    if (
      !std::isfinite(candidate.stop_deceleration[axis]) ||
      candidate.stop_deceleration[axis] <= 0.0 ||
      candidate.stop_deceleration[axis] < acceleration[axis]) {
      error = "stop_deceleration must be positive and not below the motion acceleration limit";
      return false;
    }
    if (!std::isfinite(candidate.stop_jerk[axis]) || candidate.stop_jerk[axis] <= 0.0) {
      error = "stop_jerk must be positive";
      return false;
    }
  }
  std::array<double, kAxisCount> margins{};
  if (
    !read_axis_values("position_margins", margins) ||
    get_node()->get_parameter("position_margin").as_double() != -1.0) {
    error =
      "provide exactly 15 position_margins in native units; scalar position_margin is unsupported";
    return false;
  }
  DynamicEnvelope envelope;
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    const double margin = margins[axis];
    envelope.axes[axis] = AxisEnvelope{lower[axis],
                                       upper[axis],
                                       velocity[axis],
                                       velocity[axis],
                                       acceleration[axis],
                                       acceleration[axis],
                                       acceleration[axis],
                                       acceleration[axis],
                                       margin,
                                       margin};
  }

  BufferConfiguration buffer_configuration;
  buffer_configuration.capacity = candidate.buffer_capacity;
  buffer_configuration.max_horizon_ns = candidate.max_horizon_ns;
  buffer_configuration.splice_position_tolerance = candidate.splice_position_tolerances;
  buffer_configuration.splice_velocity_tolerance = candidate.splice_velocity_tolerances;
  if (!buffer_.configure(buffer_configuration, envelope)) {
    error = "buffer configuration or robot-model limits are invalid";
    return false;
  }
  const RollingExecutionConfiguration execution_configuration{
    candidate.nominal_controller_period_ns,
    candidate.maximum_controller_period_ns,
    candidate.replace_lead_ns,
    candidate.update_timeout_ns,
    candidate.low_water_guard_ns,
    StopEnvelope{candidate.stop_deceleration, candidate.stop_jerk, candidate.stop_lift}};
  RollingSampleSource sample_source;
  if (candidate.queued_source_enabled) {
    try {
      // RT retirement work is bounded by the ready ring, independently of input length.
      const auto discard = candidate.queued_source_capacity;
      queued_source_ = std::make_unique<RollingQueuedSource>(QueuedSourceConfiguration{
        candidate.queued_source_capacity, candidate.queued_source_high_water, discard});
      queued_inputs_.assign(candidate.queued_source_input_point_capacity / 2U, nullptr);
      sample_source = {
        &RollingTrajectoryController::sampleQueued, this,
        &RollingTrajectoryController::queuedReadiness};
    } catch (const std::exception & exception) {
      error = std::string("queued source allocation/configuration failed: ") + exception.what();
      return false;
    }
  } else {
    queued_source_.reset();
  }
  if (!execution_.configure(execution_configuration, envelope, sample_source)) {
    error = "rolling execution configuration is invalid";
    return false;
  }
  runtime_configuration_ = candidate;
  return true;
}

controller_interface::CallbackReturn RollingTrajectoryController::on_configure(
  const rclcpp_lifecycle::State &)
{
  configured_ = false;
  active_.store(false, std::memory_order_release);
  stopQueuedWorker();
  clearQueuedInputs();
  queued_overflow_.reset();
  queued_pending_.reset();
  queued_candidate_.reset();
  std::string configuration_error;
  if (!loadRuntimeConfiguration(configuration_error)) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Invalid rolling runtime configuration: %s",
      configuration_error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!callback_group_) {
    callback_group_ =
      get_node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }
  rejection_publisher_ = get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "~/rejection", rclcpp::QoS(1).reliable().transient_local());
  state_publisher_ = get_node()->create_publisher<StateMessage>(
    "/rt/arms/rolling/state", robot_interfaces_qos::rolling_state());
  state_timer_ = get_node()->create_wall_timer(
    std::chrono::nanoseconds(runtime_configuration_.state_publish_period_ns),
    [this]() { (void)publishPublicState(); }, callback_group_);
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = callback_group_;
  batch_subscription_ = get_node()->create_subscription<BatchMessage>(
    "/rt/arms/rolling/target_batch", robot_interfaces_qos::rolling_command(),
    std::bind(&RollingTrajectoryController::handleBatch, this, std::placeholders::_1),
    subscription_options);
  query_state_service_ = get_node()->create_service<QueryState>(
    "~/query_state",
    [this](const QueryState::Request::SharedPtr request, QueryState::Response::SharedPtr response) {
      queryHeldState(*request, *response);
    },
    rmw_qos_profile_services_default, callback_group_);

  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    observed_positions_[axis].store(0.0, std::memory_order_relaxed);
  }
  observed_feedback_age_ms_.store(0.0, std::memory_order_relaxed);
  prime_start_ns_.store(0, std::memory_order_relaxed);
  session_epoch_.store(execution_.sessionEpoch(), std::memory_order_relaxed);
  session_publication_floor_.store(1U, std::memory_order_relaxed);
  initial_handoff_gate_.clear(std::memory_order_relaxed);
  queued_worker_failed_.store(false, std::memory_order_release);
  queued_shutdown_.store(false, std::memory_order_release);
  queued_lifecycle_epoch_.store(0U, std::memory_order_release);
  queued_ready_epoch_.store(0U, std::memory_order_release);
  queued_callback_epoch_ = 0U;
  if (runtime_configuration_.queued_source_enabled) {
    state_publisher_->on_activate();
    rejection_publisher_->on_activate();
    try {
      queued_worker_ = std::thread([this]() { queuedWorkerLoop(); });
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Cannot start queued Rolling worker: %s", exception.what());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  configured_ = true;
  parameters_frozen_.store(true, std::memory_order_release);
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace ctrl_rolling_trajectory
