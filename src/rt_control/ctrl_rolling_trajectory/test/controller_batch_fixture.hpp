// Shared fixture of the controller tests: 15 axes at rest, batches submitted without DDS.
#ifndef CONTROLLER_BATCH_FIXTURE_HPP_
#define CONTROLLER_BATCH_FIXTURE_HPP_

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <map>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_motion_interfaces/msg/rolling_joint_target_batch.hpp"
#include "robot_rt_control_interfaces/msg/rolling_joint_control_state.hpp"
#include "home_camera_fixture.hpp"
#include "rolling_test_joints.hpp"
#include "ctrl_rolling_trajectory/cubic_hermite.hpp"
#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"
#include "ctrl_rolling_trajectory/rolling_types.hpp"

namespace ctrl_rolling_trajectory
{

class RollingControllerRtTestPeer
{
public:
  using Batch = robot_motion_interfaces::msg::RollingJointTargetBatch;
  using State = robot_rt_control_interfaces::msg::RollingJointControlState;

  static void submit(RollingTrajectoryController & controller, const Batch & batch)
  {
    controller.handleBatch(std::make_shared<Batch>(batch));
  }

  static State state(RollingTrajectoryController & controller)
  {
    State state;
    EXPECT_TRUE(controller.buildPublicState(state));
    return state;
  }

  static control_msgs::srv::QueryTrajectoryState::Response held(
    RollingTrajectoryController & controller)
  {
    control_msgs::srv::QueryTrajectoryState::Request request;
    control_msgs::srv::QueryTrajectoryState::Response response;
    controller.queryHeldState(request, response);
    return response;
  }

  static SessionState sessionState(const RollingTrajectoryController & controller)
  {
    return static_cast<SessionState>(controller.rt_session_state_.load(std::memory_order_acquire));
  }

  static std::uint64_t softStopGeneration(const RollingTrajectoryController & controller)
  {
    return controller.soft_stop_->latchedGeneration();
  }

  static std::uint64_t executionTime(const RollingTrajectoryController & controller)
  {
    return controller.execution_time_ns_.load(std::memory_order_acquire);
  }

  static std::string rejectionReason(const RollingTrajectoryController & controller)
  {
    return controller.admission_failure_;
  }

  static void expireAcceptedUpdate(RollingTrajectoryController & controller)
  {
    controller.rt_last_accepted_arrival_ns_ = 0U;
  }

  static void stageUnpublishedState(RollingTrajectoryController & controller)
  {
    auto & writing = controller.rt_state_exchange_.writingSlot();
    writing.session_state = SessionState::kStopping;
    writing.stop_reason = StopReason::kInternalInvariant;
  }

  static void stageCompletion(RollingTrajectoryController & controller, bool holding)
  {
    controller.stop_reason_.store(
      static_cast<std::uint8_t>(StopReason::kCompleted), std::memory_order_release);
    if (holding) {
      controller.rt_session_state_.store(
        static_cast<std::uint8_t>(SessionState::kHolding), std::memory_order_release);
    }
  }

  static void publishState(RollingTrajectoryController & controller)
  {
    controller.publishRtStateView();
  }

  static void expireState(RollingTrajectoryController & controller)
  {
    std::lock_guard<std::mutex> lock(controller.callback_mutex_);
    auto stale = controller.readRtStateView();
    stale.published_at_ns = 0U;
    controller.rt_state_exchange_.writingSlot() = stale;
    controller.rt_state_exchange_.publish();
  }

  static void advanceBoundary(RollingTrajectoryController & controller, std::uint64_t boundary_ns)
  {
    controller.replaceable_from_ns_.store(boundary_ns, std::memory_order_release);
  }

  static void advanceExecution(RollingTrajectoryController & controller, std::uint64_t execution_ns)
  {
    controller.execution_time_ns_.store(execution_ns, std::memory_order_release);
  }

  static bool positionGuardAllows(
    RollingTrajectoryController & controller, const JointPoint & candidate)
  {
    return controller.positionGuardAllows(candidate);
  }

  static void consumePendingTrajectory(RollingTrajectoryController & controller)
  {
    EXPECT_EQ(
      controller.consumeLatestRtTrajectory(false),
      RollingTrajectoryController::SnapshotConsumeResult::kAccepted);
  }
};

namespace
{

using Batch = RollingControllerRtTestPeer::Batch;
using State = RollingControllerRtTestPeer::State;
using Peer = RollingControllerRtTestPeer;

constexpr std::int64_t kCycleNs = 4'000'000;

class ControllerBatchTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      actual_positions_[axis] = static_cast<double>(axis) * 0.25;
      command_positions_[axis] = actual_positions_[axis] + 0.01;
      command_handles_.emplace_back(kTestJointNames[axis], "position", &command_positions_[axis]);
      state_handles_.emplace_back(kTestJointNames[axis], "position", &actual_positions_[axis]);
    }
    feedback_age_ms_ = 12.0;
    state_handles_.emplace_back("ethercat_domain", "process_data_age_ms", &feedback_age_ms_);
    auto options = rclcpp::NodeOptions();
    options.parameter_overrides(testControllerParameters());
    controller_ = std::make_unique<RollingTrajectoryController>();
    ASSERT_EQ(
      controller_->init("test_rolling_batches", "", options),
      controller_interface::return_type::OK);
    ASSERT_EQ(
      controller_->on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    activate();
  }

  void TearDown() override
  {
    if (controller_) {
      (void)controller_->on_deactivate(rclcpp_lifecycle::State());
    }
  }

  void activate()
  {
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (auto & handle : command_handles_) {
      commands.emplace_back(handle);
    }
    for (auto & handle : state_handles_) {
      states.emplace_back(handle);
    }
    controller_->assign_interfaces(std::move(commands), std::move(states));
    ASSERT_EQ(
      controller_->on_activate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
  }

  rclcpp::Time now() const { return controller_->get_node()->now(); }

  void activateHome()
  {
    ASSERT_EQ(
      controller_->on_deactivate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      actual_positions_[axis] = kHomeCameraHome[axis];
      command_positions_[axis] = actual_positions_[axis];
    }
    activate();
  }

  Batch replayBatch(const HomeCameraBatch & source, const rclcpp::Time & start) const
  {
    Batch batch;
    batch.epoch = Peer::state(*controller_).epoch;
    batch.sequence = source.sequence;
    batch.replace_from = start + rclcpp::Duration::from_nanoseconds(source.replace_from_ns);
    batch.final = source.final;
    batch.points.resize(static_cast<std::size_t>(source.point_count));
    for (std::size_t index = 0U; index < static_cast<std::size_t>(source.point_count); ++index) {
      batch.points[index].time_from_start =
        rclcpp::Duration::from_nanoseconds(static_cast<std::int64_t>(source.points[index].time_ns));
      batch.points[index].positions = source.points[index].positions;
      batch.points[index].velocities = source.points[index].velocities;
    }
    return batch;
  }

  // Rest-to-rest move of every axis by `displacement` over `duration` from the held command.
  Batch move(
    std::uint64_t sequence, const rclcpp::Time & replace_from, double duration,
    double displacement) const
  {
    Batch batch;
    batch.epoch = Peer::state(*controller_).epoch;
    batch.sequence = sequence;
    batch.replace_from = replace_from;
    batch.points.resize(2U);
    batch.points[1].time_from_start = rclcpp::Duration::from_seconds(duration);
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      batch.points[0].positions[axis] = command_positions_[axis];
      batch.points[1].positions[axis] = command_positions_[axis] + displacement;
    }
    return batch;
  }

  controller_interface::return_type update(const rclcpp::Time & time)
  {
    return controller_->update(time, rclcpp::Duration::from_nanoseconds(kCycleNs));
  }

  // Runs `cycles` cycles from `time`, advancing it by one period each cycle.
  rclcpp::Time run(rclcpp::Time time, std::size_t cycles)
  {
    for (std::size_t cycle = 0U; cycle < cycles; ++cycle) {
      EXPECT_EQ(update(time), controller_interface::return_type::OK);
      time += rclcpp::Duration::from_nanoseconds(kCycleNs);
    }
    return time;
  }

  std::array<double, kAxisCount> command_positions_{};
  std::array<double, kAxisCount> actual_positions_{};
  double feedback_age_ms_{0.0};
  std::vector<hardware_interface::CommandInterface> command_handles_{};
  std::vector<hardware_interface::StateInterface> state_handles_{};
  std::unique_ptr<RollingTrajectoryController> controller_{};
};

}  // namespace
}  // namespace ctrl_rolling_trajectory

#endif  // CONTROLLER_BATCH_FIXTURE_HPP_
