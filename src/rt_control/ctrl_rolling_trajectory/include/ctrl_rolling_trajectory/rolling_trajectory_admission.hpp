#ifndef CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_ADMISSION_HPP_
#define CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_ADMISSION_HPP_

#include <array>
#include <cstdint>

#include "ctrl_rolling_trajectory/rolling_buffer.hpp"
#include "robot_motion_interfaces/msg/rolling_joint_target_batch.hpp"

namespace ctrl_rolling_trajectory
{

struct RollingAdmissionConfiguration
{
  BufferConfiguration buffer{};
  DynamicEnvelope envelope{};
  std::uint64_t replace_lead_ns{4'000'000U};
};

struct RollingAdmissionResult
{
  bool accepted{false};
  RejectCode reason{RejectCode::kNone};
  std::uint64_t generation{0U};
  TrajectoryImage image{};
  BufferRejection rejection{};
};

class RollingTrajectoryAdmission final
{
public:
  using Batch = robot_motion_interfaces::msg::RollingJointTargetBatch;

  bool configure(const RollingAdmissionConfiguration & configuration);
  bool reset(const JointPoint & anchor) noexcept;
  RollingAdmissionResult accept(
    const Batch & batch, std::int64_t ros_now_ns, std::uint64_t steady_now_ns,
    std::uint32_t epoch) noexcept;
  RollingAdmissionResult accept_points(
    std::uint64_t message_epoch, std::uint64_t sequence, const builtin_interfaces::msg::Time & from,
    bool final, const Batch::_points_type & points, std::int64_t ros_now_ns,
    std::uint64_t steady_now_ns, std::uint64_t epoch, bool defer = false) noexcept;
  void acknowledge(bool installed) noexcept;

  [[nodiscard]] std::uint64_t last_sequence() const noexcept { return last_sequence_; }
  [[nodiscard]] std::uint64_t execution_time_ns() const noexcept { return execution_time_ns_; }
  [[nodiscard]] std::uint64_t replaceable_from_ns() const noexcept { return replaceable_from_ns_; }
  [[nodiscard]] bool started() const noexcept { return started_; }

private:
  RollingAdmissionConfiguration configuration_{};
  RollingBuffer buffer_{}, proposed_{};
  bool pending_{};
  std::int64_t proposed_origin_ros_ns_{};
  std::uint64_t proposed_elapsed_ns_{};
  std::uint64_t last_sequence_{0U};
  std::uint64_t execution_time_ns_{0U};
  std::uint64_t replaceable_from_ns_{0U};
  std::int64_t session_origin_ros_ns_{0};
  std::uint64_t session_origin_steady_ns_{0U};
  bool configured_{false};
  bool started_{false};
};

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_ADMISSION_HPP_
