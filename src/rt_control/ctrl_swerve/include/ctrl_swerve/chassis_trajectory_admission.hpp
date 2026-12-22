#ifndef CTRL_SWERVE__CHASSIS_TRAJECTORY_ADMISSION_HPP_
#define CTRL_SWERVE__CHASSIS_TRAJECTORY_ADMISSION_HPP_

#include "ctrl_swerve/chassis_trajectory_executor.hpp"

namespace ctrl_swerve
{
using ChassisSession = std::array<std::uint8_t, 16>;
inline constexpr std::int64_t kMaximumHandoffNs = 750'000'000;
enum class AdmissionReason : std::uint8_t {
  accepted,
  stop_accepted,
  session,
  epoch,
  sequence,
  not_ready,
  clock_unconfirmed,
  clock_jump,
  late_lead,
  limits_version,
  geometry,
  busy,
  not_stopped,
  limit,
  stop_reserve,
  continuity,
  late_handoff,
  base_changed,
  horizon,
  capacity
};
enum class AdmissionQuantity : std::uint8_t {
  none,
  steering_angle,
  steering_rate,
  steering_acceleration,
  steering_jerk,
  wheel_speed,
  wheel_acceleration,
  linear_speed,
  linear_acceleration,
  angular_speed,
  angular_acceleration,
  equivalent_jerk,
  centripetal,
  stop_reserve,
  continuity
};
struct AdmissionResult
{
  AdmissionReason reason{AdmissionReason::not_ready};
  std::uint8_t segment{255U};
  AdmissionQuantity quantity{AdmissionQuantity::none};
  double value{0.0};
  double limit{0.0};
};
struct ChassisTrajectoryRequest
{
  ChassisSession session{};
  std::uint64_t epoch{0U}, sequence{0U}, base_revision{0U}, limits_version{0U};
  std::int64_t replace_from_ros_ns{0};
  coordinated::TrajectoryRequest trajectory{};
  std::array<coordinated::ReferenceBounds, coordinated::kMaximumTrajectorySegments> bounds{};
};
struct ChassisAdmissionContext
{
  std::int64_t ros_now_ns{0}, steady_now_ns{0};
  bool clock_synchronized{false}, measured_stopped{false};
  // The standalone transport uses the executor epoch. A coordinated caller
  // also supplies its public round and the independent/combined sequence space.
  std::uint64_t command_epoch{};
  bool combined{};
};
struct ChassisAdmissionConfig
{
  ChassisSession session{};
  coordinated::Geometry geometry{};
  coordinated::Limits limits{};
  std::int64_t handoff_lead_ns{0}, max_state_age_ns{0}, clock_jump_tolerance_ns{0};
  double handoff_margin_s{0.0};
};

// Field order: per-module x/y/min/max/margin/tolerance, then each ModuleLimits
// in declaration order, then the eight body Limits in declaration order. IEEE754
// binary64 bits feed FNV-1a least-significant byte first, independent of host endian.
std::uint64_t chassis_limits_version(
  const coordinated::Geometry & geometry, const coordinated::Limits & limits) noexcept;

class ChassisTrajectoryAdmission
{
public:
  ChassisTrajectoryAdmission(
    ChassisTrajectoryExecutor & executor, const ChassisAdmissionConfig & config) noexcept;
  // All methods are called by the single serialized non-RT owner.
  // The caller owns the immutable observation captured before sampling both clocks.
  AdmissionResult replace(
    const ChassisTrajectoryRequest & request, const ChassisAdmissionContext & context,
    const ChassisTrajectoryStateView & state, bool publish = true) noexcept;
  const ChassisTrajectoryImage & proposed_image() const noexcept { return proposed_; }
  void cancel_proposed() noexcept { awaiting_install_ = false; }
  AdmissionResult stop(
    const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence) noexcept;
  std::uint64_t limits_version() const noexcept { return limits_version_; }
  std::uint64_t last_consumed_sequence() const noexcept { return high_water_; }
  std::uint64_t consumed_epoch() const noexcept { return epoch_; }
  std::uint64_t publication_generation() const noexcept { return generation_; }

private:
  friend class ChassisAdmissionTestPeer;
  AdmissionResult commit(
    const ChassisTrajectoryRequest & request, const ChassisTrajectoryProgress & expected,
    bool publish) noexcept;
  AdmissionResult consume(
    const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence,
    std::uint64_t command_epoch = 0, bool combined = false) noexcept;
  bool reconcile_install(const ChassisTrajectoryStateView & state) noexcept;
  AdmissionResult continuity(
    const ChassisTrajectoryRequest & request,
    const ChassisTrajectoryStateView & state) const noexcept;
  AdmissionResult check_bounds(const ChassisTrajectoryRequest & request) const noexcept;

  ChassisTrajectoryExecutor & executor_;
  ChassisAdmissionConfig config_{};
  struct SequenceCursor
  {
    std::uint64_t epoch{}, sequence{};
  };
  std::array<SequenceCursor, 2> cursors_{};
  std::uint64_t limits_version_{0U}, epoch_{0U}, high_water_{0U}, generation_{0U};
  std::int64_t anchor_ros_ns_{0}, anchor_steady_ns_{0};
  std::int64_t candidate_anchor_ros_ns_{0}, candidate_anchor_steady_ns_{0};
  bool has_anchor_{false}, valid_config_{false};
  coordinated::Timeline saved_{};
  ChassisTrajectoryImage proposed_{};
  bool awaiting_install_{};
  std::int64_t now_ns_{};
  coordinated::Trajectory candidate_{};
};
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__CHASSIS_TRAJECTORY_ADMISSION_HPP_
