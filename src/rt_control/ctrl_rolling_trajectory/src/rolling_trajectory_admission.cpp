#include "ctrl_rolling_trajectory/rolling_trajectory_admission.hpp"

#include <limits>

namespace ctrl_rolling_trajectory
{
bool RollingTrajectoryAdmission::configure(const RollingAdmissionConfiguration & configuration)
{
  configuration_ = configuration;
  configured_ = configuration.replace_lead_ns > 0 &&
                configuration.replace_lead_ns <= configuration.buffer.max_horizon_ns &&
                buffer_.configure(configuration.buffer, configuration.envelope);
  return configured_;
}

bool RollingTrajectoryAdmission::reset(const JointPoint & anchor) noexcept
{
  if (!configured_ || !buffer_.reset(anchor)) {
    return false;
  }
  last_sequence_ = execution_time_ns_ = replaceable_from_ns_ = 0;
  session_origin_ros_ns_ = 0;
  session_origin_steady_ns_ = 0;
  started_ = pending_ = false;
  return true;
}

RollingAdmissionResult RollingTrajectoryAdmission::accept(
  const Batch & batch, std::int64_t ros_now_ns, std::uint64_t steady_now_ns,
  std::uint32_t epoch) noexcept
{
  return accept_points(
    batch.epoch, batch.sequence, batch.replace_from, batch.final, batch.points, ros_now_ns,
    steady_now_ns, epoch);
}

RollingAdmissionResult RollingTrajectoryAdmission::accept_points(
  std::uint64_t message_epoch, std::uint64_t sequence, const builtin_interfaces::msg::Time & from,
  bool final, const Batch::_points_type & points, std::int64_t ros_now_ns,
  std::uint64_t steady_now_ns, std::uint64_t epoch, bool defer) noexcept
{
  if (!configured_ || message_epoch != epoch || !epoch || sequence <= last_sequence_) {
    return {false, RejectCode::kSessionNotAccepting};
  }
  last_sequence_ = sequence;
  if (pending_) {
    return {false, RejectCode::kSessionNotAccepting};
  }
  if (from.sec < 0 || from.nanosec >= 1'000'000'000U || ros_now_ns < 0) {
    return {false, RejectCode::kLateReplace};
  }
  const auto replace = static_cast<std::int64_t>(from.sec) * 1'000'000'000LL + from.nanosec;
  if (replace < ros_now_ns) {
    return {false, RejectCode::kLateReplace};
  }
  const auto lead = static_cast<std::uint64_t>(replace - ros_now_ns);
  if (lead < configuration_.replace_lead_ns || (started_ && replace < session_origin_ros_ns_)) {
    return {false, RejectCode::kLateReplace};
  }
  if (!started_ && lead > configuration_.buffer.max_horizon_ns) {
    return {false, RejectCode::kHorizonExceeded};
  }
  const auto offset = started_ ? static_cast<std::uint64_t>(replace - session_origin_ros_ns_) : 0U;
  if (steady_now_ns > std::numeric_limits<std::uint64_t>::max() - lead) {
    return {false, RejectCode::kNonFinite};
  }
  const auto origin = started_ ? session_origin_steady_ns_ : steady_now_ns + lead;
  if (
    offset > std::numeric_limits<std::uint64_t>::max() - origin ||
    origin + offset < steady_now_ns ||
    origin + offset - steady_now_ns < configuration_.replace_lead_ns) {
    return {false, RejectCode::kLateReplace};
  }
  const auto elapsed = steady_now_ns > origin ? steady_now_ns - origin : 0U;
  std::array<PointView, kTransportMaxPoints> views{};
  if (points.size() > views.size()) {
    return {false, RejectCode::kCapacityExceeded};
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    const auto & t = point.time_from_start;
    if (t.sec < 0 || t.nanosec >= 1'000'000'000U) {
      return {false, RejectCode::kNonMonotonicTime};
    }
    const auto dt = static_cast<std::uint64_t>(t.sec) * 1'000'000'000ULL + t.nanosec;
    if (dt > std::numeric_limits<std::uint64_t>::max() - offset) {
      return {false, RejectCode::kHorizonExceeded};
    }
    views[i] = {
      offset + dt, point.positions.data(), point.positions.size(), point.velocities.data(),
      point.velocities.size()};
  }
  const AdmissionContext context{
    elapsed, started_ ? elapsed + configuration_.replace_lead_ns : 0U, buffer_.image().generation,
    elapsed == 0};
  RollingAdmissionResult result{};
  result.reason = buffer_.prepare(
    {offset, views.data(), points.size(), final}, context, result.image, &result.rejection);
  if (result.reason != RejectCode::kNone) {
    return result;
  }
  result.image.origin_steady_ns = origin;
  // The installed prefix remains authoritative until the common RT receipt arrives.
  proposed_ = buffer_;
  result.reason = proposed_.commit(result.image, context);
  if (result.reason != RejectCode::kNone) {
    return result;
  }
  pending_ = true;
  proposed_origin_ros_ns_ = started_ ? session_origin_ros_ns_ : replace;
  proposed_elapsed_ns_ = elapsed;
  result.generation = result.image.generation;
  result.accepted = true;
  if (!defer) {
    acknowledge(true);
  }
  return result;
}

void RollingTrajectoryAdmission::acknowledge(bool installed) noexcept
{
  if (!pending_) {
    return;
  }
  pending_ = false;
  if (!installed) {
    return;
  }
  buffer_ = proposed_;
  session_origin_ros_ns_ = proposed_origin_ros_ns_;
  session_origin_steady_ns_ = buffer_.image().origin_steady_ns;
  execution_time_ns_ = proposed_elapsed_ns_;
  replaceable_from_ns_ = execution_time_ns_ + configuration_.replace_lead_ns;
  started_ = true;
}
}  // namespace ctrl_rolling_trajectory
