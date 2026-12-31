#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <new>

#include "ctrl_swerve/chassis_trajectory_executor.hpp"

namespace
{
thread_local bool track_allocations = false;
thread_local std::uint64_t tracked_allocation_count = 0U;
void * allocate(std::size_t size, std::size_t alignment = 0U)
{
  if (track_allocations) {
    ++tracked_allocation_count;
  }
  void * memory = nullptr;
  if (alignment == 0U) {
    memory = std::malloc(size == 0U ? 1U : size);
  } else if (posix_memalign(&memory, alignment, size == 0U ? 1U : size) != 0) {
    memory = nullptr;
  }
  if (!memory) {
    throw std::bad_alloc();
  }
  return memory;
}
}  // namespace
void * operator new(std::size_t size)
{
  return allocate(size);
}
void * operator new[](std::size_t size)
{
  return allocate(size);
}
void * operator new(std::size_t size, std::align_val_t alignment)
{
  return allocate(size, static_cast<std::size_t>(alignment));
}
void * operator new[](std::size_t size, std::align_val_t alignment)
{
  return allocate(size, static_cast<std::size_t>(alignment));
}
void * operator new(std::size_t size, const std::nothrow_t &) noexcept
{
  try {
    return allocate(size);
  } catch (...) {
    return nullptr;
  }
}
void * operator new[](std::size_t size, const std::nothrow_t &) noexcept
{
  try {
    return allocate(size);
  } catch (...) {
    return nullptr;
  }
}
void * operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t &) noexcept
{
  try {
    return allocate(size, static_cast<std::size_t>(alignment));
  } catch (...) {
    return nullptr;
  }
}
void * operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t &) noexcept
{
  try {
    return allocate(size, static_cast<std::size_t>(alignment));
  } catch (...) {
    return nullptr;
  }
}
void operator delete(void * memory) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, std::size_t) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, std::size_t) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, std::align_val_t) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, std::align_val_t) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, std::size_t, std::align_val_t) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, std::size_t, std::align_val_t) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, const std::nothrow_t &) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, const std::nothrow_t &) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, std::align_val_t, const std::nothrow_t &) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, std::align_val_t, const std::nothrow_t &) noexcept
{
  std::free(memory);
}

namespace ctrl_swerve
{
namespace
{
coordinated::Limits test_limits()
{
  coordinated::Limits limits{};
  limits.linear_speed = limits.angular_speed = 2.0;
  limits.linear_acceleration = limits.angular_acceleration = 2.0;
  limits.equivalent_jerk = limits.braking_jerk = 8.0;
  limits.linear_deceleration = 2.0;
  limits.centripetal_acceleration = 10.0;
  for (auto & module : limits.modules) {
    module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};
  }
  return limits;
}

coordinated::Trajectory trajectory(double speed = 0.2)
{
  coordinated::Geometry geometry{};
  geometry.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : geometry.steering) {
    angle = {-4.0, 4.0, 0.0, 0.0};
  }
  coordinated::TrajectoryRequest request{};
  request.count = coordinated::kMaximumTrajectorySegments;
  request.track_end_s = 30.0;
  for (auto & segment : request.segments) {
    segment.duration_s = 2.0;
    segment.velocity_coefficients[0][0] = speed;
  }
  coordinated::Trajectory result{};
  EXPECT_EQ(
    coordinated::admit_trajectory(geometry, request, test_limits(), result),
    coordinated::BuildStatus::ready);
  return result;
}

class ExecutorTest : public ::testing::Test
{
protected:
  ChassisTrajectoryExecutor executor{test_limits(), 0.002};
  coordinated::Trajectory original{trajectory()};
  std::uint64_t generation{0U};

  void send(
    std::uint64_t epoch, std::uint64_t active, std::uint64_t pending, std::int64_t starts,
    const coordinated::Trajectory & candidate, std::int64_t active_start = 2'000'000)
  {
    auto & image = executor.writing_image();
    image.epoch = epoch;
    image.generation = ++generation;
    image.base_revision = active;
    image.sequence = pending;
    image.replace_from_ns = starts;
    image.clock_anchor_ros_ns = 0;
    image.clock_anchor_steady_ns = 0;
    coordinated::Timeline prefix{};
    if (active) {
      prefix.path = original;
      prefix.owners.fill({active_start, active});
    }
    if (pending) {
      ASSERT_EQ(
        coordinated::splice(prefix, 0, {starts, pending}, candidate, image.timeline),
        coordinated::SpliceStatus::ready);
    }
    executor.publish_image();
  }

  const ChassisTrajectoryStateView & step(std::int64_t now) { return executor.step(now, true); }

  void activate()
  {
    send(1U, 0U, 10U, 2'000'000, original);
    EXPECT_TRUE(step(0).progress.has_pending);
    EXPECT_EQ(step(2'000'000).progress.state, ChassisTrajectoryState::track);
  }
};

TEST_F(ExecutorTest, ActivatesOnTheStartCycleAndHoldsBeforeIt)
{
  send(1U, 0U, 10U, 2'000'000, original);
  EXPECT_EQ(step(0).progress.state, ChassisTrajectoryState::holding);
  EXPECT_EQ(step(1'999'999).progress.active_sequence, 0U);
  const auto & active = step(2'000'000);
  EXPECT_EQ(active.progress.active_sequence, 10U);
  EXPECT_TRUE(active.observed_installed);
  EXPECT_EQ(active.active_epoch, 1U);
  EXPECT_EQ(active.receipt_generation, generation);
  EXPECT_EQ(active.progress.state, ChassisTrajectoryState::track);
  EXPECT_FALSE(active.progress.has_pending);
  EXPECT_DOUBLE_EQ(active.reference.velocity[0], 0.2);
  ChassisTrajectoryProgress progress{};
  ASSERT_TRUE(executor.read_progress(progress));
  EXPECT_EQ(progress.active_sequence, 10U);
}

TEST_F(ExecutorTest, RetainsAcceptedPendingWhenAllTransportSlotsAreOverwritten)
{
  send(1U, 0U, 10U, 5'000'000, original);
  step(0);
  const auto other = trajectory(0.8);
  for (std::uint64_t sequence = 20U; sequence <= 40U; ++sequence) {
    send(1U, 0U, sequence, 10'000'000, other);
  }
  const auto & rejected = step(1'000'000);
  EXPECT_EQ(rejected.candidate_rejection, ChassisTrajectoryReason::base_changed);
  EXPECT_EQ(rejected.pending_sequence, 10U);
  EXPECT_DOUBLE_EQ(step(5'000'000).reference.velocity[0], 0.2);
  EXPECT_EQ(step(6'000'000).progress.active_sequence, 10U);
}

TEST_F(ExecutorTest, InstalledImageKeepsPrefixAndSwitchesAtTheSeam)
{
  activate();
  const auto next = trajectory(0.4);
  send(1U, 10U, 20U, 8'000'000, next);
  EXPECT_DOUBLE_EQ(step(3'000'000).reference.velocity[0], 0.2);
  for (std::uint64_t sequence = 30U; sequence < 60U; ++sequence) {
    send(1U, 10U, sequence, 10'000'000, trajectory(0.8));
  }
  EXPECT_EQ(step(4'000'000).candidate_rejection, ChassisTrajectoryReason::base_changed);
  EXPECT_DOUBLE_EQ(step(7'000'000).reference.velocity[0], 0.2);
  const auto & switched = step(8'000'000);
  EXPECT_EQ(switched.progress.active_sequence, 20U);
  EXPECT_DOUBLE_EQ(switched.reference.velocity[0], 0.4);
  send(1U, 20U, 60U, 10'000'000, original, 8'000'000);
  EXPECT_TRUE(step(9'000'000).progress.has_pending);
  EXPECT_DOUBLE_EQ(step(10'000'000).reference.velocity[0], 0.2);
}

TEST_F(ExecutorTest, BaseMismatchRejectsWithoutChangingTheInstalledImage)
{
  activate();
  send(1U, 99U, 20U, 10'000'000, original);
  const auto & result = step(3'000'000);
  EXPECT_EQ(result.progress.state, ChassisTrajectoryState::track);
  EXPECT_EQ(result.candidate_rejection, ChassisTrajectoryReason::base_changed);
  EXPECT_EQ(result.progress.timeline_revision, 10U);
  EXPECT_TRUE(result.reference_valid);
  EXPECT_FALSE(result.progress.has_pending);
}

TEST_F(ExecutorTest, StopCancelsPendingAndLateOldPublicationsCannotResurrect)
{
  activate();
  send(1U, 10U, 20U, 8'000'000, trajectory(0.4));
  step(3'000'000);
  send(1U, 10U, 30U, 9'000'000, trajectory(0.8));
  executor.request_stop(1U);
  const auto stopping = step(4'000'000);
  ASSERT_EQ(stopping.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(stopping.progress.epoch, 2U);
  EXPECT_EQ(stopping.stop_reason, ChassisTrajectoryReason::stop);
  EXPECT_FALSE(stopping.progress.has_pending);
  EXPECT_EQ(stopping.candidate_rejection, ChassisTrajectoryReason::stale_epoch);
  EXPECT_DOUBLE_EQ(stopping.reference.velocity[0], 0.2);
  const auto end = 4'000'000 + static_cast<std::int64_t>(std::ceil(stopping.stop_duration_s * 1e9));
  const auto holding = step(end);
  EXPECT_EQ(holding.progress.state, ChassisTrajectoryState::holding);
  EXPECT_EQ(holding.progress.active_sequence, 0U);
  for (std::uint64_t sequence = 40U; sequence < 80U; ++sequence) {
    send(1U, 10U, sequence, end + 10'000'000, trajectory(0.8));
  }
  const auto old = step(end + 1'000'000);
  EXPECT_EQ(old.progress.state, ChassisTrajectoryState::holding);
  EXPECT_EQ(old.progress.epoch, 2U);
  EXPECT_FALSE(old.progress.has_pending);
  EXPECT_DOUBLE_EQ(old.reference.velocity[0], 0.0);
  send(2U, 0U, 80U, end + 3'000'000, original);
  step(end + 2'000'000);
  EXPECT_EQ(step(end + 3'000'000).progress.active_sequence, 80U);
}

TEST_F(ExecutorTest, SoftStopBrakesAlongThePathAndInstallsNothingUntilANewEpoch)
{
  activate();
  send(1U, 10U, 20U, 8'000'000, trajectory(0.4));
  step(3'000'000);
  const auto stopping = executor.step(4'000'000, true, true);
  ASSERT_EQ(stopping.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(stopping.stop_reason, ChassisTrajectoryReason::stop);
  EXPECT_EQ(stopping.progress.epoch, 2U);
  EXPECT_FALSE(stopping.progress.has_pending);
  EXPECT_DOUBLE_EQ(stopping.reference.velocity[0], 0.2);
  EXPECT_GT(stopping.stop_duration_s, 0.0);

  const auto end = 4'000'000 + static_cast<std::int64_t>(std::ceil(stopping.stop_duration_s * 1e9));
  const auto held = executor.step(end, true, true);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
  EXPECT_DOUBLE_EQ(held.reference.velocity[0], 0.0);
  // Even a trajectory of the current epoch is refused while latched, and gone after the release.
  send(2U, 0U, 30U, end + 3'000'000, original);
  const auto refused = executor.step(end + 1'000'000, true, true);
  EXPECT_EQ(refused.candidate_rejection, ChassisTrajectoryReason::not_ready);
  EXPECT_FALSE(refused.progress.has_pending);
  const auto released = executor.step(end + 2'000'000, true, false);
  EXPECT_EQ(released.progress.state, ChassisTrajectoryState::holding);
  EXPECT_EQ(released.progress.epoch, 3U);
  send(2U, 0U, 40U, end + 5'000'000, original);
  EXPECT_EQ(step(end + 3'000'000).candidate_rejection, ChassisTrajectoryReason::stale_epoch);
  EXPECT_EQ(step(end + 5'000'000).progress.active_sequence, 0U);

  send(3U, 0U, 50U, end + 8'000'000, original);
  step(end + 6'000'000);
  EXPECT_EQ(step(end + 8'000'000).progress.active_sequence, 50U);
}

TEST_F(ExecutorTest, TrackEndMarginStartsCoordinatedStop)
{
  original.track_end_s = 0.01;
  activate();
  EXPECT_EQ(step(9'000'000).progress.state, ChassisTrajectoryState::track);
  const auto & stopped = step(10'000'000);
  EXPECT_EQ(stopped.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(stopped.stop_reason, ChassisTrajectoryReason::track_end);
}

// 2026-12-29 21:14:22: a spin faulted while track end stopped it 53 ms before rest.
TEST(PathStopNearRest, TrackEndInTheFinalMillimetresHoldsInsteadOfFaulting)
{
  coordinated::Limits limits{};
  limits.linear_speed = 0.8;
  limits.angular_speed = 1.0;
  limits.linear_acceleration = limits.centripetal_acceleration = 0.222222222222;
  limits.angular_acceleration = 0.666666666667;
  limits.equivalent_jerk = 1.185185185185;
  limits.linear_deceleration = 1.5;
  limits.braking_jerk = 6.0;
  for (auto & m : limits.modules) {
    m = {0.6981317, 1.3962634, 2.3271057, 0.8, 2.0, 4.712389, 15.707963};
  }
  coordinated::Geometry geometry{};
  geometry.locations = {{{0.305, 0.305}, {0.305, -0.305}, {-0.305, 0.305}, {-0.305, -0.305}}};
  for (auto & angle : geometry.steering) {
    angle = {-2.3561945, 2.3561945, 0.2617994, 0.0017453};
  }
  for (const bool spin : {true, false}) {
    for (const double before_rest : {0.01, 0.02, 0.04, 0.0527, 0.06}) {
      const double speed = spin ? 0.976 : 0.336, ramp = 3.28;
      const double angle = spin ? std::atan(1.0) : 0.0;
      coordinated::TrajectoryRequest request{};
      request.count = 2;
      request.track_end_s = 1.0 + ramp - before_rest;
      request.segments[0].duration_s = 1.0;
      request.segments[1].duration_s = ramp;
      for (auto & segment : request.segments) {
        segment.velocity_coefficients[spin ? 2 : 0][0] = speed;
        segment.steering_angle = {-angle, angle, angle, -angle};
      }
      auto & slowdown = request.segments[1].velocity_coefficients[spin ? 2 : 0];
      slowdown[3] = -10.0 * speed;
      slowdown[4] = 15.0 * speed;
      slowdown[5] = -6.0 * speed;
      coordinated::Trajectory path{};
      ASSERT_EQ(
        coordinated::admit_trajectory(geometry, request, limits, path),
        coordinated::BuildStatus::ready);
      for (int offset = 0; offset < 50; ++offset) {
        ChassisTrajectoryExecutor executor{limits, 0.002};
        executor.reset(1U, request.segments[0].steering_angle);
        auto & image = executor.writing_image();
        image.epoch = image.generation = image.sequence = 1U;
        image.replace_from_ns = 2'000'000;
        ASSERT_EQ(
          coordinated::splice({}, 0, {2'000'000, 1U}, path, image.timeline),
          coordinated::SpliceStatus::ready);
        executor.publish_image();
        (void)executor.step(0, true);
        auto state = ChassisTrajectoryState::track;
        auto now = static_cast<std::int64_t>((request.track_end_s - 0.01) * 1e9) + offset * 20'000;
        for (int cycle = 0; cycle < 100 && state != ChassisTrajectoryState::holding; ++cycle) {
          state = executor.step(now, true).progress.state;
          ASSERT_NE(state, ChassisTrajectoryState::fault)
            << (spin ? "spin " : "straight ") << before_rest << " s, offset " << offset;
          now += 1'000'000;
        }
        EXPECT_EQ(state, ChassisTrajectoryState::holding);
      }
    }
  }
}

TEST_F(ExecutorTest, RosClockChangesDoNotStopSteadyTimeline)
{
  activate();
  const auto & tracking = executor.step(3'000'000, true);
  ASSERT_EQ(tracking.progress.state, ChassisTrajectoryState::track);
  EXPECT_NEAR(tracking.phase_s, .001, 1e-12);
  EXPECT_DOUBLE_EQ(tracking.reference.velocity[0], .2);
  const auto & later = executor.step(4'000'000, true);
  EXPECT_EQ(later.progress.state, ChassisTrajectoryState::track);
  EXPECT_NEAR(later.phase_s, .002, 1e-12);
}

TEST_F(ExecutorTest, UnhealthyFeedbackAndBackwardsTimeFaultImmediately)
{
  activate();
  EXPECT_EQ(executor.step(3'000'000, false).stop_reason, ChassisTrajectoryReason::unhealthy);
  EXPECT_EQ(executor.step(4'000'000, false).progress.epoch, 2U);
  executor.reset(7U, {});
  step(4'000'000);
  const auto & backwards = executor.step(3'000'000, true);
  EXPECT_EQ(backwards.progress.state, ChassisTrajectoryState::fault);
  EXPECT_EQ(backwards.stop_reason, ChassisTrajectoryReason::time_backwards);
  EXPECT_FALSE(backwards.reference_valid);
}

TEST_F(ExecutorTest, InsufficientStoppingReserveFaults)
{
  original.track_end_s = original.duration_s;
  activate();
  const auto late = 2'000'000 + static_cast<std::int64_t>(original.duration_s * 1e9) - 1'000'000;
  const auto & result = step(late);
  EXPECT_EQ(result.progress.state, ChassisTrajectoryState::fault);
  EXPECT_EQ(result.stop_reason, ChassisTrajectoryReason::stop_reserve);
}

TEST_F(ExecutorTest, StopBeforeActivationCancelsPendingWithoutRequiringActiveGeometry)
{
  send(1U, 0U, 10U, 2'000'000, original);
  step(0);
  executor.request_stop(1U);
  const auto & held = step(1'000'000);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
  EXPECT_EQ(held.progress.epoch, 2U);
  EXPECT_EQ(held.candidate_rejection, ChassisTrajectoryReason::stop);
  EXPECT_EQ(held.observed_sequence, 10U);
  EXPECT_TRUE(held.observed_installed);
  EXPECT_FALSE(held.progress.has_pending);
  EXPECT_EQ(step(2'000'000).progress.active_sequence, 0U);
}

TEST_F(ExecutorTest, AcceptsPendingWithoutPerCycleClockCheck)
{
  send(1U, 0U, 10U, 2'000'000, original);
  const auto & held = executor.step(0, true);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
  EXPECT_TRUE(held.progress.has_pending);
  EXPECT_EQ(held.progress.timeline_revision, 10U);
  EXPECT_EQ(held.candidate_rejection, ChassisTrajectoryReason::none);
  EXPECT_TRUE(held.observed_installed);
}

TEST_F(ExecutorTest, FullCapacityActiveRemainsIndependentThroughItsLastSegment)
{
  activate();
  for (std::uint64_t sequence = 20U; sequence < 40U; ++sequence) {
    send(1U, 10U, 0U, 0, original);
  }
  const auto & late = step(29'002'000'000);
  EXPECT_EQ(late.progress.state, ChassisTrajectoryState::track);
  EXPECT_EQ(late.progress.active_sequence, 10U);
  EXPECT_DOUBLE_EQ(late.reference.velocity[0], 0.2);
}

TEST_F(ExecutorTest, LateAndRepeatedGenerationsCannotInstallPending)
{
  send(1U, 0U, 10U, 1'000'000, original);
  EXPECT_EQ(step(1'000'000).candidate_rejection, ChassisTrajectoryReason::late);
  const auto late = step(1'500'000);
  EXPECT_EQ(late.observed_sequence, 10U);
  EXPECT_EQ(late.receipt_generation, generation);
  EXPECT_EQ(late.candidate_rejection, ChassisTrajectoryReason::late);
  auto & image = executor.writing_image();
  image = {};
  image.epoch = 1U;
  image.generation = generation;
  image.sequence = 20U;
  image.replace_from_ns = 5'000'000;
  image.clock_anchor_ros_ns = 0;
  image.clock_anchor_steady_ns = 0;
  image.timeline.path = original;
  image.timeline.owners.fill({5'000'000, 20U});
  executor.publish_image();
  const auto & old = step(2'000'000);
  EXPECT_EQ(old.candidate_rejection, ChassisTrajectoryReason::stale_generation);
  EXPECT_FALSE(old.progress.has_pending);
}

TEST_F(ExecutorTest, LifecycleResetRetiresQueuedImagesAndOldStopRequest)
{
  send(1U, 0U, 10U, 2'000'000, original);
  executor.request_stop(1U);
  executor.reset(5U, {});
  const auto & held = step(0);
  EXPECT_EQ(held.progress.epoch, 5U);
  EXPECT_FALSE(held.progress.has_pending);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
}

TEST_F(ExecutorTest, UnderstatedSecondSegmentStopsAllWheelsOnOneCurvedPath)
{
  const auto geometry = original.segments[0].geometry;
  coordinated::TrajectoryRequest request{};
  request.count = 2U;
  request.track_end_s = 2.0;
  for (std::size_t i = 0; i < request.count; ++i) {
    auto & segment = request.segments[i];
    segment.duration_s = i == 0U ? 0.01 : 5.0;
    segment.velocity_coefficients[0][0] = 0.2;
    segment.velocity_coefficients[2][0] = 0.1;
    for (std::size_t m = 0; m < kSwerveModuleCount; ++m) {
      const auto & p = geometry.locations[m];
      segment.steering_angle[m] = std::atan2(0.1 * p.x, 0.2 - 0.1 * p.y);
    }
  }
  ASSERT_EQ(
    coordinated::admit_trajectory(geometry, request, test_limits(), original),
    coordinated::BuildStatus::ready);
  original.segments[1].envelope.modules[0].wheel_derivatives[0] *= 0.5;
  activate();
  ASSERT_EQ(step(11'000'000).progress.state, ChassisTrajectoryState::track);
  const auto start = step(12'000'000);
  ASSERT_EQ(start.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(start.stop_reason, ChassisTrajectoryReason::envelope_mismatch);
  const auto cycles = static_cast<std::int64_t>(std::ceil(start.stop_duration_s * 1000.0));
  ASSERT_GT(cycles, 0);
  for (std::int64_t i = 1; i <= cycles; ++i) {
    const auto & view = step(12'000'000 + i * 1'000'000);
    ASSERT_TRUE(view.reference_valid);
    const auto & sample = view.reference;
    for (std::size_t m = 0; m < kSwerveModuleCount; ++m) {
      const auto & p = geometry.locations[m];
      EXPECT_NEAR(
        sample.wheel_speed[m] * std::cos(sample.steering_angle[m]),
        sample.velocity[0] - p.y * sample.velocity[2], 1e-12);
      EXPECT_NEAR(
        sample.wheel_speed[m] * std::sin(sample.steering_angle[m]),
        sample.velocity[1] + p.x * sample.velocity[2], 1e-12);
    }
    if (i == cycles) {
      EXPECT_EQ(view.progress.state, ChassisTrajectoryState::holding);
      EXPECT_EQ(view.stop_reason, ChassisTrajectoryReason::envelope_mismatch);
      EXPECT_EQ(sample.velocity, coordinated::BodyVector{});
    }
  }
}

TEST_F(ExecutorTest, EnvelopeMismatchWithoutReserveFaults)
{
  original.segments[0].envelope.planar[0] = 0.1;
  original.remaining[0].planar[0] = test_limits().linear_speed + 1.0;
  send(1U, 0U, 10U, 2'000'000, original);
  step(0);
  const auto & view = step(2'000'000);
  EXPECT_EQ(view.progress.state, ChassisTrajectoryState::fault);
  EXPECT_EQ(view.stop_reason, ChassisTrajectoryReason::stop_reserve);
  EXPECT_FALSE(view.reference_valid);
}

TEST_F(ExecutorTest, StopSampleOutsidePhysicalWheelLimitFaults)
{
  original.segments[0].wheel_charts[0].signed_speed[0] = 4.0;
  send(1U, 0U, 10U, 2'000'000, original);
  step(0);
  const auto & view = step(2'000'000);
  EXPECT_EQ(view.progress.state, ChassisTrajectoryState::fault);
  EXPECT_FALSE(view.reference_valid);
}

TEST_F(ExecutorTest, UnhealthyFeedbackInterruptsEnvelopeStop)
{
  original.segments[0].envelope.planar[0] = 0.1;
  send(1U, 0U, 10U, 2'000'000, original);
  step(0);
  ASSERT_EQ(step(2'000'000).progress.state, ChassisTrajectoryState::stopping);
  const auto & view = executor.step(3'000'000, false);
  EXPECT_EQ(view.stop_reason, ChassisTrajectoryReason::unhealthy);
  EXPECT_FALSE(view.reference_valid);
}

TEST_F(ExecutorTest, RejectsUnstoppableLateHandoffAndRetainsOldGeometry)
{
  activate();
  auto short_path = trajectory();
  short_path.track_end_s = .01;
  send(1U, 10U, 20U, 8'000'000, short_path);
  const auto & state = step(20'000'000);
  EXPECT_EQ(state.candidate_rejection, ChassisTrajectoryReason::late);
  EXPECT_FALSE(state.progress.has_pending);
  EXPECT_EQ(state.progress.active_sequence, 10U);
  EXPECT_EQ(state.progress.state, ChassisTrajectoryState::track);
}

TEST_F(ExecutorTest, PreviewStartsBrakingBeforeRunningOutOfGeometry)
{
  original.track_end_s = original.duration_s;
  activate();
  const double half = std::sqrt(.2 / test_limits().braking_jerk);
  const auto now = 2'000'000 + static_cast<std::int64_t>((original.duration_s - half - .001) * 1e9);
  const auto & start = step(now);
  ASSERT_EQ(start.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(start.stop_reason, ChassisTrajectoryReason::stop_reserve);
  EXPECT_EQ(step(now + 400'000'000).progress.state, ChassisTrajectoryState::holding);
}

TEST_F(ExecutorTest, StepDoesNotAllocateIncludingMaximumCandidateCopyAndStop)
{
  send(1U, 0U, 10U, 2'000'000, original);
  const auto before = tracked_allocation_count;
  track_allocations = true;
  for (std::int64_t i = 0; i < 1000; ++i) {
    if (i == 10) {
      executor.request_stop(1U);
    }
    executor.step(i * 1'000'000, true);
  }
  track_allocations = false;
  EXPECT_EQ(tracked_allocation_count, before);
}
}  // namespace
}  // namespace ctrl_swerve
