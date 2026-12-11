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
  if (track_allocations) {++tracked_allocation_count;}
  void * memory = nullptr;
  if (alignment == 0U) {memory = std::malloc(size == 0U ? 1U : size);}
  else if (posix_memalign(&memory, alignment, size == 0U ? 1U : size) != 0) {memory = nullptr;}
  if (!memory) {throw std::bad_alloc();}
  return memory;
}
}  // namespace
void * operator new(std::size_t size) {return allocate(size);}
void * operator new[](std::size_t size) {return allocate(size);}
void * operator new(std::size_t size, std::align_val_t alignment)
{return allocate(size, static_cast<std::size_t>(alignment));}
void * operator new[](std::size_t size, std::align_val_t alignment)
{return allocate(size, static_cast<std::size_t>(alignment));}
void * operator new(std::size_t size, const std::nothrow_t &) noexcept
{try {return allocate(size);} catch (...) {return nullptr;}}
void * operator new[](std::size_t size, const std::nothrow_t &) noexcept
{try {return allocate(size);} catch (...) {return nullptr;}}
void * operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t &) noexcept
{try {return allocate(size, static_cast<std::size_t>(alignment));} catch (...) {return nullptr;}}
void * operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t &) noexcept
{try {return allocate(size, static_cast<std::size_t>(alignment));} catch (...) {return nullptr;}}
void operator delete(void * memory) noexcept {std::free(memory);}
void operator delete[](void * memory) noexcept {std::free(memory);}
void operator delete(void * memory, std::size_t) noexcept {std::free(memory);}
void operator delete[](void * memory, std::size_t) noexcept {std::free(memory);}
void operator delete(void * memory, std::align_val_t) noexcept {std::free(memory);}
void operator delete[](void * memory, std::align_val_t) noexcept {std::free(memory);}
void operator delete(void * memory, std::size_t, std::align_val_t) noexcept {std::free(memory);}
void operator delete[](void * memory, std::size_t, std::align_val_t) noexcept {std::free(memory);}
void operator delete(void * memory, const std::nothrow_t &) noexcept {std::free(memory);}
void operator delete[](void * memory, const std::nothrow_t &) noexcept {std::free(memory);}
void operator delete(void * memory, std::align_val_t, const std::nothrow_t &) noexcept
{std::free(memory);}
void operator delete[](void * memory, std::align_val_t, const std::nothrow_t &) noexcept
{std::free(memory);}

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
  for (auto & module : limits.modules) {module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};}
  return limits;
}

coordinated::Trajectory trajectory(double speed = 0.2)
{
  coordinated::Geometry geometry{};
  geometry.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : geometry.steering) {angle = {-4.0, 4.0, 0.0, 0.0};}
  coordinated::TrajectoryRequest request{};
  request.count = coordinated::kMaximumTrajectorySegments;
  request.track_end_s = 30.0;
  for (auto & segment : request.segments) {
    segment.duration_s = 2.0;
    segment.velocity_coefficients[0][0] = speed;
  }
  coordinated::Trajectory result{};
  EXPECT_EQ(coordinated::admit_trajectory(geometry, request, test_limits(), result),
    coordinated::BuildStatus::ready);
  return result;
}

class ExecutorTest : public ::testing::Test
{
protected:
  ChassisTrajectoryExecutor executor{test_limits(), 0.002};
  coordinated::Trajectory original{trajectory()};
  std::uint64_t generation{0U};

  void send(std::uint64_t epoch, std::uint64_t active, std::uint64_t pending,
    std::int64_t starts, const coordinated::Trajectory & candidate,
    std::int64_t active_start = 2'000'000)
  {
    auto & image = executor.writing_image();
    image.epoch = epoch;
    image.generation = ++generation;
    image.has_active = active != 0U;
    image.active_sequence = active;
    image.active_start_ros_ns = active == 0U ? 0 : active_start;
    image.active = original;
    image.has_pending = pending != 0U;
    image.pending_sequence = pending;
    image.pending_start_ros_ns = starts;
    image.pending = candidate;
    executor.publish_image();
  }

  const ChassisTrajectoryStateView & step(std::int64_t now)
  {
    return executor.step(now, now, true, true);
  }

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
  EXPECT_EQ(rejected.candidate_rejection, ChassisTrajectoryReason::busy);
  EXPECT_EQ(rejected.pending_sequence, 10U);
  EXPECT_DOUBLE_EQ(step(5'000'000).reference.velocity[0], 0.2);
  EXPECT_EQ(step(6'000'000).progress.active_sequence, 10U);
}

TEST_F(ExecutorTest, ActiveAndPendingOwnDifferentStorageAndActivationSwapsRoles)
{
  activate();
  const auto next = trajectory(0.4);
  send(1U, 10U, 20U, 8'000'000, next);
  EXPECT_DOUBLE_EQ(step(3'000'000).reference.velocity[0], 0.2);
  for (std::uint64_t sequence = 30U; sequence < 60U; ++sequence) {
    send(1U, 10U, sequence, 10'000'000, trajectory(0.8));
  }
  EXPECT_EQ(step(4'000'000).candidate_rejection, ChassisTrajectoryReason::busy);
  EXPECT_DOUBLE_EQ(step(7'000'000).reference.velocity[0], 0.2);
  const auto & switched = step(8'000'000);
  EXPECT_EQ(switched.progress.active_sequence, 20U);
  EXPECT_DOUBLE_EQ(switched.reference.velocity[0], 0.4);
  send(1U, 20U, 60U, 10'000'000, original, 8'000'000);
  EXPECT_TRUE(step(9'000'000).progress.has_pending);
  EXPECT_DOUBLE_EQ(step(10'000'000).reference.velocity[0], 0.2);
}

TEST_F(ExecutorTest, CurrentIdentityMismatchFaultsWithoutAcceptingCandidate)
{
  activate();
  send(1U, 99U, 20U, 10'000'000, original);
  const auto & result = step(3'000'000);
  EXPECT_EQ(result.progress.state, ChassisTrajectoryState::fault);
  EXPECT_EQ(result.stop_reason, ChassisTrajectoryReason::invariant);
  EXPECT_FALSE(result.reference_valid);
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

TEST_F(ExecutorTest, TrackEndMarginStartsCoordinatedStop)
{
  original.track_end_s = 0.01;
  activate();
  EXPECT_EQ(step(9'000'000).progress.state, ChassisTrajectoryState::track);
  const auto & stopped = step(10'000'000);
  EXPECT_EQ(stopped.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(stopped.stop_reason, ChassisTrajectoryReason::track_end);
}

TEST_F(ExecutorTest, InvalidClockStopsFromLastTrustworthyPhaseUsingSteadyTime)
{
  activate();
  const auto & stopped = executor.step(100'000'000'000, 3'000'000, true, false);
  ASSERT_EQ(stopped.progress.state, ChassisTrajectoryState::stopping);
  EXPECT_EQ(stopped.stop_reason, ChassisTrajectoryReason::clock);
  EXPECT_DOUBLE_EQ(stopped.phase_s, 0.0);
  const auto end = 3'000'000 + static_cast<std::int64_t>(std::ceil(stopped.stop_duration_s * 1e9));
  const auto & held = executor.step(200'000'000'000, end, true, false);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
  EXPECT_DOUBLE_EQ(held.reference.velocity[0], 0.0);
}

TEST_F(ExecutorTest, UnhealthyFeedbackAndBackwardsTimeFaultImmediately)
{
  activate();
  EXPECT_EQ(executor.step(3'000'000, 3'000'000, false, true).stop_reason,
    ChassisTrajectoryReason::unhealthy);
  EXPECT_EQ(executor.step(4'000'000, 4'000'000, false, true).progress.epoch, 2U);
  executor.reset(7U, {});
  step(4'000'000);
  const auto & backwards = executor.step(3'000'000, 5'000'000, true, true);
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
  EXPECT_FALSE(held.progress.has_pending);
  EXPECT_EQ(step(2'000'000).progress.active_sequence, 0U);
}

TEST_F(ExecutorTest, InvalidClockRejectsNewPendingInTheSameCycle)
{
  send(1U, 0U, 10U, 2'000'000, original);
  const auto & held = executor.step(0, 0, true, false);
  EXPECT_EQ(held.progress.state, ChassisTrajectoryState::holding);
  EXPECT_FALSE(held.progress.has_pending);
  EXPECT_EQ(held.stop_reason, ChassisTrajectoryReason::clock);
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
  auto & image = executor.writing_image();
  image = {};
  image.epoch = 1U;
  image.generation = generation;
  image.has_pending = true;
  image.pending_sequence = 20U;
  image.pending_start_ros_ns = 5'000'000;
  image.pending = original;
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

TEST_F(ExecutorTest, StepDoesNotAllocateIncludingMaximumCandidateCopyAndStop)
{
  send(1U, 0U, 10U, 2'000'000, original);
  const auto before = tracked_allocation_count;
  track_allocations = true;
  for (std::int64_t i = 0; i < 1000; ++i) {
    if (i == 10) {executor.request_stop(1U);}
    executor.step(i * 1'000'000, i * 1'000'000, true, true);
  }
  track_allocations = false;
  EXPECT_EQ(tracked_allocation_count, before);
}
}  // namespace
}  // namespace ctrl_swerve
