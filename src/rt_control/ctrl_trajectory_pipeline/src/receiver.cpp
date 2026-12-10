#include "ctrl_trajectory_pipeline/receiver.hpp"
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace ctrl_trajectory_pipeline
{
namespace
{
std::size_t add_size(std::size_t a, std::size_t b)
{
  if (b > std::numeric_limits<std::size_t>::max() - a) {
    throw std::invalid_argument("input storage size overflow");
  }
  return a + b;
}
std::size_t bytes(std::size_t count, std::size_t width)
{
  if (count > std::numeric_limits<std::size_t>::max() / width) {
    throw std::invalid_argument("input storage size overflow");
  }
  return count * width;
}
std::size_t storage(const Request & request)
{
  std::size_t total =
    add_size(sizeof(Request), bytes(request.joint_names.capacity(), sizeof(std::string)));
  for (const auto & name : request.joint_names) {
    total = add_size(total, add_size(name.capacity(), 1));
  }
  const auto count = [&total](const std::vector<double> & v) {
    total = add_size(total, bytes(v.capacity(), sizeof(double)));
  };
  if (const auto * p = std::get_if<ci::PointTrajectory>(&request.trajectory)) {
    count(p->times);
    count(p->positions);
    count(p->velocities);
    count(p->accelerations);
  } else {
    const auto & f = std::get<ci::TimeOptTrajectory>(request.trajectory);
    count(f.path.knots);
    count(f.path.coefficients);
    count(f.squared_speed.knots);
    count(f.squared_speed.coefficients);
    count(f.progress_grid);
  }
  return total;
}
std::vector<std::size_t> mapping(
  const std::vector<std::string> & source, const std::vector<std::string> & target)
{
  if (source.size() != target.size()) {
    throw std::invalid_argument("incomplete joint group");
  }
  std::vector<std::size_t> result;
  result.reserve(target.size());
  for (const auto & name : target) {
    if (std::count(source.begin(), source.end(), name) != 1) {
      throw std::invalid_argument("missing, duplicate or unknown joint name");
    }
    result.push_back(
      static_cast<std::size_t>(std::find(source.begin(), source.end(), name) - source.begin()));
  }
  return result;
}
void reorder(std::vector<double> & values, const std::vector<std::size_t> & order)
{
  std::vector<double> row(order.size());
  for (std::size_t offset = 0; offset < values.size(); offset += order.size()) {
    for (std::size_t j = 0; j < order.size(); ++j) {
      row[j] = values[offset + order[j]];
    }
    std::copy(row.begin(), row.end(), values.begin() + static_cast<std::ptrdiff_t>(offset));
  }
}
// Bound preparation work before handing it to the background thread. Numeric
// validation belongs to the interpolation library; no second spline validator.
void shape(const Request & request, const Configuration & c)
{
  if (request.start_time_ns <= 0 || request.joint_names.size() != c.joints.size()) {
    throw std::invalid_argument("invalid time or joint group");
  }
  const auto joints = c.joints.size();
  if (const auto * p = std::get_if<ci::PointTrajectory>(&request.trajectory)) {
    if (p->joints != joints || p->times.size() < 2 || p->times.size() > c.limits.max_points) {
      throw std::invalid_argument("point count or joint count outside budget");
    }
    const auto n = bytes(p->times.size(), joints);
    const bool quintic = request.point_algorithm == Algorithm::Quintic;
    const bool cubic = request.point_algorithm == Algorithm::Cubic;
    if (
      (!quintic && !cubic) || p->positions.size() != n || p->velocities.size() != n ||
      (quintic ? p->accelerations.size() != n : !p->accelerations.empty())) {
      throw std::invalid_argument("invalid point algorithm or incomplete q/v/a");
    }
  } else {
    const auto & f = std::get<ci::TimeOptTrajectory>(request.trajectory);
    if (
      f.path.dimensions != joints || f.squared_speed.dimensions != 1 ||
      f.path.coefficients.size() % joints != 0 ||
      f.path.coefficients.size() / joints > c.limits.max_spline_coefficients ||
      f.squared_speed.coefficients.size() > c.limits.max_spline_coefficients ||
      f.path.knots.size() != add_size(f.path.coefficients.size() / joints, 4) ||
      f.squared_speed.knots.size() != add_size(f.squared_speed.coefficients.size(), 4) ||
      f.progress_grid.size() > c.limits.max_time_grid_points) {
      throw std::invalid_argument("function shape outside budget");
    }
  }
}
Configuration checked(Configuration c)
{
  if (
    c.joints.empty() || c.joints.size() > c.limits.max_joints || c.limits.max_points < 2 ||
    c.limits.max_spline_coefficients < 4 || c.limits.max_time_grid_points < 2 || !c.max_inflight ||
    !c.max_input_bytes || !c.max_prepared_bytes || !std::isfinite(c.max_point_interval_seconds) ||
    c.max_point_interval_seconds <= 0 || c.minimum_start_lead_ns < 0) {
    throw std::invalid_argument("receiver requires explicit valid configuration");
  }
  for (const auto & name : c.joints) {
    if (name.empty() || std::count(c.joints.begin(), c.joints.end(), name) != 1) {
      throw std::invalid_argument("configured joint group is not unique");
    }
  }
  return c;
}
}  // namespace

struct Receiver::Impl
{
  struct Slot
  {
    std::uint64_t ticket{};
    bool cancelled{};
    std::unique_ptr<Request> request;
    Completion completion;
    std::size_t input_bytes{}, prepared_bytes{};
  };
  Configuration config;
  Now now;
  mutable std::mutex mutex;
  std::mutex shutdown_mutex;
  std::condition_variable wake;
  std::vector<Slot> slots;
  std::vector<std::size_t> pending, finished;
  std::size_t pending_read{}, pending_write{}, pending_count{};
  std::size_t finished_read{}, finished_write{}, finished_count{};
  Statistics usage;
  std::uint64_t next_ticket{};
  bool closing{};
  std::thread worker;

  Impl(Configuration c, Now clock)
  : config(checked(std::move(c))),
    now(std::move(clock)),
    slots(config.max_inflight),
    pending(config.max_inflight),
    finished(config.max_inflight)
  {
    if (!now) {
      throw std::invalid_argument("receiver needs a clock");
    }
    worker = std::thread([this] { run(); });
  }
  bool in_time(std::int64_t start) const
  {
    const auto current = now();
    return current >= 0 && start > current && start - current >= config.minimum_start_lead_ns;
  }
  void run()
  {
    for (;;) {
      std::unique_lock<std::mutex> lock(mutex);
      wake.wait(lock, [this] { return closing || pending_count != 0; });
      if (closing) {
        return;
      }
      const auto index = pending[pending_read];
      pending_read = (pending_read + 1) % pending.size();
      --pending_count;
      auto & slot = slots[index];
      auto request = std::move(slot.request);
      const auto ticket = slot.ticket;
      const bool cancelled = slot.cancelled;
      lock.unlock();
      Completion result;
      result.ticket = ticket;
      result.start_time_ns = request->start_time_ns;
      result.algorithm = std::holds_alternative<ci::PointTrajectory>(request->trajectory)
                           ? request->point_algorithm
                           : Algorithm::TimeOpt;
      result.code = Code::Cancelled;
      try {
        if (!cancelled) {
          if (!in_time(request->start_time_ns)) {
            result.code = Code::StartDeadlineMissed;
          } else {
            const auto order = mapping(request->joint_names, config.joints);
            if (auto * p = std::get_if<ci::PointTrajectory>(&request->trajectory)) {
              reorder(p->positions, order);
              reorder(p->velocities, order);
              reorder(p->accelerations, order);
              result.trajectory = std::make_unique<ci::PreparedTrajectory>(
                request->point_algorithm == Algorithm::Cubic
                  ? ci::PreparedTrajectory::cubic(
                      *p, config.max_point_interval_seconds, config.limits)
                  : ci::PreparedTrajectory::quintic(
                      *p, config.max_point_interval_seconds, config.limits));
            } else {
              auto & f = std::get<ci::TimeOptTrajectory>(request->trajectory);
              reorder(f.path.coefficients, order);
              result.trajectory = std::make_unique<ci::PreparedTrajectory>(
                ci::PreparedTrajectory::timeopt(f, config.limits));
            }
            result.code =
              in_time(request->start_time_ns) ? Code::Prepared : Code::StartDeadlineMissed;
          }
        }
      } catch (const std::bad_alloc &) {
        result.code = Code::ResourceExhausted;
      } catch (const std::invalid_argument &) {
        result.code = Code::InvalidInput;
      } catch (...) {
        result.code = Code::PreparationFailed;
      }
      request.reset();
      lock.lock();
      if (closing) {
        return;
      }
      usage.input_bytes -= slot.input_bytes;
      slot.input_bytes = 0;
      if (slot.cancelled) {
        result.code = Code::Cancelled;
      }
      if (result.code == Code::Prepared) {
        const auto owned = result.trajectory->storage_bytes();
        const auto available = config.max_prepared_bytes - usage.prepared_bytes;
        if (
          available < sizeof(ci::PreparedTrajectory) ||
          owned > available - sizeof(ci::PreparedTrajectory)) {
          result.code = Code::ResourceExhausted;
        } else {
          slot.prepared_bytes = sizeof(ci::PreparedTrajectory) + owned;
          usage.prepared_bytes += slot.prepared_bytes;
        }
      }
      if (result.code != Code::Prepared) {
        result.trajectory.reset();
      }
      slot.completion = std::move(result);
      // An occupied slot can finish exactly once; capacity is reserved on submit.
      finished[finished_write] = index;
      finished_write = (finished_write + 1) % finished.size();
      ++finished_count;
    }
  }
};

Receiver::Receiver(Configuration configuration, Now now)
: impl_(std::make_unique<Impl>(std::move(configuration), std::move(now)))
{
}
Receiver::~Receiver()
{
  close();
}
Receipt Receiver::submit(Request request)
{
  auto & s = *impl_;
  std::size_t size = 0;
  try {
    shape(request, s.config);
    size = storage(request);
    if (!s.in_time(request.start_time_ns)) {
      return {Code::StartDeadlineMissed, 0};
    }
  } catch (const std::invalid_argument &) {
    return {Code::InvalidInput, 0};
  } catch (...) {
    return {Code::PreparationFailed, 0};
  }
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.closing) {
    return {Code::Closed, 0};
  }
  if (s.usage.inflight == s.config.max_inflight) {
    return {Code::Full, 0};
  }
  if (size > s.config.max_input_bytes - s.usage.input_bytes || s.next_ticket == UINT64_MAX) {
    return {Code::ResourceExhausted, 0};
  }
  auto it = std::find_if(
    s.slots.begin(), s.slots.end(), [](const auto & slot) { return slot.ticket == 0; });
  try {
    it->request = std::make_unique<Request>(std::move(request));
  } catch (const std::bad_alloc &) {
    return {Code::ResourceExhausted, 0};
  }
  it->ticket = ++s.next_ticket;
  it->input_bytes = size;
  ++s.usage.inflight;
  s.usage.input_bytes += size;
  s.pending[s.pending_write] = static_cast<std::size_t>(it - s.slots.begin());
  s.pending_write = (s.pending_write + 1) % s.pending.size();
  ++s.pending_count;
  s.wake.notify_one();
  return {Code::Queued, it->ticket};
}
bool Receiver::cancel(std::uint64_t ticket)
{
  auto & s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.closing || ticket == 0) {
    return false;
  }
  for (auto & slot : s.slots) {
    if (slot.ticket == ticket) {
      slot.cancelled = true;
      return true;
    }
  }
  return false;
}
bool Receiver::try_take(Completion & completion)
{
  auto & s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.closing || s.finished_count == 0) {
    return false;
  }
  auto & slot = s.slots[s.finished[s.finished_read]];
  s.finished_read = (s.finished_read + 1) % s.finished.size();
  --s.finished_count;
  if (slot.cancelled) {
    slot.completion.code = Code::Cancelled;
    slot.completion.trajectory.reset();
  }
  completion = std::move(slot.completion);
  --s.usage.inflight;
  s.usage.prepared_bytes -= slot.prepared_bytes;
  slot = Impl::Slot{};
  return true;
}
Statistics Receiver::statistics() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->usage;
}
void Receiver::close()
{
  auto & s = *impl_;
  std::lock_guard<std::mutex> shutdown(s.shutdown_mutex);
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    s.closing = true;
    s.wake.notify_one();
  }
  if (s.worker.joinable()) {
    s.worker.join();
  }
  std::lock_guard<std::mutex> lock(s.mutex);
  for (auto & slot : s.slots) {
    slot = Impl::Slot{};
  }
  s.usage = {};
  s.pending_count = s.finished_count = 0;
}
const char * code_name(Code code) noexcept
{
  switch (code) {
    case Code::Queued:
      return "QUEUED";
    case Code::Prepared:
      return "PREPARED_ONLY";
    case Code::InvalidInput:
      return "INVALID_INPUT";
    case Code::ResourceExhausted:
      return "RESOURCE_EXHAUSTED";
    case Code::Full:
      return "FULL";
    case Code::Closed:
      return "CLOSED";
    case Code::StartDeadlineMissed:
      return "START_DEADLINE_MISSED";
    case Code::Cancelled:
      return "CANCELLED_BEFORE_HANDOFF";
    case Code::PreparationFailed:
      return "PREPARATION_FAILED";
  }
  return "UNKNOWN";
}
}  // namespace ctrl_trajectory_pipeline
