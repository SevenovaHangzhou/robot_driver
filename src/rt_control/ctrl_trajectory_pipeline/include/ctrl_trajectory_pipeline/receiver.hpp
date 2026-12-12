#ifndef CTRL_TRAJECTORY_PIPELINE__RECEIVER_HPP_
#define CTRL_TRAJECTORY_PIPELINE__RECEIVER_HPP_

#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace ctrl_trajectory_pipeline
{
namespace ci = ctrl_trajectory_interpolation;

// Internal C++ types, not a public wire contract. All methods are NON-RT.
struct Configuration
{
  std::vector<std::string> joints;
  ci::ResourceLimits limits;
  std::size_t max_inflight;
  std::size_t max_input_bytes;
  std::size_t max_prepared_bytes;
  double max_point_interval_seconds;
  std::int64_t minimum_start_lead_ns;
};
enum class Algorithm { Quintic, TimeOpt, Cubic };
enum class Code {
  Queued,
  Prepared,
  InvalidInput,
  ResourceExhausted,
  Full,
  Closed,
  StartDeadlineMissed,
  Cancelled,
  PreparationFailed
};
const char * code_name(Code code) noexcept;

struct Request
{
  std::int64_t start_time_ns{};
  std::vector<std::string> joint_names;
  std::variant<ci::PointTrajectory, ci::TimeOptTrajectory> trajectory;
  // Only applies to PointTrajectory: legacy requests remain strict q/v/a quintic.
  // Cubic must be selected explicitly and requires complete q/v with empty a.
  Algorithm point_algorithm{Algorithm::Quintic};
};
struct Receipt
{
  Code code;
  std::uint64_t ticket{};  // Local correlation only; NOT the public epoch/sequence.
};
struct Completion
{
  std::uint64_t ticket{};
  std::int64_t start_time_ns{};
  Algorithm algorithm{};
  Code code{};
  std::unique_ptr<ci::PreparedTrajectory> trajectory;
};
struct Statistics
{
  std::size_t inflight{}, input_bytes{}, prepared_bytes{};
};

// Single preparation worker. Fixed-size request/completion rings; variable input
// and evaluator storage is budgeted. No hardware or execution acceptance here.
class Receiver
{
public:
  using Now = std::function<std::int64_t()>;
  Receiver(Configuration configuration, Now now);
  ~Receiver();
  Receiver(const Receiver &) = delete;
  Receiver & operator=(const Receiver &) = delete;

  // Cheap shape/budget validation then ownership handoff. The worker maps axes
  // and prepares coefficients. Even a rejected by-value request is destroyed here.
  Receipt submit(Request request);
  bool cancel(std::uint64_t ticket);
  // Transferring a prepared object also transfers its memory accounting to caller.
  // Recheck its absolute start deadline before submitting to the execution queue.
  bool try_take(Completion & completion);
  Statistics statistics() const;
  // Reject new requests, discard queued/completed work, join an active preparation.
  // A bounded preparation cannot be interrupted internally; shutdown waits for it.
  void close();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_trajectory_pipeline
#endif
