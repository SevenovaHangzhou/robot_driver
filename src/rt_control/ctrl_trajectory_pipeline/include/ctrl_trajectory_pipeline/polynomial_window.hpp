#ifndef CTRL_TRAJECTORY_PIPELINE__POLYNOMIAL_WINDOW_HPP_
#define CTRL_TRAJECTORY_PIPELINE__POLYNOMIAL_WINDOW_HPP_

#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include "ctrl_trajectory_pipeline/admitted_point_stream.hpp"
#include "ctrl_trajectory_pipeline/pipeline/trajectory_types.hpp"
#include <cstdint>
#include <memory>

namespace ctrl_trajectory_pipeline
{
struct PolynomialWindowConfiguration
{
  std::size_t joints;
  std::size_t capacity;  // rounded up in 8192-window blocks before threads start
  std::size_t high_water;
  std::size_t discard_budget;
  double max_window_seconds;       // explicit, positive and at most 0.001
  double first_time_seconds;       // source-relative; no regeneration of an elapsed prefix
  std::int64_t origin_ns;          // source time zero on the caller's clock
  double minimum_ready_seconds{};  // producer may exceed high_water to cover this horizon
};
enum class WindowPlayback {
  Sample,
  Waiting,
  Starved,
  AfterEnd,
  DiscardBudgetExceeded,
  InvalidTime,
  ClockBackward,
  InvalidOutput,
  NumericalFailure,
  WorkerError
};
struct WindowInfo
{
  double begin_seconds, end_seconds;
  double source_begin_seconds, source_end_seconds;
  bool final;
};

// One non-RT producer and one RT consumer. Construction/destruction require both
// stopped. Storage never grows while active. A new inactive object can request
// another 8192-window block; neither producer nor consumer resizes a live ring.
class PolynomialWindow
{
public:
  // Non-RT: the source must be a prepared point curve with matching joint count.
  // Its address and published coefficients must remain stable until both producer
  // and consumer have stopped. Descriptors borrow immutable original coefficients;
  // the caller retains source ownership and RT never changes reference counts.
  PolynomialWindow(
    PolynomialWindowConfiguration, const ctrl_trajectory_interpolation::PreparedTrajectory &);
  PolynomialWindow(PolynomialWindowConfiguration, const AdmittedPointStream &);
  ~PolynomialWindow();
  PolynomialWindow(const PolynomialWindow &) = delete;
  PolynomialWindow & operator=(const PolynomialWindow &) = delete;
  // Non-RT: validate configuration and calculate requested storage before allocation.
  // Includes Impl/descriptor ring/final-state storage; excludes the borrowed source
  // and allocator overhead.
  static std::size_t estimated_storage_bytes(PolynomialWindowConfiguration);

  // Producer: a credit is either one original-segment lookup or one all-axis
  // window descriptor publication. At most budget.samples windows and budget.work_units
  // credits are consumed. Each 1024 queued windows reduces the
  // nominal per-round sample limit by one. A window never crosses an original knot.
  trajectory_pipeline::WorkReport step(trajectory_pipeline::WorkBudget) noexcept;
  // Consumer: arbitrary monotonic time, without 1 ms quantization. Internal knots
  // select the right segment; the final endpoint selects the left segment.
  // Non-Sample results leave no valid output. At most discard_budget expired
  // windows are consumed. AfterEnd never extrapolates or changes the given time.
  WindowPlayback take_at_ns(std::int64_t now_ns, ctrl_trajectory_interpolation::StateView) noexcept;
  WindowPlayback take_seconds(
    double source_seconds, ctrl_trajectory_interpolation::StateView) noexcept;
  // The owner can command this exact endpoint once when AfterEnd is observed.
  bool copy_final(ctrl_trajectory_interpolation::StateView) const noexcept;
  bool front_window(WindowInfo &) const noexcept;     // consumer only
  std::size_t ready_count() const noexcept;           // consumer only
  std::size_t producer_ready_count() const noexcept;  // producer only
  std::size_t capacity() const noexcept;
  std::size_t storage_bytes() const noexcept;  // excludes the externally owned source
  double first_time_seconds() const noexcept;
  double duration() const noexcept;
  double ready_until_seconds() const noexcept;
  bool worker_done() const noexcept;
  bool source_complete() const noexcept;
  bool source_failed() const noexcept;
  double admitted_until_seconds() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_trajectory_pipeline
#endif
