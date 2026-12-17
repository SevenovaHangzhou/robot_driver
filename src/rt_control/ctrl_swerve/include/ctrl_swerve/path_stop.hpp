#ifndef CTRL_SWERVE__PATH_STOP_HPP_
#define CTRL_SWERVE__PATH_STOP_HPP_

#include "ctrl_swerve/coordinated_trajectory.hpp"

namespace ctrl_swerve::coordinated
{
// A distance law on the installed image. The caller retains the image until HOLDING.
struct PathStop
{
  double initial_phase_s{}, end_phase_s{}, duration_s{};
  // STEER uses the original steering polynomials, never the subsequent MOTION.
  PhaseStop steering{};
  struct Ramp
  {
    double start_s{}, distance{}, speed{}, acceleration{}, jerk{};
  };
  std::array<Ramp, 3> ramps{};
  struct Span
  {
    std::size_t segment{};
    double first_s{}, last_s{}, distance{}, length{};
  };
  std::array<Span, kMaximumTrajectorySegments> spans{};
  std::size_t count{};
};

// A missing result means the available geometry or braking headroom is insufficient.
[[nodiscard]] std::optional<PathStop> begin_path_stop(
  const Trajectory & trajectory, double phase_s, const Limits & limits) noexcept;
[[nodiscard]] bool sample_path_stop(
  const Trajectory & trajectory, const PathStop & stop, double elapsed_s,
  const Limits & limits, Sample & output, Phase & phase) noexcept;
}  // namespace ctrl_swerve::coordinated
#endif  // CTRL_SWERVE__PATH_STOP_HPP_
