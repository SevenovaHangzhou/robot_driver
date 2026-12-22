#ifndef CTRL_WHOLE_BODY_ROLLING__COMMAND_FRAMES_HPP_
#define CTRL_WHOLE_BODY_ROLLING__COMMAND_FRAMES_HPP_

#include "ctrl_rolling_trajectory/rolling_types.hpp"
#include "ctrl_swerve/chassis_trajectory_image.hpp"
#include "ctrl_whole_body_rolling/whole_body_rolling_types.hpp"
#include "infra_triple_buffer/triple_buffer.hpp"

namespace ctrl_whole_body_rolling
{
struct WholeBodyCandidateFrame
{
  WholeBodyCandidate candidate{};
  ctrl_rolling_trajectory::TrajectoryImage upper_image{};
  ctrl_swerve::ChassisTrajectoryImage base_image{};
  std::uint64_t ticket{};
};
static_assert(std::is_trivially_copyable_v<WholeBodyCandidateFrame>);
using WholeBodyCandidateExchange = infra_triple_buffer::TripleBuffer<WholeBodyCandidateFrame>;
}  // namespace ctrl_whole_body_rolling
#endif  // CTRL_WHOLE_BODY_ROLLING__COMMAND_FRAMES_HPP_
