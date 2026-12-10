#ifndef CTRL_TRAJECTORY_PIPELINE__STATE_HPP_
#define CTRL_TRAJECTORY_PIPELINE__STATE_HPP_
#include <vector>
namespace ctrl_trajectory_pipeline
{
struct JointState
{
  std::vector<double> positions, velocities, accelerations;
};
}  // namespace ctrl_trajectory_pipeline
#endif
