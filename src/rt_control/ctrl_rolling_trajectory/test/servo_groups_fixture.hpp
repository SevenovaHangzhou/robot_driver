#pragma once
#include "motion_fixture.hpp"

namespace ctrl_rolling_trajectory::servo
{
// All IDs, timing and motion bounds here are synthetic test inputs.
struct GroupRig : Rig
{
  GroupRig() { cfg.limits.max_pair_skew_ns = 2 * ms; }

  ServoInput pair(
    Time seq, double right = .04, double left = -.03, Side side = Side::None, Time id = 0,
    bool retain = false) const
  {
    auto in = target(seq, right, retain);
    auto & p = in.permission;
    p.group = Group::IndependentBoxes;
    p.hold_timeout_ns = cfg.settle_timeout_ns;
    auto & t = in.target;
    t.velocity[kArmAxes] = left;
    t.hold_id = id;
    std::copy_n(cfg.joints.begin(), kBothAxes, in.names.begin());
    for (std::size_t i = 0; i < 2; ++i) {
      auto & b = p.bindings[i];
      b = {10 + i, 20 + i, 30 + i, permit_end};
      t.sources[i] = {
        b.session,
        b.calibration,
        b.permit,
        seq,
        now,
        t.valid_until_ns,
        side == (i == 0 ? Side::Right : Side::Left) ? Stage::Holding : Stage::Tracking};
    }
    return in;
  }
  ServoInput single(Group group, Time seq = 1) const
  {
    auto in = target(seq, .04);
    in.permission.group = group;
    if (group == Group::Left)
      std::copy_n(cfg.joints.begin() + kArmAxes, kArmAxes, in.names.begin());
    return in;
  }
};
}  // namespace ctrl_rolling_trajectory::servo
