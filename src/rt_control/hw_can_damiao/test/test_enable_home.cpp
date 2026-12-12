#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include "hw_can_damiao/head_state_machine.hpp"

namespace hw_can_damiao
{
namespace
{
using namespace std::chrono_literals;
constexpr double rad(double deg)
{
  return deg * 0.017453292519943295;
}
const EnableHome home{1, rad(-35), rad(20), 0., .01, .03, .3, 2s};
using Samples = std::array<MotorStatus, 2>;
Samples pose(double pitch, double rate, bool enabled, std::chrono::nanoseconds at)
{
  auto status = static_cast<std::uint8_t>(enabled);
  return {{{true, status, at, .2, 0.}, {true, status, at, pitch, rate}}};
}
TEST(EnableHomeTest, BoundsAreInclusiveAndRecheckedAtHandshake)
{
  for (double pitch : {rad(-35), rad(-30), 0., rad(15), rad(20)}) {
    HeadStateMachine sm{50ms, 250ms, home};
    EXPECT_TRUE(sm.step(1ms, true, 0, pose(pitch, 0., false, 1ms)).send_enable);
  }
  for (double pitch : {std::nextafter(rad(-35), -1.), std::nextafter(rad(20), 1.), NAN + 0.}) {
    HeadStateMachine sm{50ms, 250ms, home};
    EXPECT_TRUE(sm.step(1ms, true, 0, pose(pitch, 0., false, 1ms)).send_disable);
    EXPECT_TRUE(sm.fault_latched());
  }
  HeadStateMachine sm{50ms, 250ms, home};
  sm.step(1ms, true, 0, pose(0., 0., false, 1ms));
  EXPECT_TRUE(sm.step(2ms, true, 0, pose(rad(21), 0., true, 2ms)).send_disable);
}
TEST(EnableHomeTest, HomeOnceAndHandoffOnlyWithFreshSettledFeedback)
{
  for (double start : {rad(-35), rad(-12), rad(12), rad(20)}) {
    HeadStateMachine sm{50ms, 250ms, home};
    EXPECT_TRUE(sm.step(0ms, true, 0, pose(start, 0., false, 0ms)).seed_hold);
    auto a = sm.step(5ms, true, 0, pose(start, 0., true, 5ms));
    EXPECT_TRUE(a.home_only);
    EXPECT_FALSE(a.allow_motion);
    EXPECT_TRUE(sm.step(1000ms, true, 0, pose(0., .04, true, 1000ms)).home_only);
    EXPECT_TRUE(sm.step(1020ms, true, 0, pose(.011, 0., true, 1020ms)).home_only);
    EXPECT_TRUE(sm.step(1030ms, true, 0, pose(.01, -.03, true, 1030ms)).allow_motion);
    a = sm.step(1040ms, true, 0, pose(.1, .05, true, 1040ms));
    EXPECT_TRUE(a.allow_motion);
    EXPECT_FALSE(a.home_only);
  }
}
TEST(EnableHomeTest, DisableStaleFaultAndTimeoutCancelHome)
{
  for (int cause = 0; cause < 4; ++cause) {
    HeadStateMachine sm{50ms, 250ms, home};
    sm.step(1ms, true, 0, pose(.2, 0., false, 1ms));
    ASSERT_TRUE(sm.step(3ms, true, 0, pose(.2, 0., true, 3ms)).home_only);
    const auto now = cause == 3 ? 4000ms : 100ms;
    auto sample = pose(.1, .2, true, cause == 1 ? 3ms : now);
    if (cause == 2) sample[1].status = 8;
    auto out = sm.step(now, cause != 0, 0, sample);
    EXPECT_TRUE(out.send_disable);
    EXPECT_FALSE(out.home_only);
    EXPECT_FALSE(out.allow_motion);
    if (cause == 0) {
      sm.step(110ms, false, 0, pose(-.1, .01, false, 110ms));
      EXPECT_TRUE(sm.step(120ms, true, 0, pose(-.1, .01, false, 120ms)).seed_hold);
    } else {
      EXPECT_TRUE(sm.fault_latched());
    }
  }
}
}  // namespace
}  // namespace hw_can_damiao
