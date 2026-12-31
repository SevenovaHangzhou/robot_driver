#include "controller_batch_fixture.hpp"

#include "rclcpp/executors/single_threaded_executor.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{
using Command = ctrl_soft_stop::SoftStopFollower::Command;
using Report = ctrl_soft_stop::SoftStopFollower::Report;

class RollingSoftStopTest : public ControllerBatchTest
{
protected:
  void SetUp() override
  {
    ControllerBatchTest::SetUp();
    ASSERT_FALSE(HasFatalFailure());
    client_ = std::make_shared<rclcpp::Node>("rolling_soft_stop_client");
    commander_ = client_->create_publisher<Command>(
      ctrl_soft_stop::kCommandTopic, rclcpp::QoS(1).reliable().transient_local());
    reports_ = client_->create_subscription<Report>(
      ctrl_soft_stop::kReportTopic, rclcpp::QoS(10).reliable(),
      [this](Report::ConstSharedPtr message) { report_ = *message; });
    executor_.add_node(controller_->get_node()->get_node_base_interface());
    executor_.add_node(client_);
  }

  template <typename Predicate>
  bool until(Predicate done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return done();
  }

  bool latch(std::uint64_t generation, bool latched)
  {
    Command command;
    command.generation = generation;
    command.latched = latched;
    commander_->publish(command);
    const auto expected = latched ? generation : 0U;
    return until([&]() { return Peer::softStopGeneration(*controller_) == expected; });
  }

  std::shared_ptr<rclcpp::Node> client_;
  rclcpp::Publisher<Command>::SharedPtr commander_;
  rclcpp::Subscription<Report>::SharedPtr reports_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  Report report_;
};

TEST_F(RollingSoftStopTest, BrakesHoldsAndIgnoresTheSenderUntilItUsesTheNewEpoch)
{
  const auto start = now() + rclcpp::Duration::from_seconds(0.05);
  Peer::submit(*controller_, move(1U, start, 0.5, 0.05));
  auto time = run(start, 40U);
  ASSERT_EQ(Peer::state(*controller_).state, State::RUNNING);
  const auto old_epoch = Peer::state(*controller_).epoch;

  ASSERT_TRUE(latch(2U, true));
  const auto at_latch = command_positions_;
  time = run(time, 1U);
  EXPECT_EQ(Peer::state(*controller_).state, State::STOPPING);
  ASSERT_TRUE(until([&]() { return report_.generation == 2U; }));
  EXPECT_FALSE(report_.held);

  // Braking within the limits: it keeps moving forward and never speeds up beyond one cycle.
  double previous_step = 1.0;
  std::size_t cycles = 0U;
  while (Peer::state(*controller_).state == State::STOPPING && cycles < 1000U) {
    const auto before = command_positions_;
    time = run(time, 1U);
    const double step = command_positions_[0] - before[0];
    EXPECT_GE(step, -1.0e-12);
    EXPECT_LE(step, previous_step + 1.0e-6);
    previous_step = step;
    ++cycles;
  }
  EXPECT_GT(cycles, 1U);
  ASSERT_EQ(Peer::state(*controller_).state, State::HOLDING);
  EXPECT_GT(command_positions_[0], at_latch[0]);
  time = run(time, 1U);
  ASSERT_TRUE(until([&]() { return report_.held; }));

  // HOLDING normally starts a new trajectory; not while latched.
  actual_positions_ = command_positions_;
  time = run(time, 1U);
  const auto held = command_positions_;
  Peer::submit(*controller_, move(2U, now() + rclcpp::Duration::from_seconds(0.05), 0.5, 0.05));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::NOT_ACCEPTING);
  EXPECT_EQ(Peer::rejectionReason(*controller_), "soft_stop");
  EXPECT_EQ(Peer::state(*controller_).epoch, old_epoch);

  ASSERT_TRUE(latch(3U, false));
  const auto new_epoch = Peer::state(*controller_).epoch;
  EXPECT_EQ(new_epoch, old_epoch + 1U);
  auto stale = move(3U, now() + rclcpp::Duration::from_seconds(0.05), 0.5, 0.05);
  stale.epoch = old_epoch;
  Peer::submit(*controller_, stale);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::WRONG_EPOCH);
  run(now() + rclcpp::Duration::from_seconds(0.1), 20U);
  EXPECT_EQ(command_positions_, held);

  const auto restart = now() + rclcpp::Duration::from_seconds(0.05);
  Peer::submit(*controller_, move(1U, restart, 0.5, 0.05));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  run(restart, 50U);
  EXPECT_EQ(Peer::state(*controller_).state, State::RUNNING);
}

TEST_F(RollingSoftStopTest, ABatchWaitingForItsStartNeverMoves)
{
  const auto hold = command_positions_;
  const auto start = now() + rclcpp::Duration::from_seconds(0.05);
  Peer::submit(*controller_, move(1U, start, 0.5, 0.1));
  ASSERT_EQ(Peer::state(*controller_).state, State::STARTING);
  ASSERT_TRUE(latch(2U, true));
  run(start, 50U);
  EXPECT_EQ(Peer::state(*controller_).state, State::HOLDING);
  EXPECT_EQ(command_positions_, hold);
  ASSERT_TRUE(until([&]() { return report_.generation == 2U && report_.held; }));
  ASSERT_TRUE(latch(3U, false));
  run(start, 50U);
  EXPECT_EQ(command_positions_, hold);
}

TEST_F(RollingSoftStopTest, TheLatchSurvivesAControllerRestart)
{
  ASSERT_TRUE(latch(2U, true));
  ASSERT_EQ(
    controller_->on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  command_positions_ = actual_positions_;
  activate();
  run(now(), 1U);
  Peer::submit(*controller_, move(1U, now() + rclcpp::Duration::from_seconds(0.05), 0.5, 0.1));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::NOT_ACCEPTING);
}
}  // namespace
}  // namespace ctrl_rolling_trajectory
