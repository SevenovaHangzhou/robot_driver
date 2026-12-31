#include "swerve_controller_fixture.hpp"

namespace
{
using Command = ctrl_soft_stop::SoftStopFollower::Command;
using Report = ctrl_soft_stop::SoftStopFollower::Report;
using Transport = ctrl_swerve::ChassisTrajectoryTransport;

class SwerveSoftStopTest : public SwerveControllerTest
{
protected:
  void SetUp() override
  {
    SwerveControllerTest::SetUp();
    if (HasFatalFailure()) {
      return;
    }
    commander = client->create_publisher<Command>(
      ctrl_soft_stop::kCommandTopic, rclcpp::QoS(1).reliable().transient_local());
    reports = client->create_subscription<Report>(
      ctrl_soft_stop::kReportTopic, rclcpp::QoS(10).reliable(),
      [this](Report::ConstSharedPtr message) { report = *message; });
  }
  void latch(std::uint64_t generation, bool latched)
  {
    Command command;
    command.generation = generation;
    command.latched = latched;
    commander->publish(command);
  }
  void cycle()
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ++ticks;
    for (std::size_t i = 0; i < 4; ++i) {
      states[9 * i + 8] = (ticks % 2U) ? 0.5 : 0.0;
    }
    controller.update(controller.get_node()->now(), rclcpp::Duration::from_seconds(0.001));
  }
  double fastest_wheel() const
  {
    double speed = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
      speed = std::max(speed, std::abs(commands[2 * i + 1]));
    }
    return speed;
  }

  rclcpp::Publisher<Command>::SharedPtr commander;
  rclcpp::Subscription<Report>::SharedPtr reports;
  Report report;
  unsigned ticks{0U};
};

TEST_F(SwerveSoftStopTest, VelocityStreamCannotDriveThroughTheLatchOrResumeByItself)
{
  const auto stream = [this](double vx) {
    send_without_wait(vx);
    cycle();
  };
  spin_until([&] {
    stream(0.05);
    return fastest_wheel() > 0.1;
  });
  const double before = fastest_wheel();
  latch(2U, true);
  // The sender never stops. The wheels ramp down, not step, and then stay at zero.
  double largest_step = 0.0;
  double previous = before;
  spin_until([&] {
    stream(0.05);
    largest_step = std::max(largest_step, previous - fastest_wheel());
    previous = fastest_wheel();
    return report.generation == 2U && report.held;
  });
  EXPECT_EQ(report.controller, "swerve_test");
  EXPECT_DOUBLE_EQ(fastest_wheel(), 0.0);
  EXPECT_LT(largest_step, 0.5 * before);

  latch(3U, false);
  for (int i = 0; i < 200; ++i) {
    stream(0.05);
    executor.spin_some();
    ASSERT_DOUBLE_EQ(fastest_wheel(), 0.0);
  }
  // A zero command shows that the sender has started over.
  for (int i = 0; i < 50; ++i) {
    stream(0.0);
    executor.spin_some();
  }
  spin_until([&] {
    stream(0.05);
    return fastest_wheel() > 0.0;
  });
}

TEST_F(SwerveSoftStopTest, TrajectoryModeStopsRejectsAndNeedsTheNewEpoch)
{
  configure_trajectory_mode();
  ASSERT_FALSE(HasFatalFailure());
  Transport::State latest{};
  auto subscription = client->create_subscription<Transport::State>(
    "/rt/base/trajectory/state", robot_interfaces_qos::rolling_state(),
    [&](Transport::State::ConstSharedPtr message) { latest = *message; });
  auto trajectories = client->create_publisher<Transport::Command>(
    "/rt/base/trajectory/command", robot_interfaces_qos::control());
  spin_until([&] {
    cycle();
    return latest.measured_stopped && trajectories->get_subscription_count() == 1;
  });
  const auto replace = [&](std::uint64_t epoch, std::uint64_t sequence) {
    Transport::Command message{};
    message.operation = Transport::Command::REPLACE;
    message.activation_session = latest.activation_session;
    message.epoch = epoch;
    message.sequence = sequence;
    message.limits_version = latest.limits_version;
    message.replace_from = controller.get_node()->now() + rclcpp::Duration::from_seconds(0.1);
    message.track_end_s = 0.5;
    message.segments.resize(1);
    message.segments[0].duration_s = 1.0;
    trajectories->publish(message);
    spin_until([&] {
      cycle();
      return latest.last_command_epoch == epoch && latest.last_sequence == sequence &&
             latest.last_result != Transport::State::RESULT_STAGED;
    });
  };
  const auto first_epoch = latest.epoch;
  replace(first_epoch, 1U);
  ASSERT_EQ(latest.last_result, Transport::State::RESULT_INSTALLED);

  latch(2U, true);
  spin_until([&] {
    cycle();
    return report.generation == 2U && report.held && latest.epoch > first_epoch;
  });
  EXPECT_EQ(latest.phase, Transport::State::HOLDING);
  EXPECT_EQ(latest.stop_reason, Transport::State::REASON_STOP_REQUESTED);
  EXPECT_FALSE(latest.command_ready);
  const auto latched_epoch = latest.epoch;
  replace(latched_epoch, 1U);
  EXPECT_EQ(latest.last_result, Transport::State::RESULT_REJECTED);
  EXPECT_EQ(latest.reason, Transport::State::REASON_NOT_READY);

  latch(3U, false);
  spin_until([&] {
    cycle();
    return latest.epoch > latched_epoch && latest.command_ready;
  });
  replace(latched_epoch, 2U);
  EXPECT_EQ(latest.last_result, Transport::State::RESULT_REJECTED);
  EXPECT_EQ(latest.reason, Transport::State::REASON_EPOCH);
  spin_until([&] {
    cycle();
    return latest.measured_stopped;
  });
  replace(latest.epoch, 1U);
  EXPECT_EQ(latest.last_result, Transport::State::RESULT_INSTALLED);
}
}  // namespace
