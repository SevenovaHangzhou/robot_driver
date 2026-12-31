// Soft stop over the two motion groups of the shared fixture. The motion controllers are faked:
// they answer the latest latch at 50 Hz, held or braking as the test sets it.
#include "motion_groups_fixture.hpp"

#include "std_srvs/srv/trigger.hpp"

namespace ctrl_enable_manager
{
namespace
{
using rt_control_interfaces::msg::SoftStopCommand;
using rt_control_interfaces::msg::SoftStopReport;
using SoftStopMessage = rt_control_interfaces::msg::SoftStopState;
using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

class SoftStopFixture : public MotionGroupsFixture
{
public:
  void start()
  {
    bringUpToIdle();
    ASSERT_FALSE(HasFatalFailure());
    startManagerAndPump();
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    command_ = manager_->create_subscription<SoftStopCommand>(
      "/rt/soft_stop/command", latched, [this](SoftStopCommand::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(soft_stop_mutex_);
        last_command_ = *message;
      });
    state_ = manager_->create_subscription<SoftStopMessage>(
      "/rt/soft_stop/state", latched, [this](SoftStopMessage::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(soft_stop_mutex_);
        last_state_ = *message;
      });
    report_ = manager_->create_publisher<SoftStopReport>("/rt/soft_stop/report", 10);
    client_group_ = manager_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    stop_ = manager_->create_client<Trigger>(
      "/rt/soft_stop", rmw_qos_profile_services_default, client_group_);
    release_ = manager_->create_client<Trigger>(
      "/rt/soft_stop/release", rmw_qos_profile_services_default, client_group_);
    ASSERT_TRUE(stop_->wait_for_service(2s));
    ASSERT_TRUE(release_->wait_for_service(2s));
    timer_ = manager_->create_wall_timer(20ms, [this]() {
      std::lock_guard<std::mutex> lock(soft_stop_mutex_);
      for (const auto & [name, held] : answers_) {
        SoftStopReport report;
        report.controller = name;
        report.generation = last_command_.generation - (stale_ ? 1U : 0U);
        report.held = held;
        report_->publish(report);
      }
    });
    ASSERT_TRUE(until([this]() { return command().generation != 0U; }));
  }

  void TearDown() override
  {
    if (timer_) {
      timer_->cancel();
    }
    MotionGroupsFixture::TearDown();
  }

  void answer(const std::string & controller, bool held)
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    answers_[controller] = held;
  }
  SoftStopCommand command()
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    return last_command_;
  }
  SoftStopMessage state()
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    return last_state_;
  }
  bool until(const std::function<bool()> & done, std::chrono::milliseconds limit = 2000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(2ms);
    }
    return done();
  }
  bool reaches(std::uint8_t expected)
  {
    return until([this, expected]() { return state().state == expected; });
  }
  Trigger::Response call(const rclcpp::Client<Trigger>::SharedPtr & client)
  {
    auto future = client->async_send_request(std::make_shared<Trigger::Request>());
    if (future.wait_for(2s) != std::future_status::ready) {
      ADD_FAILURE() << "soft stop service did not answer";
      return Trigger::Response();
    }
    return *future.get();
  }

  std::mutex soft_stop_mutex_;
  std::map<std::string, bool> answers_;
  bool stale_{false};
  SoftStopCommand last_command_;
  SoftStopMessage last_state_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<Trigger>::SharedPtr stop_, release_;
  rclcpp::Subscription<SoftStopCommand>::SharedPtr command_;
  rclcpp::Subscription<SoftStopMessage>::SharedPtr state_;
  rclcpp::Publisher<SoftStopReport>::SharedPtr report_;
  rclcpp::TimerBase::SharedPtr timer_;
};

TEST_F(SoftStopFixture, OneLatchCoversBothGroupsAndReleasesOnlyAfterBothHold)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  enableDirectly();
  const auto initial = command();
  EXPECT_FALSE(initial.latched);

  EXPECT_TRUE(call(stop_).success);
  ASSERT_TRUE(until([this]() { return command().latched; }));
  const auto latched = command();
  EXPECT_NE(latched.generation, initial.generation);
  EXPECT_TRUE(call(stop_).success);
  EXPECT_EQ(command().generation, latched.generation);
  EXPECT_EQ(state().groups, (std::vector<std::string>{"arms", "base"}));

  // The arms are held, the chassis still brakes: no release, although every joint is at rest.
  answer("arm_jtc", true);
  answer("swerve_controller", false);
  std::this_thread::sleep_for(150ms);
  const auto refused = call(release_);
  EXPECT_FALSE(refused.success);
  EXPECT_NE(refused.message.find("base: braking"), std::string::npos) << refused.message;
  EXPECT_EQ(refused.message.find("arms:"), std::string::npos) << refused.message;
  EXPECT_TRUE(command().latched);

  answer("swerve_controller", true);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  EXPECT_FALSE(Access::disableRequested(*controller_));
  // No mode switch until the release.
  const auto mode = request(kArms, ModeMessage::ROLLING_READY);
  EXPECT_FALSE(mode->accepted);
  EXPECT_EQ(mode->error.detail, "soft_stop_latched");

  EXPECT_TRUE(call(release_).success);
  ASSERT_TRUE(until([this]() { return !command().latched; }));
  EXPECT_GT(command().generation, latched.generation);
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  EXPECT_TRUE(request(kArms, ModeMessage::ROLLING_READY)->accepted);
}

TEST_F(SoftStopFixture, ControllersThatHoldButStillMoveAreNotConfirmed)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  enableDirectly();
  move_arm_.store(true);
  answer("arm_jtc", true);
  answer("swerve_controller", true);
  EXPECT_TRUE(call(stop_).success);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(state().state, SoftStopMessage::STOPPING);
  EXPECT_NE(call(release_).message.find("arms: joints moving"), std::string::npos);

  move_arm_.store(false);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  // Pushed after the confirmation: the release is refused until it rests again.
  move_arm_.store(true);
  ASSERT_TRUE(reaches(SoftStopMessage::UNCONFIRMED));
  EXPECT_FALSE(call(release_).success);
  EXPECT_TRUE(command().latched);
  move_arm_.store(false);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  EXPECT_TRUE(call(release_).success);
}

TEST_F(SoftStopFixture, OnlyTheRunningControllersCurrentAnswerCounts)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  enableDirectly();
  // An inactive controller of the group and answers to another generation confirm nothing.
  answer("arm_rolling", true);
  answer("swerve_controller", true);
  EXPECT_TRUE(call(stop_).success);
  std::this_thread::sleep_for(150ms);
  EXPECT_NE(call(release_).message.find("arms: controller does not answer"), std::string::npos);
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    stale_ = true;
  }
  answer("arm_jtc", true);
  std::this_thread::sleep_for(150ms);
  EXPECT_FALSE(call(release_).success);
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    stale_ = false;
  }
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  // The answers stop: the confirmation expires.
  {
    std::lock_guard<std::mutex> lock(soft_stop_mutex_);
    answers_.clear();
  }
  ASSERT_TRUE(reaches(SoftStopMessage::UNCONFIRMED));
}

TEST_F(SoftStopFixture, MissingConfirmationIsReportedAndDisablingRecovers)
{
  twoGroupOverrides_ = {rclcpp::Parameter("soft_stop_confirm_timeout_ms", 100)};
  start();
  ASSERT_FALSE(HasFatalFailure());
  enableDirectly();
  EXPECT_TRUE(call(stop_).success);
  ASSERT_TRUE(reaches(SoftStopMessage::UNCONFIRMED));
  EXPECT_EQ(state().waiting.size(), 2U);
  // It only reports: the drives stay enabled.
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  EXPECT_FALSE(Access::disableRequested(*controller_));

  // Disabled: no controller runs, so the measured standstill alone confirms.
  Access::setPhase(*controller_, Phase::kIdle);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  EXPECT_EQ(Access::enableStage(*controller_), "soft_stop");
  EXPECT_TRUE(call(release_).success);
}

TEST_F(SoftStopFixture, StalePositionFeedbackNeverConfirms)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  {
    std::lock_guard<std::mutex> lock(update_mutex_);
    values_["ethercat_domain/process_data_age_ms"] = 1000.0;
  }
  EXPECT_TRUE(call(stop_).success);
  std::this_thread::sleep_for(150ms);
  EXPECT_NE(call(release_).message.find("position feedback stale"), std::string::npos);
}
}  // namespace
}  // namespace ctrl_enable_manager
