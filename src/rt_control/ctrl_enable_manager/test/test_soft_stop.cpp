// Soft stop over the two motion groups of the shared fixture; the joints move as the test sets it.
#include "motion_groups_fixture.hpp"

#include "std_srvs/srv/trigger.hpp"

namespace ctrl_enable_manager
{
namespace
{
using rt_control_interfaces::msg::SoftStopCommand;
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
    client_group_ = manager_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    stop_ = manager_->create_client<Trigger>(
      "/rt/soft_stop", rmw_qos_profile_services_default, client_group_);
    release_ = manager_->create_client<Trigger>(
      "/rt/soft_stop/release", rmw_qos_profile_services_default, client_group_);
    ASSERT_TRUE(stop_->wait_for_service(2s));
    ASSERT_TRUE(release_->wait_for_service(2s));
    ASSERT_TRUE(until([this]() { return command().generation != 0U; }));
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
  SoftStopCommand last_command_;
  SoftStopMessage last_state_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<Trigger>::SharedPtr stop_, release_;
  rclcpp::Subscription<SoftStopCommand>::SharedPtr command_;
  rclcpp::Subscription<SoftStopMessage>::SharedPtr state_;
};

TEST_F(SoftStopFixture, LatchKeepsTheDrivesEnabledAndReleasesOnlyAtRest)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  enableDirectly();
  const auto initial = command();
  EXPECT_FALSE(initial.latched);
  move_arm_.store(true);

  EXPECT_TRUE(call(stop_).success);
  ASSERT_TRUE(until([this]() { return command().latched; }));
  const auto latched = command();
  EXPECT_NE(latched.generation, initial.generation);
  // A repeated request is the same stop.
  EXPECT_TRUE(call(stop_).success);
  EXPECT_EQ(command().generation, latched.generation);
  EXPECT_EQ(state().groups, (std::vector<std::string>{"arms", "base"}));

  // One group still moves: no release.
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(state().state, SoftStopMessage::STOPPING);
  const auto refused = call(release_);
  EXPECT_FALSE(refused.success);
  EXPECT_NE(refused.message.find("arms: joints moving"), std::string::npos) << refused.message;
  EXPECT_EQ(refused.message.find("base:"), std::string::npos) << refused.message;
  EXPECT_TRUE(command().latched);

  move_arm_.store(false);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  EXPECT_FALSE(Access::disableRequested(*controller_));
  const auto mode = request(kArms, ModeMessage::ROLLING_READY);
  EXPECT_FALSE(mode->accepted);
  EXPECT_EQ(mode->error.detail, "soft_stop_latched");

  // Moved after it had stopped: the release waits again.
  move_arm_.store(true);
  ASSERT_TRUE(reaches(SoftStopMessage::STOPPING));
  EXPECT_FALSE(call(release_).success);
  move_arm_.store(false);
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));

  EXPECT_TRUE(call(release_).success);
  ASSERT_TRUE(until([this]() { return !command().latched; }));
  EXPECT_GT(command().generation, latched.generation);
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  EXPECT_TRUE(request(kArms, ModeMessage::ROLLING_READY)->accepted);
}

TEST_F(SoftStopFixture, EnablingIsRefusedUntilTheRelease)
{
  start();
  ASSERT_FALSE(HasFatalFailure());
  EXPECT_TRUE(call(stop_).success);
  EXPECT_EQ(Access::enableStage(*controller_), "soft_stop");
  ASSERT_TRUE(reaches(SoftStopMessage::HELD));
  EXPECT_TRUE(call(release_).success);
}

TEST_F(SoftStopFixture, StalePositionFeedbackBlocksTheRelease)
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
