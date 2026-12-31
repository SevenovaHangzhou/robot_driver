#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "ctrl_soft_stop/soft_stop_follower.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
using ctrl_soft_stop::SoftStopFollower;
using namespace std::chrono_literals;

class SoftStopFollowerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    controller = std::make_shared<rclcpp_lifecycle::LifecycleNode>("arm");
    manager = std::make_shared<rclcpp::Node>("manager");
    commands = manager->create_publisher<SoftStopFollower::Command>(
      ctrl_soft_stop::kCommandTopic, rclcpp::QoS(1).reliable().transient_local());
    executor.add_node(controller->get_node_base_interface());
    executor.add_node(manager);
  }

  void send(std::uint64_t generation, bool latched)
  {
    SoftStopFollower::Command command;
    command.generation = generation;
    command.latched = latched;
    commands->publish(command);
  }

  template <typename Predicate>
  bool until(Predicate done, std::chrono::milliseconds limit = 2000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> controller;
  std::shared_ptr<rclcpp::Node> manager;
  rclcpp::Publisher<SoftStopFollower::Command>::SharedPtr commands;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(SoftStopFollowerTest, LateControllerReceivesTheLatchAndChangesOncePerTransition)
{
  send(2U, true);
  std::vector<bool> changes;
  std::vector<bool> visible;
  std::unique_ptr<SoftStopFollower> follower;
  follower = std::make_unique<SoftStopFollower>(controller, [&](bool latched) {
    changes.push_back(latched);
    visible.push_back(follower->latched());
  });
  EXPECT_FALSE(follower->latched());
  ASSERT_TRUE(until([&]() { return follower->latched(); }));
  send(2U, true);
  send(3U, false);
  ASSERT_TRUE(until([&]() { return !follower->latched(); }));
  EXPECT_EQ(changes, (std::vector<bool>{true, false}));
  // The realtime loop still sees the latch while the release callback runs.
  EXPECT_EQ(visible, (std::vector<bool>{true, true}));
}

TEST_F(SoftStopFollowerTest, MissedReleaseStillReachesTheController)
{
  std::vector<bool> changes;
  SoftStopFollower follower(controller, [&](bool latched) { changes.push_back(latched); });
  send(2U, true);
  ASSERT_TRUE(until([&]() { return follower.latched(); }));
  send(4U, true);
  ASSERT_TRUE(until([&]() { return changes.size() == 3U; }));
  EXPECT_EQ(changes, (std::vector<bool>{true, false, true}));
}
}  // namespace
