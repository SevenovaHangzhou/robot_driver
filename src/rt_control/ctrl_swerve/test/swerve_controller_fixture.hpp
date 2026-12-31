// Shared fixture: one configured and active swerve controller on simulated interfaces.
#ifndef SWERVE_CONTROLLER_FIXTURE_HPP_
#define SWERVE_CONTROLLER_FIXTURE_HPP_

#include <gtest/gtest.h>

#include "std_msgs/msg/bool.hpp"

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>
#include <thread>
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "robot_interfaces_qos/profiles.hpp"
#include "ctrl_swerve/swerve_controller.hpp"
#include "ctrl_swerve/twist_governor.hpp"
#include "synthetic_parameters.hpp"

using CallbackReturn = controller_interface::CallbackReturn;
using Controller = ctrl_swerve::SwerveController;

class SwerveControllerTest : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  Controller controller;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr client;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher;
  std::array<double, 8> commands{};
  std::array<double, 37> states{};
  std::vector<hardware_interface::CommandInterface> command_handles;
  std::vector<hardware_interface::StateInterface> state_handles;

  void configure()
  {
    ASSERT_EQ(controller.init("swerve_test"), controller_interface::return_type::OK);
    controller.get_node()->set_parameters(synthetic_parameters());
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  }

  void bind()
  {
    command_handles.clear();
    state_handles.clear();
    const auto c = controller.command_interface_configuration().names;
    const auto s = controller.state_interface_configuration().names;
    ASSERT_EQ(c.size(), commands.size());
    ASSERT_EQ(s.size(), states.size());
    for (size_t i = 0; i < c.size(); ++i) {
      const auto slash = c[i].find_last_of('/');
      command_handles.emplace_back(c[i].substr(0, slash), c[i].substr(slash + 1), &commands[i]);
    }
    for (size_t i = 0; i < s.size(); ++i) {
      const auto slash = s[i].find_last_of('/');
      state_handles.emplace_back(s[i].substr(0, slash), s[i].substr(slash + 1), &states[i]);
    }
    std::vector<hardware_interface::LoanedCommandInterface> c_loaned;
    std::vector<hardware_interface::LoanedStateInterface> s_loaned;
    for (auto & handle : command_handles) {
      c_loaned.emplace_back(handle);
    }
    for (auto & handle : state_handles) {
      s_loaned.emplace_back(handle);
    }
    controller.assign_interfaces(std::move(c_loaned), std::move(s_loaned));
  }

  void SetUp() override
  {
    configure();
    if (HasFatalFailure()) {
      return;
    }
    const auto names = controller.state_interface_configuration().names;
    for (size_t i = 0; i < names.size(); ++i) {
      if (names[i].find("status_word") != std::string::npos) {
        states[i] = 0x0027;
      }
      if (names[i].find("mode_of_operation_display") != std::string::npos) {
        states[i] = names[i][0] == 's' ? 8.0 : 9.0;
      }
    }
    bind();
    if (HasFatalFailure()) {
      return;
    }
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    executor.add_node(controller.get_node()->get_node_base_interface());
    client = std::make_shared<rclcpp::Node>("swerve_test_client");
    executor.add_node(client);
    publisher = client->create_publisher<geometry_msgs::msg::Twist>(
      "/rt/base/cmd_vel", robot_interfaces_qos::control());
  }

  void TearDown() override { controller.on_deactivate(rclcpp_lifecycle::State{}); }

  void spin_until(std::function<bool()> done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
    }
    ASSERT_TRUE(done());
  }

  void send(double vx, double vy = 0.0)
  {
    spin_until([&]() { return publisher->get_subscription_count() == 1; });
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    publisher->publish(msg);
    spin_until([&]() {
      controller.update(controller.get_node()->now(), rclcpp::Duration::from_seconds(0.004));
      return std::abs(commands[1]) > 0.0 || std::abs(commands[0]) > 0.0;
    });
  }

  void send_without_wait(double vx)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    publisher->publish(msg);
  }

  void state(const std::string & name, double value)
  {
    const auto names = controller.state_interface_configuration().names;
    const auto it = std::find(names.begin(), names.end(), name);
    ASSERT_NE(it, names.end());
    states[static_cast<size_t>(it - names.begin())] = value;
  }

  void expect_stopped()
  {
    controller.update(controller.get_node()->now(), rclcpp::Duration::from_seconds(0.004));
    for (size_t i = 0; i < 4; ++i) {
      EXPECT_DOUBLE_EQ(commands[2 * i + 1], 0.0);
    }
  }

  void configure_trajectory_mode()
  {
    ASSERT_EQ(controller.on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    for (const auto & result : controller.get_node()->set_parameters(
           {{"command_mode", "trajectory"},
            {"trajectory_clock_synchronized", true},
            {"trajectory_handoff_lead_s", 0.02},
            {"trajectory_handoff_margin_s", 0.002},
            {"trajectory_clock_jump_tolerance_s", 0.1},
            {"trajectory_stopped_steering_rate", 0.01},
            {"trajectory_stopped_wheel_speed", 0.01},
            {"max_wheel_jerk", 100.0},
            {"max_linear_acceleration", 1.0},
            {"max_angular_acceleration", 1.0},
            {"max_body_jerk", 4.0},
            {"max_linear_deceleration", 2.0},
            {"max_braking_jerk", 8.0},
            {"max_centripetal_acceleration", 10.0},
            {"max_steering_acceleration", 4.0},
            {"max_steering_jerk", 8.0},
            {"max_steering_braking_acceleration", 8.0},
            {"max_steering_braking_jerk", 16.0},
            {"drive_mode", "unused"},
            {"velocity_deadband", 0.0},
            {"max_rotation_speed", 0.0},
            {"max_rotation_acceleration", 0.0},
            {"rotation_stop_speed", 0.0},
            {"rotation_stop_hold", 0.0}})) {
      ASSERT_TRUE(result.successful) << result.reason;
    }
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    bind();
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  }

  void configure_finite_feedback_limits()
  {
    ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    ASSERT_EQ(controller.on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    for (const auto & result : controller.get_node()->set_parameters(
           {{"max_steering_acceleration", 10.0},
            {"max_steering_jerk", 10.0},
            {"max_linear_acceleration", 1.0},
            {"max_angular_acceleration", 1.0},
            {"max_body_jerk", 4.0}})) {
      ASSERT_TRUE(result.successful) << result.reason;
    }
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    bind();
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  }
};

#endif  // SWERVE_CONTROLLER_FIXTURE_HPP_
