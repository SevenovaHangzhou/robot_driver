// Copyright 2026 kkozia
// Licensed under the Apache License, Version 2.0
//
// Two motion groups under one enable state: the arms (trajectory <-> rolling) and the chassis
// (swerve <-> wheel trajectory, drive wheels CSV <-> CSP), plus one companion controller.

#include "motion_groups_fixture.hpp"

namespace ctrl_enable_manager
{
namespace
{

TEST_F(MotionGroupsFixture, EachGroupHasItsInterfacesAndServices)
{
  ASSERT_EQ(configure(), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(Access::groupCount(*controller_), 2U);
  const auto states = controller_->state_interface_configuration().names;
  const std::vector<std::string> motion(states.begin() + 5, states.begin() + 11);
  EXPECT_EQ(
    motion, (std::vector<std::string>{
              "arm_a/position", "arm_b/position", "steer/position", "wheel_a/position",
              "wheel_b/position", "ethercat_domain/process_data_age_ms"}));
  const auto commands = controller_->command_interface_configuration().names;
  EXPECT_EQ(
    std::vector<std::string>(commands.end() - 2, commands.end()),
    (std::vector<std::string>{"wheel_a/mode_of_operation", "wheel_b/mode_of_operation"}));
  EXPECT_EQ(Access::modeService(*controller_, kArms), "/rt/arms/set_control_mode");
  EXPECT_EQ(Access::modeService(*controller_, kBase), "/rt/base/set_control_mode");
  EXPECT_EQ(
    Access::standstillService(*controller_, kArms), "/motion_groups_test/arms/confirm_standstill");
  EXPECT_EQ(
    Access::standstillService(*controller_, kBase), "/motion_groups_test/base/confirm_standstill");
}

TEST_F(MotionGroupsFixture, RejectsOverlappingOrAmbiguousGroups)
{
  const std::vector<std::vector<rclcpp::Parameter>> invalid{
    {rclcpp::Parameter(
      "base.motion_joints", std::vector<std::string>{"arm_a", "steer", "wheel_a", "wheel_b"})},
    {rclcpp::Parameter("base.motion_controller", std::string("arm_jtc"))},
    {rclcpp::Parameter("base.mode_service", std::string("/rt/arms/set_control_mode"))},
    {rclcpp::Parameter("base.trajectory_controller", std::string("")),
     rclcpp::Parameter("base.rolling_controller", std::string("base_rolling")),
     rclcpp::Parameter("base.mode_switch_joints", std::vector<std::string>{})},
    {rclcpp::Parameter("motion_groups", std::vector<std::string>{"arms", "arms"})},
    {rclcpp::Parameter("motion_groups", std::vector<std::string>{"arms", "ba.se"})},
    {rclcpp::Parameter("motion_groups", std::vector<std::string>{"a", "b", "c", "d", "e"})},
  };
  for (const auto & overrides : invalid) {
    SCOPED_TRACE(overrides.front().get_name());
    EXPECT_EQ(configure(overrides), controller_interface::CallbackReturn::ERROR);
    controller_.reset();
  }
}

TEST_F(MotionGroupsFixture, EnableActivatesEveryDefaultControllerAndTheCompanions)
{
  bringUpToIdle();
  startManagerAndPump();
  ASSERT_TRUE(Access::enable(*controller_));
  std::lock_guard<std::mutex> lock(states_mutex_);
  ASSERT_EQ(switch_requests_.size(), 1U);
  EXPECT_THAT(
    switch_requests_[0].activate_controllers,
    ::testing::UnorderedElementsAre("arm_jtc", "swerve_controller", "head_controller"));
  EXPECT_TRUE(switch_requests_[0].deactivate_controllers.empty());
}

TEST_F(MotionGroupsFixture, SwitchingOneGroupLeavesTheOtherAlone)
{
  bringUpToIdle();
  startManagerAndPump();
  enableDirectly();
  EXPECT_EQ(Access::mode(*controller_, kArms), ControlMode::kFjtReady);
  EXPECT_EQ(Access::mode(*controller_, kBase), ControlMode::kVelocityReady);

  // The chassis switches while an arm is moving: only the chassis must stand still.
  move_arm_.store(true);
  const auto base = request(kBase, ModeMessage::FJT_READY);
  move_arm_.store(false);
  EXPECT_TRUE(base->accepted) << base->error.detail;
  EXPECT_EQ(Access::mode(*controller_, kBase), ControlMode::kFjtReady);
  EXPECT_EQ(Access::mode(*controller_, kArms), ControlMode::kFjtReady);
  EXPECT_EQ(values_["wheel_a/mode_of_operation_display"], 8.0);
  {
    std::lock_guard<std::mutex> lock(states_mutex_);
    ASSERT_EQ(switch_requests_.size(), 1U);
    EXPECT_EQ(switch_requests_[0].activate_controllers, std::vector<std::string>{"wheel_jtc"});
    EXPECT_EQ(
      switch_requests_[0].deactivate_controllers, std::vector<std::string>{"swerve_controller"});
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const auto arms = request(kArms, ModeMessage::ROLLING_READY);
  EXPECT_TRUE(arms->accepted) << arms->error.detail;
  EXPECT_EQ(Access::mode(*controller_, kArms), ControlMode::kRollingReady);
  EXPECT_EQ(Access::mode(*controller_, kBase), ControlMode::kFjtReady);
  EXPECT_EQ(controllerState("wheel_jtc"), "active");
  EXPECT_EQ(controllerState("head_controller"), "active");
  std::lock_guard<std::mutex> lock(states_mutex_);
  ASSERT_EQ(switch_requests_.size(), 2U);
  EXPECT_EQ(switch_requests_[1].activate_controllers, std::vector<std::string>{"arm_rolling"});
  EXPECT_EQ(switch_requests_[1].deactivate_controllers, std::vector<std::string>{"arm_jtc"});
}

TEST_F(MotionGroupsFixture, ASwitchInProgressMakesTheOtherGroupBusy)
{
  bringUpToIdle();
  enableDirectly();
  Access::setOwner(*controller_, Owner::kMode);
  const auto base = request(kBase, ModeMessage::FJT_READY);
  EXPECT_FALSE(base->accepted);
  EXPECT_EQ(base->error.detail, "busy");
  EXPECT_EQ(Access::mode(*controller_, kBase), ControlMode::kVelocityReady);
}

TEST_F(MotionGroupsFixture, AFailedSwitchInOneGroupDisablesTheManager)
{
  bringUpToIdle();
  startManagerAndPump(false);
  enableDirectly();
  const auto base = request(kBase, ModeMessage::FJT_READY);
  EXPECT_FALSE(base->accepted);
  EXPECT_EQ(base->error.detail, "drive_mode_not_confirmed");
  EXPECT_TRUE(Access::disableRequested(*controller_));
}

TEST_F(MotionGroupsFixture, DeactivationAbortsEveryGroup)
{
  bringUpToIdle();
  controller_->on_deactivate(rclcpp_lifecycle::State());
  EXPECT_TRUE(Access::aborted(*controller_, kArms));
  EXPECT_TRUE(Access::aborted(*controller_, kBase));
  EXPECT_EQ(Access::mode(*controller_, kArms), ControlMode::kDisabled);
  EXPECT_EQ(Access::mode(*controller_, kBase), ControlMode::kDisabled);
}

TEST_F(MotionGroupsFixture, OnlyTheSwitchedDrivesMayRunInCsp)
{
  bringUpToIdle();
  enableDirectly();
  for (const auto & wheel : kWheels) {
    values_[wheel + "/mode_of_operation_display"] = 8.0;
  }
  update();
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  values_["arm_b/mode_of_operation_display"] = 9.0;
  update();
  EXPECT_EQ(Access::phase(*controller_), Phase::kEmergencyQuickStop);
}

TEST_F(MotionGroupsFixture, UnconfirmedJointsClaimNoModeDisplay)
{
  // Arm drives without a mode display: 0 leaves their startup mode unconfirmed.
  ASSERT_EQ(
    configure({rclcpp::Parameter("expected_modes", std::vector<std::int64_t>{0, 0, 8, 9, 9})}),
    controller_interface::CallbackReturn::SUCCESS);
  const auto states = controller_->state_interface_configuration().names;
  for (const auto & joint : kArmJoints) {
    EXPECT_EQ(std::count(states.begin(), states.end(), joint + "/mode_of_operation_display"), 0);
  }
  for (const auto & joint : kBaseJoints) {
    EXPECT_EQ(std::count(states.begin(), states.end(), joint + "/mode_of_operation_display"), 1);
  }
}

TEST_F(MotionGroupsFixture, AnUnconfirmedJointNeverTripsTheModeCheck)
{
  ASSERT_EQ(
    configure({rclcpp::Parameter("expected_modes", std::vector<std::int64_t>{0, 0, 8, 9, 9})}),
    controller_interface::CallbackReturn::SUCCESS);
  controller_.reset();
  twoGroupOverrides_ = {
    rclcpp::Parameter("expected_modes", std::vector<std::int64_t>{0, 0, 8, 9, 9})};
  bringUpToIdle();
  enableDirectly();
  update();
  EXPECT_EQ(Access::phase(*controller_), Phase::kEnabled);
  // A confirmed joint still stops the manager when its mode is wrong.
  values_["steer/mode_of_operation_display"] = 9.0;
  update();
  EXPECT_EQ(Access::phase(*controller_), Phase::kEmergencyQuickStop);
}

TEST_F(MotionGroupsFixture, ASwitchedDriveNeedsAConfirmedStartupMode)
{
  EXPECT_EQ(
    configure({rclcpp::Parameter("expected_modes", std::vector<std::int64_t>{8, 8, 8, 0, 9})}),
    controller_interface::CallbackReturn::ERROR);
}

}  // namespace
}  // namespace ctrl_enable_manager
