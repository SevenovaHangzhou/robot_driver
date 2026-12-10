// Test-only cases included by test_controller_batches.cpp to share its controller harness.
class LiftControllerBatchTest : public ControllerBatchTest
{
protected:
  std::vector<rclcpp::Parameter> parameters() const override
  {
    auto values = testControllerParameters();
    for (auto & value : values) {
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
        auto numbers = value.as_double_array();
        double lift = numbers.front();
        if (value.get_name() == "joint_position_lower") lift = -1.033;
        if (value.get_name() == "joint_position_upper") lift = 0.017;
        if (value.get_name() == "joint_velocity_limits") lift = 0.1666;
        if (value.get_name() == "joint_acceleration_limits") lift = 0.4;
        if (value.get_name() == "takeover_tolerances") lift = 0.002;
        if (value.get_name() == "splice_position_tolerances") lift = 0.04;
        if (value.get_name() == "splice_velocity_tolerances") lift = 0.004;
        numbers.back() = lift;
        value = rclcpp::Parameter(value.get_name(), numbers);
      }
    }
    values.erase(
      std::remove_if(
        values.begin(), values.end(),
        [](const auto & p) {
          return (p.get_name() == "position_margin" || p.get_name() == "position_margins");
        }),
      values.end());
    std::vector<double> margins(kAxisCount, 0.01);
    margins.back() = 0.02;
    values.emplace_back("position_margins", margins);
    return values;
  }

  void submit(const Batch & batch, const rclcpp::Time & before_start)
  {
    Peer::submit(*controller_, batch);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (Peer::state(*controller_).last_sequence != batch.sequence &&
           std::chrono::steady_clock::now() < deadline) {
      ASSERT_EQ(update(before_start), controller_interface::return_type::OK);
      std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
    ASSERT_EQ(Peer::state(*controller_).last_sequence, batch.sequence);
  }

  rclcpp::Time drive(rclcpp::Time time, std::size_t cycles)
  {
    for (std::size_t i = 0U; i < cycles; ++i) {
      EXPECT_EQ(update(time), controller_interface::return_type::OK);
      time += rclcpp::Duration::from_nanoseconds(kCycleNs);
    }
    return time;
  }
};

TEST_F(LiftControllerBatchTest, ClaimsAllFifteenAndCompletesLiftInMetres)
{
  EXPECT_EQ(controller_->command_interface_configuration().names.back(), "updown/position");
  EXPECT_EQ(controller_->state_interface_configuration().names.size(), kAxisCount + 1U);
  const auto held = command_positions_;
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  auto batch = move(1U, start, 0.5, 0.005);
  batch.final = true;
  submit(batch, start - rclcpp::Duration::from_nanoseconds(1));
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED)
    << Peer::rejectionReason(*controller_);
  drive(start, 127U);
  EXPECT_EQ(Peer::state(*controller_).stop_reason, State::STOP_COMPLETED);
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis)
    EXPECT_NEAR(command_positions_[axis], held[axis] + 0.005, 1e-12);
}

TEST_F(LiftControllerBatchTest, LiftVelocityLimitIsAppliedWithoutAngleConversion)
{
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  auto batch = move(1U, start, 0.5, 0.0);
  batch.points[1].velocities[kAxisCount - 1U] = 0.2;
  submit(batch, start - rclcpp::Duration::from_nanoseconds(1));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::LIMIT_EXCEEDED);
  EXPECT_DOUBLE_EQ(command_positions_[kAxisCount - 1U], -0.5);
}

TEST_F(LiftControllerBatchTest, TimeoutStopsAllFifteenAxesAndUpdatesDoNotAllocate)
{
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  auto batch = move(1U, start, 0.5, 0.005);
  submit(batch, start - rclcpp::Duration::from_nanoseconds(1));
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED)
    << Peer::rejectionReason(*controller_);
  auto time = drive(start, 20U);
  const auto before = tracked_allocation_count;
  for (std::size_t i = 0; i < 20U; ++i) {
    track_allocations = true;
    const auto result = update(time);
    track_allocations = false;
    ASSERT_EQ(result, controller_interface::return_type::OK);
    time += rclcpp::Duration::from_nanoseconds(kCycleNs);
  }
  EXPECT_EQ(tracked_allocation_count, before);
  // Trigger the existing watchdog deterministically without waiting for wall-clock timeout.
  Peer::expireAcceptedUpdate(*controller_);
  drive(time, 100U);
  EXPECT_EQ(Peer::state(*controller_).state, State::HOLDING);
  EXPECT_EQ(Peer::state(*controller_).stop_reason, State::STOP_UPDATE_TIMEOUT);
  EXPECT_GT(command_positions_[kAxisCount - 1U], -0.5);
  EXPECT_LT(command_positions_[kAxisCount - 1U], -0.495);
}

TEST_F(LiftControllerBatchTest, LiftAccelerationAndPositionMarginsUseNativeUnits)
{
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  auto too_fast = move(1U, start, 0.2, 0.0);
  too_fast.points[1].positions[kAxisCount - 1U] += 0.01;  // peak 0.075 m/s, 1.5 m/s^2
  submit(too_fast, start - rclcpp::Duration::from_nanoseconds(1));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::LIMIT_EXCEEDED);
  auto margin = move(2U, start, 0.5, 0.0);
  margin.points[1].positions[kAxisCount - 1U] = 0.0;  // inside URDF, outside its 20 mm margin
  submit(margin, start - rclcpp::Duration::from_nanoseconds(1));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::LIMIT_EXCEEDED);
  EXPECT_DOUBLE_EQ(command_positions_[kAxisCount - 1U], -0.5);
}

TEST_F(LiftControllerBatchTest, FifteenAxisConfigurationRejectsMissingOrShortMargins)
{
  for (const std::size_t size : {0U, 14U}) {
    auto values = parameters();
    for (auto & value : values) {
      if (value.get_name() == "position_margins")
        value = rclcpp::Parameter("position_margins", std::vector<double>(size, 0.02));
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(values);
    RollingTrajectoryController candidate;
    ASSERT_EQ(
      candidate.init("bad_lift_margins", "", options), controller_interface::return_type::OK);
    EXPECT_EQ(
      candidate.on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::ERROR);
  }
}

TEST_F(LiftControllerBatchTest, RejectsFourteenAxisConfiguration)
{
  auto values = parameters();
  std::vector<std::string> names(kTestJointNames.begin(), kTestJointNames.end() - 1);
  for (auto & value : values)
    if (value.get_name() == "joints") value = rclcpp::Parameter("joints", names);
  rclcpp::NodeOptions options;
  options.parameter_overrides(values);
  RollingTrajectoryController candidate;
  ASSERT_EQ(candidate.init("reject_fourteen", "", options), controller_interface::return_type::OK);
  EXPECT_EQ(
    candidate.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::ERROR);
}

TEST_F(LiftControllerBatchTest, ExplicitStationaryLiftRemainsAtItsCommand)
{
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  auto batch = move(1U, start, 0.5, 0.005);
  for (auto & point : batch.points) point.positions.back() = -0.5;
  batch.final = true;
  submit(batch, start - rclcpp::Duration::from_nanoseconds(1));
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  drive(start, 127U);
  EXPECT_DOUBLE_EQ(command_positions_.back(), -0.5);
  EXPECT_GT(command_positions_[0], 0.01);
}
