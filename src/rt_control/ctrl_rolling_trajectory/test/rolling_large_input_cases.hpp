// Exercise the pinned bounded message and, separately, the expanded interface build.
class DirectInputTest : public LiftControllerBatchTest
{
protected:
  static std::size_t batchSize() { return std::min<std::size_t>(Batch{}.points.max_size(), 4097U); }

  std::vector<rclcpp::Parameter> parameters() const override
  {
    auto values = LiftControllerBatchTest::parameters();
    for (auto & value : values) {
      if (value.get_name() == "buffer_capacity") {
        value = rclcpp::Parameter("buffer_capacity", static_cast<std::int64_t>(batchSize()));
      }
    }
    return values;
  }
};

TEST_F(DirectInputTest, DenseFifteenAxisMessageCompletesWithoutRtAllocations)
{
  const auto count = batchSize();
  ASSERT_GE(count, 256U);
  constexpr std::int64_t duration_ns = 400123456;
  constexpr double duration = static_cast<double>(duration_ns) * 1e-9;
  const auto held = command_positions_;
  const auto start = now() + rclcpp::Duration::from_seconds(0.2);
  auto batch = move(1U, start, duration, 0.001);
  batch.points.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    auto & point = batch.points[i];
    const auto ns =
      duration_ns * static_cast<std::int64_t>(i) / static_cast<std::int64_t>(count - 1);
    const double u = static_cast<double>(ns) / static_cast<double>(duration_ns);
    point.time_from_start = rclcpp::Duration::from_nanoseconds(ns);
    for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
      point.positions[axis] = held[axis] + 0.001 * (3 * u * u - 2 * u * u * u);
      point.velocities[axis] = 0.001 * (6 * u - 6 * u * u) / duration;
    }
  }
  batch.final = true;
  // Exercise the generated CDR type, not just its in-memory vector.
  rclcpp::Serialization<Batch> codec;
  rclcpp::SerializedMessage serialized;
  codec.serialize_message(&batch, &serialized);
  Batch decoded;
  codec.deserialize_message(&serialized, &decoded);
  ASSERT_EQ(decoded.points.size(), count);
  submit(decoded, start - rclcpp::Duration::from_nanoseconds(1));
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED)
    << Peer::rejectionReason(*controller_);
  auto time = start;
  for (std::size_t cycle = 0; cycle < 105; ++cycle) {
    const auto allocations_before = tracked_allocation_count;
    track_allocations = true;
    const auto result = update(time);
    track_allocations = false;
    ASSERT_EQ(result, controller_interface::return_type::OK);
    EXPECT_EQ(tracked_allocation_count, allocations_before);
    time += rclcpp::Duration::from_nanoseconds(kCycleNs);
  }
  EXPECT_EQ(Peer::state(*controller_).state, State::HOLDING);
  EXPECT_EQ(Peer::state(*controller_).stop_reason, State::STOP_COMPLETED);
  for (std::size_t axis = 0; axis < kAxisCount; ++axis)
    EXPECT_NEAR(command_positions_[axis], held[axis] + 0.001, 1e-12);
}

TEST_F(LiftControllerBatchTest, RejectedInputCannotCancelAPreviouslyAcceptedMotion)
{
  const auto held = command_positions_;
  const auto start = now() + rclcpp::Duration::from_seconds(.1);
  auto batch = move(1U, start, .4, .001);
  batch.final = true;
  Peer::submit(*controller_, batch);
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  auto invalid = batch;
  invalid.sequence = 2U;
  invalid.points.resize(65U);
  Peer::submit(*controller_, invalid);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::INVALID_BATCH);
  EXPECT_STREQ(Peer::rejectionReason(*controller_).c_str(), "input_capacity");
  ++invalid.epoch;
  invalid.sequence = 3U;
  Peer::submit(*controller_, invalid);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::WRONG_EPOCH);
  drive(start, 105U);
  EXPECT_EQ(Peer::state(*controller_).stop_reason, State::STOP_COMPLETED);
  for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
    EXPECT_NEAR(command_positions_[axis], held[axis] + .001, 1e-12);
  }
}
