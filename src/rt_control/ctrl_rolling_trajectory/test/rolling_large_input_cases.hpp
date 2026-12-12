// Uses the same 15-axis controller and real generated ROS message as the existing batch tests.
class LargeInputControllerTest : public LiftControllerBatchTest,
                                 public ::testing::WithParamInterface<int>
{
protected:
  std::vector<rclcpp::Parameter> parameters() const override
  {
    auto values = LiftControllerBatchTest::parameters();
    for (auto & value : values)
      if (value.get_name() == "buffer_capacity")
        value = rclcpp::Parameter("buffer_capacity", std::int64_t{0});
    values.emplace_back("queued_source_enabled", GetParam() != 0);
    values.emplace_back("queued_source_async", GetParam() == 2);
    for (const auto & item : std::vector<std::pair<std::string, std::int64_t>>{
           {"queued_source_capacity", 8192},
           {"queued_source_high_water", 8192},
           {"queued_source_samples_per_cycle", 128},
           {"queued_source_work_units_per_cycle", 384},
           {"queued_source_input_point_capacity", 65536},
           {"queued_source_worker_period_us", 100},
           {"queued_source_ready_guard_ms", 16}})
      values.emplace_back(item.first, item.second);
    return values;
  }
};

TEST_P(LargeInputControllerTest, DenseFifteenAxisMessageCompletesWithoutRtAllocations)
{
  constexpr std::size_t count = 4097;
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
  // Exercise the unbounded generated DDS/CDR type, not just its in-memory vector.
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
    if (GetParam() == 2) std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  EXPECT_EQ(Peer::state(*controller_).state, State::HOLDING);
  EXPECT_EQ(Peer::state(*controller_).stop_reason, State::STOP_COMPLETED);
  for (std::size_t axis = 0; axis < kAxisCount; ++axis)
    EXPECT_NEAR(command_positions_[axis], held[axis] + 0.001, 1e-12);
}

TEST_P(LargeInputControllerTest, RejectsBeyondReceivePointCapacityAndRetainsHold)
{
  if (GetParam() == 0) GTEST_SKIP() << "Direct mode has no receiving ring";
  const auto start = now() + rclcpp::Duration::from_seconds(0.1);
  const auto held = command_positions_;
  auto batch = move(1U, start, .4, 0);
  batch.points.resize(65537);
  submit(batch, start - rclcpp::Duration::from_nanoseconds(1));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::INVALID_BATCH);
  EXPECT_EQ(command_positions_, held);
}

INSTANTIATE_TEST_SUITE_P(DirectSyncAsync, LargeInputControllerTest, ::testing::Values(0, 1, 2));

TEST_P(LargeInputControllerTest, ReceiveRingCountsPointsWrapsAndDoesNotAckOverflow)
{
  if (GetParam() == 0) GTEST_SKIP() << "Direct mode has no receiving ring";
  Peer::stopQueuedWorker(*controller_);
  const auto start = now() + rclcpp::Duration::from_seconds(.1);
  auto batch = move(1U, start, .4, 0.0);
  batch.final = true;
  for (std::uint64_t sequence = 1; sequence <= 32768; ++sequence) {
    batch.sequence = sequence;
    Peer::submit(*controller_, batch);
  }
  ASSERT_EQ(Peer::queuedInputs(*controller_), 32768U);
  ASSERT_EQ(Peer::queuedInputPoints(*controller_), 65536U);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 0U);
  Peer::prepareQueuedWithoutWorker(*controller_);
  Peer::finishQueuedWithoutWorker(*controller_);
  ASSERT_EQ(Peer::state(*controller_).last_sequence, 1U);
  ASSERT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  ASSERT_EQ(Peer::queuedInputPoints(*controller_), 65534U);
  // The write cursor has wrapped; this message reuses the slot freed by the reader.
  batch.sequence = 32769;
  Peer::submit(*controller_, batch);
  ASSERT_EQ(Peer::queuedInputs(*controller_), 32768U);
  ASSERT_EQ(Peer::queuedInputPoints(*controller_), 65536U);
  batch.sequence = 32770;
  Peer::submit(*controller_, batch);
  EXPECT_EQ(Peer::queuedInputPoints(*controller_), 0U);
  Peer::prepareQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 32770U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::NOT_ACCEPTING);
  EXPECT_EQ(Peer::rejectionReason(*controller_), "queued_input_overflow");
  EXPECT_EQ(Peer::state(*controller_).state, State::STARTING);
}
