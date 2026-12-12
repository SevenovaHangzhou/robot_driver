// Stop only the admission worker to make queued/prefilling interleavings deterministic.
TEST_P(QueuedControllerBatchTest, InvalidSizeDoesNotInvalidateEarlierQueuedInput)
{
  Peer::stopQueuedWorker(*controller_);
  const auto start = now() + rclcpp::Duration::from_seconds(0.5);
  std::uint64_t sequence = 1U;
  for (const std::size_t point_count : {0U, 1U, 17U}) {
    SCOPED_TRACE(point_count);
    Peer::submit(*controller_, move(sequence, start, 0.4, 0.0));
    auto invalid = move(sequence + 1U, start, 0.4, 0.0);
    invalid.points.resize(point_count);
    Peer::submit(*controller_, invalid);
    EXPECT_EQ(Peer::state(*controller_).last_sequence, sequence + 1U);
    EXPECT_EQ(Peer::state(*controller_).last_result, State::INVALID_BATCH);
    ASSERT_EQ(Peer::queuedInputs(*controller_), 1U);
    Peer::prepareQueuedWithoutWorker(*controller_);
    ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
    Peer::finishQueuedWithoutWorker(*controller_);
    EXPECT_EQ(Peer::state(*controller_).last_sequence, sequence);
    EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
    // A rejected request still consumes its receive sequence, even after the older ACK.
    Peer::submit(*controller_, move(sequence + 1U, start, 0.4, 0.0));
    EXPECT_EQ(Peer::state(*controller_).last_result, State::STALE_SEQUENCE);
    EXPECT_EQ(Peer::queuedInputs(*controller_), 0U);
    sequence += 2U;
  }
}

TEST_P(QueuedControllerBatchTest, InvalidLaterInputPreservesQueuedFifo)
{
  Peer::stopQueuedWorker(*controller_);
  const auto start = now() + rclcpp::Duration::from_seconds(0.5);
  Peer::submit(*controller_, move(1U, start, 0.2, 0.0));
  Peer::submit(*controller_, move(2U, start + rclcpp::Duration::from_seconds(0.2), 0.2, 0.0));
  auto invalid = move(3U, start, 0.2, 0.0);
  invalid.points.resize(1U);
  Peer::submit(*controller_, invalid);
  for (std::uint64_t sequence = 1U; sequence <= 2U; ++sequence) {
    Peer::prepareQueuedWithoutWorker(*controller_);
    ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
    Peer::finishQueuedWithoutWorker(*controller_);
    EXPECT_EQ(Peer::state(*controller_).last_sequence, sequence);
    EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  }
}

TEST_P(QueuedControllerBatchTest, ForeignEpochAndStaleSequenceDoNotFlushFullInput)
{
  Peer::limitQueuedInputToOne(*controller_);
  const auto start = now() + rclcpp::Duration::from_seconds(0.5);
  Peer::submit(*controller_, move(1U, start, 0.4, 0.0));
  auto foreign = move(99U, start, 0.4, 0.0);
  --foreign.epoch;
  Peer::submit(*controller_, foreign);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::WRONG_EPOCH);
  EXPECT_EQ(Peer::queuedInputs(*controller_), 1U);
  EXPECT_EQ(Peer::queuedInputPoints(*controller_), 2U);
  Peer::submit(*controller_, move(1U, start, 0.4, 0.0));
  EXPECT_EQ(Peer::state(*controller_).last_result, State::STALE_SEQUENCE);
  ASSERT_EQ(Peer::queuedInputs(*controller_), 1U);
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::finishQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 1U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  // The foreign high sequence must not advance the current epoch's receive floor.
  Peer::submit(*controller_, move(2U, start, 0.4, 0.0));
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::finishQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 2U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
}

TEST_P(QueuedControllerBatchTest, ForeignEpochDoesNotCancelPrefillingCandidate)
{
  Peer::limitQueuedInputToOne(*controller_);
  const auto start = now() + rclcpp::Duration::from_seconds(0.5);
  Peer::submit(*controller_, move(1U, start, 0.2, 0.0));
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::submit(*controller_, move(2U, start + rclcpp::Duration::from_seconds(0.2), 0.2, 0.0));
  auto foreign = move(99U, start, 0.2, 0.0);
  --foreign.epoch;
  Peer::submit(*controller_, foreign);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::WRONG_EPOCH);
  EXPECT_EQ(Peer::queuedInputs(*controller_), 1U);
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::finishQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 1U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::finishQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 2U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
}

TEST_P(QueuedControllerBatchTest, ReactivationResetsReceiveFloorAfterRejectedInput)
{
  Peer::stopQueuedWorker(*controller_);
  auto invalid = move(99U, now() + rclcpp::Duration::from_seconds(0.5), 0.4, 0.0);
  invalid.points.resize(1U);
  Peer::submit(*controller_, invalid);
  ASSERT_EQ(Peer::state(*controller_).last_result, State::INVALID_BATCH);
  ASSERT_EQ(
    controller_->on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  activate();
  const auto start = now() + rclcpp::Duration::from_seconds(0.5);
  Peer::submit(*controller_, move(1U, start, 0.4, 0.0));
  Peer::prepareQueuedWithoutWorker(*controller_);
  ASSERT_TRUE(Peer::hasQueuedCandidate(*controller_));
  Peer::finishQueuedWithoutWorker(*controller_);
  EXPECT_EQ(Peer::state(*controller_).last_sequence, 1U);
  EXPECT_EQ(Peer::state(*controller_).last_result, State::ACCEPTED);
}
