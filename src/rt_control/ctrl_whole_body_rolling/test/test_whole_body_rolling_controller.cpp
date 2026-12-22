#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <thread>
#include <string>
#include <vector>

#include "ctrl_whole_body_rolling/whole_body_rolling_controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_whole_body_rolling
{
using Controller = WholeBodyRollingController;
using State = Controller::State;
using Whole = Controller::Whole;
using Base = Controller::Transport::State;
using Callback = Controller::Callback;
using Return = controller_interface::return_type;

class ControllerTestPeer
{
public:
  static State tick(Controller & c, std::uint64_t now)
  {
    c.update_at(rclcpp::Time(static_cast<std::int64_t>(now)), 1'000'000, now);
    c.refresh();
    return c.observed_.state;
  }
  static void advance_without_refresh(Controller & c, std::uint64_t now)
  {
    c.update_at(rclcpp::Time(static_cast<std::int64_t>(now)), 1'000'000, now);
  }
  static auto submit(Controller & c, const Whole & m, std::uint64_t now)
  {
    c.accept(m, Controller::Scope::whole, static_cast<std::int64_t>(now), now);
    return c.receipts_[2].result;
  }
  static Controller::Query::Response query(Controller & c, std::uint64_t now, int second = 0)
  {
    Controller::Query::Request request;
    Controller::Query::Response response;
    request.time.sec = second;
    c.query_hold(request, response, now);
    return response;
  }
  static auto independent(Controller & c, Whole m, std::uint64_t now, bool upper)
  {
    const auto scope = upper ? Controller::Scope::upper : Controller::Scope::base;
    if (upper) {
      m.base_present = m.base_final = false;
      m.base_segments.clear();
    } else {
      m.upper_present = m.upper_final = false;
      m.upper_points.clear();
    }
    c.accept(m, scope, static_cast<std::int64_t>(now), now);
    return c.receipts_[static_cast<std::size_t>(scope)].result;
  }
  static bool combined(const Controller & c) { return c.observed_.combined; }
  static auto version(const Controller & c) { return c.configuration_.limits_version; }
};

namespace
{
std::vector<rclcpp::Parameter> parameters()
{
  std::vector<std::string> joints, groups(15, "arms");
  groups.back() = "lift";
  for (int i = 0; i < 15; ++i) {
    joints.push_back("upper" + std::to_string(i));
  }
  using Names = std::vector<std::string>;
  using Values = std::vector<double>;
  return {
    {"upper_joints", joints},
    {"steering_joints", Names{"steer0", "steer1", "steer2", "steer3"}},
    {"drive_joints", Names{"drive0", "drive1", "drive2", "drive3"}},
    {"steering_encoders", Names{"e0", "e1", "e2", "e3"}},
    {"upper_joint_position_lower", Values(15, -2.)},
    {"upper_joint_position_upper", Values(15, 2.)},
    {"upper_joint_velocity_limits", Values(15, 2.)},
    {"upper_joint_acceleration_limits", Values(15, 10.)},
    {"upper_position_margins", Values(15, 0.)},
    {"upper_stop_deceleration", Values(15, 10.)},
    {"upper_stop_jerk", Values(15, 100.)},
    {"upper_stop_groups", groups},
    {"upper_takeover_tolerances", Values(15, .01)},
    {"upper_stopped_velocity", Values(15, .001)},
    {"upper_stopped_intervals", 20},
    {"upper_feedback_age_limit_ms", 50.},
    {"upper_splice_position_tolerances", Values(15, .001)},
    {"upper_splice_velocity_tolerances", Values(15, .001)},
    {"upper_maximum_controller_period_ms", 2},
    {"upper_buffer_capacity", 64},
    {"upper_max_horizon_ms", 600},
    {"upper_update_timeout_ms", 200},
    {"upper_replace_lead_ms", 4},
    {"upper_low_water_guard_ms", 2},
    {"base_module_x", Values{.4, .4, -.4, -.4}},
    {"base_module_y", Values{.3, -.3, .3, -.3}},
    {"wheel_radius", Values(4, .1)},
    {"steering_to_yaw_sign", Values(4, -1.)},
    {"calibration_verified", true},
    {"base_steering_min", Values(4, -2.)},
    {"base_steering_max", Values(4, 2.)},
    {"base_steering_margin", Values(4, .1)},
    {"base_steering_tolerance", Values(4, .001)},
    {"base_max_linear_speed", 1.2},
    {"base_max_angular_speed", 1.5},
    {"base_max_wheel_speed", 1.2},
    {"base_max_wheel_acceleration", 2.},
    {"base_max_wheel_jerk", 10.},
    {"base_max_linear_acceleration", .5},
    {"base_max_linear_deceleration", 1.5},
    {"base_max_angular_acceleration", 1.},
    {"base_max_centripetal_acceleration", .5},
    {"base_max_body_jerk", 4.},
    {"base_max_braking_jerk", 6.},
    {"base_max_steering_slew", 1.},
    {"base_max_steering_acceleration", 3.},
    {"base_max_steering_jerk", 7.},
    {"base_max_steering_braking_acceleration", 4.},
    {"base_max_steering_braking_jerk", 15.},
    {"base_handoff_margin_s", .002},
    {"base_handoff_lead_s", .02},
    {"base_max_state_age_s", .2},
    {"base_clock_jump_tolerance_s", .2},
    {"base_clock_synchronized", true},
    {"base_feedback_timeout", .2},
    {"base_stopped_steering_rate", .05},
    {"base_stopped_wheel_speed", .01},
    {"base_max_encoder_difference", .02},
    {"base_encoder_fault_window", .2},
    {"pose_covariance", Values(6, .03)},
    {"twist_covariance", Values(6, .05)},
    {"imu_fallback_covariance_scale", 2.},
    {"missing_module_covariance_scale", 3.},
    {"slip_covariance_scale", 4.},
    {"base_slip_residual_threshold", 1.}};
}

class WholeBodyRollingControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  std::array<double, 23> out{};
  std::array<double, 52> in{};
  std::vector<hardware_interface::CommandInterface> commands;
  std::vector<hardware_interface::StateInterface> states;
  Controller c;
  State s;
  std::uint64_t now{};
  static constexpr std::uint64_t ms = 1'000'000U;
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters());
    ASSERT_EQ(c.init("whole_body_test", "", options), Return::OK);
    ASSERT_EQ(c.on_configure({}), Callback::SUCCESS);
    auto bind = [](const auto & names, auto & storage, auto & handles) {
      ASSERT_EQ(names.size(), storage.size());
      for (const auto & name : names) {
        const auto p = name.find('/');
        handles.emplace_back(name.substr(0, p), name.substr(p + 1), &storage[handles.size()]);
      }
    };
    bind(c.command_interface_configuration().names, out, commands);
    bind(c.state_interface_configuration().names, in, states);
    std::vector<hardware_interface::LoanedCommandInterface> cl;
    std::vector<hardware_interface::LoanedStateInterface> sl;
    for (auto it = commands.rbegin(); it != commands.rend(); ++it) {
      cl.emplace_back(*it);
    }
    for (auto it = states.rbegin(); it != states.rend(); ++it) {
      sl.emplace_back(*it);
    }
    c.assign_interfaces(std::move(cl), std::move(sl));
    for (std::size_t i = 0; i < 4; ++i) {
      in[16 + i * 3] = in[29 + i * 4] = 39;
      in[17 + i * 3] = 8;
      in[30 + i * 4] = 9;
    }
    now = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                       std::chrono::steady_clock::now().time_since_epoch())
                                       .count());
  }
  void TearDown() override
  {
    c.on_deactivate({});
    c.release_interfaces();
    c.on_cleanup({});
  }
  void tick(int count = 1)
  {
    while (count-- > 0) {
      now += ms;
      for (std::size_t i = 0; i < 4; ++i) {
        in[44 + 2 * i] = static_cast<double>((now / ms) % 4);
        in[28 + 4 * i] = out[19 + i];
      }
      std::copy_n(out.begin(), 15, in.begin());
      s = ControllerTestPeer::tick(c, now);
    }
  }
  void activate()
  {
    ASSERT_EQ(c.on_activate({}), Callback::SUCCESS);
    tick(25);
    ASSERT_TRUE(s.command_ready);
  }
  Whole message(std::uint64_t seq = 1)
  {
    Whole m;
    m.activation_session = s.activation_session;
    m.generation = s.generation;
    m.epoch = s.epoch;
    m.operation = Whole::REPLACE;
    m.sequence = seq;
    m.base_revision = s.timeline_revision;
    m.replace_from = rclcpp::Time(static_cast<std::int64_t>(now + 100 * ms));
    m.upper_present = m.base_present = m.upper_final = m.base_final = true;
    m.upper_points.resize(2);
    m.upper_points[1].time_from_start.nanosec = 400'000'000;
    m.upper_points[1].positions[0] = .02;
    m.base_limits_version = ControllerTestPeer::version(c);
    m.base_track_end_s = .6;
    m.base_segments.resize(1);
    auto & segment = m.base_segments[0];
    segment.duration_s = 1.;
    segment.vx[2] = .1;
    segment.bounds.planar = segment.bounds.equivalent = {.1, .2, .2};
    for (std::size_t i = 0; i < 4; ++i) {
      segment.bounds.wheel_derivative_bounds[2 * i] = .1;
      segment.bounds.wheel_derivative_bounds[2 * i + 1] = .2;
    }
    return m;
  }
  auto send(const Whole & m) { return ControllerTestPeer::submit(c, m, now); }
};

TEST_F(WholeBodyRollingControllerTest, ClaimsTwentyThreeMotionCommands)
{
  const auto names = c.command_interface_configuration().names;
  ASSERT_EQ(names.size(), 23U);
  for (std::size_t i = 0; i < 15; ++i) {
    EXPECT_EQ(names[i], "upper" + std::to_string(i) + "/position");
  }
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(names[15 + i], "steer" + std::to_string(i) + "/position");
    EXPECT_EQ(names[19 + i], "drive" + std::to_string(i) + "/velocity");
  }
}

TEST_F(WholeBodyRollingControllerTest, ActivatesWithSafeHoldOutputs)
{
  for (std::size_t i = 0; i < 15; ++i) {
    out[i] = in[i] = .01 * static_cast<double>(i);
  }
  for (std::size_t i = 0; i < 4; ++i) {
    in[15 + i * 3] = .1 * static_cast<double>(i);
    in[43 + 2 * i] = -in[15 + i * 3];
  }
  activate();
  for (std::size_t i = 0; i < 15; ++i) {
    EXPECT_DOUBLE_EQ(out[i], in[i]);
  }
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_DOUBLE_EQ(out[15 + i], in[15 + 3 * i]);
    EXPECT_DOUBLE_EQ(out[19 + i], 0.);
  }
  EXPECT_EQ(c.on_deactivate({}), Callback::SUCCESS);
}

TEST_F(WholeBodyRollingControllerTest, RejectsUnverifiedConfigurationAndDisabledDrives)
{
  in[16] = 64;
  EXPECT_EQ(c.on_activate({}), Callback::ERROR);
  ASSERT_EQ(c.on_cleanup({}), Callback::SUCCESS);
  c.get_node()->set_parameter({"calibration_verified", false});
  EXPECT_EQ(c.on_configure({}), Callback::ERROR);
}

TEST_F(WholeBodyRollingControllerTest, RejectedEditsDoNotPrimeAndForeignEpochDoesNotConsume)
{
  activate();
  auto wrong = message(100);
  ++wrong.epoch;
  EXPECT_EQ(send(wrong), Base::RESULT_REJECTED);
  auto absent = message(1);
  absent.upper_present = false;
  absent.upper_points.clear();
  EXPECT_EQ(send(absent), Base::RESULT_REJECTED);
  auto bad = message(2);
  bad.base_segments[0].bounds.planar[0] = 9.;
  EXPECT_EQ(send(bad), Base::RESULT_REJECTED);
  EXPECT_EQ(send(message(2)), Base::RESULT_REJECTED);
  tick(3);
  EXPECT_EQ(s.timeline_revision, 0U);
  ASSERT_EQ(send(message(3)), Base::RESULT_STAGED);
  tick(99);
  EXPECT_EQ(s.timeline_revision, 3U);
  EXPECT_EQ(s.upper_staged_sequence, 3U);
  EXPECT_EQ(s.base_staged_sequence, 3U);
  EXPECT_EQ(s.upper_phase, State::HOLDING);
  EXPECT_DOUBLE_EQ(out[0], 0.);
  EXPECT_DOUBLE_EQ(out[19], 0.);
  tick(101);
  EXPECT_EQ(s.upper_active_sequence, 3U);
  EXPECT_EQ(s.base_active_sequence, 3U);
  EXPECT_GT(out[0], 0.);
  EXPECT_NEAR(out[19], .01, 1.e-9);
  tick(301);
  EXPECT_TRUE(s.upper_completed);
  EXPECT_EQ(s.base_phase, State::TRACK);
  EXPECT_EQ(s.outcome, State::OUTCOME_RUNNING);
  tick(700);
  EXPECT_TRUE(s.base_completed);
  EXPECT_EQ(s.outcome, State::OUTCOME_COMPLETED);
  EXPECT_TRUE(s.upper_measured_stopped);
  EXPECT_TRUE(s.base_measured_stopped);
  EXPECT_EQ(s.timeline_revision, 0U);
  EXPECT_EQ(s.epoch, 2U);
}

TEST_F(WholeBodyRollingControllerTest, AdmissionUsesTheObservedTickEvenWhenRtPublishesDuringDecode)
{
  activate();
  // The callback already acquired its observation and sampled both clocks. RT publishes a
  // newer tick while the non-RT owner is decoding the same edit, without changing the plan.
  // Start with a stationary prefix so the next edit can splice continuously
  // beyond the upper engine's minimum replacement offset.
  auto first = message();
  first.upper_points.back().positions[0] = 0.;
  first.base_segments.front().vx[2] = 0.;
  first.base_segments.front().bounds = {};
  ControllerTestPeer::advance_without_refresh(c, now + ms);
  ASSERT_EQ(send(first), Base::RESULT_STAGED);
  now += ms;
  tick();
  ASSERT_EQ(s.timeline_revision, 1U);
  auto second = message(2);
  second.replace_from = rclcpp::Time(first.replace_from) + rclcpp::Duration::from_seconds(.05);
  ControllerTestPeer::advance_without_refresh(c, now + ms);
  ASSERT_EQ(send(second), Base::RESULT_STAGED);
  now += ms;
  tick();
  EXPECT_EQ(s.timeline_revision, 2U);
  // Revision 2 retains the first prefix until the second splice becomes active.
  EXPECT_EQ(s.upper_staged_sequence, 1U);
  EXPECT_EQ(s.base_staged_sequence, 1U);
  tick(100);
  EXPECT_EQ(s.upper_active_sequence, 1U);
  EXPECT_EQ(s.base_active_sequence, 1U);
  EXPECT_EQ(s.upper_staged_sequence, 2U);
  EXPECT_EQ(s.base_staged_sequence, 2U);
  tick(50);
  EXPECT_EQ(s.upper_active_sequence, 2U);
  EXPECT_EQ(s.base_active_sequence, 2U);
}

TEST_F(WholeBodyRollingControllerTest, IndependentBaseUsesTheObservedTickDuringAdmission)
{
  activate();
  auto command = message();
  ControllerTestPeer::advance_without_refresh(c, now + ms);
  ASSERT_EQ(ControllerTestPeer::independent(c, command, now, false), Base::RESULT_STAGED);
  now += ms;
  tick();
  EXPECT_EQ(s.base_staged_sequence, 1U);
  EXPECT_EQ(s.upper_staged_sequence, 0U);
}

TEST_F(WholeBodyRollingControllerTest, StopFencesPendingEditAndDoesNotRestart)
{
  activate();
  auto first = message();
  ASSERT_EQ(send(first), Base::RESULT_STAGED);
  Whole stop;
  stop.activation_session = s.activation_session;
  stop.generation = s.generation;
  stop.epoch = s.epoch;
  stop.sequence = 2;
  stop.operation = Whole::STOP;
  EXPECT_EQ(send(stop), Base::RESULT_STOP_ACCEPTED);
  tick(800);
  EXPECT_EQ(s.epoch, 2U);
  EXPECT_EQ(s.outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.timeline_revision, 0U);
  EXPECT_EQ(s.upper_phase, State::HOLDING);
  EXPECT_EQ(s.base_phase, State::HOLDING);
  EXPECT_EQ(send(first), Base::RESULT_REJECTED);
  ASSERT_EQ(send(message()), Base::RESULT_STAGED);
  tick(200);
  stop.epoch = s.epoch;
  ASSERT_EQ(send(stop), Base::RESULT_STOP_ACCEPTED);
  tick();
  EXPECT_EQ(s.upper_phase, State::STOPPING);
  EXPECT_EQ(s.base_phase, State::STOPPING);
  tick(700);
  EXPECT_EQ(s.outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.epoch, 3U);
  const auto held = out;
  tick(300);
  EXPECT_EQ(out, held);
  EXPECT_DOUBLE_EQ(out[19], 0.);
}

TEST_F(WholeBodyRollingControllerTest, StopBeforeSecondRoundInstallDoesNotReusePreviousTerminal)
{
  activate();
  ASSERT_EQ(send(message(7)), Base::RESULT_STAGED);
  tick(1250);
  ASSERT_EQ(s.outcome, State::OUTCOME_COMPLETED);
  EXPECT_EQ(s.terminal_epoch, 1U);
  EXPECT_EQ(s.terminal_revision, 7U);
  EXPECT_EQ(s.terminal_generation, s.generation);
  EXPECT_EQ(s.terminal_outcome, State::OUTCOME_COMPLETED);
  const auto held = out;
  auto second = message(1);
  second.upper_points.front().positions[0] = held[0];
  second.upper_points.back().positions[0] = 0.;
  ASSERT_EQ(send(second), Base::RESULT_STAGED);
  Whole stop;
  stop.activation_session = second.activation_session;
  stop.generation = second.generation;
  stop.epoch = second.epoch;
  stop.operation = Whole::STOP;
  stop.sequence = 2;
  ASSERT_EQ(send(stop), Base::RESULT_STOP_ACCEPTED);
  tick(30);
  EXPECT_EQ(s.epoch, 3U);
  EXPECT_EQ(s.terminal_epoch, 2U);
  EXPECT_EQ(s.terminal_revision, 0U);
  EXPECT_EQ(s.terminal_outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.terminal_first_stop_side, State::SIDE_BOTH);
  EXPECT_EQ(s.timeline_revision, 0U);
  EXPECT_EQ(out, held);
  EXPECT_EQ(send(second), Base::RESULT_REJECTED);
  second.epoch = s.epoch;
  second.replace_from = rclcpp::Time(static_cast<std::int64_t>(now + 100 * ms));
  ASSERT_EQ(send(second), Base::RESULT_STAGED);
  tick(150);
  EXPECT_EQ(s.terminal_epoch, 2U);
  EXPECT_EQ(s.terminal_outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.timeline_revision, 1U);
  tick(1100);
  EXPECT_EQ(s.terminal_epoch, 3U);
  EXPECT_EQ(s.terminal_revision, 1U);
  EXPECT_EQ(s.terminal_outcome, State::OUTCOME_COMPLETED);
  EXPECT_EQ(s.epoch, 4U);
  EXPECT_TRUE(s.upper_measured_stopped && s.base_measured_stopped);
}

TEST_F(WholeBodyRollingControllerTest, IndependentStreamsResumeAfterLinkedStop)
{
  activate();
  for (bool upper : {true, false}) {
    auto start = message();
    start.upper_points.front().positions[0] = out[0];
    start.upper_points.back().positions[0] = out[0] + .02;
    ASSERT_EQ(send(start), Base::RESULT_STAGED);
    tick(220);
    ASSERT_EQ(s.upper_phase, State::TRACK);
    ASSERT_EQ(s.base_phase, State::TRACK);
    Whole stop;
    stop.operation = Whole::STOP;
    stop.activation_session = s.activation_session;
    stop.generation = s.generation;
    stop.epoch = s.epoch;
    stop.sequence = 2;
    ASSERT_EQ(send(stop), Base::RESULT_STOP_ACCEPTED);
    tick();
    ASSERT_EQ(s.epoch, start.epoch + 1);
    ASSERT_EQ(s.upper_phase, State::STOPPING);
    EXPECT_NE(s.terminal_epoch, start.epoch);
    stop.epoch = s.epoch;
    ASSERT_EQ(send(stop), Base::RESULT_STOP_ACCEPTED);
    tick(700);
    ASSERT_EQ(s.epoch, start.epoch + 1);
    ASSERT_EQ(s.terminal_epoch, start.epoch);
    ASSERT_EQ(s.terminal_outcome, State::OUTCOME_CANCELED);
    ASSERT_TRUE(s.upper_measured_stopped && s.base_measured_stopped);
    auto next = message(5);
    next.upper_points.front().positions[0] = out[0];
    next.upper_points.back().positions[0] = out[0] - .02;
    ASSERT_EQ(ControllerTestPeer::independent(c, next, now, upper), Base::RESULT_STAGED);
    tick(180);
    ASSERT_EQ(s.outcome, State::OUTCOME_RUNNING);
    EXPECT_EQ(s.upper_phase, upper ? State::TRACK : State::HOLDING);
    EXPECT_EQ(s.base_phase, upper ? State::HOLDING : State::TRACK);
    tick(1100);
    ASSERT_EQ(s.outcome, State::OUTCOME_COMPLETED);
    EXPECT_EQ(s.terminal_epoch, start.epoch);
    EXPECT_EQ(s.terminal_outcome, State::OUTCOME_CANCELED);
  }
}

TEST_F(WholeBodyRollingControllerTest, RejectedWholeEditDoesNotConsumeBaseStreamSequence)
{
  activate();
  auto bad = message(65);
  ++bad.base_limits_version;
  ASSERT_EQ(send(bad), Base::RESULT_REJECTED);
  const auto base = message(1);
  ASSERT_EQ(ControllerTestPeer::independent(c, base, now, false), Base::RESULT_STAGED);
  tick(200);
  ASSERT_EQ(s.base_phase, State::TRACK);
  EXPECT_EQ(s.base_active_sequence, 1U);
  EXPECT_EQ(ControllerTestPeer::independent(c, base, now, false), Base::RESULT_REJECTED);
  tick(1050);
  EXPECT_EQ(s.outcome, State::OUTCOME_COMPLETED);
  EXPECT_EQ(s.terminal_epoch, 0U);
}

TEST_F(WholeBodyRollingControllerTest, HoldQueryRequiresFreshSettledReferenceWithoutPendingEdit)
{
  using Peer = ControllerTestPeer;
  out[1] = in[1] = .01;
  EXPECT_FALSE(Peer::query(c, now).success);
  ASSERT_EQ(c.on_activate({}), Callback::SUCCESS);
  tick();
  EXPECT_FALSE(Peer::query(c, now).success);
  tick(24);
  const auto hold = Peer::query(c, now);
  ASSERT_TRUE(hold.success);
  ASSERT_EQ(hold.name.size(), 15U);
  EXPECT_EQ(hold.name[1], "upper1");
  EXPECT_DOUBLE_EQ(hold.position.at(1), .01);
  EXPECT_EQ(hold.velocity, std::vector<double>(15, 0.));
  EXPECT_EQ(hold.acceleration, std::vector<double>(15, 0.));
  EXPECT_FALSE(Peer::query(c, now, 1).success);
  EXPECT_FALSE(Peer::query(c, now + 3 * ms).success);
  EXPECT_FALSE(Peer::query(c, now - 1).success);
  auto m = message();
  for (auto & point : m.upper_points) {
    point.positions[1] = .01;
  }
  ASSERT_EQ(send(m), Base::RESULT_STAGED);
  EXPECT_FALSE(Peer::query(c, now).success);
  tick(50);
  EXPECT_FALSE(Peer::query(c, now).success);
  tick(160);
  EXPECT_FALSE(Peer::query(c, now).success);
  tick(400);
  EXPECT_TRUE(s.upper_measured_stopped);
  EXPECT_FALSE(Peer::query(c, now).success);
  tick(600);
  EXPECT_TRUE(Peer::query(c, now).success);
  in[51] = 300.;
  tick();
  EXPECT_FALSE(Peer::query(c, now).success);
}

TEST_F(WholeBodyRollingControllerTest, PublishesMeasuredChassisFeedbackOnTheStateClock)
{
  using namespace std::chrono_literals;
  using Joints = sensor_msgs::msg::JointState;
  using Odometry = nav_msgs::msg::Odometry;
  rclcpp::executors::SingleThreadedExecutor exec;
  auto client = std::make_shared<rclcpp::Node>("rolling_feedback_client");
  exec.add_node(c.get_node()->get_node_base_interface());
  exec.add_node(client);
  Joints joints;
  Odometry odom;
  Base state;
  auto js = client->create_subscription<Joints>(
    "/rt_control/chassis/joint_states", rclcpp::SensorDataQoS(),
    [&](Joints::ConstSharedPtr msg) { joints = *msg; });
  auto os = client->create_subscription<Odometry>(
    "/rt/base/odom", robot_interfaces_qos::fast_state(),
    [&](Odometry::ConstSharedPtr msg) { odom = *msg; });
  auto bs = client->create_subscription<Base>(
    "/rt/rolling/base/state", robot_interfaces_qos::rolling_state(),
    [&](Base::ConstSharedPtr msg) { state = *msg; });
  for (std::size_t i = 0; i < 4; ++i) {
    in[15 + 3 * i] = -.1;
    in[43 + 2 * i] = .1;
  }
  ASSERT_EQ(c.on_activate({}), Callback::SUCCESS);
  unsigned cycle = 0;
  auto until = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
      ++cycle;
      for (std::size_t i = 0; i < 4; ++i) {
        in[44 + 2 * i] = cycle % 4;
        in[27 + 4 * i] += .002;
        in[28 + 4 * i] = 2.;
      }
      if (c.update(client->now(), rclcpp::Duration::from_nanoseconds(ms)) != Return::OK) {
        return false;
      }
      exec.spin_some();
      if (predicate()) {
        return true;
      }
    }
    return false;
  };
  auto aligned = [&] {
    return state.state_sequence > 15 && joints.header.stamp == state.snapshot_time &&
           odom.header.stamp == state.snapshot_time;
  };
  ASSERT_TRUE(until(aligned));
  EXPECT_EQ(joints.header.frame_id, "base_footprint");
  EXPECT_EQ(odom.header.frame_id, "odom");
  EXPECT_EQ(odom.child_frame_id, "base_footprint");
  ASSERT_EQ(joints.name.size(), 8U);
  ASSERT_EQ(joints.position.size(), 8U);
  ASSERT_EQ(joints.velocity.size(), 8U);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(joints.name[2 * i], "module_" + std::to_string(i + 1) + "_steering");
    EXPECT_EQ(joints.name[2 * i + 1], "module_" + std::to_string(i + 1) + "_wheel");
    EXPECT_DOUBLE_EQ(joints.position[2 * i], .1);
    EXPECT_NEAR(
      joints.position[2 * i + 1], .002 * static_cast<double>(state.state_sequence), 1e-10);
    EXPECT_DOUBLE_EQ(joints.velocity[2 * i], 0.);
    EXPECT_DOUBLE_EQ(joints.velocity[2 * i + 1], 2.);
    EXPECT_DOUBLE_EQ(out[19 + i], 0.);
    EXPECT_DOUBLE_EQ(state.wheel_speed[i], 0.);
  }
  EXPECT_FALSE(state.measured_stopped);
  EXPECT_NEAR(odom.twist.twist.linear.x, .2 * std::cos(.1), 1e-10);
  EXPECT_NEAR(odom.twist.twist.linear.y, .2 * std::sin(.1), 1e-10);
  EXPECT_GT(odom.pose.pose.position.x, 0.);
  EXPECT_DOUBLE_EQ(odom.pose.covariance[0], .06);
  EXPECT_DOUBLE_EQ(odom.twist.covariance[0], .1);
  const auto last_good = state.snapshot_time;
  const auto activation = state.activation_session;
  in[51] = 300.;
  ASSERT_TRUE(until([&] { return state.phase == Base::FAULT; }));
  const auto failed = state.state_sequence;
  ASSERT_TRUE(until([&] { return state.state_sequence > failed + 30; }));
  EXPECT_FALSE(state.measured_stopped);
  EXPECT_EQ(joints.header.stamp, last_good);
  EXPECT_EQ(odom.header.stamp, last_good);
  ASSERT_EQ(c.on_deactivate({}), Callback::SUCCESS);
  in[51] = 0.;
  for (std::size_t i = 0; i < 4; ++i) {
    in[28 + i * 4] = 0.;
  }
  ASSERT_EQ(c.on_activate({}), Callback::SUCCESS);
  ASSERT_TRUE(until([&] { return state.activation_session != activation && aligned(); }));
  EXPECT_NE(odom.header.stamp, last_good);
  EXPECT_EQ(joints.name.size(), 8U);
}

TEST_F(WholeBodyRollingControllerTest, PublicTopicsUseWireSequencesAndAcknowledgeStop)
{
  using namespace std::chrono_literals;
  using Upper = Controller::Upper;
  using UpperState = Controller::UpperState;
  using Command = Controller::Transport::Command;
  using Config = Controller::Transport::Configuration;
  rclcpp::executors::SingleThreadedExecutor exec;
  auto client = std::make_shared<rclcpp::Node>("rolling_test_client");
  exec.add_node(c.get_node()->get_node_base_interface());
  exec.add_node(client);
  auto query = client->create_client<Controller::Query>("/rt/rolling/upper/query_state");
  auto upper_pub = client->create_publisher<Upper>(
    "/rt/rolling/upper/command", robot_interfaces_qos::rolling_command());
  auto base_pub =
    client->create_publisher<Command>("/rt/rolling/base/command", robot_interfaces_qos::control());
  auto whole_pub = client->create_publisher<Whole>(
    "/rt/rolling/whole_body/command", robot_interfaces_qos::control());
  using Authority = Controller::Authority;
  using Slot = Controller::Slot;
  using Source = Controller::Source;
  auto motion = client->create_client<Authority>("/rt/rolling/authority");
  auto navigation = client->create_client<Authority>("/rt/rolling/authority");
  auto foreign = client->create_publisher<Whole>(
    "/rt/rolling/whole_body/command", robot_interfaces_qos::control());
  const Source motion_source{Slot::MOTION, {12}};
  const Source navigation_source{Slot::NAVIGATION, {17}};
  // The test fixture controls both clients and their creation order. The plugin
  // itself never infers an identity from first contact or from a topic name.
  std::optional<std::array<int8_t, 16>> motion_client;
  auto caller = [&](const rmw_request_id_t & request) {
    std::array<int8_t, 16> id{};
    std::copy_n(request.writer_guid, id.size(), id.begin());
    if (!motion_client) {
      motion_client = id;
    }
    return id == *motion_client ? motion_source : navigation_source;
  };
  auto writer = [&](const rmw_gid_t & gid) -> Source {
    const auto matches = [&](const auto & pub) {
      const auto actual = pub->get_gid();
      return std::equal(std::begin(gid.data), std::end(gid.data), std::begin(actual.data));
    };
    if (matches(upper_pub) || matches(whole_pub)) {
      return motion_source;
    }
    if (matches(base_pub)) {
      return navigation_source;
    }
    return {Slot::MOTION, {77}};
  };
  ASSERT_TRUE(c.bind_sources(caller, writer));
  UpperState upper;
  Base base;
  Config config;
  auto upper_sub = client->create_subscription<UpperState>(
    "/rt/rolling/upper/state", robot_interfaces_qos::rolling_state(),
    [&](UpperState::ConstSharedPtr msg) { upper = *msg; });
  auto base_sub = client->create_subscription<Base>(
    "/rt/rolling/base/state", robot_interfaces_qos::rolling_state(),
    [&](Base::ConstSharedPtr msg) { base = *msg; });
  auto config_sub = client->create_subscription<Config>(
    "/rt/rolling/base/configuration", robot_interfaces_qos::latched(),
    [&](Config::ConstSharedPtr msg) { config = *msg; });
  auto whole_sub = client->create_subscription<State>(
    "/rt/rolling/whole_body/state", robot_interfaces_qos::rolling_state(),
    [&](State::ConstSharedPtr msg) { s = *msg; });
  ASSERT_EQ(c.on_activate(rclcpp_lifecycle::State()), Callback::SUCCESS);
  unsigned cycles = 0;
  auto until = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
      ++cycles;
      std::copy_n(out.begin(), 15, in.begin());
      for (std::size_t i = 0; i < 4; ++i) {
        in[44 + 2 * i] = cycles % 4;
        in[28 + 4 * i] = out[19 + i];
      }
      if (c.update(client->now(), rclcpp::Duration::from_nanoseconds(ms)) != Return::OK) {
        return false;
      }
      exec.spin_some();
      if (predicate()) {
        return true;
      }
    }
    return false;
  };
  ASSERT_TRUE(until([&] {
    return s.epoch && s.upper_measured_stopped && s.base_measured_stopped &&
           upper.epoch == s.epoch && motion->service_is_ready() && navigation->service_is_ready() &&
           config.activation_session == s.activation_session &&
           config.limits_version == base.limits_version && upper_pub->get_subscription_count() &&
           base_pub->get_subscription_count() && whole_pub->get_subscription_count() &&
           foreign->get_subscription_count();
  }));
  ASSERT_FALSE(c.bind_sources(caller, writer));
  EXPECT_FALSE(s.command_ready);
  EXPECT_FALSE(base.command_ready);
  EXPECT_TRUE(base.authority_required);
  std::uint8_t request_id = 0;
  Authority::Response current;
  const auto manage = [&](const auto & service, std::uint8_t scope, std::uint8_t op) {
    auto req = std::make_shared<Authority::Request>();
    if (op != Authority::Request::QUERY) {
      req->activation_session = s.activation_session;
      req->operation = op;
      req->scope = scope;
      req->request_id.uuid[0] = ++request_id;
      if (scope & Slot::UPPER) {
        req->expected_upper_generation = current.upper.generation;
      }
      if (scope & Slot::BASE) {
        req->expected_base_generation = current.base.generation;
      }
    }
    auto response = service->async_send_request(req);
    if (!until([&] { return response.wait_for(0s) == std::future_status::ready; })) {
      ADD_FAILURE() << "No authority response";
      return false;
    }
    current = *response.get();
    return current.accepted;
  };
  ASSERT_TRUE(manage(motion, 0, Authority::Request::QUERY));
  ASSERT_TRUE(manage(motion, Slot::UPPER, Authority::Request::ACQUIRE)) << current.error.message;
  ASSERT_TRUE(manage(navigation, Slot::BASE, Authority::Request::ACQUIRE)) << current.error.message;
  ASSERT_FALSE(manage(motion, Slot::WHOLE_BODY, Authority::Request::ACQUIRE));
  ASSERT_TRUE(until([&] {
    return base.command_ready && base.generation == current.base.generation &&
           upper.generation == current.upper.generation &&
           upper.activation_session == s.activation_session;
  }));
  const auto first_epoch = s.epoch;
  auto path = message();
  Upper arm;
  arm.activation_session = upper.activation_session;
  arm.generation = upper.generation;
  arm.epoch = upper.epoch;
  arm.sequence = 11;
  arm.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  arm.points = path.upper_points;
  arm.final = true;
  upper_pub->publish(arm);
  ASSERT_TRUE(until([&] {
    return upper.last_sequence == 11 && upper.state == UpperState::RUNNING && out[0] > 0.;
  }));
  EXPECT_EQ(upper.last_result, UpperState::ACCEPTED);
  EXPECT_DOUBLE_EQ(out[19], 0.);
  ASSERT_TRUE(until(
    [&] { return s.epoch == first_epoch + 1 && base.epoch == s.epoch && base.command_ready; }));
  EXPECT_DOUBLE_EQ(out[0], .02);
  ASSERT_TRUE(until([&] {
    return query->service_is_ready() && upper.state == UpperState::HOLDING &&
           upper.stop_reason == UpperState::STOP_COMPLETED && upper.last_sequence == arm.sequence;
  }));
  ASSERT_EQ(upper.epoch, arm.epoch);
  auto reply = query->async_send_request(std::make_shared<Controller::Query::Request>());
  ASSERT_TRUE(until([&] { return reply.wait_for(0s) == std::future_status::ready; }));
  const auto held = reply.get();
  ASSERT_TRUE(held->success) << held->message;
  EXPECT_DOUBLE_EQ(held->position.at(0), .02);
  arm.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  arm.points[0].positions[0] = .02;
  arm.points[1].positions[0] = .01;
  // A duplicate with a plausible new seam must leave the completed round untouched.
  const auto before = s.state_sequence;
  upper_pub->publish(arm);
  ASSERT_TRUE(until([&] { return s.state_sequence > before + 40; }));
  ASSERT_EQ(upper.state, UpperState::HOLDING);
  EXPECT_EQ(s.upper_staged_sequence, 0U);
  ++arm.sequence;
  arm.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  upper_pub->publish(arm);
  ASSERT_TRUE(until(
    [&] { return upper.last_sequence == arm.sequence && upper.state == UpperState::RUNNING; }));
  ASSERT_TRUE(until([&] {
    return s.epoch == first_epoch + 2 && base.epoch == s.epoch && base.command_ready &&
           upper.state == UpperState::HOLDING && upper.stop_reason == UpperState::STOP_COMPLETED;
  }));
  EXPECT_EQ(upper.epoch, arm.epoch);
  EXPECT_DOUBLE_EQ(out[0], .01);
  Command chassis;
  chassis.operation = Command::REPLACE;
  chassis.activation_session = config.activation_session;
  chassis.generation = base.generation;
  chassis.epoch = base.epoch;
  chassis.sequence = 17;
  chassis.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  chassis.limits_version = config.limits_version;
  chassis.track_end_s = path.base_track_end_s;
  chassis.segments = path.base_segments;
  base_pub->publish(chassis);
  ASSERT_TRUE(
    until([&] { return base.last_sequence == 17 && base.last_result != Base::RESULT_STAGED; }));
  ASSERT_EQ(base.last_result, Base::RESULT_INSTALLED) << static_cast<int>(base.reason);
  ASSERT_EQ(base.timeline_revision, 17U);
  EXPECT_FALSE(base.whole_body_active);
  EXPECT_EQ(base.last_command_session, chassis.activation_session);
  EXPECT_EQ(base.last_command_epoch, chassis.epoch);
  ASSERT_TRUE(until([&] { return base.active_sequence == 17 && out[19] > 0.; }));
  EXPECT_EQ(base.active_epoch, chassis.epoch);
  EXPECT_DOUBLE_EQ(out[0], .01);
  EXPECT_EQ(base.last_command_generation, chassis.generation);
  ASSERT_TRUE(until([&] {
    return s.epoch == first_epoch + 3 && base.command_ready && s.upper_measured_stopped &&
           s.base_measured_stopped && base.epoch == s.epoch;
  }));
  ASSERT_TRUE(manage(navigation, Slot::BASE, Authority::Request::RELEASE));
  ASSERT_TRUE(manage(motion, Slot::UPPER, Authority::Request::RELEASE));
  ASSERT_TRUE(manage(motion, Slot::WHOLE_BODY, Authority::Request::ACQUIRE));
  const auto retired_generation = current.upper.generation;
  ASSERT_TRUE(manage(motion, Slot::WHOLE_BODY, Authority::Request::RELEASE));
  ASSERT_TRUE(manage(motion, Slot::WHOLE_BODY, Authority::Request::ACQUIRE));
  ASSERT_TRUE(until([&] {
    return s.command_ready && s.generation == current.upper.generation && base.whole_body_active &&
           !base.command_ready;
  }));
  ASSERT_NE(s.generation, retired_generation);
  path = message(23);
  path.base_limits_version = config.limits_version;
  path.upper_points[0].positions[0] = .01;
  path.upper_points[1].positions[0] = 0.;
  path.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  auto stale = path;
  stale.generation = retired_generation;
  stale.sequence = 99;
  whole_pub->publish(stale);
  const auto check_start = s.state_sequence;
  ASSERT_TRUE(until([&] { return s.state_sequence > check_start + 25; }));
  EXPECT_EQ(s.last_consumed_sequence, 0U);
  stale.generation = s.generation;
  foreign->publish(stale);
  ASSERT_TRUE(until([&] { return s.state_sequence > check_start + 60; }));
  EXPECT_EQ(s.last_consumed_sequence, 0U);
  EXPECT_EQ(s.timeline_revision, 0U);
  path.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  whole_pub->publish(path);
  ASSERT_TRUE(until([&] { return s.last_sequence == 23 && s.last_result != Base::RESULT_STAGED; }));
  ASSERT_EQ(s.last_result, Base::RESULT_INSTALLED) << static_cast<int>(s.reason);
  ASSERT_EQ(s.timeline_revision, 23U);
  ASSERT_TRUE(until([&] { return base.whole_body_active && base.timeline_revision == 23; }));
  EXPECT_EQ(base.last_sequence, 17U);
  EXPECT_EQ(base.last_command_epoch, chassis.epoch);
  EXPECT_FALSE(base.command_ready);
  ASSERT_TRUE(until([&] {
    return s.upper_active_sequence == 23 && s.base_active_sequence == 23 && out[0] < .01 &&
           out[19] > 0.;
  }));
  EXPECT_FALSE(manage(motion, Slot::WHOLE_BODY, Authority::Request::RELEASE));
  EXPECT_EQ(current.upper.generation, path.generation);
  EXPECT_FALSE(base.command_ready);
  Whole stop;
  stop.operation = Whole::STOP;
  stop.activation_session = s.activation_session;
  stop.generation = s.generation;
  stop.epoch = s.epoch;
  stop.sequence = 24;
  whole_pub->publish(stop);
  ASSERT_TRUE(until([&] {
    return s.last_sequence == 24 && s.epoch == first_epoch + 4 && s.upper_phase == State::HOLDING &&
           s.base_phase == State::HOLDING && s.upper_measured_stopped && s.base_measured_stopped;
  }));
  EXPECT_EQ(s.last_result, Base::RESULT_STOP_ACCEPTED);
  EXPECT_EQ(s.configuration_id, config.configuration_id);
  EXPECT_EQ(s.limits_version, config.limits_version);
  EXPECT_EQ(s.last_command_session, stop.activation_session);
  EXPECT_EQ(s.last_command_generation, stop.generation);
  EXPECT_EQ(s.last_command_epoch, stop.epoch);
  EXPECT_EQ(s.last_consumed_sequence, 0U);
  EXPECT_EQ(s.terminal_generation, stop.generation);
  EXPECT_EQ(s.terminal_epoch, stop.epoch);
  EXPECT_EQ(s.terminal_revision, path.sequence);
  EXPECT_TRUE(base.whole_body_active);
  EXPECT_FALSE(base.command_ready);
  ASSERT_TRUE(manage(motion, Slot::WHOLE_BODY, Authority::Request::RELEASE));
  ASSERT_TRUE(until([&] { return !base.whole_body_active && !s.generation && !base.generation; }));
  EXPECT_EQ(s.terminal_generation, stop.generation);
  ASSERT_TRUE(manage(navigation, Slot::BASE, Authority::Request::ACQUIRE));
  ASSERT_TRUE(
    until([&] { return !base.whole_body_active && base.command_ready && base.epoch == s.epoch; }));
  EXPECT_EQ(s.terminal_outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.terminal_first_stop_side, State::SIDE_BOTH);
  EXPECT_EQ(s.outcome, State::OUTCOME_CANCELED);
  EXPECT_EQ(s.timeline_revision, 0U);
  EXPECT_DOUBLE_EQ(out[19], 0.);
  ASSERT_EQ(c.on_deactivate({}), Callback::SUCCESS);
  ASSERT_EQ(c.on_activate({}), Callback::SUCCESS);
  ASSERT_TRUE(until([&] {
    return upper.epoch == arm.epoch + 1 && upper.last_sequence == 0 &&
           s.activation_session != arm.activation_session && !s.generation && !base.generation &&
           !s.command_ready && s.upper_measured_stopped && s.base_measured_stopped;
  }));
  arm.sequence = 99;
  arm.replace_from = client->now() + rclcpp::Duration::from_seconds(.12);
  arm.points[0].positions[0] = out[0];
  upper_pub->publish(arm);
  const auto reactivated = s.state_sequence;
  ASSERT_TRUE(until([&] { return s.state_sequence > reactivated + 40; }));
  EXPECT_EQ(upper.last_sequence, 0U);
  EXPECT_EQ(s.upper_staged_sequence, 0U);
}

TEST_F(WholeBodyRollingControllerTest, UpperTimeoutStopsBothOnSameTick)
{
  activate();
  auto m = message();
  m.upper_final = false;
  ASSERT_EQ(send(m), Base::RESULT_STAGED);
  tick(300);
  ASSERT_EQ(s.upper_phase, State::TRACK);
  ASSERT_EQ(s.base_phase, State::TRACK);
  tick();
  EXPECT_EQ(s.upper_phase, State::STOPPING);
  EXPECT_EQ(s.base_phase, State::STOPPING);
  EXPECT_EQ(s.first_stop_side, State::SIDE_UPPER);
  EXPECT_EQ(s.outcome, State::OUTCOME_PROTECTED);
  ASSERT_EQ(s.timeline_revision, 0U);
  EXPECT_TRUE(ControllerTestPeer::combined(c));
  Whole foreign_stop;
  foreign_stop.activation_session = s.activation_session;
  foreign_stop.generation = s.generation;
  foreign_stop.epoch = s.epoch;
  foreign_stop.sequence = 1;
  foreign_stop.operation = Whole::STOP;
  EXPECT_EQ(ControllerTestPeer::independent(c, foreign_stop, now, false), Base::RESULT_REJECTED);
  tick(700);
  EXPECT_FALSE(ControllerTestPeer::combined(c));
  EXPECT_EQ(s.epoch, 2U);
  EXPECT_EQ(s.upper_phase, State::HOLDING);
  EXPECT_EQ(s.base_phase, State::HOLDING);
  EXPECT_EQ(s.first_stop_side, State::SIDE_UPPER);
  EXPECT_TRUE(s.base_measured_stopped);
}

TEST_F(WholeBodyRollingControllerTest, BaseExhaustionStopsUpperAndFeedbackFaultIsLatched)
{
  activate();
  auto m = message();
  m.base_final = false;
  m.base_track_end_s = .15;
  ASSERT_EQ(send(m), Base::RESULT_STAGED);
  tick(248);
  EXPECT_EQ(s.first_stop_side, State::SIDE_BASE);
  EXPECT_EQ(s.upper_phase, State::STOPPING);
  EXPECT_EQ(s.base_phase, State::STOPPING);
  EXPECT_EQ(s.outcome, State::OUTCOME_PROTECTED);
  in[51] = 300.;
  tick();
  EXPECT_EQ(s.outcome, State::OUTCOME_FAULT);
  EXPECT_FALSE(s.base_measured_stopped);
  in[51] = 0.;
  tick(100);
  EXPECT_FALSE(s.command_ready);
  EXPECT_EQ(s.outcome, State::OUTCOME_FAULT);
}
}  // namespace
}  // namespace ctrl_whole_body_rolling
