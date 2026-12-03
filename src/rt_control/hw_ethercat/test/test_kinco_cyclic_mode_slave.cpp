#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <unistd.h>

#include "pluginlib/class_loader.hpp"
#include "hw_ethercat/kinco_cyclic_mode_slave.hpp"

namespace
{
struct TemporaryProfile
{
  std::array<char, 36> path{};
  TemporaryProfile()
  {
    const std::string pattern = "/tmp/kinco-mode-test-XXXXXX";
    std::copy(pattern.begin(), pattern.end(), path.begin());
    const int descriptor = mkstemp(path.data());
    if (descriptor < 0) {
      throw std::runtime_error("cannot create Kinco test fixture");
    }
    close(descriptor);
  }
  ~TemporaryProfile() { std::filesystem::remove(path.data()); }
};

struct Rig
{
  explicit Rig(
    const std::string & profile = KINCO_FIXTURE, int startup_mode = 9, bool switching = false,
    bool pid_feedback = false)
  : profile_path(profile),
    states(pid_feedback ? 20 : 15, 0.0),
    commands{0.25,
             std::numeric_limits<double>::quiet_NaN(),
             static_cast<double>(startup_mode),
             0x000f,
             0.0,
             0.0}
  {
    parameters = {
      {"slave_config", profile_path},
      {"allow_mock_profile", "true"},
      {"mode_of_operation", std::to_string(startup_mode)},
      {"command_interface/position", "0"},
      {"command_interface/velocity", "1"},
      {"command_interface/mode_of_operation", "2"},
      {"command_interface/control_word", "3"},
      {"state_interface/position", "0"},
      {"state_interface/velocity", "1"},
      {"state_interface/mode_of_operation_display", "2"},
      {"state_interface/status_word", "3"},
      {"state_interface/feedback_age_ms", "4"},
      {"state_interface/mode_switch_ready", "5"},
      {"state_interface/mode_request_ack", "6"},
      {"state_interface/command_fresh", "7"},
      {"state_interface/mode_request_error", "8"},
      {"command_interface/write_sequence", "4"},
      {"command_interface/write_mask", "5"},
      {"state_interface/feedback_sequence", "9"},
      {"state_interface/sent_sequence", "10"},
      {"state_interface/feedback_sequence_at_send", "11"},
      {"state_interface/sent_velocity", "12"},
      {"state_interface/error_word_1", "13"},
      {"state_interface/error_word_2", "14"}};
    if (pid_feedback) {
      pdo.resize(13);
      const std::array<std::string, 5> names{
        "current_actual_raw", "torque_actual_raw", "dc_link_voltage_raw", "internal_limit_active",
        "sent_position"};
      for (size_t i = 0; i < names.size(); ++i) {
        parameters["state_interface/" + names[i]] = std::to_string(15 + i);
      }
    }
    if (switching) {
      // Runtime CSP<->CSV switching is opt-in; the default is the fixed startup mode.
      parameters["mode_switching"] = "true";
    }
  }

  void setup()
  {
    ASSERT_TRUE(slave.setupSlave(parameters, &states, &commands));
    const auto config = YAML::LoadFile(profile_path);
    size_t domain = 0;
    for (const char * direction : {"rpdo", "tpdo"}) {
      for (const auto & pdo : config[direction]) {
        for (const auto & channel : pdo["channels"]) {
          index[channel["index"].as<unsigned int>()] = domain++;
        }
      }
    }
    ASSERT_EQ(domain, pdo.size());
    slave.set_state_is_operational(true);
  }

  void feedback(
    int8_t mode = 9, int32_t position = 350, int32_t velocity = 0, uint16_t status = 0x0027,
    bool complete = true)
  {
    EC_WRITE_U16(bytes(0x6041), status);
    EC_WRITE_S32(bytes(0x6064), position);
    EC_WRITE_S32(bytes(0x606c), velocity);
    EC_WRITE_S8(bytes(0x6061), mode);
    slave.onPdoCycleRead(complete);
    for (size_t current = 4; current < pdo.size(); ++current) {
      slave.processData(current, pdo[current].data());
    }
  }

  void send(bool complete = true)
  {
    slave.onPdoCycleStart(complete);
    for (size_t current = 0; current < 4; ++current) {
      slave.processData(current, pdo[current].data());
    }
    slave.onPdoCycleSent();
  }

  void cycle(
    int8_t mode = 9, int32_t position = 350, int32_t velocity = 0, uint16_t status = 0x0027,
    bool complete = true)
  {
    feedback(mode, position, velocity, status, complete);
    send(complete);
  }

  uint8_t * bytes(unsigned int object) { return pdo.at(index.at(object)).data(); }

  std::string profile_path;
  hw_ethercat::KincoCyclicModeSlave slave;
  std::vector<double> states;
  std::vector<double> commands;
  std::vector<std::array<uint8_t, 8>> pdo{10};
  std::unordered_map<unsigned int, size_t> index;
  std::unordered_map<std::string, std::string> parameters;
};
}  // namespace

TEST(KincoCyclicModeSlave, DiagnosticPdoPreservesRawSignedUnitsAndInvalidatesLostFeedback)
{
  TemporaryProfile profile;
  auto config = YAML::LoadFile(KINCO_FIXTURE);
  config["kinco_cyclic_mode"]["pid_feedback"] = true;
  config["tpdo"].push_back(YAML::Load(R"(
index: 6657
channels:
- {index: 24696, sub_index: 0, type: int16}
- {index: 24695, sub_index: 0, type: int16}
- {index: 24697, sub_index: 0, type: uint32}
)"));
  std::ofstream(profile.path.data()) << config;
  Rig rig(profile.path.data(), 8, false, true);
  rig.setup();
  for (size_t i = 15; i < 20; ++i) {
    EXPECT_TRUE(std::isnan(rig.states[i]));
  }
  EC_WRITE_S16(rig.bytes(0x6078), -32768);
  EC_WRITE_S16(rig.bytes(0x6077), 32767);
  EC_WRITE_U32(rig.bytes(0x6079), 0xffffffffU);
  rig.feedback(8, 350, 0, 0x0827);
  EXPECT_DOUBLE_EQ(rig.states[15], -32768);
  EXPECT_DOUBLE_EQ(rig.states[16], 32767);
  EXPECT_DOUBLE_EQ(rig.states[17], 4294967295.0);
  EXPECT_DOUBLE_EQ(rig.states[18], 1.0);
  EXPECT_TRUE(std::isnan(rig.states[19]));
  // Diagnostics must not advance the motion acknowledgement sequence.
  Rig baseline(KINCO_FIXTURE, 8);
  baseline.setup();
  baseline.feedback(8, 350, 0, 0x0827);
  EXPECT_DOUBLE_EQ(rig.states[9], baseline.states[9]);
  rig.send();
  EXPECT_DOUBLE_EQ(rig.states[19], 0.25);
  rig.feedback(8, 350, 0, 0x0027);
  EXPECT_DOUBLE_EQ(rig.states[18], 0.0);
  EXPECT_DOUBLE_EQ(rig.states[19], 0.25);  // recorder observes previous confirmed write
  rig.send();
  rig.feedback(8, 350, 0, 0x0027, false);
  for (size_t i = 15; i < 20; ++i) {
    EXPECT_TRUE(std::isnan(rig.states[i]));
  }
  rig.cycle(8);
  EXPECT_DOUBLE_EQ(rig.states[15], -32768);
  rig.slave.set_state_is_operational(false);
  for (size_t i = 15; i < 20; ++i) {
    EXPECT_TRUE(std::isnan(rig.states[i]));
  }
}

TEST(KincoCyclicModeSlave, CurrentVoltageOnlyOmitsTorqueAndKeepsOtherStateIndices)
{
  TemporaryProfile profile;
  auto config = YAML::LoadFile(KINCO_FIXTURE);
  config["kinco_cyclic_mode"]["pid_feedback"] = true;
  config["kinco_cyclic_mode"]["pid_torque_feedback"] = false;
  config["tpdo"].push_back(YAML::Load(R"(
index: 6657
channels:
- {index: 24696, sub_index: 0, type: int16}
- {index: 24697, sub_index: 0, type: uint32}
)"));
  std::ofstream(profile.path.data()) << config;
  Rig rig(profile.path.data(), 8, false, true);
  rig.parameters.erase("state_interface/torque_actual_raw");
  rig.parameters["state_interface/dc_link_voltage_raw"] = "16";
  rig.parameters["state_interface/internal_limit_active"] = "17";
  rig.parameters["state_interface/sent_position"] = "18";
  rig.states.resize(19);
  rig.pdo.resize(12);
  rig.setup();
  EC_WRITE_S16(rig.bytes(0x6078), -42);
  EC_WRITE_U32(rig.bytes(0x6079), 48800);
  rig.cycle(8, 350, 0, 0x0827);
  EXPECT_DOUBLE_EQ(rig.states[15], -42);
  EXPECT_DOUBLE_EQ(rig.states[16], 48800);
  EXPECT_DOUBLE_EQ(rig.states[17], 1);
  EXPECT_DOUBLE_EQ(rig.states[18], 0.25);
  EXPECT_DOUBLE_EQ(rig.states[0], 0.25);
  rig.slave.set_state_is_operational(false);
  for (size_t i = 15; i < 19; ++i) {
    EXPECT_TRUE(std::isnan(rig.states[i]));
  }
  Rig mismatched(profile.path.data(), 8, false, true);
  EXPECT_FALSE(
    mismatched.slave.setupSlave(mismatched.parameters, &mismatched.states, &mismatched.commands));
}

TEST(KincoCyclicModeSlave, DiagnosticPdoRejectsMismatchedLayoutAndBindings)
{
  TemporaryProfile profile;
  auto config = YAML::LoadFile(KINCO_FIXTURE);
  config["kinco_cyclic_mode"]["pid_feedback"] = true;
  std::ofstream(profile.path.data()) << config;
  Rig missing(profile.path.data(), 9, false, true);
  EXPECT_FALSE(missing.slave.setupSlave(missing.parameters, &missing.states, &missing.commands));
  config["tpdo"].push_back(YAML::Load(R"(
index: 6657
channels:
- {index: 24696, sub_index: 0, type: int16}
- {index: 24695, sub_index: 0, type: int16}
- {index: 24697, sub_index: 0, type: uint32}
)"));
  std::ofstream(profile.path.data()) << config;
  Rig alias(profile.path.data(), 9, false, true);
  alias.parameters["state_interface/current_actual_raw"] = "0";
  EXPECT_FALSE(alias.slave.setupSlave(alias.parameters, &alias.states, &alias.commands));
  config["tpdo"][1]["channels"][0]["type"] = "uint16";
  std::ofstream(profile.path.data()) << config;
  Rig wrong_type(profile.path.data(), 9, false, true);
  EXPECT_FALSE(
    wrong_type.slave.setupSlave(wrong_type.parameters, &wrong_type.states, &wrong_type.commands));
  Rig unselected(KINCO_FIXTURE, 9, false, true);
  EXPECT_FALSE(
    unselected.slave.setupSlave(unselected.parameters, &unselected.states, &unselected.commands));
}

TEST(KincoCyclicModeSlave, StartupSeedsActualRawPositionInCsvBeforeReportingInitialized)
{
  Rig rig;
  rig.setup();
  EXPECT_FALSE(rig.slave.initialized());
  rig.cycle();
  EXPECT_TRUE(rig.slave.initialized());
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0x0007);
  EXPECT_NEAR(rig.states[0], 0.25, 1e-12);
  EXPECT_DOUBLE_EQ(rig.states[1], 0.0);
  EXPECT_TRUE(std::isnan(rig.commands[1]));

  rig.commands[1] = 1.5;
  rig.cycle();
  EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0x000f);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 150);
  EXPECT_DOUBLE_EQ(rig.states[6], 1.0);
  EXPECT_DOUBLE_EQ(rig.states[7], 1.0);
}

TEST(KincoCyclicModeSlave, ErrorWordsAreExportedEveryCycle)
{
  Rig rig;
  rig.setup();
  EC_WRITE_U16(rig.bytes(0x2601), 0x0011);
  EC_WRITE_U16(rig.bytes(0x2602), 0x8000);
  rig.cycle();
  EXPECT_DOUBLE_EQ(rig.states[13], 0x0011);
  EXPECT_DOUBLE_EQ(rig.states[14], 0x8000);
  EC_WRITE_U16(rig.bytes(0x2601), 0);
  EC_WRITE_U16(rig.bytes(0x2602), 0);
  rig.cycle();
  EXPECT_DOUBLE_EQ(rig.states[13], 0.0);
  EXPECT_DOUBLE_EQ(rig.states[14], 0.0);
}

TEST(KincoCyclicModeSlave, DisabledModeZeroWritesStartupModeUntilEnabledReadbackConfirms)
{
  Rig rig;
  rig.setup();
  // Kinco reports 0x6061=0 while switch-on disabled; the startup mode goes out with the seed.
  rig.cycle(0, 350, 0, 0x0040);
  EXPECT_TRUE(rig.slave.initialized());
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  // Enabled but not yet confirmed: zero velocity in the startup mode, no error latch.
  rig.commands[1] = 1.5;
  rig.cycle(0, 350, 0, 0x0027);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  // Confirmed CSV still requires a fresh velocity command before motion.
  rig.cycle(9, 350, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  rig.commands[1] = 1.5;
  rig.cycle(9, 350, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 150);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
}

TEST(KincoCyclicModeSlave, CspHoldsWithoutProducerAndChecksFirstTakeover)
{
  Rig rig("" KINCO_FIXTURE, 8);
  rig.commands[0] = std::numeric_limits<double>::quiet_NaN();
  rig.setup();
  rig.cycle(8, 350, 0, 0x0040);  // disabled: seed and latch the hold
  rig.cycle(8, 352, 0, 0x0027);  // enabled, no producer yet
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  rig.cycle(8, 352, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  // A target 0.05 rad (50 counts) away from the hold is rejected and latched.
  rig.commands[0] = 0.30;
  rig.cycle(8, 352, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);
}

TEST(KincoCyclicModeSlave, CspTakeoverWithinToleranceThenFollowsController)
{
  Rig rig("" KINCO_FIXTURE, 8);
  rig.commands[0] = std::numeric_limits<double>::quiet_NaN();
  rig.setup();
  rig.cycle(8, 350, 0, 0x0040);
  rig.cycle(8, 350, 0, 0x0027);
  rig.commands[0] = 0.255;  // 355 counts, within 0.01 rad of the hold
  rig.cycle(8, 350, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 355);
  rig.commands[0] = 0.4;  // owned: normal tracking, no takeover window
  rig.cycle(8, 355, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 500);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
}

TEST(KincoCyclicModeSlave, CsvToCspRequiresStationaryExactPreseedSentBeforeModeRequest)
{
  Rig rig(KINCO_FIXTURE, 9, true);
  rig.setup();
  rig.cycle();
  rig.commands[0] = 0.25;
  rig.commands[1] = 0.0;
  rig.commands[2] = 8.0;

  rig.cycle(9, 350, 3);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[5], 0.0);

  rig.cycle(9, 350, 0);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[5], 1.0);

  rig.cycle(9, 350, 0);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 8);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[6], 0.0);

  rig.cycle(9, 351, 0);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 8);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(rig.states[6], 0.0);

  rig.cycle(8, 351, 0);
  EXPECT_DOUBLE_EQ(rig.states[6], 1.0);
  rig.commands[0] = 0.35;
  rig.cycle(8, 350, 0);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 450);
  EXPECT_DOUBLE_EQ(rig.states[7], 1.0);
}

TEST(KincoCyclicModeSlave, CspToCsvSendsZeroDiscardsStaleAndRequiresPostAckCommand)
{
  Rig rig(KINCO_FIXTURE, 8, true);
  rig.setup();
  rig.cycle(8);
  rig.commands[0] = 0.30;
  rig.commands[1] = 2.0;
  rig.commands[2] = 9.0;

  rig.cycle(8);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_TRUE(std::isnan(rig.commands[1]));
  EXPECT_DOUBLE_EQ(rig.states[6], 0.0);

  rig.commands[1] = 3.0;
  rig.cycle(8);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_TRUE(std::isnan(rig.commands[1]));

  rig.commands[1] = 3.0;
  rig.cycle(9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_TRUE(std::isnan(rig.commands[1]));
  EXPECT_DOUBLE_EQ(rig.states[6], 1.0);
  EXPECT_DOUBLE_EQ(rig.states[7], 0.0);

  rig.commands[1] = 3.0;
  rig.cycle(9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_TRUE(std::isnan(rig.commands[1]));
  rig.commands[1] = -1.5;
  rig.cycle(9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), -150);
  EXPECT_DOUBLE_EQ(rig.states[7], 1.0);
}

TEST(KincoCyclicModeSlave, DisabledSwitchingAxisReturnsToTheStartupMode)
{
  Rig rig(KINCO_FIXTURE, 9, true);
  rig.setup();
  rig.cycle(9);
  // Running in CSP after a handoff, then the drive is disabled while CSP is still requested.
  rig.commands[2] = 8.0;
  rig.cycle(8, 350, 0, 0x0040);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  // The next enable starts from the startup mode with no producer.
  rig.commands[2] = std::numeric_limits<double>::quiet_NaN();
  rig.cycle(9, 360, 0, 0x0040);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 360);
}

TEST(KincoCyclicModeSlave, DisabledAxisDiscardsTheLastPositionTarget)
{
  Rig rig(KINCO_FIXTURE, 8);
  rig.setup();
  rig.cycle(8);
  rig.commands[0] = 0.25;
  rig.cycle(8);
  // Disabled: the target the previous controller left behind is not a producer any more.
  rig.cycle(0, 350, 0, 0x0040);
  EXPECT_TRUE(std::isnan(rig.commands[0]));
  // The drive drifts while disabled; the enable holds there and does not latch an error.
  rig.cycle(0, 400, 0, 0x0040);
  rig.cycle(0, 400, 0, 0x0027);
  rig.cycle(8, 400, 0, 0x0027);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 400);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
}

TEST(KincoCyclicModeSlave, RejectsInvalidModesCommandsAndOutOfRangeValues)
{
  Rig switching(KINCO_FIXTURE, 9, true);
  switching.setup();
  switching.cycle();
  switching.commands[2] = 7.0;
  switching.commands[1] = 1.0;
  switching.cycle();
  EXPECT_EQ(EC_READ_S8(switching.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(switching.bytes(0x60ff)), 0);
  EXPECT_DOUBLE_EQ(switching.states[8], 1.0);

  Rig rig;
  rig.setup();
  rig.cycle();

  rig.commands[2] = 9.0;
  rig.commands[1] = 4.01;
  rig.cycle();
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  rig.commands[1] = std::numeric_limits<double>::quiet_NaN();
  rig.commands[3] = std::numeric_limits<double>::infinity();
  rig.cycle();
  EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0);

  Rig csp(KINCO_FIXTURE, 8);
  csp.setup();
  csp.cycle(8);
  csp.commands[0] = 2.01;
  csp.cycle(8);
  EXPECT_EQ(EC_READ_S32(csp.bytes(0x607a)), 350);
  EXPECT_DOUBLE_EQ(csp.states[8], 1.0);
}

TEST(KincoCyclicModeSlave, IncompleteDataAndLifecycleLossClearReadinessAndOutputs)
{
  Rig rig;
  rig.setup();
  rig.cycle();
  rig.commands[1] = 1.0;
  rig.cycle();
  ASSERT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 100);

  // Up to five consecutive lost cycles repeat the last outputs (field 2026-10-18: single
  // frames are lost while power stages switch on); the drive stays enabled.
  for (int lost = 0; lost < 5; ++lost) {
    rig.cycle(9, 350, 0, 0x0027, false);
    EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 100);
    EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0x000f);
    EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  }
  rig.cycle();
  EXPECT_TRUE(rig.slave.initialized());
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 100);

  // The sixth consecutive lost cycle ends the handoff strictly.
  for (int lost = 0; lost < 5; ++lost) {
    rig.cycle(9, 350, 0, 0x0027, false);
  }
  rig.cycle(9, 350, 0, 0x0027, false);
  EXPECT_FALSE(rig.slave.initialized());
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0);
  EXPECT_TRUE(std::isinf(rig.states[4]));
  EXPECT_DOUBLE_EQ(rig.states[5], 0.0);
  EXPECT_DOUBLE_EQ(rig.states[6], 0.0);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);

  rig.slave.set_state_is_operational(false);
  EXPECT_TRUE(std::isnan(rig.commands[1]));
  rig.slave.set_state_is_operational(true);
  rig.cycle();
  EXPECT_TRUE(rig.slave.initialized());
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
}

TEST(KincoCyclicModeSlave, ChannelOrderingDoesNotChangeSameCycleModeAndPositionOutput)
{
  auto config = YAML::LoadFile(KINCO_FIXTURE);
  auto reversed = [](const YAML::Node & channels) {
    YAML::Node result(YAML::NodeType::Sequence);
    for (size_t index = channels.size(); index > 0; --index) {
      result.push_back(YAML::Clone(channels[index - 1]));
    }
    return result;
  };
  config["rpdo"][0]["channels"] = reversed(config["rpdo"][0]["channels"]);
  config["tpdo"][0]["channels"] = reversed(config["tpdo"][0]["channels"]);
  TemporaryProfile file;
  std::ofstream(file.path.data()) << config;
  Rig rig(file.path.data(), 9, true);
  rig.setup();
  rig.cycle();
  rig.commands[0] = 0.25;
  rig.commands[2] = 8.0;
  rig.cycle();
  rig.cycle();
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 8);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
}

TEST(KincoCyclicModeSlave, DelayedReadbackExpiresExplicitModeTimeoutAndLatchesSafeOutput)
{
  auto config = YAML::LoadFile(KINCO_FIXTURE);
  config["kinco_cyclic_mode"]["mode_ack_timeout_seconds"] = 0.001;
  TemporaryProfile file;
  std::ofstream(file.path.data()) << config;
  Rig rig(file.path.data(), 9, true);
  rig.setup();
  rig.cycle();
  rig.commands[0] = 0.25;
  rig.commands[2] = 8.0;
  rig.cycle();
  rig.cycle();
  ASSERT_EQ(EC_READ_S8(rig.bytes(0x6060)), 8);
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  rig.cycle(9);
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_DOUBLE_EQ(rig.states[6], 0.0);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);

  rig.commands[2] = 9.0;
  rig.commands[1] = 1.0;
  rig.cycle(9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 0);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);
}

TEST(KincoCyclicModeSlave, FixedModeIgnoresTheModeCommand)
{
  Rig rig;
  rig.setup();
  rig.cycle();
  // No producer of the mode command (NaN) and an explicit different mode are both ignored.
  rig.commands[2] = std::numeric_limits<double>::quiet_NaN();
  rig.commands[1] = 1.0;
  rig.cycle();
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 100);
  rig.commands[2] = 8.0;
  rig.cycle();
  EXPECT_EQ(EC_READ_S8(rig.bytes(0x6060)), 9);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x60ff)), 100);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
}

TEST(KincoCyclicModeSlave, EnabledAxisNeverFollowsTheMeasurementAfterAnError)
{
  Rig rig(KINCO_FIXTURE, 8);
  rig.commands[0] = std::numeric_limits<double>::quiet_NaN();
  rig.setup();
  rig.cycle(8, 350, 0, 0x0040);
  rig.cycle(8, 350, 0, 0x0027);
  rig.commands[0] = 0.30;  // 50 counts from the measurement: takeover rejected
  rig.cycle(8, 350, 0, 0x0027);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);
  // The axis is pushed: the target stays the latched hold and operation is inhibited.
  for (int32_t pushed : {360, 375, 400}) {
    rig.cycle(8, pushed, 0, 0x0027);
    EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
    EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0x0007);
  }
}

TEST(KincoCyclicModeSlave, DriftBeforeTakeoverLatchesAndClearsOnlyAfterDisable)
{
  Rig rig(KINCO_FIXTURE, 8);
  rig.commands[0] = std::numeric_limits<double>::quiet_NaN();
  rig.setup();
  rig.cycle(8, 350, 0, 0x0040);
  rig.cycle(8, 350, 0, 0x0027);
  // No producer yet, but the axis moved 20 counts (> 0.01 rad) from the enable hold.
  rig.cycle(8, 370, 0, 0x0027);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 350);
  EXPECT_EQ(EC_READ_U16(rig.bytes(0x6040)), 0x0007);
  // Disabled while enable is still requested: the error stays latched.
  rig.cycle(8, 370, 0, 0x0040);
  EXPECT_DOUBLE_EQ(rig.states[8], 1.0);
  // Enable no longer requested and the drive disabled: clean again, hold re-latched.
  rig.commands[3] = 0x0000;
  rig.cycle(8, 370, 0, 0x0040);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 370);
}

TEST(KincoCyclicModeSlave, FirstCommandIsCheckedAgainstTheMeasurementNotTheHold)
{
  Rig rig(KINCO_FIXTURE, 8);
  rig.commands[0] = std::numeric_limits<double>::quiet_NaN();
  rig.setup();
  rig.cycle(8, 350, 0, 0x0040);
  rig.cycle(8, 358, 0, 0x0027);  // settled 8 counts from the hold, within tolerance
  rig.commands[0] = 0.266;       // raw 366: 8 counts from the measurement, 16 from the hold
  rig.cycle(8, 358, 0, 0x0027);
  EXPECT_DOUBLE_EQ(rig.states[8], 0.0);
  EXPECT_EQ(EC_READ_S32(rig.bytes(0x607a)), 366);
}

TEST(KincoCyclicModeSlave, MockProfileRequiresExplicitOptInAndMalformedProfilesFailClosed)
{
  Rig rig;
  rig.parameters.erase("allow_mock_profile");
  EXPECT_FALSE(rig.slave.setupSlave(rig.parameters, &rig.states, &rig.commands));

  const auto original = YAML::LoadFile(KINCO_FIXTURE);
  const std::vector<std::function<void(YAML::Node)>> mutations{
    [](auto config) { config["kinco_cyclic_mode"]["verified"] = false; },
    [](auto config) { config["use_slave_pdo_defaults"] = false; },
    [](auto config) { config["kinco_cyclic_mode"]["stationary_velocity"] = 5.0; },
    [](auto config) { config["kinco_cyclic_mode"]["feedback_timeout_seconds"] = 0.0; },
    [](auto config) { config["rpdo"][0]["channels"][0]["command_interface"] = "control_word"; },
    [](auto config) { config["rpdo"][0]["channels"][3]["type"] = "uint8"; },
    [](auto config) { config["tpdo"][0]["channels"].remove(3); },
    [](auto config) {
      config["sdo"] = YAML::Load("[{index: 0x6060, sub_index: 0, type: int8, value: 8}]");
    }};
  for (const auto & mutate : mutations) {
    auto config = YAML::Clone(original);
    mutate(config);
    TemporaryProfile file;
    std::ofstream(file.path.data()) << config;
    Rig candidate(file.path.data());
    EXPECT_FALSE(
      candidate.slave.setupSlave(candidate.parameters, &candidate.states, &candidate.commands));
  }
}

TEST(KincoCyclicModePlugin, LoadsIndependentInstancesFromRegistry)
{
  pluginlib::ClassLoader<ethercat_interface::EcSlave> loader(
    "ethercat_interface", "ethercat_interface::EcSlave");
  const auto first = loader.createSharedInstance("hw_ethercat/KincoCyclicModeSlave");
  const auto second = loader.createSharedInstance("hw_ethercat/KincoCyclicModeSlave");
  ASSERT_TRUE(first);
  ASSERT_TRUE(second);
  EXPECT_NE(first.get(), second.get());
}
