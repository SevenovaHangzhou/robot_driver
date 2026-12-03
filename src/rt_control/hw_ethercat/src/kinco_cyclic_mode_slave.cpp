#include "hw_ethercat/kinco_cyclic_mode_slave.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

#include "hw_semantic_components/cia402_state.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace hw_ethercat
{
namespace
{
bool exact_integer(double value, double maximum) noexcept
{
  return std::isfinite(value) && value >= 0.0 && value <= maximum && std::floor(value) == value;
}

bool finite_positive(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool valid_raw(double value) noexcept
{
  return std::isfinite(value) &&
         value >= static_cast<double>(std::numeric_limits<int32_t>::min()) &&
         value <= static_cast<double>(std::numeric_limits<int32_t>::max());
}
}  // namespace

bool KincoCyclicModeSlave::setupSlave(
  std::unordered_map<std::string, std::string> parameters, std::vector<double> * states,
  std::vector<double> * commands)
{
  if (!states || !commands || startup_mode_ != 0) {
    return false;
  }
  try {
    const auto config = YAML::LoadFile(parameters.at("slave_config"));
    const auto kinco = config["kinco_cyclic_mode"];
    if (!kinco || !kinco["verified"].as<bool>() || !config["use_slave_pdo_defaults"].as<bool>()) {
      return false;
    }
    const bool mock_only = kinco["mock_only"].as<bool>();
    const bool allow_mock =
      parameters.count("allow_mock_profile") != 0 && parameters.at("allow_mock_profile") == "true";
    if (mock_only && !allow_mock) {
      return false;
    }

    position_counts_per_unit_ = kinco["position_counts_per_unit"].as<double>();
    velocity_counts_per_unit_ = kinco["velocity_counts_per_unit"].as<double>();
    position_offset_counts_ = kinco["position_offset_counts"].as<double>();
    min_position_ = kinco["min_position"].as<double>();
    max_position_ = kinco["max_position"].as<double>();
    max_abs_velocity_ = kinco["max_abs_velocity"].as<double>();
    stationary_velocity_ = kinco["stationary_velocity"].as<double>();
    feedback_timeout_seconds_ = kinco["feedback_timeout_seconds"].as<double>();
    mode_ack_timeout_seconds_ = kinco["mode_ack_timeout_seconds"].as<double>();
    takeover_tolerance_ = kinco["takeover_tolerance"].as<double>();
    if (
      !finite_positive(std::abs(position_counts_per_unit_)) ||
      !finite_positive(std::abs(velocity_counts_per_unit_)) ||
      !std::isfinite(position_offset_counts_) || !std::isfinite(min_position_) ||
      !std::isfinite(max_position_) || min_position_ >= max_position_ ||
      !finite_positive(max_abs_velocity_) || !finite_positive(stationary_velocity_) ||
      stationary_velocity_ > max_abs_velocity_ || !finite_positive(feedback_timeout_seconds_) ||
      !finite_positive(mode_ack_timeout_seconds_) || !finite_positive(takeover_tolerance_)) {
      return false;
    }
    const double raw_min = min_position_ * position_counts_per_unit_ + position_offset_counts_;
    const double raw_max = max_position_ * position_counts_per_unit_ + position_offset_counts_;
    if (
      !valid_raw(raw_min) || !valid_raw(raw_max) ||
      !valid_raw(max_abs_velocity_ * std::abs(velocity_counts_per_unit_))) {
      return false;
    }

    size_t consumed = 0;
    const std::string startup_text = parameters.at("mode_of_operation");
    const int startup = std::stoi(startup_text, &consumed);
    if (consumed != startup_text.size() || (startup != kCsp && startup != kCsv)) {
      return false;
    }
    startup_mode_ = static_cast<int8_t>(startup);
    // Fixed mode (default, like the fixed-mode plugin): the axis always runs its startup mode
    // and the mode command is ignored. Runtime CSP<->CSV switching needs mode_switching=true.
    const auto switching = parameters.find("mode_switching");
    if (
      switching != parameters.end() && switching->second != "true" &&
      switching->second != "false") {
      return false;
    }
    mode_switching_ = switching != parameters.end() && switching->second == "true";

    const std::array<std::string, kCommandCount> command_names{
      "position", "velocity", "mode_of_operation", "control_word", "write_sequence", "write_mask"};
    const std::array<std::string, kStateCount> state_names{
      "position",          "velocity",        "mode_of_operation_display",
      "status_word",       "feedback_age_ms", "mode_switch_ready",
      "mode_request_ack",  "command_fresh",   "mode_request_error",
      "feedback_sequence", "sent_sequence",   "feedback_sequence_at_send",
      "sent_velocity",     "error_word_1",    "error_word_2"};
    auto bind = [&parameters](
                  const auto & names, auto & indices, const char * prefix, size_t size) {
      std::set<size_t> used;
      for (size_t index = 0; index < names.size(); ++index) {
        const std::string text = parameters.at(std::string(prefix) + names[index]);
        size_t parsed = 0;
        const size_t value = std::stoul(text, &parsed);
        if (parsed != text.size() || value >= size || !used.insert(value).second) {
          throw std::invalid_argument("invalid Kinco interface index");
        }
        indices[index] = value;
      }
    };
    bind(command_names, commands_, "command_interface/", commands->size());
    bind(state_names, states_, "state_interface/", states->size());
    pid_feedback_ = kinco["pid_feedback"] && kinco["pid_feedback"].as<bool>();
    const std::array<std::string, kPidStateCount> pid_names{
      "current_actual_raw", "torque_actual_raw", "dc_link_voltage_raw", "internal_limit_active",
      "sent_position"};
    pid_torque_feedback_ = !kinco["pid_torque_feedback"] || kinco["pid_torque_feedback"].as<bool>();
    if (pid_feedback_) {
      std::set<size_t> all(states_.begin(), states_.end());
      for (size_t i = 0; i < pid_names.size(); ++i) {
        const auto key = "state_interface/" + pid_names[i];
        if (i == kTorqueActualRaw && !pid_torque_feedback_) {
          if (parameters.count(key) != 0) {
            throw std::invalid_argument("torque interface without torque PDO");
          }
          continue;
        }
        size_t parsed = 0;
        const auto text = parameters.at(key);
        const auto index = std::stoul(text, &parsed);
        if (parsed != text.size() || index >= states->size() || !all.insert(index).second) {
          throw std::invalid_argument("invalid or overlapping Kinco PID interface index");
        }
        pid_states_[i] = index;
      }
    } else {
      for (const auto & name : pid_names) {
        if (parameters.count("state_interface/" + name) != 0) {
          throw std::invalid_argument("PID interface without diagnostic PDO");
        }
      }
    }

    const std::map<unsigned int, std::string> outputs{
      {0x6040, "uint16"}, {0x607a, "int32"}, {0x60ff, "int32"}, {0x6060, "int8"}};
    const std::map<unsigned int, std::string> inputs{{0x6041, "uint16"}, {0x6064, "int32"},
                                                     {0x606c, "int32"},  {0x6061, "int8"},
                                                     {0x2601, "uint16"}, {0x2602, "uint16"}};
    auto validate_pdo = [](const YAML::Node & pdo, const auto & expected, unsigned int mapping) {
      if (pdo["index"].as<unsigned int>() != mapping) {
        return false;
      }
      const auto channels = pdo["channels"];
      if (!channels.IsSequence() || channels.size() != expected.size()) {
        return false;
      }
      std::set<unsigned int> found;
      for (const auto & channel : channels) {
        const auto object = channel["index"].as<unsigned int>();
        if (
          expected.count(object) != 1 || !found.insert(object).second ||
          channel["sub_index"].as<unsigned int>() != 0 ||
          channel["type"].as<std::string>() != expected.at(object) ||
          channel["command_interface"] || channel["state_interface"] || channel["factor"] ||
          channel["offset"] || channel["default"]) {
          return false;
        }
      }
      return found.size() == expected.size();
    };
    const auto rpdo = config["rpdo"], tpdo = config["tpdo"];
    std::map<unsigned int, std::string> pid_inputs{
      {0x6078, "int16"}, {0x6077, "int16"}, {0x6079, "uint32"}};
    if (!pid_torque_feedback_) {
      pid_inputs.erase(0x6077);
    }
    if (
      !rpdo.IsSequence() || rpdo.size() != 1 || !tpdo.IsSequence() ||
      tpdo.size() != (pid_feedback_ ? 2U : 1U) || !validate_pdo(rpdo[0], outputs, 0x1600) ||
      !validate_pdo(tpdo[0], inputs, 0x1a00) ||
      (pid_feedback_ && !validate_pdo(tpdo[1], pid_inputs, 0x1a01))) {
      return false;
    }
    if (config["sdo"]) {
      for (const auto & sdo : config["sdo"]) {
        if (sdo["index"].as<unsigned int>() == 0x6060U) {
          return false;
        }
      }
    }
    if (!GenericEcSlave::setupSlave(parameters, states, commands)) {
      return false;
    }
    for (const size_t index : states_) {
      (*states)[index] = std::numeric_limits<double>::quiet_NaN();
    }
    invalidate_pid_feedback();
    set_state(kFeedbackAge, std::numeric_limits<double>::infinity());
    set_state(kModeSwitchReady, 0.0);
    set_state(kModeRequestAck, 0.0);
    set_state(kCommandFresh, 0.0);
    set_state(kModeRequestError, 0.0);
    set_state(kFeedbackSequence, 0.0);
    set_state(kSentSequence, 0.0);
    set_state(kFeedbackSequenceAtSend, 0.0);
    set_state(kSentVelocity, std::numeric_limits<double>::quiet_NaN());
    invalidate_velocity_command();
    return true;
  } catch (const std::exception & error) {
    std::cerr << "Kinco cyclic-mode configuration rejected: " << error.what() << '\n';
    startup_mode_ = 0;
    return false;
  }
}

void KincoCyclicModeSlave::processData(size_t index, uint8_t * address)
{
  auto & channel = pdo_channels_info_[domain_map_[index]];
  if (channel.pdo_type == ethercat_interface::RPDO) {
    switch (channel.index) {
      case 0x6040:
        EC_WRITE_U16(address, output_control_word_);
        written_outputs_ |= 0x01U;
        break;
      case 0x607a:
        EC_WRITE_S32(address, output_position_raw_);
        written_outputs_ |= 0x02U;
        break;
      case 0x60ff:
        EC_WRITE_S32(address, output_velocity_raw_);
        written_outputs_ |= 0x04U;
        break;
      case 0x6060:
        EC_WRITE_S8(address, output_mode_);
        written_outputs_ |= 0x08U;
        break;
      default:
        break;
    }
    return;
  }
  if (!cycle_complete_) {
    return;
  }
  switch (channel.index) {
    case 0x6041:
      status_word_ = EC_READ_U16(address);
      have_status_ = true;
      set_state(kStatusWord, status_word_);
      set_pid_state(kInternalLimitActive, (status_word_ & 0x0800U) != 0 ? 1.0 : 0.0);
      break;
    case 0x6064:
      actual_position_raw_ = EC_READ_S32(address);
      have_position_ = true;
      set_state(
        kActualPosition, (static_cast<double>(actual_position_raw_) - position_offset_counts_) /
                           position_counts_per_unit_);
      break;
    case 0x606c:
      actual_velocity_raw_ = EC_READ_S32(address);
      have_velocity_ = true;
      set_state(kActualVelocity, actual_velocity_raw_ / velocity_counts_per_unit_);
      break;
    case 0x6061:
      mode_display_ = EC_READ_S8(address);
      have_mode_ = true;
      set_state(kModeDisplay, mode_display_);
      break;
    case 0x6078:
      set_pid_state(kCurrentActualRaw, EC_READ_S16(address));
      return;
    case 0x6077:
      set_pid_state(kTorqueActualRaw, EC_READ_S16(address));
      return;
    case 0x6079:
      set_pid_state(kDcLinkVoltageRaw, EC_READ_U32(address));
      return;
    case 0x2601:
      set_state(kErrorWord1, EC_READ_U16(address));
      break;
    case 0x2602:
      set_state(kErrorWord2, EC_READ_U16(address));
      break;
    default:
      break;
  }
  if (have_position_ && have_velocity_ && have_status_ && have_mode_) {
    if (feedback_sequence_ >= 9007199254740991ULL) {
      clear_handoff(true);
      return;
    }
    set_state(kFeedbackSequence, static_cast<double>(++feedback_sequence_));
  }
}

void KincoCyclicModeSlave::onPdoCycleRead(bool complete)
{
  have_position_ = have_velocity_ = have_status_ = have_mode_ = false;
  // Keep the last confirmed sent target during valid reads; the recorder runs before write.
  for (size_t index = 0; index < kSentPosition; ++index) {
    set_pid_state(static_cast<PidState>(index), std::numeric_limits<double>::quiet_NaN());
  }
  if (!complete) {
    invalidate_pid_feedback();
  }
  read_hook_seen_ = true;
  cycle_complete_ = complete;
  if (complete) {
    last_complete_feedback_ = std::chrono::steady_clock::now();
    set_state(kFeedbackAge, 0.0);
    incomplete_cycles_ = 0U;
  } else {
    // Field 2026-10-18: single frames are corrupted/unmatched while power stages switch on.
    // Up to kMaxRideThroughCycles consecutive lost cycles repeat the last outputs (the drive
    // watchdog is 100 ms); beyond that the handoff ends strictly, as in the fixed-mode plugin.
    if (incomplete_cycles_ < 255U) {
      ++incomplete_cycles_;
    }
    if (!startup_seed_sent_ || incomplete_cycles_ > kMaxRideThroughCycles) {
      startup_seed_sent_ = false;
      clear_handoff(true);
    }
    set_state(kFeedbackAge, std::numeric_limits<double>::infinity());
  }
}

void KincoCyclicModeSlave::onPdoCycleStart(bool complete)
{
  const auto now = std::chrono::steady_clock::now();
  cycle_complete_ = complete;
  if (complete && !read_hook_seen_) {
    last_complete_feedback_ = now;
  }
  written_outputs_ = 0U;
  const double sequence = (*command_interface_ptr_)[commands_[kWriteSequence]];
  const double mask = (*command_interface_ptr_)[commands_[kWriteMask]];
  pending_valid_ = exact_integer(sequence, 9007199254740991.0) && sequence > 0 &&
                   exact_integer(mask, 7.0) && mask > 0;
  pending_sequence_ = pending_valid_ ? static_cast<uint64_t>(sequence) : 0;
  pending_mask_ = pending_valid_ ? static_cast<uint8_t>(mask) : 0;
  pending_mode_ = requested_mode();
  if ((pending_mask_ & 1U) != 0) {
    pending_valid_ = valid_velocity_command(pending_velocity_) && pending_valid_;
  }
  if ((pending_mask_ & 2U) != 0) {
    pending_valid_ = valid_position_command(pending_position_) && pending_valid_;
  }
  if ((pending_mask_ & 4U) != 0) {
    pending_valid_ = pending_mode_ != 0 && pending_valid_;
  }
  const uint16_t requested_word = requested_control_word();
  const bool ride_through = !complete && is_operational_ && startup_seed_sent_ &&
                            incomplete_cycles_ <= kMaxRideThroughCycles;
  output_control_word_ = (complete || ride_through) && is_operational_ ? requested_word : 0U;
  if (!startup_seed_sent_ && (output_control_word_ & 0x008fU) == 0x000fU) {
    output_control_word_ = 0x0007U;
  }
  // Never fall back to the live actual position: it jitters, and a target that follows it
  // lets an enabled CSP axis drift. Every path sends the latched hold unless a branch below
  // takes one deliberate reading (seed, disabled, CSV->CSP stationary seed) or a command.
  output_position_raw_ =
    hold_known_ ? hold_position_raw_ : (have_position_ ? actual_position_raw_ : 0);
  output_velocity_raw_ = 0;
  output_mode_ =
    have_mode_ && (mode_display_ == kCsp || mode_display_ == kCsv) ? mode_display_ : startup_mode_;
  set_state(kModeSwitchReady, 0.0);
  set_state(kModeRequestAck, 0.0);
  set_state(kCommandFresh, 0.0);

  if (!complete) {
    if (ride_through) {
      // Repeat the last outputs; the position output above is already the hold.
      output_velocity_raw_ = last_sent_velocity_raw_;
      output_mode_ = last_sent_mode_;
      return;
    }
    startup_seed_sent_ = false;
    clear_handoff(true);
    return;
  }
  if (!is_operational_ || !have_position_ || !have_velocity_ || !have_status_ || !have_mode_) {
    startup_seed_sent_ = false;
    clear_handoff(false);
    return;
  }
  // Mode 0 is the drive's display before enable; the startup mode is written with the enable.
  const bool startup_mode_pending = mode_display_ == 0;
  if (
    !feedback_fresh(now) ||
    (!startup_mode_pending && mode_display_ != kCsp && mode_display_ != kCsv)) {
    startup_seed_sent_ = false;
    clear_handoff(true);
    return;
  }
  set_state(
    kFeedbackAge, std::chrono::duration<double, std::milli>(now - last_complete_feedback_).count());

  if (!startup_seed_sent_) {
    output_position_raw_ = actual_position_raw_;
    output_velocity_raw_ = 0;
    output_mode_ = startup_mode_pending ? startup_mode_ : mode_display_;
    hold_position_raw_ = actual_position_raw_;
    hold_known_ = true;
    position_owned_ = false;
    startup_seed_pending_ = true;
    invalidate_velocity_command();
    return;
  }

  const bool enable_requested = (requested_control_word() & 0x008FU) == 0x000FU;
  if (!operation_enabled()) {
    // While disabled the hold tracks the drive, so the enable latches the last disabled
    // reading. As in the fixed-mode plugin, a latched error ends only when the drive is
    // disabled and enable is no longer requested; the next enable starts clean.
    hold_position_raw_ = actual_position_raw_;
    hold_known_ = true;
    output_position_raw_ = hold_position_raw_;
    if (!enable_requested) {
      error_latched_ = false;
    }
  }
  if (error_latched_) {
    // Fixed-mode behaviour: keep the latched hold and inhibit operation (0x0007), so the
    // drive leaves Operation Enabled and the enable manager sees the failure.
    set_state(kModeRequestError, 1.0);
    inhibit_operation();
    return;
  }

  // Fixed mode: always the startup mode. Switching: NaN (no producer) keeps the startup
  // mode; any other value must be CSP or CSV.
  int desired = startup_mode_;
  if (mode_switching_ && !std::isnan((*command_interface_ptr_)[commands_[kMode]])) {
    desired = requested_mode();
  }
  if (desired != kCsp && desired != kCsv) {
    clear_handoff(true);
    return;
  }
  if (!operation_enabled()) {
    // The enable transition starts from the last disabled position; no producer owns it yet.
    // A disabled drive returns to the startup mode, so every enable confirms that fixed mode.
    // A deactivated controller leaves its last position target behind; discard it, so the next
    // producer's first command is checked against the measurement (bench 2026-11-07: a stale
    // trajectory-controller target 0.12 deg off a drifted steering axis latched the next enable).
    hold_position_raw_ = actual_position_raw_;
    output_mode_ = startup_mode_;
    position_owned_ = false;
    (*command_interface_ptr_)[commands_[kPosition]] = std::numeric_limits<double>::quiet_NaN();
    startup_mode_waiting_ = false;
    clear_handoff(false);
    return;
  }
  if (startup_mode_pending) {
    // Enabled but not yet confirmed: keep the seeded hold/zero in the startup mode.
    if (!startup_mode_waiting_) {
      startup_mode_waiting_ = true;
      startup_mode_wait_started_ = now;
    }
    if (
      desired != startup_mode_ ||
      std::chrono::duration<double>(now - startup_mode_wait_started_).count() >
        mode_ack_timeout_seconds_) {
      clear_handoff(true);
      return;
    }
    output_mode_ = startup_mode_;
    output_position_raw_ = hold_position_raw_;
    invalidate_velocity_command();
    return;
  }
  startup_mode_waiting_ = false;
  if (mode_display_ != kCsp) {
    // Leaving CSP ends position ownership; a later CSP takeover is checked again. The hold is
    // not refreshed here: a CSV->CSP switch takes its own stationary seed.
    position_owned_ = false;
  }

  if (mode_request_in_flight_) {
    if (
      desired != mode_request_target_ ||
      std::chrono::duration<double>(now - mode_request_started_).count() >
        mode_ack_timeout_seconds_) {
      clear_handoff(true);
      return;
    }
    output_mode_ = mode_request_target_;
    if (mode_request_target_ == kCsp) {
      output_position_raw_ = csp_seed_raw_;
      set_state(kModeSwitchReady, csp_preseed_sent_ ? 1.0 : 0.0);
      if (mode_display_ == kCsp) {
        // The coordinator supplied the exact stationary seed: it owns CSP from here.
        position_owned_ = true;
        hold_position_raw_ = csp_seed_raw_;
        mode_request_in_flight_ = false;
        csp_preseed_sent_ = false;
        set_state(kModeRequestAck, 1.0);
      }
    } else {
      output_position_raw_ = csv_hold_raw_;
      output_velocity_raw_ = 0;
      invalidate_velocity_command();
      if (mode_display_ == kCsv) {
        csv_zero_pending_ = true;
      }
    }
    return;
  }

  if (desired != mode_display_) {
    if (mode_display_ == kCsv && desired == kCsp) {
      int32_t requested_position = 0;
      const double actual_velocity = actual_velocity_raw_ / velocity_counts_per_unit_;
      if (
        !valid_position_command(requested_position) || requested_position != actual_position_raw_ ||
        std::abs(actual_velocity) > stationary_velocity_) {
        return;
      }
      output_position_raw_ = actual_position_raw_;
      csp_seed_raw_ = actual_position_raw_;
      if (!csp_preseed_sent_) {
        csp_preseed_pending_ = true;
        return;
      }
      set_state(kModeSwitchReady, 1.0);
      output_mode_ = kCsp;
      mode_request_target_ = kCsp;
    } else if (mode_display_ == kCsp && desired == kCsv) {
      if (!valid_position_command(csv_hold_raw_)) {
        clear_handoff(true);
        return;
      }
      output_position_raw_ = csv_hold_raw_;
      output_mode_ = kCsv;
      output_velocity_raw_ = 0;
      invalidate_velocity_command();
      mode_request_target_ = kCsv;
    } else {
      clear_handoff(true);
      return;
    }
    mode_request_in_flight_ = true;
    mode_request_started_ = now;
    return;
  }

  set_state(kModeSwitchReady, 1.0);
  set_state(kModeRequestAck, 1.0);
  if (desired == kCsp) {
    output_position_raw_ = hold_position_raw_;
    // Fixed-mode takeover rule: until a controller owns the axis, the drive must stay within
    // the takeover tolerance of the enable hold, and the first command must lie within the
    // same tolerance of the current measurement.
    const double tolerance_counts = takeover_tolerance_ * std::abs(position_counts_per_unit_);
    if (
      !position_owned_ && std::abs(
                            static_cast<double>(actual_position_raw_) -
                            static_cast<double>(hold_position_raw_)) > tolerance_counts) {
      clear_handoff(true);
      inhibit_operation();
      return;
    }
    const double value = (*command_interface_ptr_)[commands_[kPosition]];
    // NaN before takeover means no producer: keep the latched hold, not an error.
    if (std::isnan(value) && !position_owned_) {
      return;
    }
    int32_t target = 0;
    if (
      !valid_position_command(target) ||
      (!position_owned_ &&
       std::abs(static_cast<double>(target) - static_cast<double>(actual_position_raw_)) >
         tolerance_counts)) {
      clear_handoff(true);
      inhibit_operation();
      return;
    }
    position_owned_ = true;
    hold_position_raw_ = target;
    output_position_raw_ = target;
    set_state(kCommandFresh, 1.0);
    return;
  }

  // The coordinator retains its held position until it observes the CSV acknowledgement.
  // Preserve that command even after mode readback; actual position may have a valid
  // settling residual and must not replace the exact value covered by the sent sequence.
  if (pending_valid_ && (pending_mask_ & 2U) != 0) {
    output_position_raw_ = pending_position_;
  }
  int32_t target_velocity = 0;
  if (csv_post_ack_quarantine_) {
    csv_post_ack_quarantine_ = false;
    invalidate_velocity_command();
    return;
  }
  if (csv_requires_fresh_command_) {
    if (valid_velocity_command(target_velocity)) {
      csv_requires_fresh_command_ = false;
      output_velocity_raw_ = target_velocity;
      set_state(kCommandFresh, 1.0);
    }
  } else if (valid_velocity_command(target_velocity)) {
    output_velocity_raw_ = target_velocity;
    set_state(kCommandFresh, 1.0);
  } else {
    set_state(kModeRequestError, 1.0);
  }
}

void KincoCyclicModeSlave::onPdoCycleSent()
{
  if (written_outputs_ != kAllOutputs || !cycle_complete_ || !is_operational_) {
    return;
  }
  set_state(kSentVelocity, output_velocity_raw_ / velocity_counts_per_unit_);
  set_pid_state(
    kSentPosition, (static_cast<double>(output_position_raw_) - position_offset_counts_) /
                     position_counts_per_unit_);
  last_sent_velocity_raw_ = output_velocity_raw_;
  last_sent_mode_ = output_mode_;
  if (
    pending_valid_ && !error_latched_ && operation_enabled() &&
    pending_sequence_ > sent_sequence_ && feedback_sequence_ != 0 &&
    ((pending_mask_ & 1U) == 0 || pending_velocity_ == output_velocity_raw_) &&
    ((pending_mask_ & 2U) == 0 || pending_position_ == output_position_raw_) &&
    ((pending_mask_ & 4U) == 0 || pending_mode_ == output_mode_)) {
    sent_sequence_ = pending_sequence_;
    set_state(kSentSequence, static_cast<double>(sent_sequence_));
    set_state(kFeedbackSequenceAtSend, static_cast<double>(feedback_sequence_));
  }
  if (startup_seed_pending_ && have_position_ && have_velocity_ && have_mode_) {
    startup_seed_pending_ = false;
    startup_seed_sent_ = true;
    if (mode_display_ == kCsv || (mode_display_ == 0 && startup_mode_ == kCsv)) {
      csv_requires_fresh_command_ = true;
      invalidate_velocity_command();
    }
  }
  if (
    csp_preseed_pending_ && output_position_raw_ == actual_position_raw_ &&
    output_velocity_raw_ == 0 && output_mode_ == kCsv) {
    csp_preseed_pending_ = false;
    csp_preseed_sent_ = true;
    set_state(kModeSwitchReady, 1.0);
  }
  if (csv_zero_pending_ && output_velocity_raw_ == 0 && output_mode_ == kCsv) {
    csv_zero_pending_ = false;
    mode_request_in_flight_ = false;
    csv_requires_fresh_command_ = true;
    csv_post_ack_quarantine_ = true;
    invalidate_velocity_command();
    set_state(kModeRequestAck, 1.0);
  }
}

bool KincoCyclicModeSlave::initialized()
{
  return is_operational_ && cycle_complete_ && startup_seed_sent_ && have_position_ &&
         have_velocity_ && have_status_ && have_mode_;
}

void KincoCyclicModeSlave::set_state_is_operational(bool operational)
{
  is_operational_ = operational;
  if (!operational) {
    invalidate_pid_feedback();
    set_state(kSentSequence, 0.0);
    set_state(kFeedbackSequenceAtSend, 0.0);
    set_state(kSentVelocity, std::numeric_limits<double>::quiet_NaN());
    cycle_complete_ = false;
    startup_seed_pending_ = false;
    startup_seed_sent_ = false;
    error_latched_ = false;
    startup_mode_waiting_ = false;
    position_owned_ = false;
    hold_known_ = false;
    incomplete_cycles_ = 0U;
    clear_handoff(false);
    set_state(kFeedbackAge, std::numeric_limits<double>::infinity());
    invalidate_velocity_command();
  }
}

bool KincoCyclicModeSlave::feedback_fresh(std::chrono::steady_clock::time_point now) const noexcept
{
  return last_complete_feedback_ != std::chrono::steady_clock::time_point{} &&
         std::chrono::duration<double>(now - last_complete_feedback_).count() <=
           feedback_timeout_seconds_;
}

bool KincoCyclicModeSlave::operation_enabled() const noexcept
{
  return hw_semantic_components::decode_cia402_state(status_word_) ==
         hw_semantic_components::Cia402State::kOperationEnabled;
}

bool KincoCyclicModeSlave::valid_position_command(int32_t & raw) const noexcept
{
  const double value = (*command_interface_ptr_)[commands_[kPosition]];
  const double converted = value * position_counts_per_unit_ + position_offset_counts_;
  if (
    !std::isfinite(value) || value < min_position_ || value > max_position_ ||
    !valid_raw(converted)) {
    return false;
  }
  raw = static_cast<int32_t>(std::llround(converted));
  return true;
}

bool KincoCyclicModeSlave::valid_velocity_command(int32_t & raw) const noexcept
{
  const double value = (*command_interface_ptr_)[commands_[kVelocity]];
  const double converted = value * velocity_counts_per_unit_;
  if (!std::isfinite(value) || std::abs(value) > max_abs_velocity_ || !valid_raw(converted)) {
    return false;
  }
  raw = static_cast<int32_t>(std::llround(converted));
  return true;
}

int KincoCyclicModeSlave::requested_mode() const noexcept
{
  const double value = (*command_interface_ptr_)[commands_[kMode]];
  if (!exact_integer(value, 127.0)) {
    return 0;
  }
  const int mode = static_cast<int>(value);
  return mode == kCsp || mode == kCsv ? mode : 0;
}

uint16_t KincoCyclicModeSlave::requested_control_word() const noexcept
{
  const double value = (*command_interface_ptr_)[commands_[kControlWord]];
  return exact_integer(value, 65535.0) ? static_cast<uint16_t>(value) : 0U;
}

void KincoCyclicModeSlave::inhibit_operation() noexcept
{
  if ((output_control_word_ & 0x008FU) == 0x000FU) {
    output_control_word_ = 0x0007U;
  }
  output_velocity_raw_ = 0;
}

void KincoCyclicModeSlave::clear_handoff(bool error) noexcept
{
  if (error) {
    error_latched_ = true;
  }
  csp_preseed_pending_ = false;
  csp_preseed_sent_ = false;
  mode_request_in_flight_ = false;
  csv_zero_pending_ = false;
  csv_post_ack_quarantine_ = false;
  mode_request_target_ = 0;
  set_state(kModeSwitchReady, 0.0);
  set_state(kModeRequestAck, 0.0);
  set_state(kCommandFresh, 0.0);
  set_state(kModeRequestError, error ? 1.0 : 0.0);
}

void KincoCyclicModeSlave::set_state(State state, double value) noexcept
{
  (*state_interface_ptr_)[states_[state]] = value;
}

void KincoCyclicModeSlave::set_pid_state(PidState state, double value) noexcept
{
  if (pid_feedback_ && (state != kTorqueActualRaw || pid_torque_feedback_)) {
    (*state_interface_ptr_)[pid_states_[state]] = value;
  }
}

void KincoCyclicModeSlave::invalidate_pid_feedback() noexcept
{
  if (pid_feedback_) {
    for (size_t index = 0; index < kPidStateCount; ++index) {
      set_pid_state(static_cast<PidState>(index), std::numeric_limits<double>::quiet_NaN());
    }
  }
}

void KincoCyclicModeSlave::invalidate_velocity_command() noexcept
{
  (*command_interface_ptr_)[commands_[kVelocity]] = std::numeric_limits<double>::quiet_NaN();
}
}  // namespace hw_ethercat

PLUGINLIB_EXPORT_CLASS(hw_ethercat::KincoCyclicModeSlave, ethercat_interface::EcSlave)
