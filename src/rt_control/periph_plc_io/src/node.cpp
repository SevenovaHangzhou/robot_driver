// Hardware-only Modbus bridge; this node owns the serialised socket transactions.
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <sstream>
#include <string>
#include <thread>
#include "infra_modbus/client.hpp"
#include "paired_pump.hpp"
#include "pressure_sample.hpp"
#include "vacuum_speed_output.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces_qos/profiles.hpp"
#include "robot_rt_control_interfaces/msg/digital_input_state.hpp"
#include "robot_rt_control_interfaces/msg/digital_input_state_array.hpp"
#include "robot_rt_control_interfaces/msg/observation_meta.hpp"
#include "robot_rt_control_interfaces/msg/sensor_status_array.hpp"
#include "robot_rt_control_interfaces/srv/set_enabled.hpp"
#include "robot_system_interfaces/msg/error_code.hpp"
#include "robot_system_interfaces/msg/error_info.hpp"
#include "rt_control_interfaces/msg/plc_io_state.hpp"
#include "rt_control_interfaces/srv/set_vacuum_speed.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
namespace periph_plc_io
{
constexpr uint8_t kReadCoils = 0x01;
constexpr uint8_t kReadDiscreteInputs = 0x02;
constexpr uint8_t kReadHoldingRegisters = 0x03;
constexpr uint8_t kReadInputRegisters = 0x04;
constexpr uint8_t kWriteSingleCoil = 0x05;
constexpr uint8_t kWriteSingleRegister = 0x06;
constexpr uint16_t kCoilOn = 0xFF00;
constexpr uint16_t kCoilOff = 0x0000;
// R-IN-04: an ordinary pump stop needs both valves released and both pressures at or above this.
constexpr float kReleasedKpa = -1.0F;
using ErrorCode = robot_system_interfaces::msg::ErrorCode;
using SensorStatus = robot_rt_control_interfaces::msg::SensorStatus;
struct ModuleConfig
{
  std::string name;
  std::string host;
  int port;
  int unit_id;
  int timeout_ms;
};
uint16_t read_uint16_be(const uint8_t * data)
{
  return static_cast<uint16_t>((data[0] << 8) | data[1]);
}
// One FC01-06 request: `value` is the count for reads and the written value for writes.
// Errors keep their type (device exception vs transport) and gain the request context.
std::vector<uint8_t> request(
  infra_modbus::Client & client, const ModuleConfig & config, uint8_t function, uint16_t address,
  uint16_t value)
{
  const auto context = "FC=" + std::to_string(function) + " address=" + std::to_string(address) +
                       " value/count=" + std::to_string(value) + ": ";
  try {
    return client.transact(
      static_cast<uint8_t>(config.unit_id),
      {function, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address),
       static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)});
  } catch (const infra_modbus::ModbusException & error) {
    throw infra_modbus::ModbusException(context + error.what());
  } catch (const std::exception & error) {
    throw std::runtime_error(context + error.what());
  }
}
class IoModuleNode final : public rclcpp::Node
{
public:
  IoModuleNode() : Node("plc_io_modbus")
  {
    declare_parameter("digital.module.interface", "");
    declare_parameter("analog.module.interface", "");
    declare_parameter("digital.module.host", "192.168.1.12");
    declare_parameter("digital.module.port", 502);
    declare_parameter("digital.module.unit_id", 1);
    declare_parameter("digital.module.timeout_ms", 1000);
    declare_parameter("analog.module.host", "192.168.1.13");
    declare_parameter("analog.module.port", 502);
    declare_parameter("analog.module.unit_id", 1);
    declare_parameter("analog.module.timeout_ms", 1000);
    declare_parameter("analog_speed.module.interface", "");
    declare_parameter("analog_speed.module.host", "192.168.1.15");
    declare_parameter("analog_speed.module.port", 502);
    declare_parameter("analog_speed.module.unit_id", 1);
    declare_parameter("analog_speed.module.timeout_ms", 1000);
    declare_parameter("analog_speed.outputs.left_pump_speed.register", -1);
    declare_parameter("analog_speed.outputs.right_pump_speed.register", -1);
    declare_parameter("analog_speed.outputs.pump_speed.max_voltage", 5.0);
    declare_parameter("analog_speed.outputs.pump_speed.max_raw", 10000);
    const double poll_period_seconds = declare_parameter("poll_period", 0.2);
    infrared_configured_ = declare_parameter("digital.inputs.infrared_laser.configured", false);
    infrared_active_high_ = declare_parameter("digital.inputs.infrared_laser.active_high", true);
    declare_parameter("digital.inputs.infrared_laser.di_address", 0);
    vacuum_configured_ = declare_parameter("vacuum_system.configured", false);
    pressure_configured_ = declare_parameter("pressure_system.configured", vacuum_configured_);
    declare_parameter("digital.outputs.vacuum_pump_relay.do_address", -1);
    declare_parameter("digital.outputs.vacuum_pump_relay.second_do_address", -1);
    declare_parameter("digital.outputs.vacuum_pump_relay.left_do_address", -1);
    declare_parameter("digital.outputs.left_vacuum_valve.do_address", -1);
    declare_parameter("digital.outputs.right_vacuum_valve.do_address", -1);
    declare_pressure_parameters("left", "left_vacuum_sensor");
    declare_pressure_parameters("right", "right_vacuum_sensor");
    // Battery pack Key outputs (ELECTRI-270): each pulse toggles the pack; only power-off is offered.
    battery_keys_enabled_ = declare_parameter("battery_keys.enabled", false);
    declare_parameter("battery_keys.left.do_address", -1);
    declare_parameter("battery_keys.right.do_address", -1);
    declare_parameter("battery_keys.pulse_ms", 500);
    declare_parameter("battery_keys.latch_file", "");
    if (!std::isfinite(poll_period_seconds) || poll_period_seconds < 1e-3) {
      throw std::invalid_argument("poll_period must be finite and at least 0.001 s");
    }
    digital_config_ = read_module_config("digital.module", "DI/DO");
    analog_config_ = read_module_config("analog.module", "AI/AO");
    analog_speed_config_ = read_module_config("analog_speed.module", "AO");
    digital_client_.emplace(
      digital_config_.host, static_cast<uint16_t>(digital_config_.port),
      std::chrono::milliseconds(digital_config_.timeout_ms),
      get_parameter("digital.module.interface").as_string());
    analog_client_.emplace(
      analog_config_.host, static_cast<uint16_t>(analog_config_.port),
      std::chrono::milliseconds(analog_config_.timeout_ms),
      get_parameter("analog.module.interface").as_string());
    analog_speed_client_.emplace(
      analog_speed_config_.host, static_cast<uint16_t>(analog_speed_config_.port),
      std::chrono::milliseconds(analog_speed_config_.timeout_ms),
      get_parameter("analog_speed.module.interface").as_string());
    validate_parameters();
    initialise_instance_id();
    for (size_t index = 0; index < pressure_publishers_.size(); ++index) {
      pressure_publishers_[index] = create_publisher<sensor_msgs::msg::FluidPressure>(
        pressure_topic(index == 0U ? "left" : "right"), robot_interfaces_qos::state());
    }
    sensor_state_publisher_ = create_publisher<robot_rt_control_interfaces::msg::SensorStatusArray>(
      "/rt/sensors/state", robot_interfaces_qos::state());
    laser_publisher_ = create_publisher<std_msgs::msg::Bool>("/plc_io/infrared_laser", 10);
    infrared_state_publisher_ =
      create_publisher<robot_rt_control_interfaces::msg::DigitalInputStateArray>(
        "/rt/infrared/state", robot_interfaces_qos::state());
    plc_state_publisher_ =
      create_publisher<rt_control_interfaces::msg::PlcIoState>("/plc/io_state", 10);
    // R-IN-04, R-IN-05L/R.
    pump_service_ = create_output_service(
      "/rt/vacuum/pump/set_enabled", "digital.outputs.vacuum_pump_relay.do_address", &pump_on_);
    left_valve_service_ = create_output_service(
      "/rt/vacuum/left_valve/set_enabled", "digital.outputs.left_vacuum_valve.do_address",
      &left_valve_on_);
    if (declare_parameter("vacuum_system.right_valve_control_enabled", true)) {
      right_valve_service_ = create_output_service(
        "/rt/vacuum/right_valve/set_enabled", "digital.outputs.right_vacuum_valve.do_address",
        &right_valve_on_);
    }
    speed_outputs_ = std::make_unique<VacuumSpeedOutputs>(
      *this, *analog_speed_client_, static_cast<uint8_t>(analog_speed_config_.unit_id),
      read_integer_parameter("analog_speed.outputs.left_pump_speed.register", -1, 65535),
      read_integer_parameter("analog_speed.outputs.right_pump_speed.register", -1, 65535),
      get_parameter("analog_speed.outputs.pump_speed.max_voltage").as_double(),
      static_cast<uint16_t>(
        read_integer_parameter("analog_speed.outputs.pump_speed.max_raw", 1, 65535)),
      [this]() { publish_plc_state(); });
    if (battery_keys_enabled_) {
      setup_battery_keys();
    }
    poll_timer_ = create_wall_timer(
      std::chrono::duration<double>(poll_period_seconds), [this]() { poll_all_inputs(); });
  }

private:
  using SetEnabled = robot_rt_control_interfaces::srv::SetEnabled;
  static std::string pressure_topic(const std::string & channel)
  {
    return "/rt/vacuum/" + channel + "/pressure";  // R-OUT-05L/R
  }
  void validate_parameters()
  {
    if (vacuum_configured_) {
      validate_vacuum_configuration();
    }
    if (pressure_configured_) {
      const auto left = read_pressure_config("left");
      const auto right = read_pressure_config("right");
      if (left.address == right.address) {
        throw std::invalid_argument("left and right pressure registers must be distinct");
      }
    }
    if (infrared_configured_) {
      (void)read_integer_parameter("digital.inputs.infrared_laser.di_address", 0, 65535);
    }
    if (battery_keys_enabled_) {
      validate_battery_keys();
    }
  }
  void initialise_instance_id()
  {
    std::random_device random;
    for (auto & byte : producer_instance_id_.uuid) {
      byte = static_cast<uint8_t>(random());
    }
  }
  void declare_pressure_parameters(const std::string & side, const std::string & sensor_id)
  {
    const auto prefix = "analog.inputs." + side + "_vacuum_sensor";
    declare_parameter(prefix + ".sensor_id", sensor_id);
    declare_parameter(prefix + ".register", -1);
    declare_parameter(prefix + ".raw_at_zero_kpa", 1000.0);
    declare_parameter(prefix + ".raw_at_full_scale", 5000.0);
    declare_parameter(prefix + ".full_scale_kpa", -101.0);
    declare_parameter(prefix + ".valid_raw_min", 800);
    declare_parameter(prefix + ".valid_raw_max", 5200);
  }
  int read_integer_parameter(const std::string & name, int minimum, int maximum) const
  {
    const auto value = get_parameter(name).as_int();
    if (value < minimum || value > maximum) {
      throw std::invalid_argument(name + " out of range");
    }
    return static_cast<int>(value);
  }
  ModuleConfig read_module_config(const std::string & prefix, const std::string & name) const
  {
    const auto host = get_parameter(prefix + ".host").as_string();
    if (host.empty()) {
      throw std::invalid_argument(prefix + ".host must not be empty");
    }
    return ModuleConfig{
      name, host, read_integer_parameter(prefix + ".port", 1, 65535),
      read_integer_parameter(prefix + ".unit_id", 0, 255),
      read_integer_parameter(prefix + ".timeout_ms", 1, 60000)};
  }
  PressureConfig read_pressure_config(const std::string & side) const
  {
    const auto prefix = "analog.inputs." + side + "_vacuum_sensor";
    PressureConfig config{
      side,
      get_parameter(prefix + ".sensor_id").as_string(),
      read_integer_parameter(prefix + ".register", 0, 65535),
      get_parameter(prefix + ".raw_at_zero_kpa").as_double(),
      get_parameter(prefix + ".raw_at_full_scale").as_double(),
      get_parameter(prefix + ".full_scale_kpa").as_double(),
      read_integer_parameter(prefix + ".valid_raw_min", 0, 65535),
      read_integer_parameter(prefix + ".valid_raw_max", 0, 65535)};
    if (!config.valid()) {
      throw std::invalid_argument(prefix + " conversion parameters are invalid");
    }
    return config;
  }
  void validate_vacuum_configuration()
  {
    const std::array<int, 3> outputs{
      read_integer_parameter("digital.outputs.vacuum_pump_relay.do_address", 0, 65535),
      read_integer_parameter("digital.outputs.left_vacuum_valve.do_address", 0, 65535),
      read_integer_parameter("digital.outputs.right_vacuum_valve.do_address", 0, 65535)};
    if (outputs[0] == outputs[1] || outputs[0] == outputs[2] || outputs[1] == outputs[2]) {
      throw std::invalid_argument("vacuum pump and valve output addresses must be distinct");
    }
    const int second =
      read_integer_parameter("digital.outputs.vacuum_pump_relay.second_do_address", -1, 65535);
    if (second != -1) {
      paired_pump_.emplace(
        *digital_client_, static_cast<uint8_t>(digital_config_.unit_id),
        static_cast<uint16_t>(outputs[0]));
      paired_pump_->setup(*this, outputs, second, [this]() { poll_all_inputs(); });
    }
  }
  rclcpp::Service<SetEnabled>::SharedPtr create_output_service(
    const std::string & service_name, const std::string & address_parameter, bool * state)
  {
    return create_service<SetEnabled>(
      service_name,
      [this, service_name, address_parameter, state](
        SetEnabled::Request::SharedPtr request, SetEnabled::Response::SharedPtr response) {
        on_output_command(service_name, address_parameter, *state, *request, *response);
        RCLCPP_INFO(
          get_logger(), "%s enabled=%s reason='%s': %s", service_name.c_str(),
          request->enabled ? "true" : "false", request->reason.c_str(),
          response->error.message.c_str());
      });
  }
  // Why an ordinary pump stop is refused, or empty: a held box would drop (R-IN-04).
  std::string pump_stop_blocker()
  {
    if (
      read_output("digital.outputs.left_vacuum_valve.do_address") ||
      read_output("digital.outputs.right_vacuum_valve.do_address")) {
      return "a vacuum valve is still on";
    }
    if (!pressure_configured_) {
      return "pressure feedback is not configured; release cannot be confirmed";
    }
    for (const auto * sample : {&left_pressure_, &right_pressure_}) {
      if (!sample->valid || sample->pressure_kpa < kReleasedKpa) {
        return "a pressure is invalid or below -1 kPa";
      }
    }
    return "";
  }
  void on_output_command(
    const std::string & service_name, const std::string & address_parameter, bool & state,
    const SetEnabled::Request & command, SetEnabled::Response & response)
  {
    const bool enabled = command.enabled;
    response.accepted = false;
    response.enabled = state;
    if (!vacuum_configured_) {
      fill_error(response.error, ErrorCode::NOT_READY, "vacuum hardware is not configured", false);
      return;
    }
    bool write_may_have_occurred = false;
    try {
      const auto address =
        static_cast<uint16_t>(read_integer_parameter(address_parameter, 0, 65535));
      // Manual stop is operator-authorized; still require coil write/readback verification.
      if (&state == &pump_on_ && !enabled && command.reason != "manual") {
        const auto blocker = pump_stop_blocker();
        if (!blocker.empty()) {
          fill_error(
            response.error, ErrorCode::RT_POSSIBLE_LOAD_HELD, "pump stop refused: " + blocker,
            false);
          return;
        }
      }
      if (&state == &pump_on_ && paired_pump_) {
        paired_pump_->set(enabled, write_may_have_occurred);
        state = enabled;
        pump_output_valid_ = true;
      } else {
        if (read_single_bit(kReadCoils, address) != enabled) {
          write_may_have_occurred = true;
          write_single_coil(address, enabled);
        }
        state = read_single_bit(kReadCoils, address);
      }
      response.enabled = state;
      if (state != enabled) {
        throw std::runtime_error("coil state readback mismatch");
      }
      response.accepted = true;
      fill_error(
        response.error, ErrorCode::SUCCESS,
        service_name + (enabled ? "=ON verified" : "=OFF verified"), false);
      digital_error_.clear();
    } catch (const std::exception & error) {
      digital_client_->close();
      if (&state == &pump_on_) pump_output_valid_ = false;
      const std::string what =
        write_may_have_occurred ? "output state unknown: " : "not executed: ";
      fill_error(response.error, ErrorCode::RT_PLC_UNAVAILABLE, what + error.what(), true);
      digital_error_ = error.what();
    }
    publish_plc_state();
  }
  bool read_single_bit(uint8_t function, uint16_t address)
  {
    const auto reply = request(*digital_client_, digital_config_, function, address, 1);
    if (reply.size() != 3 || reply[1] != 1) {
      throw std::runtime_error("invalid single-bit response");
    }
    return (reply[2] & 0x01) != 0;
  }
  // Battery pack Key (ELECTRI-270/273): a pulse toggles the pack. Guards without BMS feedback: a
  // powered-off pack stays latched until `replaced` (persisted before the pulse, never automatic),
  // never both packs, and every pulse is released and verified.
  static constexpr std::array<const char *, 2> kBatterySides{"left", "right"};
  void validate_battery_keys() const
  {
    const int left = read_integer_parameter("battery_keys.left.do_address", 0, 65535);
    const int right = read_integer_parameter("battery_keys.right.do_address", 0, 65535);
    if (left == right) {
      throw std::invalid_argument("battery Key output addresses must be distinct");
    }
    if (vacuum_configured_) {
      const auto second =
        get_parameter("digital.outputs.vacuum_pump_relay.second_do_address").as_int();
      if (second == left || second == right)
        throw std::invalid_argument("battery Key overlaps second pump");
      for (const char * name : {"vacuum_pump_relay", "left_vacuum_valve", "right_vacuum_valve"}) {
        const int output =
          read_integer_parameter(std::string("digital.outputs.") + name + ".do_address", 0, 65535);
        if (output == left || output == right) {
          throw std::invalid_argument("battery Key outputs must not share a vacuum output");
        }
      }
    }
    (void)read_integer_parameter("battery_keys.pulse_ms", 100, 2000);
    const std::filesystem::path latch(get_parameter("battery_keys.latch_file").as_string());
    if (latch.empty() || !latch.is_absolute()) {
      throw std::invalid_argument("battery_keys.latch_file must be an absolute path");
    }
  }
  void setup_battery_keys()
  {
    battery_key_address_ = {
      read_integer_parameter("battery_keys.left.do_address", 0, 65535),
      read_integer_parameter("battery_keys.right.do_address", 0, 65535)};
    battery_pulse_ =
      std::chrono::milliseconds(read_integer_parameter("battery_keys.pulse_ms", 100, 2000));
    battery_latch_file_ = get_parameter("battery_keys.latch_file").as_string();
    load_battery_latch();
    battery_state_publisher_ = create_publisher<std_msgs::msg::String>(
      "~/battery/power_off_state", rclcpp::QoS(1).reliable().transient_local());
    for (size_t side = 0; side < kBatterySides.size(); ++side) {
      const std::string prefix = std::string("~/battery/") + kBatterySides[side];
      battery_services_[2 * side] = create_service<std_srvs::srv::Trigger>(
        prefix + "/power_off", [this, side](
                                 std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr response) {
          on_battery_power_off(side, *response);
        });
      battery_services_[2 * side + 1] = create_service<std_srvs::srv::Trigger>(
        prefix + "/replaced", [this, side](
                                std_srvs::srv::Trigger::Request::SharedPtr,
                                std_srvs::srv::Trigger::Response::SharedPtr response) {
          on_battery_replaced(side, *response);
        });
    }
    publish_battery_state();
    RCLCPP_INFO(
      get_logger(), "battery Keys: left DO%d right DO%d pulse %ld ms latch %s (left=%s right=%s)",
      battery_key_address_[0], battery_key_address_[1], static_cast<long>(battery_pulse_.count()),
      battery_latch_file_.c_str(), battery_latched_[0] ? "off" : "on",
      battery_latched_[1] ? "off" : "on");
  }
  void load_battery_latch()
  {
    battery_latched_ = {false, false};
    std::ifstream input(battery_latch_file_);
    if (!input) {
      return;  // first use: no pack has been powered off by software
    }
    std::stringstream buffer;
    buffer << input.rdbuf();
    std::string text = buffer.str();
    text.erase(
      std::remove_if(text.begin(), text.end(), [](unsigned char c) { return std::isspace(c); }),
      text.end());
    bool parsed = true;
    for (size_t side = 0; side < kBatterySides.size(); ++side) {
      const std::string key = std::string("\"") + kBatterySides[side] + "_powered_off\":";
      if (text.find(key + "true") != std::string::npos) {
        battery_latched_[side] = true;
      } else if (text.find(key + "false") == std::string::npos) {
        parsed = false;
      }
    }
    if (!parsed) {
      // Unknown history: refuse pulses until an operator confirms each pack with `replaced`.
      battery_latched_ = {true, true};
      RCLCPP_WARN(
        get_logger(), "battery latch file %s is unreadable; both packs treated as powered off",
        battery_latch_file_.c_str());
    }
  }
  void persist_battery_latch() const
  {
    const std::filesystem::path path(battery_latch_file_);
    std::filesystem::create_directories(path.parent_path());
    const auto temporary = path.string() + ".tmp";
    std::ofstream output(temporary, std::ios::trunc);
    output << "{\"left_powered_off\": " << (battery_latched_[0] ? "true" : "false")
           << ", \"right_powered_off\": " << (battery_latched_[1] ? "true" : "false") << "}\n";
    output.close();
    if (!output) {
      throw std::runtime_error("cannot write " + temporary);
    }
    std::filesystem::rename(temporary, path);
  }
  void publish_battery_state()
  {
    std_msgs::msg::String message;
    message.data = std::string("{\"left_powered_off\": ") +
                   (battery_latched_[0] ? "true" : "false") +
                   ", \"right_powered_off\": " + (battery_latched_[1] ? "true" : "false") + "}";
    battery_state_publisher_->publish(message);
  }
  void write_battery_key(size_t side, bool on)
  {
    write_single_coil(static_cast<uint16_t>(battery_key_address_[side]), on);
  }
  void write_single_coil(uint16_t address, bool on)
  {
    const uint16_t value = on ? kCoilOn : kCoilOff;
    const auto reply = request(*digital_client_, digital_config_, kWriteSingleCoil, address, value);
    if (
      reply.size() != 5 || read_uint16_be(reply.data() + 1) != address ||
      read_uint16_be(reply.data() + 3) != value) {
      throw std::runtime_error("coil write echo mismatch");
    }
  }
  // Releasing never toggles a pack, so it is retried until the coil reads back OFF.
  bool release_battery_key(size_t side)
  {
    for (int attempt = 0; attempt < 5; ++attempt) {
      try {
        write_battery_key(side, false);
        if (!read_single_bit(kReadCoils, static_cast<uint16_t>(battery_key_address_[side]))) {
          return true;
        }
      } catch (const std::exception & error) {
        digital_client_->close();
        RCLCPP_WARN(
          get_logger(), "%s battery Key release attempt %d failed: %s", kBatterySides[side],
          attempt + 1, error.what());
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
  }
  void release_stuck_battery_keys()
  {
    for (size_t side = 0; side < kBatterySides.size(); ++side) {
      if (read_single_bit(kReadCoils, static_cast<uint16_t>(battery_key_address_[side]))) {
        RCLCPP_WARN(
          get_logger(), "%s battery Key output found ON at start; releasing", kBatterySides[side]);
        write_battery_key(side, false);
        if (read_single_bit(kReadCoils, static_cast<uint16_t>(battery_key_address_[side]))) {
          throw std::runtime_error("battery Key output stays ON after release");
        }
      }
    }
    battery_release_checked_ = true;
  }
  void on_battery_power_off(size_t side, std_srvs::srv::Trigger::Response & response)
  {
    const size_t other = 1U - side;
    const std::string name = kBatterySides[side];
    response.success = false;
    if (battery_latched_[side]) {
      response.message = name + " battery is already powered off; call " + name +
                         "/replaced after the new pack is inserted";
    } else if (battery_latched_[other]) {
      response.message = std::string(kBatterySides[other]) + " battery is powered off; call " +
                         kBatterySides[other] + "/replaced before powering off the " + name +
                         " pack";
    } else {
      battery_latched_[side] = true;
      try {
        persist_battery_latch();
      } catch (const std::exception & error) {
        battery_latched_[side] = false;
        response.message = std::string("nothing sent: latch not persisted: ") + error.what();
      }
    }
    if (!battery_latched_[side] || !response.message.empty()) {
      RCLCPP_WARN(
        get_logger(), "%s battery power-off refused: %s", name.c_str(), response.message.c_str());
      return;
    }
    publish_battery_state();
    bool pressed = false;
    std::string press_error;
    const auto start = std::chrono::steady_clock::now();
    try {
      write_battery_key(side, true);
      pressed = true;
    } catch (const std::exception & error) {
      digital_client_->close();
      press_error = error.what();
    }
    if (pressed) {
      std::this_thread::sleep_until(start + battery_pulse_);
    }
    const bool released = release_battery_key(side);
    const auto held_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                           std::chrono::steady_clock::now() - start)
                           .count();
    if (pressed && released) {
      response.success = true;
      response.message = name + " battery Key pulsed for " + std::to_string(held_ms) +
                         " ms; latched until " + name + "/replaced";
    } else if (!pressed) {
      response.message = "Key press not confirmed (" + press_error +
                         "); battery state unknown; latched until " + name + "/replaced" +
                         (released ? "" : "; Key output may still be ON");
    } else {
      response.message = name + " battery Key output may still be ON after " +
                         std::to_string(held_ms) + " ms; check the module";
    }
    RCLCPP_WARN(get_logger(), "%s battery power-off: %s", name.c_str(), response.message.c_str());
  }
  void on_battery_replaced(size_t side, std_srvs::srv::Trigger::Response & response)
  {
    const std::string name = kBatterySides[side];
    const bool previous = battery_latched_[side];
    battery_latched_[side] = false;
    try {
      persist_battery_latch();
    } catch (const std::exception & error) {
      battery_latched_[side] = previous;
      response.success = false;
      response.message = std::string("latch not persisted: ") + error.what();
      return;
    }
    publish_battery_state();
    response.success = true;
    response.message = name + " battery marked replaced; power-off allowed";
    RCLCPP_INFO(get_logger(), "%s", response.message.c_str());
  }
  void poll_all_inputs()
  {
    digital_fresh_ = false;
    analog_connected_ = false;
    poll_digital_module();
    poll_pressure_channels();
    publish_plc_state();
  }
  void poll_digital_module()
  {
    if (!infrared_configured_ && !vacuum_configured_ && !battery_keys_enabled_) {
      publish_infrared_state(false, false, false, "infrared input is not configured");
      digital_error_ = "no digital IO capability is configured";
      return;
    }
    try {
      if (battery_keys_enabled_ && !battery_release_checked_) {
        release_stuck_battery_keys();
      }
      if (infrared_configured_) {
        read_and_publish_laser();
      } else {
        publish_infrared_state(false, false, false, "infrared input is not configured");
      }
      if (vacuum_configured_) {
        pump_on_ = paired_pump_ ? paired_pump_->read()
                                : read_output("digital.outputs.vacuum_pump_relay.do_address");
        left_valve_on_ = read_output("digital.outputs.left_vacuum_valve.do_address");
        right_valve_on_ = read_output("digital.outputs.right_vacuum_valve.do_address");
        pump_output_valid_ = true;
        left_valve_output_valid_ = true;
        right_valve_output_valid_ = true;
      }
      digital_fresh_ = true;
      digital_error_.clear();
    } catch (const std::exception & error) {
      digital_client_->close();
      pump_output_valid_ = false;
      left_valve_output_valid_ = false;
      right_valve_output_valid_ = false;
      digital_error_ = error.what();
      if (infrared_configured_) {
        publish_infrared_state(false, false, false, error.what());
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "DI/DO module poll failed: %s", error.what());
    }
  }
  bool read_output(const std::string & parameter)
  {
    return read_single_bit(
      kReadCoils, static_cast<uint16_t>(read_integer_parameter(parameter, 0, 65535)));
  }
  void poll_pressure_channels()
  {
    left_pressure_ = PressureSample{};
    right_pressure_ = PressureSample{};
    if (!pressure_configured_) {
      analog_error_.clear();
      publish_sensor_states();
      return;
    }
    try {
      left_pressure_ = read_pressure(read_pressure_config("left"));
      right_pressure_ = read_pressure(read_pressure_config("right"));
      analog_connected_ = true;
      analog_error_.clear();
    } catch (const std::exception & error) {
      analog_client_->close();
      analog_error_ = error.what();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "AI/AO module poll failed: %s", error.what());
    }
    publish_pressure("left", left_pressure_, 0U);
    publish_pressure("right", right_pressure_, 1U);
    publish_sensor_states();
  }
  PressureSample read_pressure(const PressureConfig & config)
  {
    PressureSample sample;
    const auto reply = request(
      *analog_client_, analog_config_, kReadInputRegisters, static_cast<uint16_t>(config.address),
      1);
    if (reply.size() != 4 || reply[1] != 2) {
      throw std::runtime_error("invalid analog input response for " + config.channel);
    }
    sample.raw = read_uint16_be(reply.data() + 2);
    sample.pressure_kpa = static_cast<float>(
      (sample.raw - config.raw_at_zero_kpa) * config.full_scale_kpa /
      (config.raw_at_full_scale - config.raw_at_zero_kpa));
    const auto stamp_ns = now().nanoseconds();
    sample.stamp_sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
    sample.stamp_nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
    if (sample.raw < config.valid_raw_min || sample.raw > config.valid_raw_max) {
      sample.error = "analog input outside configured valid range";
    } else if (!std::isfinite(sample.pressure_kpa)) {
      sample.error = "vacuum pressure conversion overflow";
    } else {
      sample.valid = true;
    }
    return sample;
  }
  // Gauge pressure in Pa, negative for vacuum (R-OUT-05L/R); invalid samples are not sent.
  void publish_pressure(const std::string & channel, const PressureSample & sample, size_t index)
  {
    if (!sample.valid) {
      return;
    }
    sensor_msgs::msg::FluidPressure message;
    message.header.stamp.sec = sample.stamp_sec;
    message.header.stamp.nanosec = sample.stamp_nanosec;
    message.header.frame_id = channel + "_vacuum_sensor";
    message.fluid_pressure = static_cast<double>(sample.pressure_kpa) * 1000.0;
    message.variance = 0.0;
    pressure_publishers_[index]->publish(message);
  }
  // Coil readback of the pump and both valves (DI/DO module); its failure means the outputs
  // real state is unknown, so it is reported like a sensor.
  SensorStatus output_status(const builtin_interfaces::msg::Time & stamp)
  {
    using ObservationMeta = robot_rt_control_interfaces::msg::ObservationMeta;
    SensorStatus status;
    status.sensor_id = "vacuum_outputs";
    status.module_id = "plc_digital_module";
    status.data_topic = "/rt/vacuum/pump/set_enabled";
    uint32_t code = ErrorCode::SUCCESS;
    std::string message;
    const bool valid = pump_output_valid_ && left_valve_output_valid_ && right_valve_output_valid_;
    if (!vacuum_configured_) {
      status.measurement_state = SensorStatus::MEASUREMENT_NOT_CONFIGURED;
      code = ErrorCode::NOT_READY;
      message = "vacuum hardware is not configured";
    } else if (!valid) {
      status.measurement_state = SensorStatus::MEASUREMENT_COMMUNICATION_ERROR;
      code = ErrorCode::RT_PLC_UNAVAILABLE;
      message = digital_error_;
    } else {
      status.measurement_state = SensorStatus::MEASUREMENT_VALID;
    }
    status.observation.stamp = stamp;
    status.observation.time_source = ObservationMeta::TIME_SOURCE_READ_COMPLETE;
    status.observation.valid = valid;
    status.observation.source_instance_id = producer_instance_id_;
    status.observation.sample_sequence = ++pressure_sample_sequence_;
    fill_error(status.observation.error, code, message, code != ErrorCode::SUCCESS);
    status.error = status.observation.error;
    if (code != ErrorCode::SUCCESS) {
      status.fault_detected_at = stamp;
      status.fault_detected_time_valid = true;
    }
    return status;
  }
  // R-OUT-20 entries for both pressure sensors; each keeps its own read time.
  void publish_sensor_states()
  {
    using ObservationMeta = robot_rt_control_interfaces::msg::ObservationMeta;
    robot_rt_control_interfaces::msg::SensorStatusArray array;
    array.header.stamp = now();
    for (const auto & [channel, sample] :
         {std::pair<const char *, const PressureSample *>{"left", &left_pressure_},
          {"right", &right_pressure_}}) {
      SensorStatus status;
      const std::string side{channel};
      status.sensor_id =
        pressure_configured_
          ? get_parameter("analog.inputs." + side + "_vacuum_sensor.sensor_id").as_string()
          : side + "_vacuum_sensor";
      status.module_id = "plc_analog_module";
      status.data_topic = pressure_topic(side);
      uint32_t code = ErrorCode::SUCCESS;
      std::string message;
      if (!pressure_configured_) {
        status.measurement_state = SensorStatus::MEASUREMENT_NOT_CONFIGURED;
        code = ErrorCode::NOT_READY;
        message = "pressure feedback is not configured";
      } else if (sample->stamp_sec == 0 && sample->stamp_nanosec == 0U) {
        status.measurement_state = SensorStatus::MEASUREMENT_COMMUNICATION_ERROR;
        code = ErrorCode::RT_PLC_UNAVAILABLE;
        message = analog_error_;
      } else if (!sample->valid) {
        status.measurement_state = SensorStatus::MEASUREMENT_INVALID;
        code = ErrorCode::RT_SENSOR_INVALID;
        message = sample->error;
      } else {
        status.measurement_state = SensorStatus::MEASUREMENT_VALID;
      }
      status.observation.stamp.sec = sample->stamp_sec;
      status.observation.stamp.nanosec = sample->stamp_nanosec;
      status.observation.time_source = ObservationMeta::TIME_SOURCE_READ_COMPLETE;
      status.observation.valid = sample->valid;
      status.observation.source_instance_id = producer_instance_id_;
      status.observation.sample_sequence = ++pressure_sample_sequence_;
      fill_error(status.observation.error, code, message, code != ErrorCode::SUCCESS);
      status.error = status.observation.error;
      if (code != ErrorCode::SUCCESS) {
        status.fault_detected_at = array.header.stamp;
        status.fault_detected_time_valid = true;
      }
      array.sensors.push_back(std::move(status));
    }
    array.sensors.push_back(output_status(array.header.stamp));
    sensor_state_publisher_->publish(array);
  }
  static void fill_error(
    robot_system_interfaces::msg::ErrorInfo & error, uint32_t code, const std::string & message,
    bool retryable)
  {
    error.code = code;
    error.message = message;
    error.retryable = retryable;
    error.severity = code == 0U ? robot_system_interfaces::msg::ErrorInfo::OK
                                : robot_system_interfaces::msg::ErrorInfo::FAULT;
    error.source = "rt_control";
    error.detail = "";
  }
  void publish_infrared_state(
    bool raw_level, bool active, bool valid, const std::string & error_text)
  {
    using ObservationMeta = robot_rt_control_interfaces::msg::ObservationMeta;
    robot_rt_control_interfaces::msg::DigitalInputStateArray array;
    array.header.stamp = now();
    robot_rt_control_interfaces::msg::DigitalInputState input;
    input.input_id = "infrared_laser";
    input.side = "";
    input.raw_level = raw_level;
    input.active = active;
    if (valid) {
      input.observation.stamp = array.header.stamp;
      input.observation.time_source = ObservationMeta::TIME_SOURCE_READ_COMPLETE;
      input.observation.sample_sequence = ++infrared_sample_sequence_;
    } else {
      input.observation.time_source = ObservationMeta::TIME_SOURCE_UNKNOWN;
      input.observation.sample_sequence = infrared_sample_sequence_;
    }
    input.observation.valid = valid;
    input.observation.source_instance_id = producer_instance_id_;
    fill_error(
      input.observation.error, valid ? 0U : (infrared_configured_ ? 1100U : 10U), error_text,
      infrared_configured_ && !valid);
    array.inputs.push_back(std::move(input));
    infrared_state_publisher_->publish(array);
  }
  void read_and_publish_laser()
  {
    const int address =
      read_integer_parameter("digital.inputs.infrared_laser.di_address", 0, 65535);
    const bool raw_level = read_single_bit(kReadDiscreteInputs, static_cast<uint16_t>(address));
    std_msgs::msg::Bool legacy;
    legacy.data = raw_level;
    laser_publisher_->publish(legacy);
    publish_infrared_state(raw_level, infrared_active_high_ ? raw_level : !raw_level, true, "");
  }
  void publish_plc_state()
  {
    rt_control_interfaces::msg::PlcIoState message;
    message.header.stamp = now();
    message.header.frame_id = "plc";
    message.hardware_configured = vacuum_configured_;
    message.connected =
      vacuum_configured_ && digital_fresh_ && (!pressure_configured_ || analog_connected_);
    message.data_fresh =
      message.connected &&
      (!pressure_configured_ || (left_pressure_.valid && right_pressure_.valid)) &&
      pump_output_valid_ && left_valve_output_valid_ && right_valve_output_valid_;
    message.pump_output_valid = pump_output_valid_;
    if (paired_pump_) {
      paired_pump_->publish(message.data_fresh);
    }
    message.vacuum_pump_on = pump_on_;
    message.left_valve_output_valid = left_valve_output_valid_;
    message.left_solenoid_on = left_valve_on_;
    message.right_valve_output_valid = right_valve_output_valid_;
    message.right_solenoid_on = right_valve_on_;
    message.left_pressure_stamp.sec = left_pressure_.stamp_sec;
    message.left_pressure_stamp.nanosec = left_pressure_.stamp_nanosec;
    message.left_pressure_sensor_id =
      pressure_configured_ ? get_parameter("analog.inputs.left_vacuum_sensor.sensor_id").as_string()
                           : "";
    message.left_pressure_raw = left_pressure_.raw;
    message.left_pressure_valid = left_pressure_.valid;
    message.left_pressure_kpa = left_pressure_.pressure_kpa;
    message.right_pressure_stamp.sec = right_pressure_.stamp_sec;
    message.right_pressure_stamp.nanosec = right_pressure_.stamp_nanosec;
    message.right_pressure_sensor_id =
      pressure_configured_
        ? get_parameter("analog.inputs.right_vacuum_sensor.sensor_id").as_string()
        : "";
    message.right_pressure_raw = right_pressure_.raw;
    message.right_pressure_valid = right_pressure_.valid;
    message.right_pressure_kpa = right_pressure_.pressure_kpa;
    message.left_pump_speed_valid =
      speed_outputs_ && speed_outputs_->left() && speed_outputs_->left()->valid;
    message.left_pump_speed_voltage =
      speed_outputs_ && speed_outputs_->left() ? speed_outputs_->left()->voltage : 0.0F;
    message.left_pump_speed_raw =
      speed_outputs_ && speed_outputs_->left() ? speed_outputs_->left()->raw : 0U;
    message.right_pump_speed_valid =
      speed_outputs_ && speed_outputs_->right() && speed_outputs_->right()->valid;
    message.right_pump_speed_voltage =
      speed_outputs_ && speed_outputs_->right() ? speed_outputs_->right()->voltage : 0.0F;
    message.right_pump_speed_raw =
      speed_outputs_ && speed_outputs_->right() ? speed_outputs_->right()->raw : 0U;
    message.io_alarm = 0;
    message.error = digital_error_;
    if (!analog_error_.empty()) {
      if (!message.error.empty()) {
        message.error += "; ";
      }
      message.error += analog_error_;
    }
    plc_state_publisher_->publish(message);
  }
  ModuleConfig digital_config_;
  ModuleConfig analog_config_;
  ModuleConfig analog_speed_config_;
  std::optional<infra_modbus::Client> digital_client_;
  std::optional<infra_modbus::Client> analog_client_;
  std::optional<infra_modbus::Client> analog_speed_client_;
  std::optional<PairedPump> paired_pump_;
  bool vacuum_configured_{false};
  bool pressure_configured_{false};
  bool infrared_configured_{false};
  bool infrared_active_high_{true};
  bool digital_fresh_{false};
  bool analog_connected_{false};
  bool pump_output_valid_{false};
  bool left_valve_output_valid_{false};
  bool right_valve_output_valid_{false};
  bool pump_on_{false};
  bool left_valve_on_{false};
  bool right_valve_on_{false};
  PressureSample left_pressure_;
  PressureSample right_pressure_;
  std::string digital_error_;
  std::string analog_error_;
  std::unique_ptr<VacuumSpeedOutputs> speed_outputs_;
  unique_identifier_msgs::msg::UUID producer_instance_id_;
  uint64_t infrared_sample_sequence_{0};
  uint64_t pressure_sample_sequence_{0};
  std::array<rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr, 2>
    pressure_publishers_{};
  rclcpp::Publisher<robot_rt_control_interfaces::msg::SensorStatusArray>::SharedPtr
    sensor_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr laser_publisher_;
  rclcpp::Publisher<robot_rt_control_interfaces::msg::DigitalInputStateArray>::SharedPtr
    infrared_state_publisher_;
  rclcpp::Publisher<rt_control_interfaces::msg::PlcIoState>::SharedPtr plc_state_publisher_;
  rclcpp::Service<SetEnabled>::SharedPtr pump_service_;
  rclcpp::Service<SetEnabled>::SharedPtr left_valve_service_;
  rclcpp::Service<SetEnabled>::SharedPtr right_valve_service_;
  bool battery_keys_enabled_{false};
  bool battery_release_checked_{false};
  std::array<int, 2> battery_key_address_{-1, -1};
  std::array<bool, 2> battery_latched_{false, false};
  std::chrono::milliseconds battery_pulse_{500};
  std::string battery_latch_file_;
  std::array<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr, 4> battery_services_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr battery_state_publisher_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
};
}  // namespace periph_plc_io
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<periph_plc_io::IoModuleNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("plc_io_modbus"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
