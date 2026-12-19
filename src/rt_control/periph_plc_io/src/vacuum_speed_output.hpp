#ifndef PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_
#define PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "infra_modbus/client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_system_interfaces/msg/error_code.hpp"
#include "robot_system_interfaces/msg/error_info.hpp"
#include "rt_control_interfaces/srv/set_vacuum_speed.hpp"

namespace periph_plc_io
{
class VacuumSpeedOutput
{
public:
  struct State
  {
    bool valid{false};
    float voltage{0.0F};
    uint16_t raw{0U};
  };

  VacuumSpeedOutput(
    rclcpp::Node & node, infra_modbus::Client & client, uint8_t unit, uint16_t address,
    double maximum_voltage, uint16_t maximum_raw, std::string service_name,
    std::function<void()> publish)
  : client_(client),
    unit_(unit),
    address_(address),
    maximum_voltage_(maximum_voltage),
    maximum_raw_(maximum_raw),
    publish_(std::move(publish))
  {
    service_ = node.create_service<rt_control_interfaces::srv::SetVacuumSpeed>(
      service_name, [this](
                      rt_control_interfaces::srv::SetVacuumSpeed::Request::SharedPtr request,
                      rt_control_interfaces::srv::SetVacuumSpeed::Response::SharedPtr response) {
        command(*request, *response);
      });
  }

  const State & state() const { return state_; }

private:
  void command(
    const rt_control_interfaces::srv::SetVacuumSpeed::Request & request,
    rt_control_interfaces::srv::SetVacuumSpeed::Response & response)
  {
    response.accepted = false;
    response.voltage = state_.voltage;
    response.raw = state_.raw;
    try {
      if (
        !std::isfinite(request.voltage) || request.voltage < 0.0F ||
        request.voltage > maximum_voltage_) {
        throw std::invalid_argument(
          "speed voltage must be within 0.." + std::to_string(maximum_voltage_));
      }
      const auto next_raw =
        static_cast<uint16_t>(std::lround(request.voltage / maximum_voltage_ * maximum_raw_));
      const std::vector<uint8_t> write{
        0x06, static_cast<uint8_t>(address_ >> 8), static_cast<uint8_t>(address_),
        static_cast<uint8_t>(next_raw >> 8), static_cast<uint8_t>(next_raw)};
      if (client_.transact(unit_, write) != write) {
        throw std::runtime_error("analog speed write echo mismatch");
      }
      const auto read = client_.transact(
        unit_, {0x03, static_cast<uint8_t>(address_ >> 8), static_cast<uint8_t>(address_), 0, 1});
      if (read.size() != 4 || static_cast<uint16_t>((read[2] << 8) | read[3]) != next_raw) {
        throw std::runtime_error("analog speed readback mismatch");
      }
      state_.valid = true;
      state_.raw = next_raw;
      state_.voltage = static_cast<float>(next_raw) / static_cast<float>(maximum_raw_) *
                       static_cast<float>(maximum_voltage_);
      response.accepted = true;
      response.voltage = state_.voltage;
      response.raw = state_.raw;
      fill_error(response.error, 0U, "analog speed verified", false);
    } catch (const std::exception & error) {
      client_.close();
      state_.valid = false;
      fill_error(
        response.error, robot_system_interfaces::msg::ErrorCode::RT_PLC_UNAVAILABLE,
        std::string("not executed: ") + error.what(), true);
    }
    publish_();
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

  infra_modbus::Client & client_;
  uint8_t unit_;
  uint16_t address_;
  double maximum_voltage_;
  uint16_t maximum_raw_;
  std::function<void()> publish_;
  State state_;
  rclcpp::Service<rt_control_interfaces::srv::SetVacuumSpeed>::SharedPtr service_;
};

inline std::unique_ptr<VacuumSpeedOutput> make_vacuum_speed_output(
  rclcpp::Node & node, infra_modbus::Client & client, uint8_t unit, uint16_t address,
  double maximum_voltage, uint16_t maximum_raw, const std::string & service_name,
  std::function<void()> publish)
{
  return std::make_unique<VacuumSpeedOutput>(
    node, client, unit, address, maximum_voltage, maximum_raw, service_name, std::move(publish));
}

class VacuumSpeedOutputs
{
public:
  VacuumSpeedOutputs(
    rclcpp::Node & node, infra_modbus::Client & client, uint8_t unit, int left_address,
    int right_address, double maximum_voltage, uint16_t maximum_raw, std::function<void()> publish)
  : publish_(std::move(publish))
  {
    if (left_address >= 0) {
      left_ = make_vacuum_speed_output(
        node, client, unit, static_cast<uint16_t>(left_address), maximum_voltage, maximum_raw,
        "/rt/vacuum/left_pump/set_speed", publish_);
    }
    if (right_address >= 0) {
      right_ = make_vacuum_speed_output(
        node, client, unit, static_cast<uint16_t>(right_address), maximum_voltage, maximum_raw,
        "/rt/vacuum/right_pump/set_speed", publish_);
    }
  }

  const VacuumSpeedOutput::State * left() const { return left_ ? &left_->state() : nullptr; }
  const VacuumSpeedOutput::State * right() const { return right_ ? &right_->state() : nullptr; }

private:
  std::function<void()> publish_;
  std::unique_ptr<VacuumSpeedOutput> left_;
  std::unique_ptr<VacuumSpeedOutput> right_;
};
}  // namespace periph_plc_io

#endif  // PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_
