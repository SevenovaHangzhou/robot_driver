#ifndef PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_
#define PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "infra_modbus/client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_system_interfaces/msg/error_code.hpp"
#include "rt_control_interfaces/srv/set_vacuum_speed.hpp"

namespace periph_plc_io
{
// One mutually exclusive group owns the AO socket, requests and timer. Only the
// most recent measurements cross into the main PLC callback group.
class VacuumSpeedOutputs
{
  using Speed = rt_control_interfaces::srv::SetVacuumSpeed;
  using Service = rclcpp::Service<Speed>;
  using Clock = std::chrono::steady_clock;
  static constexpr auto kPoll = std::chrono::milliseconds(500);
  static constexpr auto kSettle = std::chrono::milliseconds(300);

public:
  struct State
  {
    bool valid{false};
    float voltage{0.0F};
    uint16_t raw{0U};
  };

  VacuumSpeedOutputs(
    rclcpp::Node & node, infra_modbus::Client & client, uint8_t unit, int left_address,
    int right_address, double maximum_voltage, uint16_t maximum_raw)
  : client_(client),
    unit_(unit),
    addresses_{left_address, right_address},
    maximum_voltage_(maximum_voltage),
    maximum_raw_(maximum_raw),
    logger_(node.get_logger())
  {
    if (left_address < 0 && right_address < 0) {
      return;
    }
    if (
      left_address == right_address || !std::isfinite(maximum_voltage_) ||
      maximum_voltage_ <= 0.0 || maximum_raw_ == 0) {
      throw std::invalid_argument("invalid pump speed range or duplicate AO addresses");
    }
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    for (size_t side = 0; side < addresses_.size(); ++side) {
      if (addresses_[side] < 0) {
        continue;
      }
      services_[side] = node.create_service<Speed>(
        side == 0 ? "/rt/vacuum/left_pump/set_speed" : "/rt/vacuum/right_pump/set_speed",
        [this, side](std::shared_ptr<rmw_request_id_t> id, Speed::Request::SharedPtr request) {
          command(side, id, request->voltage);
        },
        rmw_qos_profile_services_default, group_);
    }
    timer_ = node.create_wall_timer(
      kPoll, [this]() { poll(); }, group_);
  }

  std::array<State, 2> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (Clock::now() - received_ >= 2 * kPoll) {
      return {};
    }
    return states_;
  }

private:
  struct Pending
  {
    size_t side;
    std::shared_ptr<rmw_request_id_t> id;
    uint16_t target;
    Clock::time_point verify_after;
  };

  void reply(
    size_t side, rmw_request_id_t & id, const State & state, const std::string & message,
    bool accepted = false)
  {
    Speed::Response response;
    response.raw = state.raw;
    response.voltage = state.voltage;
    response.accepted = accepted;
    auto & error = response.error;
    error.code = accepted ? 0U : robot_system_interfaces::msg::ErrorCode::RT_PLC_UNAVAILABLE;
    error.message = message;
    error.source = "rt_control";
    error.severity = accepted ? error.OK : error.FAULT;
    error.retryable = false;
    services_[side]->send_response(id, response);
  }

  void command(size_t side, const std::shared_ptr<rmw_request_id_t> & id, float voltage)
  {
    if (!std::isfinite(voltage) || voltage < 0.0F || voltage > maximum_voltage_) {
      return reply(side, *id, {}, "speed voltage outside configured range");
    }
    if (pending_) {
      return reply(side, *id, {}, "previous speed command awaiting readback");
    }
    const auto target =
      static_cast<uint16_t>(std::lround(voltage / maximum_voltage_ * maximum_raw_));
    const int address = addresses_[side];
    const std::vector<uint8_t> write{
      0x06, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address),
      static_cast<uint8_t>(target >> 8), static_cast<uint8_t>(target)};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      states_[side] = {};
    }
    try {
      if (client_.transact(unit_, write) != write) {
        throw std::runtime_error("analog speed write echo mismatch");
      }
      // The module echoes FC06 before its output register has settled. A later
      // FC03 completes the service. No timer or recovery path sends FC06.
      pending_ = Pending{side, id, target, Clock::now() + kSettle};
    } catch (const std::exception & error) {
      client_.close();
      reply(side, *id, {}, std::string("speed write unconfirmed: ") + error.what());
    }
  }

  void read(int first, uint8_t count, std::array<State, 2> & next)
  {
    const auto data = client_.transact(
      unit_, {0x03, static_cast<uint8_t>(first >> 8), static_cast<uint8_t>(first), 0, count});
    if (data.size() != 2U + 2U * count || data[0] != 3 || data[1] != 2 * count) {
      throw std::runtime_error("invalid AO register response");
    }
    for (size_t side = 0; side < addresses_.size(); ++side) {
      const int offset = addresses_[side] - first;
      if (offset < 0 || offset >= count) {
        continue;
      }
      const size_t index = 2U + 2U * static_cast<size_t>(offset);
      const auto raw = static_cast<uint16_t>((data[index] << 8) | data[index + 1]);
      if (raw <= maximum_raw_) {
        next[side] = {true, static_cast<float>(raw * maximum_voltage_ / maximum_raw_), raw};
      }
    }
  }

  void poll()
  {
    const auto started = Clock::now();
    std::array<State, 2> next{};
    try {
      if (
        addresses_[0] >= 0 && addresses_[1] >= 0 && std::abs(addresses_[0] - addresses_[1]) == 1) {
        read(std::min(addresses_[0], addresses_[1]), 2, next);
      } else {
        for (const auto address : addresses_) {
          if (address >= 0) {
            read(address, 1, next);
          }
        }
      }
      if (failed_) {
        RCLCPP_INFO(logger_, "AO communication recovered");
      }
      failed_ = false;
    } catch (const std::exception & error) {
      client_.close();
      if (!failed_) {
        RCLCPP_WARN(logger_, "AO read failed: %s", error.what());
      }
      failed_ = true;
    }
    if (failed_ || Clock::now() - started >= 2 * kPoll) {
      next = {};
    }
    const bool waiting = pending_ && started < pending_->verify_after && !failed_;
    if (waiting) {
      next[pending_->side] = {};
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      states_ = next;
      received_ = started;
    }
    if (pending_ && !waiting) {
      const auto request = *pending_;
      pending_.reset();
      const auto & state = next[request.side];
      const bool match = state.valid && state.raw == request.target;
      if (!match) {
        RCLCPP_WARN(
          logger_, "AO%d unconfirmed target=%u valid=%d raw=%u", addresses_[request.side],
          request.target, state.valid, state.raw);
      }
      reply(
        request.side, *request.id, state,
        !state.valid ? "analog speed readback unavailable"
                     : (match ? "analog speed verified" : "analog speed readback mismatch"),
        match);
    }
  }

  infra_modbus::Client & client_;
  const uint8_t unit_;
  const std::array<int, 2> addresses_;
  const double maximum_voltage_;
  const uint16_t maximum_raw_;
  rclcpp::Logger logger_;
  mutable std::mutex mutex_;
  Clock::time_point received_{};
  std::array<State, 2> states_{};
  std::optional<Pending> pending_;
  bool failed_{false};
  rclcpp::CallbackGroup::SharedPtr group_;
  std::array<Service::SharedPtr, 2> services_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace periph_plc_io

#endif  // PERIPH_PLC_IO__VACUUM_SPEED_OUTPUT_HPP_
