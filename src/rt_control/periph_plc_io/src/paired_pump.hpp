#ifndef PERIPH_PLC_IO__PAIRED_PUMP_HPP_
#define PERIPH_PLC_IO__PAIRED_PUMP_HPP_

#include <array>
#include <functional>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <cstdint>
#include <stdexcept>
#include "infra_modbus/client.hpp"

namespace periph_plc_io
{
// The second output is the next coil. FC15 updates exactly these two bits in one request.
class PairedPump
{
public:
  PairedPump(infra_modbus::Client & client, uint8_t unit, uint16_t first)
  : client_(client),
    unit_(unit),
    high_(static_cast<uint8_t>(first >> 8)),
    low_(static_cast<uint8_t>(first))
  {
  }

  // A partial readback is neither an acknowledgement nor a safe OFF indication.
  uint8_t read_bits() const
  {
    const auto reply = client_.transact(unit_, {0x01, high_, low_, 0, 2});
    if (reply.size() != 3 || reply[1] != 1) {
      throw std::runtime_error("invalid pump coil readback");
    }
    return reply[2] & 3U;
  }

  bool read()
  {
    const auto bits = read_bits();
    if (bits != 0 && bits != 3 && bits != intended_single_) {
      throw std::runtime_error("pump outputs disagree");
    }
    if (bits == 0 || bits == 3) {
      intended_single_ = 0;
    }
    last_bits_ = bits;
    return bits != 0;
  }

  void setup(
    rclcpp::Node & node, const std::array<int, 3> & outputs, int second,
    std::function<void()> refresh)
  {
    using Trigger = std_srvs::srv::Trigger;
    if (second != outputs[0] + 1 || second == outputs[1] || second == outputs[2]) {
      throw std::invalid_argument("second pump must use the next coil, distinct from both valves");
    }
    const auto left =
      node.get_parameter("digital.outputs.vacuum_pump_relay.left_do_address").as_int();
    if (left == -1) {
      return;
    }
    if (left != outputs[0] && left != second) {
      throw std::invalid_argument("left pump must be one of the two configured coils");
    }
    left_first_ = left == outputs[0];
    publisher_ = node.create_publisher<std_msgs::msg::UInt8>("~/pump/state", 1);
    for (size_t i = 0; i < 2; ++i) {
      services_[i] = node.create_service<Trigger>(
        i == 0 ? "~/pump/left/start" : "~/pump/right/start",
        [this, i, refresh](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          try {
            start_one((i == 0) == left_first_);
            response->success = true;
            response->message = "pump coil confirmed";
          } catch (const std::exception & error) {
            client_.close();
            response->success = false;
            response->message = error.what();
          }
          refresh();
        });
    }
  }

  void publish(bool valid) const
  {
    if (!publisher_) {
      return;
    }
    std_msgs::msg::UInt8 message;
    // Bit 0 is left, bit 1 right, independent of PLC address order.
    message.data = !valid ? 255U
                   : left_first_
                     ? last_bits_
                     : static_cast<uint8_t>(((last_bits_ & 1U) << 1) | (last_bits_ >> 1));
    publisher_->publish(message);
  }

  void start_one(bool first)
  {
    read();  // Refuse an unexplained partial pair before issuing a new write.
    const auto wanted = static_cast<uint8_t>(last_bits_ | (first ? 1U : 2U));
    if (wanted == last_bits_) {
      return;
    }
    const auto address = static_cast<uint16_t>((high_ << 8) + low_ + (first ? 0 : 1));
    const std::vector<uint8_t> command{
      0x05, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address), 0xff, 0};
    if (client_.transact(unit_, command) != command || read_bits() != wanted) {
      throw std::runtime_error("single pump write/readback mismatch");
    }
    intended_single_ = wanted == 3 ? 0 : wanted;
    last_bits_ = wanted;
  }

  void set(bool enabled, bool & attempted)
  {
    const uint8_t wanted = enabled ? 3 : 0;
    intended_single_ = 0;
    if (read_bits() != wanted) {
      attempted = true;
      const auto reply = client_.transact(unit_, {0x0F, high_, low_, 0, 2, 1, wanted});
      if (reply != std::vector<uint8_t>{0x0F, high_, low_, 0, 2}) {
        throw std::runtime_error("pump pair write echo mismatch");
      }
      if (read() != enabled) {
        throw std::runtime_error("pump pair readback mismatch");
      }
    }
    last_bits_ = wanted;
  }

private:
  bool left_first_{false};
  uint8_t intended_single_{0}, last_bits_{0};
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr publisher_;
  std::array<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr, 2> services_{};
  infra_modbus::Client & client_;
  uint8_t unit_, high_, low_;
};
}  // namespace periph_plc_io
#endif
