#ifndef PERIPH_PLC_IO__PLC_STATE_RECORD_HPP_
#define PERIPH_PLC_IO__PLC_STATE_RECORD_HPP_

#include <optional>
#include <string>
#include <tuple>

#include "rclcpp/rclcpp.hpp"
#include "rt_control_interfaces/msg/plc_io_state.hpp"

namespace periph_plc_io
{
// Record the exact published sample at the source, even when DDS or the web is down.
class PlcStateRecord
{
public:
  using State = rt_control_interfaces::msg::PlcIoState;

  void update(
    State & state, const std::string & digital, const std::string & analog,
    const std::string & left, const std::string & right, const rclcpp::Logger & logger)
  {
    auto append = [&](const char * source, const std::string & error) {
      if (error.empty()) return;
      if (!state.error.empty()) state.error += "; ";
      state.error += source + error;
    };
    append("DI/DO: ", digital);
    append("AI/AO: ", analog);
    append("left pressure: ", left);
    append("right pressure: ", right);

    if (!state.hardware_configured) return;
    // Raw values and stamps change every poll. Only changes in health need a snapshot.
    const Health health{
      state.connected,
      state.data_fresh,
      state.pump_output_valid,
      state.left_valve_output_valid,
      state.right_valve_output_valid,
      state.left_pressure_valid,
      state.right_pressure_valid,
      state.error};
    const bool healthy = state.data_fresh && state.error.empty();
    if (healthy) last_valid_ = state.header.stamp;
    if (previous_ && *previous_ == health) return;
    const bool initial = !previous_;
    previous_ = health;
    if (healthy && initial) return;
    const auto sample = rt_control_interfaces::msg::to_yaml(state, true);
    if (healthy) {
      RCLCPP_INFO(logger, "/plc/io_state recovered %s", sample.c_str());
    } else {
      const auto last = last_valid_ ? builtin_interfaces::msg::to_yaml(*last_valid_, true) : "none";
      RCLCPP_WARN(logger, "/plc/io_state fault last_valid=%s %s", last.c_str(), sample.c_str());
    }
  }

private:
  using Health = std::tuple<bool, bool, bool, bool, bool, bool, bool, std::string>;
  std::optional<Health> previous_;
  std::optional<builtin_interfaces::msg::Time> last_valid_;
};
}  // namespace periph_plc_io

#endif  // PERIPH_PLC_IO__PLC_STATE_RECORD_HPP_
