#ifndef PERIPH_PLC_IO__PRESSURE_SAMPLE_HPP_
#define PERIPH_PLC_IO__PRESSURE_SAMPLE_HPP_

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace periph_plc_io
{
struct PressureConfig
{
  std::string channel;
  std::string sensor_id;
  int address;
  double raw_at_zero_kpa;
  double raw_at_full_scale;
  double full_scale_kpa;
  int valid_raw_min;
  int valid_raw_max;

  bool valid() const
  {
    return !sensor_id.empty() && std::isfinite(raw_at_zero_kpa) &&
           std::isfinite(raw_at_full_scale) && std::isfinite(full_scale_kpa) &&
           raw_at_full_scale > raw_at_zero_kpa && valid_raw_max >= valid_raw_min;
  }
};

struct PressureSample
{
  int32_t stamp_sec{0};
  uint32_t stamp_nanosec{0};
  uint16_t raw{0};
  float pressure_kpa{std::numeric_limits<float>::quiet_NaN()};
  bool valid{false};
  std::string error;
};
}  // namespace periph_plc_io
#endif
