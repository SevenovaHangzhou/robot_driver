#ifndef PERIPH_BMS__BUS_PACK_SELECTION_HPP_
#define PERIPH_BMS__BUS_PACK_SELECTION_HPP_

#include "periph_bms/protocol/protocol.hpp"

namespace periph_bms
{
enum class BusPackSelection { kOffline, kPrimary, kSecondary, kAmbiguous };

// A fresh total-status response establishes address presence even if other frames are missing.
// Never hide a second responding pack by selecting whichever has a complete/healthy status first.
inline BusPackSelection select_bus_pack(
  const PackState & primary, const PackState & secondary, double now_s, double timeout_s) noexcept
{
  const bool first = primary.sample.is_fresh(now_s, timeout_s);
  const bool second = secondary.sample.is_fresh(now_s, timeout_s);
  if (first && second) {
    return BusPackSelection::kAmbiguous;
  }
  if (first) {
    return BusPackSelection::kPrimary;
  }
  return second ? BusPackSelection::kSecondary : BusPackSelection::kOffline;
}
}  // namespace periph_bms
#endif
