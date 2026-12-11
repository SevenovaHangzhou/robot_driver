#include <gtest/gtest.h>

#include "periph_bms/bus_pack_selection.hpp"

#include <array>

namespace
{
using periph_bms::BusPackSelection;
using periph_bms::PackState;
using periph_bms::select_bus_pack;

void respond(PackState & state, std::uint8_t address, double at)
{
  periph_bms::GoldenPhoenixPack decoder{periph_bms::ByteOrder::kBigEndian, address, 0x40};
  const std::array<std::uint8_t, 8> total{0x01, 0xeb, 0, 0, 0x75, 0x30, 0x01, 0xa2};
  ASSERT_TRUE(decoder.ingest(
    state, periph_bms::make_can_id(0x90, 0x40, address), total.data(), total.size(), at));
}

TEST(BusPackSelection, RoutesEitherAddressWithoutChangingSlot)
{
  PackState first, second;
  EXPECT_EQ(select_bus_pack(first, second, 10.0, 3.0), BusPackSelection::kOffline);
  respond(second, 2, 10.0);
  EXPECT_EQ(select_bus_pack(first, second, 10.1, 3.0), BusPackSelection::kSecondary);
  EXPECT_NEAR(*second.sample.voltage_v, 49.1, 0.001);
  EXPECT_NEAR(*second.sample.soc_fraction, 0.418, 0.001);
  EXPECT_EQ(select_bus_pack(first, second, 13.01, 3.0), BusPackSelection::kOffline);
  respond(first, 1, 14.0);
  EXPECT_EQ(select_bus_pack(first, second, 14.1, 3.0), BusPackSelection::kPrimary);
}

TEST(BusPackSelection, RejectsOverlapUntilOldAddressExpires)
{
  PackState first, second;
  respond(first, 1, 10.0);
  respond(second, 2, 11.0);
  EXPECT_EQ(select_bus_pack(first, second, 11.1, 3.0), BusPackSelection::kAmbiguous);
  EXPECT_EQ(select_bus_pack(first, second, 13.0, 3.0), BusPackSelection::kAmbiguous);
  EXPECT_EQ(select_bus_pack(first, second, 13.01, 3.0), BusPackSelection::kSecondary);
  EXPECT_EQ(select_bus_pack(first, second, 14.01, 3.0), BusPackSelection::kOffline);
}

TEST(BusPackSelection, MissingAlarmFramesDoNotHideSecondRespondingAddress)
{
  PackState first, second;
  respond(first, 1, 10.0);
  first.mos_frame_s = first.fault_frame_s = 10.0;
  respond(second, 2, 10.0);
  ASSERT_TRUE(first.status_fresh(10.1, 3.0));
  ASSERT_FALSE(second.status_fresh(10.1, 3.0));
  EXPECT_EQ(select_bus_pack(first, second, 10.1, 3.0), BusPackSelection::kAmbiguous);
}

TEST(BusPackSelection, FutureOrMalformedSamplesAreNotCandidates)
{
  PackState first, second;
  respond(first, 1, 10.0);
  EXPECT_EQ(select_bus_pack(first, second, 9.0, 3.0), BusPackSelection::kOffline);
  periph_bms::GoldenPhoenixPack decoder{periph_bms::ByteOrder::kBigEndian, 2, 0x40};
  const std::array<std::uint8_t, 8> data{};
  EXPECT_FALSE(
    decoder.ingest(second, periph_bms::make_can_id(0x90, 0x40, 2), data.data(), 7, 11.0));
  EXPECT_EQ(select_bus_pack(first, second, 11.0, 3.0), BusPackSelection::kPrimary);
}
}  // namespace
