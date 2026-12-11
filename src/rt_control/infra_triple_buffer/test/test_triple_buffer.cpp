#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>

#include "infra_triple_buffer/triple_buffer.hpp"

namespace infra_triple_buffer
{
namespace
{

struct Snapshot
{
  std::uint64_t generation{0U};
  std::array<std::uint64_t, 64U> values{};
};

void publish(TripleBuffer<Snapshot> & exchange, std::uint64_t generation)
{
  auto & slot = exchange.writingSlot();
  slot.generation = generation;
  for (std::size_t i = 0U; i < slot.values.size(); ++i) {
    slot.values[i] = generation ^ i;
  }
  exchange.publish();
}

bool coherent(const Snapshot & snapshot)
{
  for (std::size_t i = 0U; i < snapshot.values.size(); ++i) {
    if (snapshot.values[i] != (snapshot.generation ^ i)) {
      return false;
    }
  }
  return true;
}

TEST(TripleBuffer, NoPublicationReturnsNull)
{
  TripleBuffer<Snapshot> exchange;
  EXPECT_EQ(exchange.acquire(), nullptr);
  publish(exchange, 1U);
  ASSERT_NE(exchange.acquire(), nullptr);
  EXPECT_EQ(exchange.acquire(), nullptr);
}

TEST(TripleBuffer, ConsecutivePublicationsReturnLatest)
{
  TripleBuffer<Snapshot> exchange;
  for (std::uint64_t generation = 1U; generation <= 100U; ++generation) {
    publish(exchange, generation);
  }
  const auto * latest = exchange.acquire();
  ASSERT_NE(latest, nullptr);
  EXPECT_EQ(latest->generation, 100U);
  EXPECT_TRUE(coherent(*latest));
}

TEST(TripleBuffer, ReadingSlotRemainsStableUntilNextSuccessfulAcquire)
{
  TripleBuffer<Snapshot> exchange;
  publish(exchange, 1U);
  const auto * held = exchange.acquire();
  ASSERT_NE(held, nullptr);
  EXPECT_EQ(exchange.acquire(), nullptr);
  for (std::uint64_t generation = 2U; generation <= 100U; ++generation) {
    publish(exchange, generation);
    EXPECT_EQ(held->generation, 1U);
    EXPECT_TRUE(coherent(*held));
  }
  const auto * latest = exchange.acquire();
  ASSERT_NE(latest, nullptr);
  EXPECT_EQ(latest->generation, 100U);
  EXPECT_TRUE(coherent(*latest));
}

TEST(TripleBuffer, MillionPublicationsNeverTearOrOverwriteTheReadingSlot)
{
  TripleBuffer<Snapshot> exchange;
  constexpr std::uint64_t count = 1'000'000U;
  std::atomic_bool done{false};
  std::thread producer([&] {
    for (std::uint64_t generation = 1U; generation <= count; ++generation) {
      publish(exchange, generation);
    }
    done.store(true, std::memory_order_release);
  });
  std::uint64_t previous = 0U;
  bool ok = true;
  while (previous < count) {
    // Read done before acquire so a completed producer's last publication is visible.
    const bool finished = done.load(std::memory_order_acquire);
    if (const auto * snapshot = exchange.acquire()) {
      const auto generation = snapshot->generation;
      if (generation <= previous || !coherent(*snapshot)) {
        ok = false;
        break;
      }
      std::this_thread::yield();
      if (snapshot->generation != generation || !coherent(*snapshot)) {
        ok = false;
        break;
      }
      previous = generation;
    } else if (finished) {
      break;
    } else {
      std::this_thread::yield();
    }
  }
  producer.join();
  EXPECT_TRUE(ok);
  EXPECT_EQ(previous, count);
}

}  // namespace
}  // namespace infra_triple_buffer
