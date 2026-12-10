#include "ctrl_trajectory_pipeline/pipeline/pipeline.hpp"
#include "allocation_probe.hpp"
#include <iostream>

int main()
{
  using namespace trajectory_pipeline;
  constexpr std::uint64_t period = 1000000;
  Pipeline<14> pipeline({period, 4, 8192, 64, 16 * 1024 * 1024});
  auto points = std::make_unique<Waypoints<14>>();
  for (std::uint64_t i = 0; i < 20000; ++i) {
    Knot<14> point;
    point.offset_ns = i * period;
    points->append(point);
  }
  auto algorithm = HermiteFactory<14, 5>().prepare(std::move(points));
  if (!pipeline.submit(algorithm, 0)) return 1;
  bool correct = true;
  Sample<14> output;
  audited = true;
  for (std::uint64_t i = 0; i < 20000; ++i) {
    pipeline.step({8, 32});
    if (pipeline.take(i * period, 0, 4, output) != Playback::sample) correct = false;
  }
  pipeline.step({8, 32});  // includes task retirement, but no destruction
  audited = false;
  const auto reclaimed = pipeline.reclaim();
  if (!correct || allocations || releases || reclaimed != 1 || pipeline.retained_bytes() != 0)
    return 1;
  std::cout << "PASS: 20000 samples, step/take C++ allocations=0, releases=0; non-RT reclaimed=1\n";
}
