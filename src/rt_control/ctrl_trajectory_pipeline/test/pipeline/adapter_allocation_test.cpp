#include "ctrl_trajectory_pipeline/pipeline/interpolation_adapter.hpp"
#include "ctrl_trajectory_pipeline/pipeline/pipeline.hpp"
#include "allocation_probe.hpp"
#include <iostream>

int main()
{
  using namespace trajectory_pipeline;
  constexpr std::uint64_t period = 1000000;
  const ci::ResourceLimits limits{14, 24576, 100, 1000};
  for (bool native : {false, true}) {
    std::unique_ptr<PreparedTrajectory<14>> task;
    if (native) {
      auto input = std::make_unique<TimeOptInput>();
      input->function = {
        {14, {0, 0, 0, 0, 1, 1, 1, 1}, std::vector<double>(56, 0)},
        {1, {0, 0, 0, 0, 1, 1, 1, 1}, {4, 4, 4, 4}},
        {0, .2, .5, .8, 1},
        1e-10};
      task = TimeOptLibraryFactory<14>(limits).prepare(std::move(input));
    } else {
      auto points = std::make_unique<Waypoints<14>>();
      for (std::uint64_t i = 0; i < 20000; ++i) {
        Knot<14> p;
        p.offset_ns = i * period;
        points->append(p);
      }
      task = QuinticLibraryFactory<14>(limits, .01).prepare(std::move(points));
    }
    const auto count = (task->duration_ns() + period - 1) / period + 1;
    Pipeline<14> pipeline({period, 4, 8192, 64, 64 * 1024 * 1024});
    if (!pipeline.submit(task, 0)) return 1;
    allocations = 0;
    releases = 0;
    bool correct = true;
    Sample<14> out;
    audited = true;
    for (std::uint64_t i = 0; i < count; ++i) {
      pipeline.step({8, 32});
      if (pipeline.take(i * period, 0, 4, out) != Playback::sample) correct = false;
    }
    pipeline.step({8, 32});
    audited = false;
    if (!correct || allocations || releases || pipeline.reclaim() != 1 || pipeline.retained_bytes())
      return 1;
    std::cout << (native ? "timeopt" : "quintic") << ": samples=" << count
              << " allocations=0 releases=0\n";
  }
}
