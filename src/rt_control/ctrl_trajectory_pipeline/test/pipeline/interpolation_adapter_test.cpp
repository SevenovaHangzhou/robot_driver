#include "ctrl_trajectory_pipeline/pipeline/joint_mapping.hpp"
#include "ctrl_trajectory_pipeline/pipeline/pipeline.hpp"
#include <iostream>

using namespace trajectory_pipeline;
#define CHECK(x)                                                                      \
  do {                                                                                \
    if (!(x)) throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #x); \
  } while (false)
constexpr std::uint64_t tick = 1000000;
const ci::ResourceLimits resources{2, 24576, 100, 1000};  // explicit test budgets
template <class F>
void rejects(F f)
{
  try {
    f();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("invalid input accepted");
}
ci::TimeOptTrajectory function(double duration = .5)
{
  return {
    {2, {0, 0, 0, 0, 1, 1, 1, 1}, {0, 0, 0, 0, 0, 0, 1, 2}},
    {1, {0, 0, 0, 0, 1, 1, 1, 1}, std::vector<double>(4, 1 / (duration * duration))},
    {0, .2, .5, .8, 1},
    1e-10};
}
int main()
{
  try {
    InputRouter<2> router;
    router.add_algorithm("quintic", std::make_unique<QuinticLibraryFactory<2>>(resources, .01));
    router.add_algorithm("timeopt", std::make_unique<TimeOptLibraryFactory<2>>(resources));
    router.add_route("points", "quintic");
    router.add_route("function", "timeopt");
    router.freeze();
    for (const std::string route : {"points", "function"}) {
      std::unique_ptr<InputPayload> payload;
      if (route == "points") {
        auto p = std::make_unique<Waypoints<2>>();
        for (std::uint64_t i = 0; i <= 50; ++i) {
          Knot<2> k;
          k.offset_ns = i * 10 * tick;
          double t = static_cast<double>(i) * .01;
          for (std::size_t j = 0; j < 2; ++j) {
            const double scale = static_cast<double>(j + 1);
            k.q[j] = scale * 8 * t * t * t;
            k.v[j] = scale * 24 * t * t;
            k.a[j] = scale * 48 * t;
          }
          p->append(k);
        }
        payload = std::move(p);
      } else {
        auto p = std::make_unique<TimeOptInput>();
        p->function = function();
        payload = std::move(p);
      }
      auto task = router.prepare(route, std::move(payload));
      CHECK(task->duration_ns() == 500 * tick);
      Pipeline<2> pipeline({tick, 4, 8192, 32, 16 * 1024 * 1024});
      const auto retained = task->retained_bytes();
      CHECK(pipeline.submit(task, 0));
      CHECK(pipeline.retained_bytes() == retained);
      Sample<2> out;
      for (std::uint64_t i = 0; i <= 500; ++i) {
        auto work = pipeline.step({4, 8});
        CHECK(work.samples <= 4 && work.credits <= 8);
        CHECK(pipeline.take(i * tick, 0, 4, out) == Playback::sample);
        const double t = static_cast<double>(i) * .001;
        for (std::size_t j = 0; j < 2; ++j) {
          const double scale = static_cast<double>(j + 1);
          CHECK(std::abs(out.q[j] - scale * 8 * t * t * t) < 1e-12);
          CHECK(std::abs(out.v[j] - scale * 24 * t * t) < 1e-10);
          CHECK(std::abs(out.a[j] - scale * 48 * t) < 1e-7);
        }
      }
      CHECK(out.final);
      pipeline.step({4, 8});
      CHECK(pipeline.reclaim() == 1);
    }
    // Exact endpoint must survive ns quantization both up and down.
    for (double duration : {.0015000004, .0015000006}) {
      auto payload = std::make_unique<TimeOptInput>();
      payload->function = function(duration);
      auto task = router.prepare("function", std::move(payload));
      Pipeline<2> pipeline({tick, 4, 8192, 32, 16 * 1024 * 1024});
      CHECK(pipeline.submit(task, 0));
      pipeline.step({4, 8});
      Sample<2> out;
      for (std::uint64_t i = 0; i < 3; ++i)
        CHECK(pipeline.take(i * tick, 0, 4, out) == Playback::sample);
      CHECK(out.final && std::abs(out.q[0] - 1) < 1e-12);
    }
    const std::array<std::string, 2> expected{"axis_a", "axis_b"};
    const std::vector<std::string> reversed{"axis_b", "axis_a"};
    auto reordered = map_timeopt(function(), reversed, expected);
    CHECK(
      reordered->function.path.coefficients[6] == 2 &&
      reordered->function.path.coefficients[7] == 1);
    auto mapped = router.prepare("function", std::move(reordered));
    Sample<2> out;
    CHECK(
      mapped->advance(500 * tick, out) == AlgorithmStep::sample && out.q[0] == 2 && out.q[1] == 1);
    Waypoints<2> points;
    Knot<2> knot;
    knot.q = {1, 2};
    knot.v = {3, 4};
    knot.a = {5, 6};
    points.append(knot);
    auto reordered_points = map_points(points, reversed, expected);
    CHECK(reordered_points->points()[0].q[0] == 2 && reordered_points->points()[0].a[1] == 5);
    rejects([&] { joint_mapping(std::vector<std::string>{"axis_a", "axis_a"}, expected); });
    rejects([&] { joint_mapping(std::vector<std::string>{"axis_a", "unknown"}, expected); });
    rejects([&] { router.prepare("points", std::make_unique<TimeOptInput>()); });
    rejects([&] {
      auto p = std::make_unique<TimeOptInput>();
      p->function = function();
      p->function.path.dimensions = 1;
      router.prepare("function", std::move(p));
    });
    rejects([&] {
      auto p = std::make_unique<TimeOptInput>();
      p->function = function();
      p->function.squared_speed.coefficients[0] = 0;
      router.prepare("function", std::move(p));
    });
    // Adapter reports library failure, including out-of-domain, as no sample.
    CHECK(mapped->advance(501 * tick, out) == AlgorithmStep::error);
    std::cout << "PASS: both library routes, bounded pipeline, memory ownership, exact endpoints, "
                 "joint mapping and rejected inputs\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
