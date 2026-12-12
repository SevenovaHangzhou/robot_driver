// Offline file adapter only. This format is a test fixture, not a motion protocol.
#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
namespace ci = ctrl_trajectory_interpolation;
void read(std::istream & in, std::vector<double> & v, std::size_t n)
{
  v.resize(n);
  for (double & x : v) {
    in >> x;
  }
}
void spline(std::istream & in, ci::CubicBSpline & s)
{
  std::size_t nk, nc;
  in >> s.dimensions >> nk >> nc;
  read(in, s.knots, nk);
  read(in, s.coefficients, nc);
}
int main(int argc, char ** argv)
{
  try {
    if (argc != 3) {
      throw std::invalid_argument("usage: interpolation_offline fixture.txt output.csv");
    }
    std::ifstream in(argv[1]);
    ci::ResourceLimits limits{};
    in >> limits.max_joints >> limits.max_points >> limits.max_spline_coefficients >>
      limits.max_time_grid_points;
    ci::PointTrajectory points{};
    std::size_t n;
    in >> points.joints >> n;
    read(in, points.times, n);
    read(in, points.positions, n * points.joints);
    read(in, points.velocities, n * points.joints);
    read(in, points.accelerations, n * points.joints);
    ci::TimeOptTrajectory native;
    spline(in, native.path);
    spline(in, native.squared_speed);
    in >> n >> native.time_tolerance_seconds;
    read(in, native.progress_grid, n);
    std::vector<double> fractions;
    in >> n;
    read(in, fractions, n);
    if (!in) {
      throw std::invalid_argument("Truncated fixture");
    }
    const auto before = std::chrono::steady_clock::now();
    const auto quintic = ci::PreparedTrajectory::quintic(points, .01, limits);
    const auto middle = std::chrono::steady_clock::now();
    const auto direct = ci::PreparedTrajectory::timeopt(native, limits);
    const auto after = std::chrono::steady_clock::now();
    std::cerr << std::setprecision(17) << "prepare_us quintic="
              << std::chrono::duration<double, std::micro>(middle - before).count()
              << " timeopt=" << std::chrono::duration<double, std::micro>(after - middle).count()
              << '\n';
    std::vector<double> q(points.joints), v(points.joints), a(points.joints);
    const ci::StateView out{q.data(), v.data(), a.data(), points.joints};
    std::ofstream csv(argv[2]);
    csv << "method,t,axis,q,v,a\n" << std::setprecision(17);
    for (const auto * curve : {&quintic, &direct}) {
      const std::string name = curve == &quintic ? "quintic" : "timeopt";
      for (double f : fractions) {
        const double t = f * curve->duration();
        if (curve->sample(t, out) != ci::SampleStatus::Ok) {
          throw std::runtime_error("Sample failed");
        }
        for (std::size_t j = 0; j < q.size(); ++j) {
          csv << name << ',' << t << ',' << j << ',' << q[j] << ',' << v[j] << ',' << a[j] << '\n';
        }
      }
      const auto start = std::chrono::steady_clock::now();
      double checksum = 0;
      for (int i = 0; i < 100000; ++i) {
        const double t = static_cast<double>(i % 1001) / 1000 * curve->duration();
        if (curve->sample(t, out) != ci::SampleStatus::Ok) {
          throw std::runtime_error("Timed sample failed");
        }
        checksum += q[0] + v[0] + a[0];
      }
      std::cerr << name << " mean_us="
                << std::chrono::duration<double, std::micro>(
                     std::chrono::steady_clock::now() - start)
                       .count() /
                     100000
                << " duration=" << curve->duration() << " checksum=" << checksum << '\n';
    }
    if (!csv) {
      throw std::runtime_error("Output write failed");
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
