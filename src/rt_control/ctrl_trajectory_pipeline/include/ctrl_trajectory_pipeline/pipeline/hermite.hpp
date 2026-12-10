#pragma once
#include "trajectory_types.hpp"

namespace trajectory_pipeline
{
// Replaceable evaluator, used here to compare the scheduling core with the old
// offline experiments. It is not an algorithm selection for production.
template <std::size_t Axes, unsigned Degree>
class HermiteEvaluator
{
  static_assert(Degree == 3 || Degree == 5);

public:
  void prepare(const Knot<Axes> & l, const Knot<Axes> & r) noexcept
  {
    start_ = l.offset_ns;
    duration_ = static_cast<double>(r.offset_ns - l.offset_ns) * 1e-9;
    for (std::size_t j = 0; j < Axes; ++j) {
      auto & c = coefficients_[j];
      const auto displacement = r.q[j] - l.q[j];
      const auto v0 = l.v[j] * duration_, v1 = r.v[j] * duration_;
      c[0] = l.q[j];
      c[1] = v0;
      if constexpr (Degree == 3) {
        c[2] = 3 * displacement - 2 * v0 - v1;
        c[3] = -2 * displacement + v0 + v1;
        c[4] = c[5] = 0;
      } else {
        const auto a0 = l.a[j] * duration_ * duration_;
        const auto a1 = r.a[j] * duration_ * duration_;
        c[2] = a0 / 2;
        c[3] = 10 * displacement - 6 * v0 - 4 * v1 - 1.5 * a0 + 0.5 * a1;
        c[4] = -15 * displacement + 8 * v0 + 7 * v1 + 1.5 * a0 - a1;
        c[5] = 6 * displacement - 3 * v0 - 3 * v1 - 0.5 * a0 + 0.5 * a1;
      }
    }
  }
  void evaluate(std::uint64_t offset_ns, Sample<Axes> & out) const noexcept
  {
    const double u = static_cast<double>(offset_ns - start_) * 1e-9 / duration_;
    for (std::size_t j = 0; j < Axes; ++j) {
      const auto & c = coefficients_[j];
      out.q[j] = (((((c[5] * u + c[4]) * u + c[3]) * u + c[2]) * u + c[1]) * u + c[0]);
      out.v[j] =
        ((((5 * c[5] * u + 4 * c[4]) * u + 3 * c[3]) * u + 2 * c[2]) * u + c[1]) / duration_;
      out.a[j] =
        (((20 * c[5] * u + 12 * c[4]) * u + 6 * c[3]) * u + 2 * c[2]) / (duration_ * duration_);
    }
  }

private:
  std::array<std::array<double, 6>, Axes> coefficients_{};
  std::uint64_t start_{};
  double duration_{};
};

}  // namespace trajectory_pipeline
