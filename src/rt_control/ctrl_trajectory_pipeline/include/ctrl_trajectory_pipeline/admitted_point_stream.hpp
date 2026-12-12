#ifndef CTRL_TRAJECTORY_PIPELINE__ADMITTED_POINT_STREAM_HPP_
#define CTRL_TRAJECTORY_PIPELINE__ADMITTED_POINT_STREAM_HPP_

#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include <memory>

namespace ctrl_trajectory_pipeline
{
// One non-RT writer publishes consecutive admitted segments into storage reserved
// at construction. Published coefficients never change. Readers may run concurrently;
// the owner must keep this object alive until all readers have stopped.
class AdmittedPointStream
{
public:
  AdmittedPointStream(std::size_t joints, std::size_t total_segments, double duration);
  ~AdmittedPointStream();
  AdmittedPointStream(const AdmittedPointStream &) = delete;
  AdmittedPointStream & operator=(const AdmittedPointStream &) = delete;
  // False latches failure without publishing a partial segment. Only the last
  // declared segment may be final, and it must be final when appended.
  bool append(ctrl_trajectory_interpolation::PointSegmentView, bool final) noexcept;
  void fail() noexcept;
  bool point_segment(std::size_t, ctrl_trajectory_interpolation::PointSegmentView &) const noexcept;
  ctrl_trajectory_interpolation::SampleStatus sample(
    double seconds, ctrl_trajectory_interpolation::StateView) const noexcept;
  std::size_t joints() const noexcept;
  std::size_t point_segments() const noexcept;  // total declared segments
  double duration() const noexcept;
  double published_until() const noexcept;
  bool complete() const noexcept;
  bool failed() const noexcept;
  // Includes owned implementation/arrays; excludes sizeof(this) and allocator overhead.
  std::size_t storage_bytes() const noexcept;
  static std::size_t estimated_storage_bytes(std::size_t joints, std::size_t total_segments);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_trajectory_pipeline
#endif
