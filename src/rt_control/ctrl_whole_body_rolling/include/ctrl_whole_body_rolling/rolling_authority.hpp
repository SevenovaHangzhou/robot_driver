#ifndef CTRL_WHOLE_BODY_ROLLING__ROLLING_AUTHORITY_HPP_
#define CTRL_WHOLE_BODY_ROLLING__ROLLING_AUTHORITY_HPP_

#include <array>
#include <cstdint>

#include "ctrl_whole_body_rolling/whole_body_rolling_types.hpp"
#include "robot_rt_control_interfaces/srv/manage_rolling_authority.hpp"

namespace ctrl_whole_body_rolling
{
// Single serialized non-RT owner. Caller and publisher identities must come
// from a trusted binding outside the request payload.
class RollingAuthority final
{
public:
  using Service = robot_rt_control_interfaces::srv::ManageRollingAuthority;
  using Request = Service::Request;
  using Response = Service::Response;
  using Slot = robot_rt_control_interfaces::msg::AuthoritySlot;
  struct Source
  {
    std::uint8_t role{};
    ActivationSession instance{};
    bool operator==(const Source & other) const noexcept
    {
      return role == other.role && instance == other.instance;
    }
  };
  struct Readiness
  {
    std::uint64_t epoch{};
    bool fresh{}, fault{}, pending{}, upper_held{}, base_held{};
  };

  void activate(const ActivationSession & session) noexcept;
  void deactivate() noexcept;
  void manage(const Request &, const Source &, const Readiness &, Response &);
  bool permits(const Source &, std::uint8_t scope, std::uint64_t generation) const noexcept;
  const Slot & upper() const noexcept { return upper_.slot; }
  const Slot & base() const noexcept { return base_.slot; }

private:
  struct Resource
  {
    Slot slot{};
    Source holder{};
    Source last_caller{};
    Request last_request{};
  };
  std::uint32_t mutate(const Request &, const Source &, const Readiness &);
  ActivationSession session_{};
  Resource upper_{}, base_{};
  std::uint64_t generation_{};
};
}  // namespace ctrl_whole_body_rolling
#endif  // CTRL_WHOLE_BODY_ROLLING__ROLLING_AUTHORITY_HPP_
