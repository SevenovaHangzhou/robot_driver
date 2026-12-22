#include "ctrl_whole_body_rolling/rolling_authority.hpp"

#include <limits>

#include "robot_system_interfaces/msg/error_code.hpp"

namespace ctrl_whole_body_rolling
{
namespace
{
using Code = robot_system_interfaces::msg::ErrorCode;
using Request = RollingAuthority::Request;
using Slot = RollingAuthority::Slot;

bool allowed(std::uint8_t role, std::uint8_t scope) noexcept
{
  return (role == Slot::MOTION && (scope == Slot::UPPER || scope == Slot::WHOLE_BODY)) ||
         (role == Slot::NAVIGATION && scope == Slot::BASE);
}

const char * message(std::uint32_t code) noexcept
{
  switch (code) {
    case Code::SUCCESS:
      return "";
    case Code::INVALID_GOAL:
      return "Invalid operation, scope or request identity";
    case Code::VERSION_MISMATCH:
      return "Query current activation and authority generations";
    case Code::SAFETY_DENIED:
      return "Unavailable source binding or unauthorized resource";
    case Code::NOT_READY:
      return "Fresh, stationary and uncommitted resources required";
    case Code::GOAL_REJECTED:
      return "Resource already held";
    default:
      return "Authority generation exhausted";
  }
}
}  // namespace

void RollingAuthority::activate(const ActivationSession & session) noexcept
{
  deactivate();
  session_ = session;
}

void RollingAuthority::deactivate() noexcept
{
  session_ = {};
  upper_ = {};
  base_ = {};
  generation_ = 0;
}

bool RollingAuthority::permits(
  const Source & source, std::uint8_t scope, std::uint64_t generation) const noexcept
{
  if (!generation || !allowed(source.role, scope) || source.instance == ActivationSession{}) {
    return false;
  }
  const auto matches = [&](const Resource & resource) {
    return resource.slot.scope == scope && resource.slot.generation == generation &&
           resource.holder == source;
  };
  return (!(scope & Slot::UPPER) || matches(upper_)) && (!(scope & Slot::BASE) || matches(base_));
}

std::uint32_t RollingAuthority::mutate(
  const Request & request, const Source & caller, const Readiness & state)
{
  const auto scope = request.scope;
  const bool upper = (scope & Slot::UPPER) != 0;
  const bool base = (scope & Slot::BASE) != 0;
  const bool acquire = request.operation == Request::ACQUIRE;
  if (
    (!acquire && request.operation != Request::RELEASE) || !scope || scope > Slot::WHOLE_BODY ||
    request.request_id.uuid == ActivationSession{} ||
    (!upper && request.expected_upper_generation) || (!base && request.expected_base_generation)) {
    return Code::INVALID_GOAL;
  }
  if (request.activation_session.uuid != session_) {
    return Code::VERSION_MISMATCH;
  }
  if (!allowed(caller.role, scope) || caller.instance == ActivationSession{}) {
    return Code::SAFETY_DENIED;
  }

  // Only the last committed operation of each slot can be retried. A changed
  // request, caller or partially superseded pair never replays a grant.
  const auto same_id = [&](const Resource & resource) {
    return resource.slot.last_change_request_id == request.request_id;
  };
  if (same_id(upper_) || same_id(base_)) {
    const auto same = [&](const Resource & resource) {
      return same_id(resource) && resource.last_caller == caller &&
             resource.last_request == request;
    };
    return (!upper || same(upper_)) && (!base || same(base_)) ? Code::SUCCESS : Code::INVALID_GOAL;
  }
  if (
    (upper && request.expected_upper_generation != upper_.slot.generation) ||
    (base && request.expected_base_generation != base_.slot.generation)) {
    return Code::VERSION_MISMATCH;
  }
  if (acquire) {
    if ((upper && upper_.slot.owner) || (base && base_.slot.owner)) {
      return Code::GOAL_REJECTED;
    }
  } else if (!permits(caller, scope, upper ? upper_.slot.generation : base_.slot.generation)) {
    return Code::SAFETY_DENIED;
  }
  if (
    !state.fresh || !state.epoch || state.pending || state.fault || (upper && !state.upper_held) ||
    (base && !state.base_held)) {
    return Code::NOT_READY;
  }
  if (generation_ == std::numeric_limits<std::uint64_t>::max()) {
    return Code::INTERNAL_ERROR;
  }
  ++generation_;
  const auto commit = [&](Resource & resource) {
    resource.holder = acquire ? caller : Source{};
    resource.slot.owner = resource.holder.role;
    resource.slot.scope = acquire ? scope : 0;
    resource.slot.generation = generation_;
    resource.slot.last_change_request_id = request.request_id;
    resource.last_caller = caller;
    resource.last_request = request;
  };
  if (upper) {
    commit(upper_);
  }
  if (base) {
    commit(base_);
  }
  return Code::SUCCESS;
}

void RollingAuthority::manage(
  const Request & request, const Source & caller, const Readiness & state, Response & response)
{
  std::uint32_t code = Code::NOT_READY;
  if (session_ != ActivationSession{}) {
    upper_.slot.epoch = base_.slot.epoch = state.epoch;
    if (request.operation == Request::QUERY) {
      code = request == Request{} ? Code::SUCCESS : Code::INVALID_GOAL;
    } else {
      code = mutate(request, caller, state);
    }
  }
  response = Response{};
  response.activation_session.uuid = session_;
  response.upper = upper_.slot;
  response.base = base_.slot;
  response.accepted = code == Code::SUCCESS;
  response.error.code = code;
  response.error.retryable = code == Code::NOT_READY;
  response.error.severity = response.accepted ? response.error.OK : response.error.WARN;
  response.error.source = "rt_control";
  response.error.message = message(code);
}
}  // namespace ctrl_whole_body_rolling
