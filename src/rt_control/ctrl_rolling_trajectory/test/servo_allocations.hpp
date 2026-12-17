#pragma once
#include <cstddef>
namespace servo_test
{
extern thread_local bool tracking;
extern thread_local std::size_t allocations;
}  // namespace servo_test
