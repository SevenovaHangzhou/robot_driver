#include <new>
#include <cstdlib>
#include "servo_allocations.hpp"
namespace servo_test
{
thread_local bool tracking = false;
thread_local std::size_t allocations = 0;
[[gnu::noinline]] void freeMemory(void * ptr) noexcept
{
  std::free(ptr);
}
}  // namespace servo_test
void * operator new(std::size_t n)
{
  if (servo_test::tracking) ++servo_test::allocations;
  if (auto * p = std::malloc(n ? n : 1U)) return p;
  throw std::bad_alloc();
}
void * operator new[](std::size_t n)
{
  return ::operator new(n);
}
void operator delete(void * p) noexcept
{
  servo_test::freeMemory(p);
}
void operator delete[](void * p) noexcept
{
  servo_test::freeMemory(p);
}
void operator delete(void * p, std::size_t) noexcept
{
  servo_test::freeMemory(p);
}
void operator delete[](void * p, std::size_t) noexcept
{
  servo_test::freeMemory(p);
}
