#pragma once
#include <cstdlib>
#include <new>

namespace
{
thread_local bool audited = false;
thread_local std::size_t allocations = 0, releases = 0;
void note_allocate()
{
  if (audited) ++allocations;
}
void note_release(void * p)
{
  if (p && audited) ++releases;
}
}  // namespace
// Keep replacements out of line so GCC does not confuse their malloc/free
// implementation with a caller pairing new with free.
[[gnu::noinline]] void * operator new(std::size_t n)
{
  note_allocate();
  if (void * p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void * operator new[](std::size_t n)
{
  return ::operator new(n);
}
[[gnu::noinline]] void operator delete(void * p) noexcept
{
  note_release(p);
  std::free(p);
}
void operator delete[](void * p) noexcept
{
  ::operator delete(p);
}
void operator delete(void * p, std::size_t) noexcept
{
  ::operator delete(p);
}
void operator delete[](void * p, std::size_t) noexcept
{
  ::operator delete(p);
}
void * operator new(std::size_t n, std::align_val_t alignment)
{
  note_allocate();
  void * p = nullptr;
  if (::posix_memalign(&p, static_cast<std::size_t>(alignment), n ? n : 1) == 0) return p;
  throw std::bad_alloc();
}
void * operator new[](std::size_t n, std::align_val_t alignment)
{
  return ::operator new(n, alignment);
}
void operator delete(void * p, std::align_val_t) noexcept
{
  ::operator delete(p);
}
void operator delete[](void * p, std::align_val_t) noexcept
{
  ::operator delete(p);
}
void operator delete(void * p, std::size_t, std::align_val_t) noexcept
{
  ::operator delete(p);
}
void operator delete[](void * p, std::size_t, std::align_val_t) noexcept
{
  ::operator delete(p);
}
