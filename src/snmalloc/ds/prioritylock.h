#pragma once

#include "../aal/aal.h"
#include "../pal/pal.h"
#include "snmalloc/stl/atomic.h"

#ifdef SNMALLOC_PRIORITY_LOCK
#  if defined(__linux__)
#    include <errno.h>
#    include <linux/futex.h>
#    include <sys/syscall.h>
#    include <unistd.h>
#  elif defined(__APPLE__)
#    include <os/lock.h>
#  elif defined(_WIN32)
#    include <windows.h>
#  else
#    error "SNMALLOC_PRIORITY_LOCK: no lock for this platform"
#  endif

namespace snmalloc
{
  /**
   * Replaces CombiningLock where a real-time thread and ordinary threads
   * share it: waiters sleep instead of spinning, and each request is run by
   * the thread that made it.
   *
   * - Linux: a priority-inheritance futex. The holder runs at the priority of
   *   its highest waiter until it unlocks.
   * - macOS: os_unfair_lock, which records its owner; the kernel resolves
   *   priority inversions through it.
   * - Windows: SRWLOCK. User-mode Windows has no lock with priority
   *   inheritance. Waiters sleep, so a holder on the same core can run, but
   *   it keeps its own priority: a mid-priority thread can still delay it.
   *
   * Linux: the kernel identifies the owner by its thread id. It is asked for at
   * each lock() rather than cached: a cached one would be the parent's in the
   * child of a fork(), and the lock is taken once per refill of a thread's
   * chunk cache only.
   */
  class PriorityLock
  {
#  if defined(__linux__)
    stl::Atomic<unsigned> word{0};
#    if defined(__SANITIZE_THREAD__) || \
      defined(SNMALLOC_THREAD_SANITIZER_ENABLED)
    // The kernel hands the lock over: ThreadSanitizer cannot see that.
    stl::Atomic<unsigned> handover{0};
#    endif
    // Thread id of the owner; only the owner accesses it.
    unsigned owner{0};

    long futex(int op)
    {
      return syscall(SYS_futex, &word, op, 0, nullptr, nullptr, 0);
    }

    SNMALLOC_SLOW_PATH void lock_slow()
    {
      const int keep = errno;
      while (futex(FUTEX_LOCK_PI_PRIVATE) != 0)
      {
        if (errno != EINTR && errno != EAGAIN)
          error("Priority lock: FUTEX_LOCK_PI failed.");
      }
      errno = keep;
    }

    SNMALLOC_SLOW_PATH void unlock_slow()
    {
      const int keep = errno;
      if (futex(FUTEX_UNLOCK_PI_PRIVATE) != 0)
        error("Priority lock: FUTEX_UNLOCK_PI failed.");
      errno = keep;
    }

  public:
    void lock()
    {
      const auto tid = static_cast<unsigned>(syscall(SYS_gettid));
      unsigned expected = 0;
      if (SNMALLOC_UNLIKELY(!word.compare_exchange_strong(
            expected, tid, stl::memory_order_acquire)))
        lock_slow();
#    if defined(__SANITIZE_THREAD__) || \
      defined(SNMALLOC_THREAD_SANITIZER_ENABLED)
      (void)handover.load(stl::memory_order_acquire);
#    endif
      owner = tid;
    }

    void unlock()
    {
      unsigned expected = owner;
#    if defined(__SANITIZE_THREAD__) || \
      defined(SNMALLOC_THREAD_SANITIZER_ENABLED)
      handover.store(1, stl::memory_order_release);
#    endif
      // Fails when the kernel set FUTEX_WAITERS.
      if (SNMALLOC_UNLIKELY(!word.compare_exchange_strong(
            expected, 0, stl::memory_order_release)))
        unlock_slow();
    }
#  elif defined(__APPLE__)
    os_unfair_lock l = OS_UNFAIR_LOCK_INIT;

  public:
    void lock()
    {
      if (SNMALLOC_LIKELY(os_unfair_lock_trylock(&l)))
        return;
      os_unfair_lock_lock(&l);
    }

    void unlock()
    {
      os_unfair_lock_unlock(&l);
    }
#  else
    SRWLOCK l = SRWLOCK_INIT;

  public:
    void lock()
    {
      if (SNMALLOC_LIKELY(TryAcquireSRWLockExclusive(&l)))
        return;
      AcquireSRWLockExclusive(&l);
    }

    void unlock()
    {
      ReleaseSRWLockExclusive(&l);
    }
#  endif

    constexpr PriorityLock() = default;
  };

  template<typename F>
  inline void with(PriorityLock& lock, F&& f)
  {
    PreventFork pf;
    snmalloc::UNUSED(pf);
    lock.lock();
    f();
    lock.unlock();
  }
} // namespace snmalloc
#endif
