/**
 * SNMALLOC_PRIORITY_LOCK: mutual exclusion, and use after a fork().  On Linux
 * the kernel identifies the owner by thread id, which differs in the child: a
 * wrong one only shows once another thread waits for the lock.
 */
#include <cstdio>
#include <test/setup.h>

#ifdef SNMALLOC_PRIORITY_LOCK
#  include <chrono>
#  include <snmalloc/snmalloc.h>
#  include <test/helpers.h>
#  include <thread>
#  include <vector>

// ThreadSanitizer does not support threads in the child of a fork().
#  if defined(__has_feature)
#    if __has_feature(thread_sanitizer)
#      define TEST_NO_FORK
#    endif
#  endif
#  if defined(_WIN32) || defined(__SANITIZE_THREAD__) || \
    defined(SNMALLOC_THREAD_SANITIZER_ENABLED)
#    define TEST_NO_FORK
#  endif
#  ifndef TEST_NO_FORK
#    include <signal.h>
#    include <sys/wait.h>
#    include <unistd.h>
#  endif

using namespace snmalloc;

static PriorityLock lock{};
static size_t counter = 0; // not atomic: the lock protects it

static void contend()
{
  constexpr size_t threads = 4;
  constexpr size_t rounds = 20000;
  counter = 0;
  std::vector<std::thread> ts;
  for (size_t t = 0; t < threads; t++)
    ts.emplace_back([] {
      for (size_t i = 0; i < rounds; i++)
        with(lock, [] { counter++; });
    });
  for (auto& t : ts)
    t.join();
  SNMALLOC_CHECK(counter == threads * rounds);
}

// The calling thread holds the lock until another one surely waits for it.
static void hold_while_awaited()
{
  std::thread waiter;
  with(lock, [&] {
    waiter = std::thread([] { with(lock, [] { counter++; }); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  });
  waiter.join();
}

int main()
{
  setup();
  hold_while_awaited();
  contend();
#  ifndef TEST_NO_FORK
  fflush(stdout);
  const pid_t child = fork();
  SNMALLOC_CHECK(child >= 0);
  if (child == 0)
  {
    hold_while_awaited();
    contend();
    // Through the allocator: larger than a thread's chunk cache.
    std::vector<std::thread> ts;
    for (int t = 0; t < 4; t++)
      ts.emplace_back([] {
        for (int i = 0; i < 200; i++)
          dealloc(alloc(size_t(4) << 20));
      });
    for (auto& t : ts)
      t.join();
    _exit(0);
  }
  // A child that hangs must not hang the test for ever.
  int status = -1;
  pid_t done = 0;
  for (int i = 0; i < 600 && done == 0; i++)
  {
    done = waitpid(child, &status, WNOHANG);
    if (done == 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (done == 0)
  {
    printf("the child hangs\n");
    kill(child, SIGKILL);
    return 1;
  }
  SNMALLOC_CHECK(done == child);
  SNMALLOC_CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  contend();
#  endif
  return 0;
}
#else
int main()
{
  printf("SNMALLOC_PRIORITY_LOCK only: skipped\n");
  return 77;
}
#endif
