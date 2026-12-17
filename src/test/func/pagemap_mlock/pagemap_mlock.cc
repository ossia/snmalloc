/**
 * With SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND, locking all of the process's
 * memory, as jack1 clients do with mlockall(MCL_CURRENT | MCL_FUTURE),
 * faults in the pagemap pages in use only, not the pagemap of the whole
 * address space (256 GiB on x86-64), and lookups of addresses snmalloc never
 * registered return "not owned" without faulting.
 *
 * The kernel still counts the whole inaccessible reservation as locked
 * (VmLck, and the RLIMIT_MEMLOCK check of mlockall(MCL_CURRENT) against the
 * process's total size), so mlockall needs an unlimited RLIMIT_MEMLOCK or
 * CAP_IPC_LOCK.  The test raises the soft limit to the hard one, and is
 * skipped (exit code 77) if mlockall is still refused for that reason.
 */
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <test/setup.h>
#include <test/snmalloc_testlib.h>
#include <vector>

#if defined(__linux__) && defined(SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND)
#  include <sys/mman.h>
#  include <sys/resource.h>

using namespace snmalloc;

static size_t status_kib(const char* key)
{
  FILE* f = fopen("/proc/self/status", "r");
  if (f == nullptr)
    return 0;
  char line[256];
  size_t value = 0;
  size_t len = strlen(key);
  while (fgets(line, sizeof(line), f) != nullptr)
  {
    if (strncmp(line, key, len) == 0)
    {
      value = strtoull(line + len, nullptr, 10);
      break;
    }
  }
  fclose(f);
  return value;
}

static void allocate_some(std::vector<void*>& kept)
{
  // Small, medium and large objects; the large ones make the backend
  // register new address space, hence new pagemap pages, after the lock.
  for (size_t size : {16u, 100u, 4096u, 70000u, 1u << 20, 32u << 20})
  {
    for (int i = 0; i < 8; i++)
    {
      void* p = alloc(size);
      SNMALLOC_CHECK(p != nullptr);
      memset(p, 1, size);
      SNMALLOC_CHECK(is_owned(p));
      kept.push_back(p);
    }
  }
}

int main()
{
  setup();

  std::vector<void*> kept;
  allocate_some(kept);

  // Addresses snmalloc never registered: a stack address, a fresh mapping,
  // the top of the covered address space and beyond it.
  int on_stack = 0;
  void* foreign = mmap(
    nullptr,
    1 << 20,
    PROT_READ | PROT_WRITE,
    MAP_PRIVATE | MAP_ANONYMOUS,
    -1,
    0);
  SNMALLOC_CHECK(foreign != MAP_FAILED);
  SNMALLOC_CHECK(!is_owned(&on_stack));
  SNMALLOC_CHECK(!is_owned(foreign));
  SNMALLOC_CHECK(!is_owned(reinterpret_cast<void*>(uintptr_t(0x7fff00000000))));
  SNMALLOC_CHECK(!is_owned(reinterpret_cast<void*>(uintptr_t(1) << 48)));
  SNMALLOC_CHECK(
    !is_owned(reinterpret_cast<void*>(uintptr_t(0x002985ce47578ae8))));

  rlimit lim{};
  getrlimit(RLIMIT_MEMLOCK, &lim);
  lim.rlim_cur = lim.rlim_max;
  setrlimit(RLIMIT_MEMLOCK, &lim);
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
  {
    int error = errno;
    printf(
      "mlockall: %s (RLIMIT_MEMLOCK %llu)\n",
      strerror(error),
      (unsigned long long)lim.rlim_cur);
    // Refused for the limit, not for a fault: needs an unlimited
    // RLIMIT_MEMLOCK or CAP_IPC_LOCK.
    if ((error == ENOMEM || error == EPERM) && lim.rlim_cur != RLIM_INFINITY)
    {
      printf("skipped: lookups checked, lock not\n");
      return 77;
    }
    return 1;
  }

  const size_t locked_after_lock = status_kib("VmLck:");
  allocate_some(kept);
  const size_t locked_after_alloc = status_kib("VmLck:");
  const size_t rss = status_kib("VmRSS:");
  printf(
    "VmLck after mlockall %zu KiB, after more allocations %zu KiB, "
    "VmRSS %zu KiB\n",
    locked_after_lock,
    locked_after_alloc,
    rss);

  // Locked means resident here: what mlockall faulted in must be about what
  // the process uses (about 600 MiB), not the 256 GiB pagemap reservation.
  SNMALLOC_CHECK(rss < (2u << 20)); // 2 GiB
  SNMALLOC_CHECK(!is_owned(foreign));

  munlockall();
  for (void* p : kept)
    dealloc(p);
  munmap(foreign, 1 << 20);
  return 0;
}
#else
int main()
{
  printf("Linux with SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND only: skipped\n");
  return 77;
}
#endif
