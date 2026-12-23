/**
 * Windows commits the pagemap lazily: reading a pagemap page that was never
 * committed faults, and a vectored exception handler commits it read-only
 * and resumes.  When the process is out of commit, that commit fails; the
 * handler must then let the access violation through, not resume into the
 * same fault forever.
 *
 * The test runs itself as a child process, in a job whose commit limit the
 * child exhausts before looking up an address snmalloc never registered.
 * The child must end with an access violation, quickly.
 *
 * Exits with 77 (skipped) on other platforms, and on 32-bit Windows, which
 * has no address outside of the range that snmalloc covers.
 */
#include <cstdio>

#if defined(_WIN64)
#  include <cstdint>
#  include <cstring>
#  include <snmalloc/snmalloc.h>
#  include <windows.h>

namespace
{
  constexpr DWORD LOOKUP_RETURNED = 3;
  constexpr DWORD SETUP_FAILED = 4;
  constexpr DWORD LOOKUP_SPUN = 5;

  LONG WINAPI exit_with_exception_code(EXCEPTION_POINTERS* info)
  {
    TerminateProcess(GetCurrentProcess(), info->ExceptionRecord->ExceptionCode);
    return EXCEPTION_EXECUTE_HANDLER;
  }

  __declspec(noinline) void touch_stack()
  {
    volatile char buffer[256 * 1024];
    for (size_t i = 0; i < sizeof(buffer); i += 4096)
      buffer[i] = 1;
  }

  int child()
  {
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
    SetUnhandledExceptionFilter(exit_with_exception_code);
    // Initialise snmalloc, its pagemap and its exception handler, and
    // commit the stack this thread will need.
    snmalloc::dealloc(snmalloc::alloc(64));
    touch_stack();

    HANDLE job = CreateJobObjectW(nullptr, nullptr);
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION limit{};
    limit.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_PROCESS_MEMORY;
    limit.ProcessMemoryLimit = 64u << 20;
    if (
      job == nullptr ||
      !SetInformationJobObject(
        job, JobObjectExtendedLimitInformation, &limit, sizeof(limit)) ||
      !AssignProcessToJobObject(job, GetCurrentProcess()))
    {
      printf("job setup failed: %lu\n", GetLastError());
      return SETUP_FAILED;
    }

    // Use up the commit the job allows.
    size_t blocks = 0;
    for (size_t size = 1u << 20; size >= 4096; size /= 2)
      while (
        VirtualAlloc(nullptr, size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE) !=
        nullptr)
        blocks++;
    printf("commit exhausted after %zu blocks\n", blocks);
    fflush(stdout);

    // Its pagemap page was never committed: the lookup faults, and the
    // read-only commit fails.
    void* foreign = reinterpret_cast<void*>(uintptr_t(0x600000001234));
    ULONGLONG start = GetTickCount64();
    bool owned = snmalloc::is_owned(foreign);
    ULONGLONG ms = GetTickCount64() - start;
    printf("lookup returned %d after %llu ms\n", int(owned), ms);
    // Returning late means the handler retried until something else in the
    // process released commit.
    return ms > 1000 ? LOOKUP_SPUN : LOOKUP_RETURNED;
  }
} // namespace

int main(int argc, char** argv)
{
  if (argc > 1 && strcmp(argv[1], "child") == 0)
    return child();

  char self[MAX_PATH];
  GetModuleFileNameA(nullptr, self, MAX_PATH);
  char command[MAX_PATH + 16];
  snprintf(command, sizeof(command), "\"%s\" child", self);
  STARTUPINFOA si{};
  si.cb = sizeof(si);
  PROCESS_INFORMATION pi{};
  if (!CreateProcessA(
        nullptr,
        command,
        nullptr,
        nullptr,
        TRUE,
        0,
        nullptr,
        nullptr,
        &si,
        &pi))
  {
    printf("CreateProcess failed: %lu\n", GetLastError());
    return 1;
  }
  DWORD waited = WaitForSingleObject(pi.hProcess, 60000);
  if (waited != WAIT_OBJECT_0)
  {
    TerminateProcess(pi.hProcess, 1);
    printf("child still running after 60 s: the lookup retries\n");
    return 1;
  }
  DWORD code = 0;
  GetExitCodeProcess(pi.hProcess, &code);
  printf("child exit code 0x%lx\n", code);
  if (code == SETUP_FAILED)
    return 77;
  if (code == LOOKUP_RETURNED)
  {
    printf("the lookup did not need a commit: not exercised\n");
    return 77;
  }
  return code == EXCEPTION_ACCESS_VIOLATION ? 0 : 1;
}
#else
int main()
{
  printf("64-bit Windows only: skipped\n");
  return 77;
}
#endif
