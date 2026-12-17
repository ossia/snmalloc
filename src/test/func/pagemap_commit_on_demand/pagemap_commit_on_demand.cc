/**
 * FlatPagemap with SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND, driven through PALs
 * that reproduce what the default PAL cannot show on a 4 KiB-page host:
 *
 *  - a reservation that is aligned to the kernel's page only, not to the
 *    PAL's larger page (SNMALLOC_PAGESIZE=65536 on a 4 KiB or 16 KiB arm64
 *    kernel): every page made accessible must lie inside the reservation;
 *  - lookups from another thread while `init` is half done (free(nullptr)
 *    and malloc_usable_size(nullptr) need no initialisation);
 *  - a pagemap initialised with memory provided by the caller.
 *
 * Exits with 77 (skipped) where the option is off or unsupported.
 */
#include <cstdio>
#include <test/setup.h>

#if defined(SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND) && \
  (defined(__linux__) || defined(__APPLE__) || defined(__FreeBSD__))
#  include <atomic>
#  include <snmalloc/snmalloc_core.h>
#  include <sys/mman.h>
#  include <thread>

using namespace snmalloc;

namespace
{
  struct Entry
  {
    size_t v = 99;
  };

  constexpr size_t GRANULARITY_BITS = 24;

  /// A page size larger than the kernel's.
  constexpr size_t BIG_PAGE = DefaultPal::page_size * 16;

  std::atomic<size_t> violations{0};
  std::atomic<uintptr_t> reservation_lo{0};
  std::atomic<uintptr_t> reservation_hi{0};

  /**
   * A PAL whose page is BIG_PAGE, and whose `reserve_inaccessible` returns
   * memory that starts one kernel page past a BIG_PAGE boundary, with
   * nothing mapped just below it and a neighbouring mapping just above it.
   * `make_accessible` reports any request that is not BIG_PAGE-aligned or
   * that strays out of the reservation, and refuses it as the kernel would.
   */
  struct MisalignedPal : public DefaultPal
  {
    static constexpr size_t page_size = BIG_PAGE;

    static void* reserve_inaccessible(size_t size) noexcept
    {
      size_t mapped = size + 3 * BIG_PAGE;
      auto raw = static_cast<char*>(DefaultPal::reserve_inaccessible(mapped));
      if (raw == nullptr)
        return nullptr;
      char* base =
        pointer_align_up<BIG_PAGE, char>(raw) + DefaultPal::page_size;
      munmap(raw, pointer_diff(raw, base));
      char* hi = base + bits::align_up(size, DefaultPal::page_size);
      reservation_lo = reinterpret_cast<uintptr_t>(base);
      reservation_hi = reinterpret_cast<uintptr_t>(hi);
      return base;
    }

    static bool make_accessible(void* p, size_t size) noexcept
    {
      auto a = reinterpret_cast<uintptr_t>(p);
      if (
        !is_aligned_block<BIG_PAGE>(p, size) || a < reservation_lo ||
        a + size > reservation_hi)
      {
        printf(
          "make_accessible(%p, %zu) outside [%p, %p) or not aligned to %zu\n",
          p,
          size,
          reinterpret_cast<void*>(reservation_lo.load()),
          reinterpret_cast<void*>(reservation_hi.load()),
          BIG_PAGE);
        violations++;
        return false;
      }
      return DefaultPal::make_accessible(p, size);
    }
  };

  template<bool randomize>
  void test_misaligned_reservation()
  {
    static FlatPagemap<GRANULARITY_BITS, Entry, MisalignedPal, false> pm;
    pm.template init<randomize>();
    SNMALLOC_CHECK(violations == 0);

    constexpr address_t top = bits::one_at_bit(MisalignedPal::address_bits);
    constexpr size_t granule = bits::one_at_bit(GRANULARITY_BITS);

    // The lowest and highest granules: their pagemap entries are in the
    // first and last pages of the pagemap.
    for (address_t a : {address_t(0), top - granule})
    {
      SNMALLOC_CHECK(pm.register_range(a, granule));
      pm.set(a, Entry{7});
      SNMALLOC_CHECK(pm.template get<false>(a).v == 7);
    }
    // Never registered, and beyond the covered address bits.
    SNMALLOC_CHECK(pm.template get<true>(top / 2).v == 99);
    SNMALLOC_CHECK(pm.template get<true>(top).v == 99);
    SNMALLOC_CHECK(violations == 0);
    printf("misaligned reservation (randomize %d): ok\n", int(randomize));
  }

  enum Stage
  {
    Running,
    Paused,
    Resumed
  };

  std::atomic<bool> pausing{false};
  std::atomic<int> stage{Running};
  std::atomic<size_t> pauses{0};

  /**
   * A PAL that stops in each request `init` makes, until another thread has
   * looked addresses up in the half-initialised pagemap.
   */
  struct PausingPal : public DefaultPal
  {
    static void pause()
    {
      if (!pausing)
        return;
      pauses++;
      stage = Paused;
      while (stage != Resumed)
        std::this_thread::yield();
      stage = Running;
    }

    static void* reserve(size_t size) noexcept
    {
      pause();
      return DefaultPal::reserve(size);
    }

    static void* reserve_inaccessible(size_t size) noexcept
    {
      pause();
      return DefaultPal::reserve_inaccessible(size);
    }

    static bool make_accessible(void* p, size_t size) noexcept
    {
      pause();
      return DefaultPal::make_accessible(p, size);
    }
  };

  FlatPagemap<GRANULARITY_BITS, Entry, PausingPal, false> racing;

  void lookups(address_t foreign)
  {
    SNMALLOC_CHECK(racing.get<false>(0).v == 99);
    SNMALLOC_CHECK(racing.get<true>(0).v == 99);
    SNMALLOC_CHECK(racing.get<true>(foreign).v == 99);
    SNMALLOC_CHECK(
      racing.get<true>(bits::one_at_bit(PausingPal::address_bits)).v == 99);
  }

  void test_lookups_during_init()
  {
    // Not registered, and its pagemap page is not the first one, which init
    // makes accessible (and whose unregistered entries then read as zero):
    // with 16 KiB pages that page covers the lowest 32 GiB, stacks included.
    address_t foreign =
      bits::one_at_bit(PausingPal::address_bits - 2) + 0x12345;
    lookups(foreign);

    std::atomic<bool> done{false};
    size_t looked = 0;
    std::thread reader([&] {
      while (!done)
      {
        if (stage == Paused)
        {
          lookups(foreign);
          looked++;
          stage = Resumed;
        }
        std::this_thread::yield();
      }
    });
    pausing = true;
    racing.init<false>();
    pausing = false;
    done = true;
    reader.join();

    SNMALLOC_CHECK(looked == pauses && looked > 0);
    lookups(foreign);
    printf("lookups during init: ok (%zu pauses)\n", looked);
  }

  void test_preallocated()
  {
    using Pagemap = FlatPagemap<36, size_t, DefaultPal, false>;
    constexpr size_t entries = Pagemap::required_size() / sizeof(size_t);
    // Memory of the caller's, far from the pagemap's own static data.
    auto buffer = static_cast<size_t*>(mmap(
      nullptr,
      Pagemap::required_size(),
      PROT_READ | PROT_WRITE,
      MAP_PRIVATE | MAP_ANONYMOUS,
      -1,
      0));
    SNMALLOC_CHECK(buffer != MAP_FAILED);

    static Pagemap pm;
    pm.init(buffer);
    constexpr address_t last = bits::one_at_bit(DefaultPal::address_bits) - 1;
    pm.set(0, 7);
    pm.set(last, 5);
    SNMALLOC_CHECK(pm.get<false>(0) == 7);
    SNMALLOC_CHECK(pm.get<true>(0) == 7);
    SNMALLOC_CHECK(pm.get<false>(last) == 5);
    SNMALLOC_CHECK(buffer[0] == 7 && buffer[entries - 1] == 5);
    SNMALLOC_CHECK(pm.get<true>(last + 1) == 0);
    printf("preallocated pagemap: ok\n");
    // The pagemap is static and keeps pointing to it: no munmap.
  }
} // namespace

int main()
{
  setup();
  test_misaligned_reservation<false>();
  test_misaligned_reservation<true>();
  test_lookups_during_init();
  test_preallocated();
  return 0;
}
#else
int main()
{
  printf("SNMALLOC_PAGEMAP_COMMIT_ON_DEMAND is off: skipped\n");
  return 77;
}
#endif
