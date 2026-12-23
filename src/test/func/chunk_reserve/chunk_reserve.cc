/**
 * SNMALLOC_CHUNK_RESERVE: a thread's reserve of chunks serves its allocations
 * without the global range, falls back to it once empty, is topped up by
 * refill_chunk_reserves() and is given back at the end of the thread.
 *
 * What a reserve holds counts as in use for the global range, so the usage
 * does not change while allocations are served from it.
 */
#include <cstdio>
#include <test/setup.h>

#if defined(SNMALLOC_CHUNK_RESERVE) && !defined(SNMALLOC_CHECK_CLIENT)
#  include <atomic>
#  include <chrono>
#  include <cstring>
#  include <mutex>
#  include <snmalloc/snmalloc.h>
#  include <test/helpers.h>
#  include <thread>
#  include <vector>

using namespace snmalloc;

namespace
{
  constexpr size_t KiB = 1024;
  constexpr size_t MiB = 1024 * KiB;

  size_t usage()
  {
    return Config::Backend::get_current_usage();
  }

  size_t level()
  {
    return ThreadAlloc::get()
      .get_backend_local_state()
      .chunk_reserve()
      ->level();
  }

  struct Block
  {
    unsigned char* p = nullptr;
    size_t size = 0;
    unsigned char mark = 0;
  };

  Block take(size_t size, unsigned char mark)
  {
    Block b{static_cast<unsigned char*>(alloc(size)), size, mark};
    SNMALLOC_CHECK(b.p != nullptr);
    memset(b.p, mark, size);
    return b;
  }

  // A block handed out twice shows up here.
  void give(Block& b)
  {
    if (b.p == nullptr)
      return;
    for (size_t i = 0; i < b.size; i++)
      SNMALLOC_CHECK(b.p[i] == b.mark);
    dealloc(b.p);
    b.p = nullptr;
  }

  template<typename F>
  void in_thread(F&& f)
  {
    std::thread(std::forward<F>(f)).join();
  }

  void test_serves()
  {
    in_thread([] {
      SNMALLOC_CHECK(reserve_chunks(16 * MiB) == 16 * MiB);
      SNMALLOC_CHECK(level() == 16 * MiB);
      const size_t before = usage();
      std::vector<Block> blocks;
      for (int pass = 0; pass < 4; pass++)
      {
        for (int i = 0; i < 128; i++)
          blocks.push_back(take(64 * KiB, static_cast<unsigned char>(i)));
        blocks.push_back(take(2 * MiB, 200));
        SNMALLOC_CHECK(usage() == before);
        for (auto& b : blocks)
          give(b);
        blocks.clear();
        SNMALLOC_CHECK(usage() == before);
      }
      // Smaller, then none.
      SNMALLOC_CHECK(reserve_chunks(2 * MiB) == 2 * MiB);
      SNMALLOC_CHECK(reserve_chunks(0) == 0);
      SNMALLOC_CHECK(usage() < before);
    });
  }

  void test_runs_out_alone()
  {
    in_thread([] {
      reserve_chunks(4 * MiB);
      const size_t before = usage();
      std::vector<Block> blocks;
      for (int i = 0; i < 256; i++)
        blocks.push_back(take(64 * KiB, static_cast<unsigned char>(i)));
      SNMALLOC_CHECK(level() < 64 * KiB);
      SNMALLOC_CHECK(usage() > before);
      for (auto& b : blocks)
        give(b);
      // Keeps what it is given back, but no more than it was told to.
      SNMALLOC_CHECK(level() > 0);
      SNMALLOC_CHECK(level() <= 4 * MiB);
    });
  }

  // Every thread empties its reserve again and again, so that all of them
  // meet on the global lock, while a helper refills and blocks change hands.
  void test_runs_out_contended()
  {
    constexpr size_t threads = 6;
    constexpr int rounds = 40;
    std::atomic<bool> stop{false};
    std::atomic<size_t> emptied{0};
    std::thread helper([&] {
      while (!stop)
      {
        refill_chunk_reserves();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
    });

    std::mutex m;
    std::vector<Block> passed;
    std::vector<std::thread> ts;
    for (size_t t = 0; t < threads; t++)
      ts.emplace_back([&, t] {
        reserve_chunks(4 * MiB, 2 * MiB);
        for (int round = 0; round < rounds; round++)
        {
          std::vector<Block> mine;
          for (size_t i = 0; i < 100; i++)
          {
            const size_t size = (i % 10 == 0) ? 1 * MiB : (16 * KiB) << (i % 4);
            mine.push_back(take(size, static_cast<unsigned char>(t + i)));
          }
          if (level() < 1 * MiB)
            emptied++;
          {
            std::lock_guard<std::mutex> g(m);
            for (size_t i = 0; i < mine.size(); i += 3)
              std::swap(
                mine[i], passed.emplace_back()); // another thread frees it
          }
          for (auto& b : mine)
            give(b);
          mine.clear();
          {
            std::lock_guard<std::mutex> g(m);
            for (int i = 0; i < 33 && !passed.empty(); i++)
            {
              mine.push_back(passed.back());
              passed.pop_back();
            }
          }
          for (auto& b : mine)
            give(b);
        }
      });
    for (auto& t : ts)
      t.join();
    stop = true;
    helper.join();
    for (auto& b : passed)
      give(b);
    printf("reserve found empty %zu times\n", emptied.load());
    SNMALLOC_CHECK(emptied > 0);
  }

  void test_refill()
  {
    in_thread([] {
      reserve_chunks(16 * MiB, 8 * MiB);
      SNMALLOC_CHECK(refill_chunk_reserves() == 0);
      std::vector<Block> blocks;
      while (level() >= 4 * MiB)
        blocks.push_back(take(128 * KiB, 1));
      size_t supplied = 0;
      in_thread([&] { supplied = refill_chunk_reserves(); });
      SNMALLOC_CHECK(supplied >= 8 * MiB);
      const size_t before = usage();
      for (int i = 0; i < 64; i++) // more than was left
        blocks.push_back(take(128 * KiB, static_cast<unsigned char>(i)));
      SNMALLOC_CHECK(usage() == before);
      for (auto& b : blocks)
        give(b);
    });
  }

  void test_thread_exit()
  {
    auto visit = [] {
      in_thread([] {
        reserve_chunks(8 * MiB, 8 * MiB);
        Block b[16];
        for (auto& x : b)
          x = take(256 * KiB, 1);
        for (auto& x : b)
          give(x);
      });
    };
    visit();
    const size_t before = usage();
    std::atomic<bool> stop{false};
    std::thread helper([&] {
      while (!stop)
        refill_chunk_reserves();
    });
    for (int i = 0; i < 50; i++)
      visit();
    stop = true;
    helper.join();
    // A block of the helper is 2 MiB: none may be left behind.  The helper's
    // own chunk cache, and what the visitors' caches keep, are smaller.
    SNMALLOC_CHECK(usage() < before + 2 * MiB);
  }
}

int main()
{
  setup();
  test_serves();
  test_runs_out_alone();
  test_runs_out_contended();
  test_refill();
  test_thread_exit();
  return 0;
}
#else
int main()
{
  printf(
    "SNMALLOC_CHUNK_RESERVE without SNMALLOC_CHECK_CLIENT only: skipped\n");
  return 77;
}
#endif
