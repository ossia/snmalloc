

#pragma once

#include "../backend/backend.h"

namespace snmalloc
{
  /**
   * Base range configuration contains common parts of other ranges.
   */
  struct BaseLocalStateConstants
  {
    // For local states without a reserve of chunks.
    static constexpr bool HasChunkReserve = false;

    void release_chunk_reserve() {}

  protected:
    // Size of requests that the global cache should use
    static constexpr size_t GlobalCacheSizeBits = 24;

    // Size from which the per-thread cache of chunks no longer keeps blocks:
    // it keeps blocks smaller than 2^LocalCacheSizeBits, and sends larger
    // requests and frees to the global range.
#ifdef SNMALLOC_LOCAL_CACHE_SIZE_BITS
    static constexpr size_t LocalCacheSizeBits = SNMALLOC_LOCAL_CACHE_SIZE_BITS;
#else
    static constexpr size_t LocalCacheSizeBits = 21;
#endif

    // Most the per-thread cache of chunks takes from the global range at a
    // time. The unused part of each refill stays committed in that thread's
    // cache, so a smaller refill lowers memory held by idle threads.
#ifdef SNMALLOC_LOCAL_CACHE_REFILL_BITS
    static constexpr size_t LocalCacheRefillBits =
      SNMALLOC_LOCAL_CACHE_REFILL_BITS;
#else
    static constexpr size_t LocalCacheRefillBits = LocalCacheSizeBits;
#endif
    static_assert(
      LocalCacheRefillBits <= LocalCacheSizeBits,
      "SNMALLOC_LOCAL_CACHE_REFILL_BITS > SNMALLOC_LOCAL_CACHE_SIZE_BITS");
    static_assert(
      LocalCacheRefillBits >= MIN_CHUNK_BITS,
      "SNMALLOC_LOCAL_CACHE_REFILL_BITS is smaller than a chunk "
      "(MIN_CHUNK_BITS)");
    static_assert(
      LocalCacheSizeBits > MIN_CHUNK_BITS,
      "SNMALLOC_LOCAL_CACHE_SIZE_BITS must be larger than MIN_CHUNK_BITS");
    static_assert(
      LocalCacheSizeBits <= GlobalCacheSizeBits,
      "SNMALLOC_LOCAL_CACHE_SIZE_BITS is larger than the global range's "
      "refill (GlobalCacheSizeBits)");
  };
} // namespace snmalloc