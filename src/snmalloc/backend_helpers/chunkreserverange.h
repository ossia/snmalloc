#pragma once

#include "../ds/ds.h"
#include "../mem/mem.h"
#include "buddy.h"
#include "empty_range.h"
#include "largebuddyrange.h"
#include "range_helpers.h"

namespace snmalloc
{
  /**
   * A per-thread stock of chunks between the thread's chunk cache and the
   * global range. Empty and inert until the owning thread calls set_target():
   * then chunks taken from it need neither the global lock nor, as their pages
   * were touched beforehand, a page fault. A chunk given back is kept while
   * the stock is below its target. When it cannot serve a request, the request
   * goes to the parent range as before.
   *
   * Only the owning thread may call the member functions. One other thread may
   * call the static refill_all(), which tops up the stocks through a mailbox
   * per stock.
   *
   * Blocks are kept in a buddy allocator whose nodes live in the pagemap, as
   * for LargeBuddyRange. MAX_SIZE_BITS must be large enough that the target
   * cannot consolidate to 2^MAX_SIZE_BITS.
   */
  template<
    size_t MAX_SIZE_BITS,
    SNMALLOC_CONCEPT(IsWritablePagemap) Pagemap,
    size_t HELPER_BLOCK_BITS = 21>
  struct ChunkReserveRange
  {
    template<typename ParentRange = EmptyRange<>>
    class Type : public ContainsParent<ParentRange>
    {
      using ContainsParent<ParentRange>::parent;

      Buddy<BuddyChunkRep<Pagemap>, MIN_CHUNK_BITS, MAX_SIZE_BITS> stock;

      // Most the stock keeps, and what it holds now, in bytes.
      size_t target = 0;
      size_t held = 0;

    public:
      static constexpr size_t MAX_TARGET = bits::one_at_bit(MAX_SIZE_BITS - 1);
      static constexpr size_t HELPER_BLOCK =
        bits::one_at_bit(HELPER_BLOCK_BITS);

      static constexpr bool Aligned = ParentRange::Aligned;
      static_assert(Aligned, "ParentRange must be aligned");
      static constexpr bool ConcurrencySafe = false;
      using ChunkBounds = capptr::bounds::Arena;

    private:
      void put(capptr::Arena<void> base, size_t size)
      {
        auto overflow =
          capptr::Arena<void>::unsafe_from(reinterpret_cast<void*>(
            stock.add_block(base.unsafe_uintptr(), size)));
        held += size;
        if (SNMALLOC_UNLIKELY(overflow != nullptr))
        {
          held -= bits::one_at_bit(MAX_SIZE_BITS);
          parent.dealloc_range(overflow, bits::one_at_bit(MAX_SIZE_BITS));
        }
      }

      capptr::Arena<void> take(size_t size)
      {
        if (size >= bits::one_at_bit(MAX_SIZE_BITS))
          return nullptr;
        auto result = capptr::Arena<void>::unsafe_from(
          reinterpret_cast<void*>(stock.remove_block(size)));
        if (result != nullptr)
          held -= size;
        return result;
      }

      template<typename Pal>
      static void touch_pages(capptr::Arena<void> base, size_t size)
      {
        auto* p = static_cast<volatile char*>(base.unsafe_ptr());
        for (size_t i = 0; i < size; i += Pal::page_size)
          p[i] = 0;
      }

      static constexpr size_t MAILBOX_SLOTS = 8;
      static constexpr size_t MAX_RESERVES = 256;

      struct Mailbox
      {
        // Written by the owner.
        stl::Atomic<bool> open{false};
        stl::Atomic<size_t> held{0};
        stl::Atomic<size_t> low{0};
        stl::Atomic<size_t> target{0};
        // Blocks of HELPER_BLOCK bytes: the helper fills empty slots, the
        // owner empties full ones.
        stl::Atomic<uintptr_t> slots[MAILBOX_SLOTS]{};
      };

      Mailbox mailbox{};
      bool registered = false;

      // Allocators, and so their local state, are never freed: a mailbox
      // stays valid once it is listed.
      static inline stl::Atomic<Mailbox*> mailboxes[MAX_RESERVES]{};

      void collect()
      {
        for (auto& s : mailbox.slots)
        {
          if (s.load(stl::memory_order_relaxed) == 0)
            continue;
          uintptr_t b = s.exchange(0, stl::memory_order_seq_cst);
          if (b == 0)
            continue;
          put(
            capptr::Arena<void>::unsafe_from(reinterpret_cast<void*>(b)),
            HELPER_BLOCK);
        }
      }

      void publish_level()
      {
        mailbox.held.store(held, stl::memory_order_relaxed);
      }

      void open_mailbox(size_t low)
      {
        if (!registered)
        {
          for (auto& m : mailboxes)
          {
            Mailbox* expected = nullptr;
            if (m.compare_exchange_strong(expected, &mailbox))
            {
              registered = true;
              break;
            }
          }
          if (!registered)
            return; // no help for this one: it falls back to the parent
        }
        mailbox.low.store(low, stl::memory_order_relaxed);
        mailbox.target.store(target, stl::memory_order_relaxed);
        publish_level();
        mailbox.open.store(true, stl::memory_order_seq_cst);
      }

      void close_mailbox()
      {
        // Either the helper sees this after it filled a slot, and empties it,
        // or collect() sees the slot full: both orders are seq_cst.
        mailbox.open.store(false, stl::memory_order_seq_cst);
        for (auto& s : mailbox.slots)
        {
          uintptr_t b = s.exchange(0, stl::memory_order_seq_cst);
          if (b != 0)
            put(
              capptr::Arena<void>::unsafe_from(reinterpret_cast<void*>(b)),
              HELPER_BLOCK);
        }
      }

    public:
      /**
       * Tops up every stock that is below its low watermark, up to its target.
       * One thread at a time, not a real-time one. Returns the bytes supplied.
       */
      template<typename Pal>
      static size_t refill_all()
      {
        size_t supplied = 0;
        for (auto& listed : mailboxes)
        {
          Mailbox* m = listed.load(stl::memory_order_acquire);
          if (m == nullptr)
            break; // filled in order
          if (!m->open.load(stl::memory_order_seq_cst))
            continue;

          size_t level = m->held.load(stl::memory_order_relaxed);
          for (auto& s : m->slots)
            if (s.load(stl::memory_order_relaxed) != 0)
              level += HELPER_BLOCK;
          if (level >= m->low.load(stl::memory_order_relaxed))
            continue;

          const size_t goal = m->target.load(stl::memory_order_relaxed);
          for (auto& s : m->slots)
          {
            if (level + HELPER_BLOCK > goal)
              break;
            if (s.load(stl::memory_order_relaxed) != 0)
              continue;
            ParentRange source{};
            auto block = source.alloc_range(HELPER_BLOCK);
            if (block == nullptr)
              return supplied;
            touch_pages<Pal>(block, HELPER_BLOCK);
            s.store(block.unsafe_uintptr(), stl::memory_order_seq_cst);
            level += HELPER_BLOCK;
            supplied += HELPER_BLOCK;

            if (!m->open.load(stl::memory_order_seq_cst))
            {
              // Closed meanwhile: nobody may look at this slot again.
              uintptr_t b = s.exchange(0, stl::memory_order_seq_cst);
              if (b != 0)
              {
                source.dealloc_range(
                  capptr::Arena<void>::unsafe_from(reinterpret_cast<void*>(b)),
                  HELPER_BLOCK);
                supplied -= HELPER_BLOCK;
              }
              break;
            }
          }
        }
        return supplied;
      }

    public:
      constexpr Type() = default;

      capptr::Arena<void> alloc_range(size_t size)
      {
        if (target == 0)
          return parent.alloc_range(size);

        auto result = take(size);
        if (result == nullptr)
        {
          collect();
          result = take(size);
        }
        publish_level();
        if (result != nullptr)
        {
          return result;
        }
        return parent.alloc_range(size);
      }

      void dealloc_range(capptr::Arena<void> base, size_t size)
      {
        if (size <= target && held <= target - size)
        {
          put(base, size);
          publish_level();
          return;
        }
        parent.dealloc_range(base, size);
      }

      /**
       * Sets how much the stock keeps, and fills it with pages already
       * touched. low is the level under which a helper tops it up. Takes the
       * global lock and faults pages in: call it before the deadlines start.
       * Returns the bytes held.
       */
      template<typename Pal>
      size_t set_target(size_t bytes, size_t low)
      {
        close_mailbox();
        target = bits::min(bytes, MAX_TARGET) & ~(MIN_CHUNK_SIZE - 1);
        size_t want = bits::one_at_bit(MAX_SIZE_BITS - 2);
        while (held < target)
        {
          const size_t missing = target - held;
          while (want > missing)
            want >>= 1;
          if (want < bits::max(MIN_CHUNK_SIZE, size_t(Pal::page_size)))
            break;
          auto block = parent.alloc_range(want);
          if (block == nullptr)
          {
            want >>= 1;
            continue;
          }
          touch_pages<Pal>(block, want);
          put(block, want);
        }
        trim();
        if (target != 0)
          open_mailbox(low);
        return held;
      }

      /**
       * Gives everything above the target back to the parent range.
       */
      void trim()
      {
        for (size_t size = bits::one_at_bit(MAX_SIZE_BITS - 1);
             held > target && size >= MIN_CHUNK_SIZE;
             size >>= 1)
        {
          while (held >= target + size)
          {
            auto block = take(size);
            if (block == nullptr)
              break;
            parent.dealloc_range(block, size);
          }
        }
      }

      /**
       * Gives the whole stock back: for the end of the owning thread.
       */
      void release()
      {
        if (target == 0)
          return;
        close_mailbox();
        target = 0;
        trim();
      }

      size_t level() const
      {
        return held;
      }
    };
  };
} // namespace snmalloc
