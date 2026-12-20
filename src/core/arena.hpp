/**
 * @file arena.hpp
 * @brief Zero-heap-allocation fixed Arena and Slab memory pools for real-time edge hot path.
 */

#ifndef NEXUS_CORE_ARENA_HPP
#define NEXUS_CORE_ARENA_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <type_traits>

namespace nexus::core {

/**
 * @brief Fixed-capacity linear bump arena backed by a pre-allocated byte buffer.
 * Zero dynamic heap allocations occur after initialization.
 */
template <size_t CapacityBytes>
class FixedArena {
public:
    FixedArena() noexcept : offset_(0) {
        std::memset(buffer_, 0, sizeof(buffer_));
    }

    void reset() noexcept {
        offset_ = 0;
    }

    void* allocate(size_t bytes, size_t alignment = alignof(std::max_align_t)) noexcept {
        const size_t mask = alignment - 1;
        const size_t aligned = (offset_ + mask) & ~mask;
        if (aligned + bytes > CapacityBytes) {
            return nullptr;
        }
        void* ptr = buffer_ + aligned;
        offset_ = aligned + bytes;
        return ptr;
    }

    template <typename T, typename... Args>
    T* create(Args&&... args) noexcept {
        void* mem = allocate(sizeof(T), alignof(T));
        if (!mem) return nullptr;
        return new (mem) T(static_cast<Args&&>(args)...);
    }

    size_t used_bytes() const noexcept { return offset_; }
    constexpr size_t capacity_bytes() const noexcept { return CapacityBytes; }

private:
    alignas(64) uint8_t buffer_[CapacityBytes];
    size_t offset_;
};

/**
 * @brief Fixed-capacity O(1) Slab Pool with free-list indices (zero heap allocations).
 */
template <typename T, size_t MaxItems>
class FixedSlabPool {
public:
    FixedSlabPool() noexcept {
        reset();
    }

    void reset() noexcept {
        active_count_ = 0;
        for (size_t i = 0; i < MaxItems; ++i) {
            next_free_[i] = static_cast<int32_t>(i + 1);
            alive_[i] = false;
        }
        next_free_[MaxItems - 1] = -1;
        free_head_ = 0;
    }

    int32_t acquire() noexcept {
        if (free_head_ < 0) return -1;
        const int32_t idx = free_head_;
        free_head_ = next_free_[idx];
        alive_[idx] = true;
        ++active_count_;
        if constexpr (std::is_trivially_default_constructible_v<T>) {
            std::memset(&storage_[idx], 0, sizeof(T));
        } else {
            storage_[idx] = T{};
        }
        return idx;
    }

    void release(int32_t idx) noexcept {
        if (idx < 0 || static_cast<size_t>(idx) >= MaxItems || !alive_[idx]) return;
        alive_[idx] = false;
        next_free_[idx] = free_head_;
        free_head_ = idx;
        --active_count_;
    }

    T* get(int32_t idx) noexcept {
        if (idx < 0 || static_cast<size_t>(idx) >= MaxItems || !alive_[idx]) return nullptr;
        return &storage_[idx];
    }

    const T* get(int32_t idx) const noexcept {
        if (idx < 0 || static_cast<size_t>(idx) >= MaxItems || !alive_[idx]) return nullptr;
        return &storage_[idx];
    }

    size_t active_count() const noexcept { return active_count_; }
    constexpr size_t capacity() const noexcept { return MaxItems; }

private:
    alignas(64) T storage_[MaxItems];
    int32_t next_free_[MaxItems];
    bool alive_[MaxItems];
    int32_t free_head_;
    size_t active_count_;
};

}  // namespace nexus::core

#endif  // NEXUS_CORE_ARENA_HPP
