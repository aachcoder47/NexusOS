/**
 * @file shm_ring.hpp
 * @brief Lock-free ring buffer over POSIX shared memory (shm_open/mmap) or Win32 FileMapping.
 */

#ifndef NEXUS_NET_SHM_RING_HPP
#define NEXUS_NET_SHM_RING_HPP

#include <atomic>
#include <cstdint>
#include "nexus_edge.h"

namespace nexus::net {

constexpr uint32_t SHM_RING_CAPACITY = 1024u;  // Power of two for fast masking
constexpr uint32_t SHM_MAGIC = 0x4E58534Du;    // "NXSM"

struct alignas(64) ShmRingHeader {
    uint32_t magic;
    uint32_t capacity;
    alignas(64) std::atomic<uint64_t> write_idx;
    alignas(64) std::atomic<uint64_t> read_idx;
    NexusSpatialIntentPacket slots[SHM_RING_CAPACITY];
};

/**
 * @brief Lock-free SPSC shared-memory ring buffer for local sensor/controller IPC.
 */
class ShmRingBuffer {
public:
    ShmRingBuffer() noexcept = default;
    ~ShmRingBuffer() noexcept;

    ShmRingBuffer(const ShmRingBuffer&) = delete;
    ShmRingBuffer& operator=(const ShmRingBuffer&) = delete;

    bool open(const char* name, bool create_if_missing = true) noexcept;
    void close() noexcept;

    bool push(const NexusSpatialIntentPacket& pkt) noexcept;
    bool pop(NexusSpatialIntentPacket& out_pkt) noexcept;

    bool is_open() const noexcept { return header_ != nullptr; }
    uint64_t available() const noexcept;

private:
    ShmRingHeader* header_{nullptr};
    bool is_owner_{false};
    char name_[64]{};
#ifdef _WIN32
    void* map_handle_{nullptr};
#else
    int shm_fd_{-1};
#endif
};

}  // namespace nexus::net

#endif  // NEXUS_NET_SHM_RING_HPP
