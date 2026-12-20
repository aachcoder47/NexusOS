/**
 * @file shm_ring.cpp
 * @brief Cross-platform lock-free shared-memory ring buffer implementation.
 */

#include "net/shm_ring.hpp"
#include <cstdio>
#include <cstring>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <windows.h>
#else
  #include <fcntl.h>
  #include <sys/mman.h>
  #include <sys/stat.h>
  #include <unistd.h>
#endif

namespace nexus::net {

ShmRingBuffer::~ShmRingBuffer() noexcept {
    close();
}

bool ShmRingBuffer::open(const char* name, bool create_if_missing) noexcept {
    close();
    if (!name || name[0] == '\0') return false;

    std::strncpy(name_, name, sizeof(name_) - 1);
    name_[sizeof(name_) - 1] = '\0';

#ifdef _WIN32
    char win_name[80];
    // Replace leading '/' with "Local\\" for Win32 named shared memory
    const char* clean = (name_[0] == '/') ? (name_ + 1) : name_;
    std::snprintf(win_name, sizeof(win_name), "Local\\%s", clean);

    HANDLE hMap = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, win_name);
    if (!hMap && create_if_missing) {
        hMap = CreateFileMappingA(
            INVALID_HANDLE_VALUE,
            nullptr,
            PAGE_READWRITE,
            0,
            static_cast<DWORD>(sizeof(ShmRingHeader)),
            win_name
        );
        is_owner_ = (hMap != nullptr && GetLastError() != ERROR_ALREADY_EXISTS);
    }
    if (!hMap) return false;

    void* view = MapViewOfFile(hMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ShmRingHeader));
    if (!view) {
        CloseHandle(hMap);
        return false;
    }
    map_handle_ = hMap;
    header_ = static_cast<ShmRingHeader*>(view);
#else
    int fd = shm_open(name_, O_RDWR, 0666);
    if (fd < 0 && create_if_missing) {
        fd = shm_open(name_, O_CREAT | O_RDWR, 0666);
        if (fd >= 0) {
            if (ftruncate(fd, static_cast<off_t>(sizeof(ShmRingHeader))) != 0) {
                ::close(fd);
                return false;
            }
            is_owner_ = true;
        }
    }
    if (fd < 0) return false;

    void* view = mmap(nullptr, sizeof(ShmRingHeader), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (view == MAP_FAILED) {
        ::close(fd);
        return false;
    }
    shm_fd_ = fd;
    header_ = static_cast<ShmRingHeader*>(view);
#endif

    if (is_owner_ || header_->magic != SHM_MAGIC) {
        header_->magic = SHM_MAGIC;
        header_->capacity = SHM_RING_CAPACITY;
        header_->write_idx.store(0, std::memory_order_relaxed);
        header_->read_idx.store(0, std::memory_order_release);
    }
    return true;
}

void ShmRingBuffer::close() noexcept {
#ifdef _WIN32
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (map_handle_) {
        CloseHandle(static_cast<HANDLE>(map_handle_));
        map_handle_ = nullptr;
    }
#else
    if (header_) {
        munmap(header_, sizeof(ShmRingHeader));
        header_ = nullptr;
    }
    if (shm_fd_ >= 0) {
        ::close(shm_fd_);
        shm_fd_ = -1;
    }
    if (is_owner_ && name_[0] != '\0') {
        shm_unlink(name_);
    }
#endif
    is_owner_ = false;
}

bool ShmRingBuffer::push(const NexusSpatialIntentPacket& pkt) noexcept {
    if (!header_) return false;
    const uint64_t w = header_->write_idx.load(std::memory_order_relaxed);
    const uint64_t r = header_->read_idx.load(std::memory_order_acquire);
    if (w - r >= SHM_RING_CAPACITY) {
        return false;  // Ring full (lock-free drop-newest policy)
    }
    header_->slots[w & (SHM_RING_CAPACITY - 1u)] = pkt;
    header_->write_idx.store(w + 1u, std::memory_order_release);
    return true;
}

bool ShmRingBuffer::pop(NexusSpatialIntentPacket& out_pkt) noexcept {
    if (!header_) return false;
    const uint64_t r = header_->read_idx.load(std::memory_order_relaxed);
    const uint64_t w = header_->write_idx.load(std::memory_order_acquire);
    if (r >= w) {
        return false;
    }
    out_pkt = header_->slots[r & (SHM_RING_CAPACITY - 1u)];
    header_->read_idx.store(r + 1u, std::memory_order_release);
    return true;
}

uint64_t ShmRingBuffer::available() const noexcept {
    if (!header_) return 0;
    const uint64_t w = header_->write_idx.load(std::memory_order_acquire);
    const uint64_t r = header_->read_idx.load(std::memory_order_acquire);
    return (w >= r) ? (w - r) : 0;
}

}  // namespace nexus::net
