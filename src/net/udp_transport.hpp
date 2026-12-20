/**
 * @file udp_transport.hpp
 * @brief Non-blocking 64-byte UDP multicast Spatial Intent Packet transport with CRC32.
 */

#ifndef NEXUS_NET_UDP_TRANSPORT_HPP
#define NEXUS_NET_UDP_TRANSPORT_HPP

#include <cstdint>
#include "nexus_edge.h"

namespace nexus::net {

/**
 * @brief Compute IEEE 802.3 CRC32 over buffer bytes.
 */
uint32_t crc32_ieee(const void* data, size_t len) noexcept;

/**
 * @brief Non-blocking UDP multicast / loopback transport for 64-byte Spatial Intent Packets.
 */
class UdpMulticastTransport {
public:
    UdpMulticastTransport() noexcept = default;
    ~UdpMulticastTransport() noexcept;

    UdpMulticastTransport(const UdpMulticastTransport&) = delete;
    UdpMulticastTransport& operator=(const UdpMulticastTransport&) = delete;

    bool open(const char* multicast_group, uint16_t port, bool loopback = true) noexcept;
    void close() noexcept;

    bool send_packet(const NexusSpatialIntentPacket& pkt) noexcept;
    bool recv_packet(NexusSpatialIntentPacket& out_pkt) noexcept;

    bool is_open() const noexcept { return open_; }

private:
    bool open_{false};
    uint16_t port_{42420};
    char group_[32]{"239.255.42.1"};
#ifdef _WIN32
    uintptr_t sock_{~uintptr_t(0)};
    bool wsa_init_{false};
#else
    int sock_{-1};
#endif
};

}  // namespace nexus::net

#endif  // NEXUS_NET_UDP_TRANSPORT_HPP
