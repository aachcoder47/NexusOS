/**
 * @file udp_transport.cpp
 * @brief Cross-platform UDP multicast transport & IEEE 802.3 CRC32 implementation.
 */

#include "net/udp_transport.hpp"
#include <cstring>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <winsock2.h>
  #include <ws2tcpip.h>
#else
  #include <arpa/inet.h>
  #include <fcntl.h>
  #include <netinet/in.h>
  #include <sys/socket.h>
  #include <unistd.h>
#endif

namespace nexus::net {

uint32_t crc32_ieee(const void* data, size_t len) noexcept {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

UdpMulticastTransport::~UdpMulticastTransport() noexcept {
    close();
}

bool UdpMulticastTransport::open(const char* multicast_group, uint16_t port, bool loopback) noexcept {
    close();
    port_ = port;
    if (multicast_group && multicast_group[0] != '\0') {
        std::strncpy(group_, multicast_group, sizeof(group_) - 1);
        group_[sizeof(group_) - 1] = '\0';
    }

#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        return false;
    }
    wsa_init_ = true;
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) {
        close();
        return false;
    }
    BOOL reuse = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    u_long nonblock = 1;
    ioctlsocket(s, FIONBIO, &nonblock);
#else
    int s = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) {
        return false;
    }
    int reuse = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    int flags = fcntl(s, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(s, F_SETFL, flags | O_NONBLOCK);
    }
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

#ifdef _WIN32
    if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
        closesocket(s);
        close();
        return false;
    }
    ip_mreq mreq{};
    inet_pton(AF_INET, group_, &mreq.imr_multiaddr);
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, reinterpret_cast<const char*>(&mreq), sizeof(mreq));
    unsigned char loop_val = loopback ? 1 : 0;
    setsockopt(s, IPPROTO_IP, IP_MULTICAST_LOOP, reinterpret_cast<const char*>(&loop_val), sizeof(loop_val));
    sock_ = static_cast<uintptr_t>(s);
#else
    if (::bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(s);
        return false;
    }
    ip_mreq mreq{};
    inet_pton(AF_INET, group_, &mreq.imr_multiaddr);
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq));
    unsigned char loop_val = loopback ? 1 : 0;
    setsockopt(s, IPPROTO_IP, IP_MULTICAST_LOOP, &loop_val, sizeof(loop_val));
    sock_ = s;
#endif
    open_ = true;
    return true;
}

void UdpMulticastTransport::close() noexcept {
#ifdef _WIN32
    if (sock_ != ~uintptr_t(0)) {
        closesocket(static_cast<SOCKET>(sock_));
        sock_ = ~uintptr_t(0);
    }
    if (wsa_init_) {
        WSACleanup();
        wsa_init_ = false;
    }
#else
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
#endif
    open_ = false;
}

bool UdpMulticastTransport::send_packet(const NexusSpatialIntentPacket& pkt) noexcept {
    if (!open_) return false;
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(port_);
    inet_pton(AF_INET, group_, &dst.sin_addr);

#ifdef _WIN32
    const int sent = sendto(
        static_cast<SOCKET>(sock_),
        reinterpret_cast<const char*>(&pkt),
        static_cast<int>(sizeof(pkt)),
        0,
        reinterpret_cast<const sockaddr*>(&dst),
        sizeof(dst)
    );
    return sent == static_cast<int>(sizeof(pkt));
#else
    const ssize_t sent = ::sendto(
        sock_,
        &pkt,
        sizeof(pkt),
        0,
        reinterpret_cast<const sockaddr*>(&dst),
        sizeof(dst)
    );
    return sent == static_cast<ssize_t>(sizeof(pkt));
#endif
}

bool UdpMulticastTransport::recv_packet(NexusSpatialIntentPacket& out_pkt) noexcept {
    if (!open_) return false;
#ifdef _WIN32
    const int n = recvfrom(
        static_cast<SOCKET>(sock_),
        reinterpret_cast<char*>(&out_pkt),
        static_cast<int>(sizeof(out_pkt)),
        0,
        nullptr,
        nullptr
    );
    return n == static_cast<int>(sizeof(out_pkt));
#else
    const ssize_t n = ::recvfrom(sock_, &out_pkt, sizeof(out_pkt), 0, nullptr, nullptr);
    return n == static_cast<ssize_t>(sizeof(out_pkt));
#endif
}

}  // namespace nexus::net
