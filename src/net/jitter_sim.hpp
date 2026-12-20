/**
 * @file jitter_sim.hpp
 * @brief Deterministic Industrial Wi-Fi Jitter & Packet-Loss Channel Simulator.
 */

#ifndef NEXUS_NET_JITTER_SIM_HPP
#define NEXUS_NET_JITTER_SIM_HPP

#include <cstdint>
#include "nexus_edge.h"

namespace nexus::net {

struct WifiChannelMetrics {
    double latency_ms{35.0};
    double jitter_ms{10.0};
    double packet_loss_pct{0.0};
    bool   blackout_burst{false};
};

/**
 * @brief Zero-allocation deterministic ring queue delaying or dropping packets
 * according to industrial Wi-Fi degradation (e.g., 300ms jitter, 15% packet loss).
 */
class WifiJitterSimulator {
public:
    static constexpr size_t MAX_INFLIGHT = 1024u;

    WifiJitterSimulator(uint32_t seed = 42u, double mean_jitter_ms = 300.0, double drop_prob = 0.15) noexcept;

    void configure(uint32_t seed, double mean_jitter_ms, double drop_prob) noexcept;
    void reset() noexcept;

    WifiChannelMetrics sample_channel(double sim_time_s) const noexcept;

    /**
     * @brief Enqueue a packet onto the simulated flaky Wi-Fi link.
     * Returns false if dropped due to packet loss.
     */
    bool transmit(const NexusSpatialIntentPacket& pkt, double sim_time_s) noexcept;

    /**
     * @brief Pop next packet whose simulated arrival time <= sim_time_s.
     */
    bool receive(double sim_time_s, NexusSpatialIntentPacket& out_pkt) noexcept;

    uint64_t total_sent() const noexcept { return total_sent_; }
    uint64_t total_dropped() const noexcept { return total_dropped_; }

private:
    struct InflightSlot {
        bool occupied{false};
        double deliver_at_s{0.0};
        NexusSpatialIntentPacket pkt{};
    };

    uint32_t rng_state_{42u};
    double mean_jitter_ms_{300.0};
    double drop_prob_{0.15};
    uint64_t total_sent_{0};
    uint64_t total_dropped_{0};
    InflightSlot slots_[MAX_INFLIGHT];

    double next_uniform() noexcept;
};

}  // namespace nexus::net

#endif  // NEXUS_NET_JITTER_SIM_HPP
