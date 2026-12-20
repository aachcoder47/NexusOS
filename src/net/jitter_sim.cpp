/**
 * @file jitter_sim.cpp
 * @brief Deterministic Wi-Fi 300ms jitter + 15% packet-loss simulator implementation.
 */

#include "net/jitter_sim.hpp"
#include <algorithm>
#include <cmath>

namespace nexus::net {

WifiJitterSimulator::WifiJitterSimulator(uint32_t seed, double mean_jitter_ms, double drop_prob) noexcept {
    configure(seed, mean_jitter_ms, drop_prob);
}

void WifiJitterSimulator::configure(uint32_t seed, double mean_jitter_ms, double drop_prob) noexcept {
    rng_state_ = (seed == 0u) ? 42u : seed;
    mean_jitter_ms_ = std::max(0.0, mean_jitter_ms);
    drop_prob_ = std::clamp(drop_prob, 0.0, 0.95);
    reset();
}

void WifiJitterSimulator::reset() noexcept {
    total_sent_ = 0;
    total_dropped_ = 0;
    for (auto& s : slots_) {
        s.occupied = false;
        s.deliver_at_s = 0.0;
    }
}

double WifiJitterSimulator::next_uniform() noexcept {
    // Xorshift32 PRNG — deterministic & zero-allocation
    uint32_t x = rng_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state_ = x;
    return static_cast<double>(x) / 4294967296.0;
}

WifiChannelMetrics WifiJitterSimulator::sample_channel(double sim_time_s) const noexcept {
    WifiChannelMetrics m;
    if (sim_time_s < 8.0) {
        m.latency_ms = 38.0 + 8.0 * std::sin(sim_time_s * 2.1);
        m.jitter_ms = 12.0;
        m.packet_loss_pct = 0.4;
        m.blackout_burst = false;
        return m;
    }
    const bool burst =
        (sim_time_s >= 11.5 && sim_time_s <= 16.5) ||
        (sim_time_s >= 28.0 && sim_time_s <= 34.0) ||
        (sim_time_s >= 48.0 && sim_time_s <= 54.5) ||
        (sim_time_s >= 68.0 && sim_time_s <= 74.0);

    const double wave = 0.5 + 0.5 * std::sin(sim_time_s * 0.93) * std::cos(sim_time_s * 0.41);
    m.jitter_ms = mean_jitter_ms_ * (0.78 + 0.42 * wave) + (burst ? 135.0 : 0.0);
    m.latency_ms = 140.0 + m.jitter_ms * (burst ? 1.28 : 0.92);
    m.packet_loss_pct = (drop_prob_ * 100.0) * (burst ? 1.45 : 0.90);
    m.blackout_burst = burst;
    return m;
}

bool WifiJitterSimulator::transmit(const NexusSpatialIntentPacket& pkt, double sim_time_s) noexcept {
    ++total_sent_;
    const WifiChannelMetrics ch = sample_channel(sim_time_s);
    const double p_drop = std::clamp(ch.packet_loss_pct / 100.0, 0.0, 0.95);
    if (next_uniform() < p_drop) {
        ++total_dropped_;
        return false;
    }

    // Jittered delay (supports out-of-order delivery across packets)
    const double u = next_uniform();
    const double delay_ms = (sim_time_s < 8.0)
        ? (25.0 + u * 25.0)
        : (110.0 + u * ch.jitter_ms * 1.6 + (ch.blackout_burst ? 240.0 : 0.0));

    for (auto& s : slots_) {
        if (!s.occupied) {
            s.occupied = true;
            s.deliver_at_s = sim_time_s + (delay_ms / 1000.0);
            s.pkt = pkt;
            return true;
        }
    }
    ++total_dropped_;
    return false;
}

bool WifiJitterSimulator::receive(double sim_time_s, NexusSpatialIntentPacket& out_pkt) noexcept {
    int best_idx = -1;
    double best_t = sim_time_s + 1e-9;
    for (int i = 0; i < static_cast<int>(MAX_INFLIGHT); ++i) {
        if (slots_[i].occupied && slots_[i].deliver_at_s <= best_t) {
            best_t = slots_[i].deliver_at_s;
            best_idx = i;
        }
    }
    if (best_idx < 0) return false;
    out_pkt = slots_[best_idx].pkt;
    slots_[best_idx].occupied = false;
    return true;
}

}  // namespace nexus::net
