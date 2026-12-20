/**
 * @file runtime.cpp
 * @brief NexusOS Industrial C-ABI Edge Runtime Implementation.
 * Zero heap allocations in the real-time hot path (pre-allocated arena only).
 */

#include "nexus_edge.h"
#include "core/arena.hpp"
#include "core/ecs.hpp"
#include "core/sat3d.hpp"
#include "core/tiebreak.hpp"
#include "net/shm_ring.hpp"
#include "net/udp_transport.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace {

constexpr size_t TICK_HIST_SIZE = 512u;

struct RuntimeState {
    bool initialized{false};
    NexusConfig cfg{};
    nexus::core::FixedArena<262144> arena{};  // 256 KB deterministic arena
    nexus::core::SparseSetECS* ecs{nullptr};
    nexus::core::ZoneReservationTable* zone_table{nullptr};
    nexus::net::UdpMulticastTransport udp{};
    nexus::net::ShmRingBuffer shm{};

    uint64_t sim_clock_ns{0};
    uint64_t total_ticks{0};
    uint32_t active_blackouts{0};
    uint32_t sat_collisions{0};
    uint32_t tiebreaks_resolved{0};
    uint32_t cbs_resolutions{0};
    uint32_t seq_counter{0};

    double last_tick_us{0.0};
    double max_tick_us{0.0};
    double p99_tick_us{0.0};
    double tick_hist[TICK_HIST_SIZE]{};
    size_t tick_hist_count{0};
    size_t tick_hist_cursor{0};
};

// Static pre-allocated runtime block (zero heap alloc in hot path)
RuntimeState g_rt;

uint64_t steady_now_ns() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

void record_tick_latency(double us) noexcept {
    g_rt.last_tick_us = us;
    if (us > g_rt.max_tick_us) g_rt.max_tick_us = us;
    g_rt.tick_hist[g_rt.tick_hist_cursor] = us;
    g_rt.tick_hist_cursor = (g_rt.tick_hist_cursor + 1u) % TICK_HIST_SIZE;
    if (g_rt.tick_hist_count < TICK_HIST_SIZE) ++g_rt.tick_hist_count;

    // Insertion-sort stack copy for exact P99 without heap allocation
    double sorted[TICK_HIST_SIZE];
    const size_t n = g_rt.tick_hist_count;
    std::memcpy(sorted, g_rt.tick_hist, n * sizeof(double));
    std::sort(sorted, sorted + n);
    const size_t p99_idx = std::min(n - 1, static_cast<size_t>(std::ceil(0.99 * static_cast<double>(n))) - 1);
    g_rt.p99_tick_us = sorted[p99_idx];
}

void apply_default_config(NexusConfig& cfg) noexcept {
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.local_robot_id = 0;
    cfg.udp_port = 42420;
    cfg.enable_udp_transport = 0;
    cfg.enable_shm_ring = 0;
    cfg.blackout_threshold_ns = NEXUS_BLACKOUT_THRESH_NS;
    cfg.safety_margin_m = 0.14f;
    cfg.dead_reckon_gain = 1.35f;
    std::strncpy(cfg.multicast_group, "239.255.42.1", sizeof(cfg.multicast_group) - 1);
    std::strncpy(cfg.shm_name, "/nexus_edge_ring", sizeof(cfg.shm_name) - 1);
}

}  // namespace

extern "C" {

NEXUS_API int32_t nexus_init(const NexusConfig* config) {
    if (g_rt.initialized) {
        nexus_shutdown();
    }

    apply_default_config(g_rt.cfg);
    if (config != nullptr) {
        g_rt.cfg = *config;
        if (g_rt.cfg.blackout_threshold_ns == 0) {
            g_rt.cfg.blackout_threshold_ns = NEXUS_BLACKOUT_THRESH_NS;
        }
        if (g_rt.cfg.safety_margin_m <= 0.0f) {
            g_rt.cfg.safety_margin_m = 0.14f;
        }
        if (g_rt.cfg.dead_reckon_gain <= 0.0f) {
            g_rt.cfg.dead_reckon_gain = 1.35f;
        }
    }

    g_rt.arena.reset();
    g_rt.ecs = g_rt.arena.create<nexus::core::SparseSetECS>();
    g_rt.zone_table = g_rt.arena.create<nexus::core::ZoneReservationTable>();
    if (!g_rt.ecs || !g_rt.zone_table) {
        return NEXUS_ERR_CAPACITY_FULL;
    }
    g_rt.ecs->clear();
    g_rt.zone_table->reset();

    if (g_rt.cfg.enable_udp_transport) {
        g_rt.udp.open(g_rt.cfg.multicast_group, g_rt.cfg.udp_port, true);
    }
    if (g_rt.cfg.enable_shm_ring) {
        g_rt.shm.open(g_rt.cfg.shm_name, true);
    }

    g_rt.sim_clock_ns = steady_now_ns();
    g_rt.total_ticks = 0;
    g_rt.active_blackouts = 0;
    g_rt.sat_collisions = 0;
    g_rt.tiebreaks_resolved = 0;
    g_rt.cbs_resolutions = 0;
    g_rt.seq_counter = 0;
    g_rt.last_tick_us = 0.0;
    g_rt.max_tick_us = 0.0;
    g_rt.p99_tick_us = 0.0;
    g_rt.tick_hist_count = 0;
    g_rt.tick_hist_cursor = 0;
    g_rt.initialized = true;
    return NEXUS_OK;
}

NEXUS_API int32_t nexus_submit_pose(const NexusRobotPose* pose) {
    if (!g_rt.initialized) return NEXUS_ERR_NOT_INITIALIZED;
    if (!pose || pose->robot_id == 0) return NEXUS_ERR_INVALID_ARG;

    const uint32_t idx = g_rt.ecs->upsert(pose->robot_id);
    if (idx == nexus::core::SparseSetECS::INVALID_INDEX) {
        return NEXUS_ERR_CAPACITY_FULL;
    }

    auto& p = g_rt.ecs->pose(idx);
    auto& v = g_rt.ecs->velocity(idx);
    auto& b = g_rt.ecs->bounds(idx);
    auto& m = g_rt.ecs->meta(idx);

    p.x = pose->pos[0];
    p.y = pose->pos[1];
    p.z = pose->pos[2];
    p.yaw = pose->yaw;
    p.dr_x = p.x;
    p.dr_y = p.y;
    p.dr_z = p.z;

    v.vx = pose->vel[0];
    v.vy = pose->vel[1];
    v.vz = pose->vel[2];
    v.yaw_rate = pose->yaw_rate;

    b.half_extents[0] = (pose->half_extents[0] > 0.05f) ? pose->half_extents[0] : 0.40f;
    b.half_extents[1] = (pose->half_extents[1] > 0.05f) ? pose->half_extents[1] : 0.28f;
    b.half_extents[2] = (pose->half_extents[2] > 0.05f) ? pose->half_extents[2] : 0.25f;
    std::memcpy(b.expanded_extents, b.half_extents, sizeof(b.expanded_extents));

    std::memcpy(m.robot_name, pose->robot_name, sizeof(m.robot_name));
    m.robot_name[sizeof(m.robot_name) - 1] = '\0';
    m.current_zone_id = pose->current_zone_id;
    m.next_zone_id = pose->next_zone_id;
    m.priority = pose->priority;
    m.battery_pct = pose->battery_pct;
    m.loaded = pose->loaded;
    m.vendor_type = pose->vendor_type;
    m.last_packet_ns = (pose->packet_timestamp_ns != 0) ? pose->packet_timestamp_ns : g_rt.sim_clock_ns;

    return NEXUS_OK;
}

NEXUS_API int32_t nexus_build_packet(
    const NexusRobotPose* pose,
    uint32_t seq_id,
    uint8_t state_flags,
    uint8_t fault_code,
    NexusSpatialIntentPacket* out_pkt
) {
    if (!pose || !out_pkt) return NEXUS_ERR_INVALID_ARG;
    std::memset(out_pkt, 0, sizeof(*out_pkt));
    out_pkt->magic_header = NEXUS_PACKET_MAGIC;
    out_pkt->robot_id = pose->robot_id;
    out_pkt->monotonic_timestamp_ns = (pose->packet_timestamp_ns != 0) ? pose->packet_timestamp_ns : steady_now_ns();
    out_pkt->pos[0] = pose->pos[0];
    out_pkt->pos[1] = pose->pos[1];
    out_pkt->pos[2] = pose->pos[2];
    out_pkt->vel[0] = pose->vel[0];
    out_pkt->vel[1] = pose->vel[1];
    out_pkt->vel[2] = pose->vel[2];
    out_pkt->yaw = pose->yaw;
    out_pkt->current_zone_id = pose->current_zone_id;
    out_pkt->next_zone_id = pose->next_zone_id;
    out_pkt->priority = pose->priority;
    out_pkt->state_flags = static_cast<uint8_t>(state_flags | (pose->loaded ? NEXUS_FLAG_LOADED : 0u));
    out_pkt->battery_pct = pose->battery_pct;
    out_pkt->fault_code = fault_code;
    out_pkt->seq_id = seq_id;
    const uint16_t hl_mm = static_cast<uint16_t>(std::clamp(pose->half_extents[0] * 1000.0f, 50.0f, 5000.0f));
    const uint16_t hw_mm = static_cast<uint16_t>(std::clamp(pose->half_extents[1] * 1000.0f, 50.0f, 5000.0f));
    out_pkt->flags_ext = (static_cast<uint32_t>(hl_mm) << 16) | static_cast<uint32_t>(hw_mm);
    out_pkt->crc32 = nexus::net::crc32_ieee(out_pkt, sizeof(*out_pkt) - sizeof(uint32_t));
    return NEXUS_OK;
}

NEXUS_API int32_t nexus_verify_packet(const NexusSpatialIntentPacket* pkt) {
    if (!pkt) return NEXUS_ERR_INVALID_ARG;
    if (pkt->magic_header != NEXUS_PACKET_MAGIC) return NEXUS_ERR_MAGIC_MISMATCH;
    const uint32_t calc = nexus::net::crc32_ieee(pkt, sizeof(*pkt) - sizeof(uint32_t));
    if (calc != pkt->crc32) return NEXUS_ERR_CRC_MISMATCH;
    return NEXUS_OK;
}

NEXUS_API int32_t nexus_submit_packet(const NexusSpatialIntentPacket* pkt, uint64_t rx_timestamp_ns) {
    if (!g_rt.initialized) return NEXUS_ERR_NOT_INITIALIZED;
    const int32_t v = nexus_verify_packet(pkt);
    if (v != NEXUS_OK) return v;
    if (pkt->robot_id == 0) return NEXUS_ERR_INVALID_ARG;

    const uint32_t idx = g_rt.ecs->upsert(pkt->robot_id);
    if (idx == nexus::core::SparseSetECS::INVALID_INDEX) {
        return NEXUS_ERR_CAPACITY_FULL;
    }

    auto& m = g_rt.ecs->meta(idx);
    // Monotonic sequence ID check: reject stale reordered packets
    if (m.last_seq_id != 0 && pkt->seq_id <= m.last_seq_id) {
        return NEXUS_OK;
    }
    m.last_seq_id = pkt->seq_id;

    auto& p = g_rt.ecs->pose(idx);
    auto& vel = g_rt.ecs->velocity(idx);
    auto& b = g_rt.ecs->bounds(idx);

    p.x = pkt->pos[0];
    p.y = pkt->pos[1];
    p.z = pkt->pos[2];
    p.yaw = pkt->yaw;
    p.dr_x = p.x;
    p.dr_y = p.y;
    p.dr_z = p.z;

    vel.vx = pkt->vel[0];
    vel.vy = pkt->vel[1];
    vel.vz = pkt->vel[2];

    const uint16_t hl_mm = static_cast<uint16_t>((pkt->flags_ext >> 16) & 0xFFFFu);
    const uint16_t hw_mm = static_cast<uint16_t>(pkt->flags_ext & 0xFFFFu);
    if (hl_mm > 0 && hw_mm > 0) {
        b.half_extents[0] = static_cast<float>(hl_mm) / 1000.0f;
        b.half_extents[1] = static_cast<float>(hw_mm) / 1000.0f;
    }

    m.current_zone_id = pkt->current_zone_id;
    m.next_zone_id = pkt->next_zone_id;
    m.priority = pkt->priority;
    m.battery_pct = pkt->battery_pct;
    m.loaded = (pkt->state_flags & NEXUS_FLAG_LOADED) ? 1u : 0u;
    m.last_packet_ns = (rx_timestamp_ns != 0) ? rx_timestamp_ns : g_rt.sim_clock_ns;

    return NEXUS_OK;
}

NEXUS_API int32_t nexus_tick(double dt) {
    if (!g_rt.initialized) return NEXUS_ERR_NOT_INITIALIZED;
    if (dt < 0.0) return NEXUS_ERR_INVALID_ARG;

    const auto t_start = std::chrono::steady_clock::now();

    const uint64_t dt_ns = static_cast<uint64_t>(dt * 1e9);
    g_rt.sim_clock_ns += (dt_ns > 0) ? dt_ns : 1000000ULL;

    // 1. Drain UDP multicast & SHM ring inbound packets (if enabled)
    NexusSpatialIntentPacket rx_pkt;
    if (g_rt.udp.is_open()) {
        for (int k = 0; k < 64 && g_rt.udp.recv_packet(rx_pkt); ++k) {
            nexus_submit_packet(&rx_pkt, g_rt.sim_clock_ns);
        }
    }
    if (g_rt.shm.is_open()) {
        for (int k = 0; k < 64 && g_rt.shm.pop(rx_pkt); ++k) {
            nexus_submit_packet(&rx_pkt, g_rt.sim_clock_ns);
        }
    }

    const uint32_t n = g_rt.ecs->count();
    g_rt.active_blackouts = 0;

    // 2. Graceful Degradation (150ms Wi-Fi Blackout Dead-Reckoning Envelope Expansion)
    for (uint32_t i = 0; i < n; ++i) {
        auto& p = g_rt.ecs->pose(i);
        const auto& v = g_rt.ecs->velocity(i);
        auto& b = g_rt.ecs->bounds(i);
        auto& m = g_rt.ecs->meta(i);

        m.sat_conflict = 0;
        m.min_separation_m = 99.0f;

        const uint64_t age_ns = (g_rt.sim_clock_ns >= m.last_packet_ns)
            ? (g_rt.sim_clock_ns - m.last_packet_ns)
            : 0ULL;

        if (age_ns > g_rt.cfg.blackout_threshold_ns) {
            m.blackout_active = 1;
            ++g_rt.active_blackouts;
            const double missed_s = static_cast<double>(age_ns - g_rt.cfg.blackout_threshold_ns) * 1e-9;
            const float pos_in[3] = {p.x, p.y, p.z};
            const float vel_in[3] = {v.vx, v.vy, v.vz};
            float dr_out[3];
            nexus::core::compute_blackout_envelope(
                pos_in,
                vel_in,
                b.half_extents,
                missed_s,
                g_rt.cfg.dead_reckon_gain,
                g_rt.cfg.safety_margin_m,
                dr_out,
                b.expanded_extents
            );
            p.dr_x = dr_out[0];
            p.dr_y = dr_out[1];
            p.dr_z = dr_out[2];
        } else {
            m.blackout_active = 0;
            p.dr_x = p.x;
            p.dr_y = p.y;
            p.dr_z = p.z;
            b.expanded_extents[0] = b.half_extents[0] + g_rt.cfg.safety_margin_m;
            b.expanded_extents[1] = b.half_extents[1] + g_rt.cfg.safety_margin_m * 0.7f;
            b.expanded_extents[2] = b.half_extents[2];
        }
    }

    // 3. Pairwise 3D SAT OBB Solver across active entities
    for (uint32_t i = 0; i < n; ++i) {
        const auto& pi = g_rt.ecs->pose(i);
        const auto& bi = g_rt.ecs->bounds(i);
        auto& mi = g_rt.ecs->meta(i);
        const float pos_a[3] = {pi.dr_x, pi.dr_y, pi.dr_z};
        const auto obb_a = nexus::core::make_yaw_obb(pos_a, pi.yaw, bi.expanded_extents);

        for (uint32_t j = i + 1; j < n; ++j) {
            const auto& pj = g_rt.ecs->pose(j);
            const auto& bj = g_rt.ecs->bounds(j);
            auto& mj = g_rt.ecs->meta(j);

            const float dx = pj.dr_x - pi.dr_x;
            const float dy = pj.dr_y - pi.dr_y;
            // Broadphase distance cull
            if (dx * dx + dy * dy > 25.0f) continue;

            const float pos_b[3] = {pj.dr_x, pj.dr_y, pj.dr_z};
            const auto obb_b = nexus::core::make_yaw_obb(pos_b, pj.yaw, bj.expanded_extents);
            const auto sat = nexus::core::test_obb_sat_3d(obb_a, obb_b);

            if (sat.colliding) {
                mi.sat_conflict = 1;
                mj.sat_conflict = 1;
                mi.min_separation_m = 0.0f;
                mj.min_separation_m = 0.0f;
                ++g_rt.sat_collisions;
            } else {
                mi.min_separation_m = std::min(mi.min_separation_m, sat.separation_distance);
                mj.min_separation_m = std::min(mj.min_separation_m, sat.separation_distance);
            }
        }
    }

    // 4. Deterministic Tie-Breaker & Local CBS Intersection Solver
    nexus::core::resolve_zone_reservations_and_cbs(
        *g_rt.ecs,
        *g_rt.zone_table,
        g_rt.sim_clock_ns,
        g_rt.tiebreaks_resolved,
        g_rt.cbs_resolutions
    );

    // 5. Publish local robot Spatial Intent Packet if acting as single-robot node
    if (g_rt.cfg.local_robot_id != 0) {
        const uint32_t local_idx = g_rt.ecs->find_dense(g_rt.cfg.local_robot_id);
        if (local_idx != nexus::core::SparseSetECS::INVALID_INDEX) {
            const auto& lp = g_rt.ecs->pose(local_idx);
            const auto& lv = g_rt.ecs->velocity(local_idx);
            const auto& lb = g_rt.ecs->bounds(local_idx);
            const auto& lm = g_rt.ecs->meta(local_idx);

            NexusRobotPose rp{};
            rp.robot_id = lm.robot_id;
            rp.pos[0] = lp.x; rp.pos[1] = lp.y; rp.pos[2] = lp.z;
            rp.vel[0] = lv.vx; rp.vel[1] = lv.vy; rp.vel[2] = lv.vz;
            rp.yaw = lp.yaw;
            rp.half_extents[0] = lb.half_extents[0];
            rp.half_extents[1] = lb.half_extents[1];
            rp.half_extents[2] = lb.half_extents[2];
            rp.current_zone_id = lm.current_zone_id;
            rp.next_zone_id = lm.next_zone_id;
            rp.priority = lm.priority;
            rp.battery_pct = lm.battery_pct;
            rp.loaded = lm.loaded;
            rp.packet_timestamp_ns = g_rt.sim_clock_ns;

            NexusSpatialIntentPacket tx_pkt;
            const uint8_t flags = static_cast<uint8_t>(
                (lm.loaded ? NEXUS_FLAG_LOADED : 0u) |
                (lm.decision == NEXUS_RESERVE_DENIED_YIELD ? NEXUS_FLAG_YIELDING : NEXUS_FLAG_RESERVE_HELD) |
                (lm.blackout_active ? NEXUS_FLAG_BLACKOUT_DR : 0u)
            );
            if (nexus_build_packet(&rp, ++g_rt.seq_counter, flags, 0, &tx_pkt) == NEXUS_OK) {
                if (g_rt.udp.is_open()) g_rt.udp.send_packet(tx_pkt);
                if (g_rt.shm.is_open()) g_rt.shm.push(tx_pkt);
            }
        }
    }

    ++g_rt.total_ticks;
    const auto t_end = std::chrono::steady_clock::now();
    const double us = std::chrono::duration<double, std::micro>(t_end - t_start).count();
    record_tick_latency(us);

    return NEXUS_OK;
}

NEXUS_API int32_t nexus_query_reservation(
    uint32_t robot_id,
    uint16_t zone_id,
    NexusReservationResult* out_result
) {
    if (!g_rt.initialized) return NEXUS_ERR_NOT_INITIALIZED;
    if (!out_result || robot_id == 0) return NEXUS_ERR_INVALID_ARG;

    const uint32_t idx = g_rt.ecs->find_dense(robot_id);
    if (idx == nexus::core::SparseSetECS::INVALID_INDEX) {
        return NEXUS_ERR_NOT_FOUND;
    }

    const auto& m = g_rt.ecs->meta(idx);
    const auto& b = g_rt.ecs->bounds(idx);

    std::memset(out_result, 0, sizeof(*out_result));
    out_result->decision = m.decision;
    out_result->blackout_degraded = m.blackout_active;
    out_result->sat_conflict_detected = m.sat_conflict;
    out_result->cbs_reroute_suggested = m.cbs_rerouted;
    out_result->winning_robot_id = m.winning_robot_id;
    out_result->granted_zone_id = (m.reserved_zone_id != 0) ? m.reserved_zone_id : zone_id;
    out_result->recommended_speed_scale = m.recommended_speed_scale;
    out_result->min_separation_m = m.min_separation_m;
    std::memcpy(out_result->expanded_half_extents, b.expanded_extents, sizeof(b.expanded_extents));
    return NEXUS_OK;
}

NEXUS_API int32_t nexus_get_metrics(NexusRuntimeMetrics* out_metrics) {
    if (!g_rt.initialized) return NEXUS_ERR_NOT_INITIALIZED;
    if (!out_metrics) return NEXUS_ERR_INVALID_ARG;

    out_metrics->active_entities = g_rt.ecs->count();
    out_metrics->active_blackouts = g_rt.active_blackouts;
    out_metrics->sat_collisions_detected = g_rt.sat_collisions;
    out_metrics->tiebreaks_resolved = g_rt.tiebreaks_resolved;
    out_metrics->cbs_resolutions = g_rt.cbs_resolutions;
    out_metrics->total_ticks = g_rt.total_ticks;
    out_metrics->last_tick_us = g_rt.last_tick_us;
    out_metrics->max_tick_us = g_rt.max_tick_us;
    out_metrics->p99_tick_us = g_rt.p99_tick_us;
    out_metrics->arena_bytes_used = g_rt.arena.used_bytes();
    out_metrics->arena_bytes_capacity = g_rt.arena.capacity_bytes();
    return NEXUS_OK;
}

NEXUS_API int32_t nexus_check_obb_collision(
    const float pos_a[3], float yaw_a, const float half_a[3],
    const float pos_b[3], float yaw_b, const float half_b[3],
    float* out_penetration_depth
) {
    if (!pos_a || !half_a || !pos_b || !half_b) return NEXUS_ERR_INVALID_ARG;
    const auto obb_a = nexus::core::make_yaw_obb(pos_a, yaw_a, half_a);
    const auto obb_b = nexus::core::make_yaw_obb(pos_b, yaw_b, half_b);
    const auto res = nexus::core::test_obb_sat_3d(obb_a, obb_b);
    if (out_penetration_depth) {
        *out_penetration_depth = res.colliding ? res.penetration_depth : 0.0f;
    }
    return res.colliding ? 1 : 0;
}

NEXUS_API int32_t nexus_resolve_tiebreak(
    uint8_t prio_a, uint8_t bat_a, uint8_t loaded_a, const char* id_a,
    uint8_t prio_b, uint8_t bat_b, uint8_t loaded_b, const char* id_b
) {
    return nexus::core::compare_deterministic_priority(
        prio_a, bat_a, loaded_a, id_a, 0,
        prio_b, bat_b, loaded_b, id_b, 0
    );
}

NEXUS_API void nexus_shutdown(void) {
    if (!g_rt.initialized) return;
    g_rt.udp.close();
    g_rt.shm.close();
    if (g_rt.ecs) g_rt.ecs->clear();
    if (g_rt.zone_table) g_rt.zone_table->reset();
    g_rt.ecs = nullptr;
    g_rt.zone_table = nullptr;
    g_rt.arena.reset();
    g_rt.initialized = false;
}

}  // extern "C"
