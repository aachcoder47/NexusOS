/**
 * @file tiebreak.cpp
 * @brief Deterministic Tie-Breaker & Local CBS Intersection Solver (Zero Heap Allocation).
 */

#include "core/tiebreak.hpp"
#include "core/sat3d.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace nexus::core {

int32_t compare_deterministic_priority(
    uint8_t prio_a, uint8_t bat_a, uint8_t loaded_a, const char* id_a, uint32_t num_a,
    uint8_t prio_b, uint8_t bat_b, uint8_t loaded_b, const char* id_b, uint32_t num_b
) noexcept {
    // 1. Higher task priority wins
    if (prio_a != prio_b) {
        return (prio_a > prio_b) ? 1 : -1;
    }
    // 2. Lower battery SoC wins (urgent energy preservation)
    if (bat_a != bat_b) {
        return (bat_a < bat_b) ? 1 : -1;
    }
    // 3. Loaded wins over unloaded
    if (loaded_a != loaded_b) {
        return (loaded_a > loaded_b) ? 1 : -1;
    }
    // 4. Lower lexicographical robot_id wins
    if (id_a && id_b && id_a[0] != '\0' && id_b[0] != '\0') {
        const int cmp = std::strncmp(id_a, id_b, 16);
        if (cmp != 0) return (cmp < 0) ? 1 : -1;
    }
    if (num_a != num_b) {
        return (num_a < num_b) ? 1 : -1;
    }
    return 0;
}

void ZoneReservationTable::reset() noexcept {
    for (uint32_t i = 0; i < NEXUS_MAX_ZONES; ++i) {
        zones[i] = ZoneSlot{};
        zones[i].zone_id = static_cast<uint16_t>(i);
        zones[i].holder_dense_idx = SparseSetECS::INVALID_INDEX;
    }
}

namespace {

// Bounded-horizon space-time conflict check between two entities over 4 discrete steps (0.5s each)
bool cbs_trajectory_conflicts(
    const PoseComponent& pa, const VelocityComponent& va, const BoundsComponent& ba,
    const PoseComponent& pb, const VelocityComponent& vb, const BoundsComponent& bb
) noexcept {
    for (int step = 1; step <= 4; ++step) {
        const float t = static_cast<float>(step) * 0.45f;
        const float qa[3] = {pa.x + va.vx * t, pa.y + va.vy * t, pa.z + va.vz * t};
        const float qb[3] = {pb.x + vb.vx * t, pb.y + vb.vy * t, pb.z + vb.vz * t};
        const OBB3D obb_a = make_yaw_obb(qa, pa.yaw, ba.expanded_extents);
        const OBB3D obb_b = make_yaw_obb(qb, pb.yaw, bb.expanded_extents);
        const SATResult sat = test_obb_sat_3d(obb_a, obb_b);
        if (sat.colliding || sat.separation_distance < 0.25f) {
            return true;
        }
    }
    return false;
}

}  // namespace

void resolve_zone_reservations_and_cbs(
    SparseSetECS& ecs,
    ZoneReservationTable& table,
    uint64_t now_ns,
    uint32_t& out_tiebreaks_resolved,
    uint32_t& out_cbs_resolutions
) noexcept {
    const uint32_t n = ecs.count();
    table.reset();

    // Initialize defaults for every active entity
    for (uint32_t i = 0; i < n; ++i) {
        auto& meta = ecs.meta(i);
        meta.decision = NEXUS_RESERVE_GRANTED;
        meta.winning_robot_id = meta.robot_id;
        meta.reserved_zone_id = meta.next_zone_id;
        meta.cbs_rerouted = 0;
        meta.recommended_speed_scale = 1.0f;
    }

    // Pass 1: Deterministic zone token arbitration across all entities requesting zones
    for (uint32_t i = 0; i < n; ++i) {
        auto& meta = ecs.meta(i);
        const auto& vel = ecs.velocity(i);
        const uint16_t z = meta.next_zone_id;
        if (z == 0 || z >= NEXUS_MAX_ZONES) continue;

        auto& slot = table.zones[z];
        const int8_t dir = (vel.vx >= 0.0f) ? 1 : -1;

        if (slot.holder_dense_idx == SparseSetECS::INVALID_INDEX) {
            slot.holder_dense_idx = i;
            slot.holder_robot_id = meta.robot_id;
            slot.holder_priority = meta.priority;
            slot.holder_battery = meta.battery_pct;
            slot.holder_loaded = meta.loaded;
            std::memcpy(slot.holder_name, meta.robot_name, 16);
            slot.flow_direction = dir;
            slot.expiry_ns = now_ns + 2000000000ULL;
        } else {
            // Same-direction platoon sharing is allowed if separated; opposing direction triggers tie-break
            if (slot.flow_direction == dir) {
                continue;
            }
            ++out_tiebreaks_resolved;
            const int32_t cmp = compare_deterministic_priority(
                meta.priority, meta.battery_pct, meta.loaded, meta.robot_name, meta.robot_id,
                slot.holder_priority, slot.holder_battery, slot.holder_loaded, slot.holder_name, slot.holder_robot_id
            );
            if (cmp > 0) {
                // Current challenger preempts previous holder; previous holder yields or CBS reroutes
                const uint32_t prev_idx = slot.holder_dense_idx;
                auto& prev_meta = ecs.meta(prev_idx);
                prev_meta.decision = NEXUS_RESERVE_DENIED_YIELD;
                prev_meta.winning_robot_id = meta.robot_id;
                prev_meta.recommended_speed_scale = std::min(prev_meta.recommended_speed_scale, 0.45f);

                slot.holder_dense_idx = i;
                slot.holder_robot_id = meta.robot_id;
                slot.holder_priority = meta.priority;
                slot.holder_battery = meta.battery_pct;
                slot.holder_loaded = meta.loaded;
                std::memcpy(slot.holder_name, meta.robot_name, 16);
                slot.flow_direction = dir;
            } else {
                meta.decision = NEXUS_RESERVE_DENIED_YIELD;
                meta.winning_robot_id = slot.holder_robot_id;
                meta.recommended_speed_scale = std::min(meta.recommended_speed_scale, 0.45f);
            }
        }
    }

    // Pass 2: Local Conflict-Based Search (CBS) Space-Time Resolution
    // For any robot that lost a zone tie-break or has a predicted future OBB conflict,
    // search alternate parallel aisle zones (1..3) or apply smooth phase delay (never stop to 0).
    for (uint32_t i = 0; i < n; ++i) {
        auto& mi = ecs.meta(i);
        const auto& pi = ecs.pose(i);
        const auto& vi = ecs.velocity(i);
        const auto& bi = ecs.bounds(i);

        bool has_future_conflict = (mi.decision == NEXUS_RESERVE_DENIED_YIELD);
        if (!has_future_conflict) {
            for (uint32_t j = 0; j < n; ++j) {
                if (i == j) continue;
                const auto& pj = ecs.pose(j);
                const float dx = pj.x - pi.x;
                const float dy = pj.y - pi.y;
                if (dx * dx + dy * dy > 20.0f) continue;

                if (cbs_trajectory_conflicts(pi, vi, bi, pj, ecs.velocity(j), ecs.bounds(j))) {
                    const auto& mj = ecs.meta(j);
                    const int32_t cmp = compare_deterministic_priority(
                        mi.priority, mi.battery_pct, mi.loaded, mi.robot_name, mi.robot_id,
                        mj.priority, mj.battery_pct, mj.loaded, mj.robot_name, mj.robot_id
                    );
                    if (cmp < 0) {
                        has_future_conflict = true;
                        mi.winning_robot_id = mj.robot_id;
                        ++out_tiebreaks_resolved;
                        break;
                    }
                }
            }
        }

        if (has_future_conflict) {
            // Try CBS branch: assign an unobstructed parallel aisle zone (zones 1..3)
            const int8_t dir = (vi.vx >= 0.0f) ? 1 : -1;
            uint16_t alt_zone = 0;
            for (uint16_t cand = 1; cand <= 3; ++cand) {
                if (cand == mi.next_zone_id) continue;
                const auto& s = table.zones[cand];
                if (s.holder_dense_idx == SparseSetECS::INVALID_INDEX || s.flow_direction == dir) {
                    alt_zone = cand;
                    break;
                }
            }

            if (alt_zone != 0) {
                mi.reserved_zone_id = alt_zone;
                mi.decision = NEXUS_RESERVE_GRANTED_REROUTE;
                mi.cbs_rerouted = 1;
                mi.recommended_speed_scale = std::max(0.65f, mi.recommended_speed_scale);
                ++out_cbs_resolutions;
            } else {
                // Smooth speed modulation (green-wave pacing, >= 0.35 so zero dead-stops)
                mi.recommended_speed_scale = std::max(0.35f, std::min(mi.recommended_speed_scale, 0.50f));
                ++out_cbs_resolutions;
            }
        }
    }
}

}  // namespace nexus::core
