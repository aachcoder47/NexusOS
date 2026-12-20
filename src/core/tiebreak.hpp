/**
 * @file tiebreak.hpp
 * @brief Deterministic Tie-Breaker & Bounded-Horizon Local CBS Intersection Solver.
 */

#ifndef NEXUS_CORE_TIEBREAK_HPP
#define NEXUS_CORE_TIEBREAK_HPP

#include <cstdint>
#include "core/ecs.hpp"

namespace nexus::core {

/**
 * @brief Deterministic 4-tier tie-breaking comparison:
 *   1. Higher task priority
 *   2. Lower battery SoC (%)
 *   3. Loaded (1) over unloaded (0)
 *   4. Lower lexicographical robot_id (fallback: numeric robot_id)
 * @return >0 if A wins over B, <0 if B wins over A, 0 if identical.
 */
int32_t compare_deterministic_priority(
    uint8_t prio_a, uint8_t bat_a, uint8_t loaded_a, const char* id_a, uint32_t num_a,
    uint8_t prio_b, uint8_t bat_b, uint8_t loaded_b, const char* id_b, uint32_t num_b
) noexcept;

struct ZoneReservationTable {
    struct ZoneSlot {
        uint16_t zone_id{0};
        uint32_t holder_robot_id{0};
        uint32_t holder_dense_idx{SparseSetECS::INVALID_INDEX};
        uint8_t  holder_priority{0};
        uint8_t  holder_battery{100};
        uint8_t  holder_loaded{0};
        char     holder_name[16]{};
        int8_t   flow_direction{0};  // +1 Eastbound, -1 Westbound, 0 bidirectional
        uint64_t expiry_ns{0};
    };

    ZoneSlot zones[NEXUS_MAX_ZONES];

    void reset() noexcept;
};

/**
 * @brief Run deterministic zone token-passing & bounded local CBS conflict resolution
 * across all active entities in the sparse-set ECS (zero heap allocation).
 *
 * Updates each entity's `decision`, `winning_robot_id`, `reserved_zone_id`,
 * `cbs_rerouted`, and `recommended_speed_scale`.
 */
void resolve_zone_reservations_and_cbs(
    SparseSetECS& ecs,
    ZoneReservationTable& table,
    uint64_t now_ns,
    uint32_t& out_tiebreaks_resolved,
    uint32_t& out_cbs_resolutions
) noexcept;

}  // namespace nexus::core

#endif  // NEXUS_CORE_TIEBREAK_HPP
