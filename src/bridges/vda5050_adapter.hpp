/**
 * @file vda5050_adapter.hpp
 * @brief Lightweight zero-dependency VDA 5050 MQTT/JSON Adapter (order, state, instantActions).
 */

#ifndef NEXUS_BRIDGES_VDA5050_ADAPTER_HPP
#define NEXUS_BRIDGES_VDA5050_ADAPTER_HPP

#include <cstdint>
#include <cstddef>
#include "nexus_edge.h"

namespace nexus::bridges {

enum class VdaMessageType : uint8_t {
    UNKNOWN = 0,
    ORDER = 1,
    STATE = 2,
    INSTANT_ACTIONS = 3
};

struct VdaOrderIntent {
    uint32_t robot_id{0};
    char     robot_name[16]{};
    char     order_id[32]{};
    uint32_t order_update_id{0};
    uint16_t current_node_zone{0};
    uint16_t next_node_zone{0};
    float    pos_x{0.0f};
    float    pos_y{0.0f};
    float    yaw{0.0f};
    float    vel_x{0.0f};
    float    vel_y{0.0f};
    uint8_t  priority{1};
    uint8_t  battery_pct{100};
    uint8_t  loaded{0};
    bool     paused{false};
    bool     cancel_requested{false};
};

/**
 * @brief Zero-dependency VDA 5050 v2.0 JSON parser and deterministic reservation mapper.
 */
class Vda5050Adapter {
public:
    /**
     * @brief Parse a VDA 5050 JSON payload (order / state / instantActions) into VdaOrderIntent.
     */
    static VdaMessageType parse_json(const char* json_str, size_t len, VdaOrderIntent& out_intent) noexcept;

    /**
     * @brief Submit parsed VDA 5050 state/order into Nexus-Edge C-ABI and return zone decision.
     */
    static int32_t ingest_and_reserve(
        const VdaOrderIntent& intent,
        const float half_extents[3],
        NexusReservationResult* out_res
    ) noexcept;

    /**
     * @brief Format a deterministic VDA 5050 state JSON snippet reflecting edge reservation.
     */
    static int32_t format_state_json(
        const VdaOrderIntent& intent,
        const NexusReservationResult& res,
        char* out_buf,
        size_t buf_cap
    ) noexcept;
};

}  // namespace nexus::bridges

#endif  // NEXUS_BRIDGES_VDA5050_ADAPTER_HPP
