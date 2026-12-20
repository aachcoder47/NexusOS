/**
 * @file vda5050_adapter.cpp
 * @brief Zero-dependency VDA 5050 v2.0 parser/serializer mapping MQTT JSON to deterministic ECS zones.
 */

#include "bridges/vda5050_adapter.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace nexus::bridges {

namespace {

const char* find_key_value(const char* json, size_t len, const char* key) noexcept {
    if (!json || !key) return nullptr;
    const size_t klen = std::strlen(key);
    for (size_t i = 0; i + klen + 3 < len; ++i) {
        if (json[i] == '"' && std::strncmp(json + i + 1, key, klen) == 0 && json[i + 1 + klen] == '"') {
            size_t j = i + 2 + klen;
            while (j < len && (json[j] == ' ' || json[j] == ':' || json[j] == '\t')) {
                ++j;
            }
            if (j < len) return json + j;
        }
    }
    return nullptr;
}

bool extract_float(const char* json, size_t len, const char* key, float& out) noexcept {
    const char* p = find_key_value(json, len, key);
    if (!p) return false;
    char* endp = nullptr;
    const float val = std::strtof(p, &endp);
    if (endp == p) return false;
    out = val;
    return true;
}

bool extract_uint(const char* json, size_t len, const char* key, uint32_t& out) noexcept {
    const char* p = find_key_value(json, len, key);
    if (!p) return false;
    char* endp = nullptr;
    const unsigned long val = std::strtoul(p, &endp, 10);
    if (endp == p) return false;
    out = static_cast<uint32_t>(val);
    return true;
}

bool extract_string(const char* json, size_t len, const char* key, char* out, size_t cap) noexcept {
    const char* p = find_key_value(json, len, key);
    if (!p || *p != '"') return false;
    ++p;
    size_t idx = 0;
    while (*p != '\0' && *p != '"' && idx + 1 < cap && static_cast<size_t>(p - json) < len) {
        out[idx++] = *p++;
    }
    out[idx] = '\0';
    return idx > 0;
}

bool extract_bool(const char* json, size_t len, const char* key, bool& out) noexcept {
    const char* p = find_key_value(json, len, key);
    if (!p) return false;
    if (std::strncmp(p, "true", 4) == 0) { out = true; return true; }
    if (std::strncmp(p, "false", 5) == 0) { out = false; return true; }
    return false;
}

}  // namespace

VdaMessageType Vda5050Adapter::parse_json(const char* json_str, size_t len, VdaOrderIntent& out_intent) noexcept {
    if (!json_str || len == 0) return VdaMessageType::UNKNOWN;

    uint32_t tmp_u = 0;
    float tmp_f = 0.0f;
    bool tmp_b = false;

    if (extract_uint(json_str, len, "robotId", tmp_u)) out_intent.robot_id = tmp_u;
    extract_string(json_str, len, "serialNumber", out_intent.robot_name, sizeof(out_intent.robot_name));
    extract_string(json_str, len, "orderId", out_intent.order_id, sizeof(out_intent.order_id));
    if (extract_uint(json_str, len, "orderUpdateId", tmp_u)) out_intent.order_update_id = tmp_u;
    if (extract_uint(json_str, len, "currentZoneId", tmp_u)) out_intent.current_node_zone = static_cast<uint16_t>(tmp_u);
    if (extract_uint(json_str, len, "nextZoneId", tmp_u)) out_intent.next_node_zone = static_cast<uint16_t>(tmp_u);
    if (extract_float(json_str, len, "x", tmp_f)) out_intent.pos_x = tmp_f;
    if (extract_float(json_str, len, "y", tmp_f)) out_intent.pos_y = tmp_f;
    if (extract_float(json_str, len, "theta", tmp_f)) out_intent.yaw = tmp_f;
    if (extract_float(json_str, len, "vx", tmp_f)) out_intent.vel_x = tmp_f;
    if (extract_float(json_str, len, "vy", tmp_f)) out_intent.vel_y = tmp_f;
    if (extract_uint(json_str, len, "priority", tmp_u)) out_intent.priority = static_cast<uint8_t>(tmp_u);
    if (extract_float(json_str, len, "batteryCharge", tmp_f)) {
        out_intent.battery_pct = static_cast<uint8_t>(tmp_f < 0.0f ? 0.0f : (tmp_f > 100.0f ? 100.0f : tmp_f));
    }
    if (extract_bool(json_str, len, "loaded", tmp_b)) out_intent.loaded = tmp_b ? 1u : 0u;
    if (extract_bool(json_str, len, "paused", tmp_b)) out_intent.paused = tmp_b;

    char action_type[32]{};
    if (extract_string(json_str, len, "actionType", action_type, sizeof(action_type))) {
        if (std::strcmp(action_type, "startPause") == 0) out_intent.paused = true;
        if (std::strcmp(action_type, "stopPause") == 0) out_intent.paused = false;
        if (std::strcmp(action_type, "cancelOrder") == 0) out_intent.cancel_requested = true;
        return VdaMessageType::INSTANT_ACTIONS;
    }

    if (std::strstr(json_str, "\"nodes\"") != nullptr || std::strstr(json_str, "\"edges\"") != nullptr) {
        return VdaMessageType::ORDER;
    }
    if (std::strstr(json_str, "\"agvPosition\"") != nullptr || std::strstr(json_str, "\"batteryState\"") != nullptr) {
        return VdaMessageType::STATE;
    }
    return VdaMessageType::UNKNOWN;
}

int32_t Vda5050Adapter::ingest_and_reserve(
    const VdaOrderIntent& intent,
    const float half_extents[3],
    NexusReservationResult* out_res
) noexcept {
    NexusRobotPose pose{};
    pose.robot_id = intent.robot_id;
    std::memcpy(pose.robot_name, intent.robot_name, sizeof(pose.robot_name));
    pose.pos[0] = intent.pos_x;
    pose.pos[1] = intent.pos_y;
    pose.pos[2] = 0.0f;
    pose.vel[0] = intent.paused ? 0.0f : intent.vel_x;
    pose.vel[1] = intent.paused ? 0.0f : intent.vel_y;
    pose.yaw = intent.yaw;
    if (half_extents) {
        pose.half_extents[0] = half_extents[0];
        pose.half_extents[1] = half_extents[1];
        pose.half_extents[2] = half_extents[2];
    } else {
        pose.half_extents[0] = 0.40f;
        pose.half_extents[1] = 0.29f;
        pose.half_extents[2] = 0.25f;
    }
    pose.current_zone_id = intent.current_node_zone;
    pose.next_zone_id = intent.cancel_requested ? 0 : intent.next_node_zone;
    pose.priority = intent.priority;
    pose.battery_pct = intent.battery_pct;
    pose.loaded = intent.loaded;
    pose.vendor_type = NEXUS_VENDOR_GENERIC;

    const int32_t st = nexus_submit_pose(&pose);
    if (st != NEXUS_OK) return st;
    if (out_res) {
        return nexus_query_reservation(intent.robot_id, intent.next_node_zone, out_res);
    }
    return NEXUS_OK;
}

int32_t Vda5050Adapter::format_state_json(
    const VdaOrderIntent& intent,
    const NexusReservationResult& res,
    char* out_buf,
    size_t buf_cap
) noexcept {
    if (!out_buf || buf_cap == 0) return NEXUS_ERR_INVALID_ARG;
    const int written = std::snprintf(
        out_buf,
        buf_cap,
        "{\"serialNumber\":\"%s\",\"orderId\":\"%s\",\"orderUpdateId\":%u,"
        "\"agvPosition\":{\"x\":%.3f,\"y\":%.3f,\"theta\":%.3f},"
        "\"batteryState\":{\"batteryCharge\":%u},"
        "\"nexusEdge\":{\"decision\":%u,\"grantedZoneId\":%u,\"speedScale\":%.2f,\"blackoutDR\":%s}}",
        intent.robot_name,
        intent.order_id,
        intent.order_update_id,
        intent.pos_x,
        intent.pos_y,
        intent.yaw,
        static_cast<unsigned>(intent.battery_pct),
        static_cast<unsigned>(res.decision),
        static_cast<unsigned>(res.granted_zone_id),
        res.recommended_speed_scale,
        res.blackout_degraded ? "true" : "false"
    );
    return (written > 0 && static_cast<size_t>(written) < buf_cap) ? written : NEXUS_ERR_CAPACITY_FULL;
}

}  // namespace nexus::bridges
