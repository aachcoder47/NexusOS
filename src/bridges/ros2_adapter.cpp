/**
 * @file ros2_adapter.cpp
 * @brief ROS 2 Adapter implementation translating /odom, /cmd_vel, and /map into ECS.
 */

#include "bridges/ros2_adapter.hpp"
#include <cmath>
#include <cstring>

namespace nexus::bridges {

namespace {

float quat_to_yaw(float qx, float qy, float qz, float qw) noexcept {
    const float siny_cosp = 2.0f * (qw * qz + qx * qy);
    const float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

int32_t Ros2Adapter::ingest_odom(
    const Ros2OdomMsg& odom,
    const float half_extents[3],
    uint16_t current_zone_id,
    uint16_t next_zone_id,
    uint8_t priority,
    uint8_t battery_pct,
    uint8_t loaded
) noexcept {
    NexusRobotPose pose{};
    pose.robot_id = odom.robot_id;
    std::memcpy(pose.robot_name, odom.robot_name, sizeof(pose.robot_name));
    pose.robot_name[sizeof(pose.robot_name) - 1] = '\0';

    const float yaw = quat_to_yaw(odom.qx, odom.qy, odom.qz, odom.qw);
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);

    pose.pos[0] = odom.x;
    pose.pos[1] = odom.y;
    pose.pos[2] = odom.z;
    // Rotate body-frame ROS 2 twist into world-frame velocity
    pose.vel[0] = odom.twist.linear_x * c - odom.twist.linear_y * s;
    pose.vel[1] = odom.twist.linear_x * s + odom.twist.linear_y * c;
    pose.vel[2] = odom.twist.linear_z;
    pose.yaw = yaw;
    pose.yaw_rate = odom.twist.angular_z;

    if (half_extents) {
        pose.half_extents[0] = half_extents[0];
        pose.half_extents[1] = half_extents[1];
        pose.half_extents[2] = half_extents[2];
    } else {
        pose.half_extents[0] = 0.38f;
        pose.half_extents[1] = 0.27f;
        pose.half_extents[2] = 0.25f;
    }

    pose.current_zone_id = current_zone_id;
    pose.next_zone_id = next_zone_id;
    pose.priority = priority;
    pose.battery_pct = battery_pct;
    pose.loaded = loaded;
    pose.vendor_type = NEXUS_VENDOR_GENERIC;
    pose.packet_timestamp_ns = odom.stamp_ns;

    return nexus_submit_pose(&pose);
}

Ros2TwistMsg Ros2Adapter::apply_reservation_to_cmd_vel(
    uint32_t robot_id,
    uint16_t target_zone_id,
    const Ros2TwistMsg& raw_cmd
) noexcept {
    NexusReservationResult res{};
    if (nexus_query_reservation(robot_id, target_zone_id, &res) != NEXUS_OK) {
        return raw_cmd;
    }
    Ros2TwistMsg governed = raw_cmd;
    governed.linear_x *= res.recommended_speed_scale;
    governed.linear_y *= res.recommended_speed_scale;
    return governed;
}

bool Ros2Adapter::check_costmap_corridor_blocked(
    const Ros2CostmapSlice& map,
    float x,
    float y,
    float yaw,
    float lookahead_m
) noexcept {
    if (!map.cells || map.resolution_m <= 0.0f || map.width == 0 || map.height == 0) {
        return false;
    }
    const int steps = static_cast<int>(lookahead_m / map.resolution_m);
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);

    for (int k = 1; k <= steps; ++k) {
        const float px = x + c * (static_cast<float>(k) * map.resolution_m);
        const float py = y + s * (static_cast<float>(k) * map.resolution_m);
        const int gx = static_cast<int>((px - map.origin_x) / map.resolution_m);
        const int gy = static_cast<int>((py - map.origin_y) / map.resolution_m);
        if (gx < 0 || gy < 0 || gx >= static_cast<int>(map.width) || gy >= static_cast<int>(map.height)) {
            continue;
        }
        const uint8_t occ = map.cells[static_cast<size_t>(gy) * map.width + static_cast<size_t>(gx)];
        if (occ >= 80u && occ != 255u) {
            return true;
        }
    }
    return false;
}

}  // namespace nexus::bridges
