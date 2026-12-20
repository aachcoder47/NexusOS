/**
 * @file ros2_adapter.hpp
 * @brief Minimal C-ABI / C++ ROS 2 Adapter (/cmd_vel, /odom, /map -> ECS).
 */

#ifndef NEXUS_BRIDGES_ROS2_ADAPTER_HPP
#define NEXUS_BRIDGES_ROS2_ADAPTER_HPP

#include <cstdint>
#include "nexus_edge.h"

namespace nexus::bridges {

struct Ros2TwistMsg {
    float linear_x{0.0f};
    float linear_y{0.0f};
    float linear_z{0.0f};
    float angular_x{0.0f};
    float angular_y{0.0f};
    float angular_z{0.0f};
};

struct Ros2OdomMsg {
    uint32_t robot_id{0};
    char     robot_name[16]{};
    float    x{0.0f};
    float    y{0.0f};
    float    z{0.0f};
    float    qx{0.0f};
    float    qy{0.0f};
    float    qz{0.0f};
    float    qw{1.0f};
    Ros2TwistMsg twist{};
    uint64_t stamp_ns{0};
};

struct Ros2CostmapSlice {
    float resolution_m{0.25f};
    float origin_x{0.0f};
    float origin_y{0.0f};
    uint16_t width{0};
    uint16_t height{0};
    const uint8_t* cells{nullptr};  // 0..100 occupancy, 255 unknown
};

/**
 * @brief Translates ROS 2 /odom, /cmd_vel, and /map messages into Nexus-Edge ECS poses.
 */
class Ros2Adapter {
public:
    Ros2Adapter() noexcept = default;

    /**
     * @brief Convert /odom quaternion + twist into NexusRobotPose and submit to C-ABI.
     */
    int32_t ingest_odom(
        const Ros2OdomMsg& odom,
        const float half_extents[3],
        uint16_t current_zone_id,
        uint16_t next_zone_id,
        uint8_t priority,
        uint8_t battery_pct,
        uint8_t loaded
    ) noexcept;

    /**
     * @brief Scale a ROS 2 /cmd_vel twist by deterministic reservation speed factor.
     */
    Ros2TwistMsg apply_reservation_to_cmd_vel(
        uint32_t robot_id,
        uint16_t target_zone_id,
        const Ros2TwistMsg& raw_cmd
    ) noexcept;

    /**
     * @brief Inspect /map costmap slice along robot forward corridor for physical blockage.
     */
    bool check_costmap_corridor_blocked(
        const Ros2CostmapSlice& map,
        float x,
        float y,
        float yaw,
        float lookahead_m
    ) noexcept;
};

}  // namespace nexus::bridges

#endif  // NEXUS_BRIDGES_ROS2_ADAPTER_HPP
