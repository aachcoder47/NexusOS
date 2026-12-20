/**
 * @file edge_node_main.cpp
 * @brief Standalone NexusOS Industrial Edge Node Daemon (`nexus_edge_node`).
 */

#include "nexus_edge.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

int main(int argc, char** argv) {
    uint32_t robot_id = 1;
    int ticks = 200;  // 4 seconds at 50 Hz by default
    bool use_net = false;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--id") == 0 && i + 1 < argc) {
            robot_id = static_cast<uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--ticks") == 0 && i + 1 < argc) {
            ticks = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--net") == 0) {
            use_net = true;
        }
    }

    NexusConfig cfg{};
    cfg.local_robot_id = robot_id;
    cfg.udp_port = 42420;
    cfg.enable_udp_transport = use_net ? 1 : 0;
    cfg.enable_shm_ring = use_net ? 1 : 0;
    cfg.blackout_threshold_ns = NEXUS_BLACKOUT_THRESH_NS;
    cfg.safety_margin_m = 0.14f;
    cfg.dead_reckon_gain = 1.35f;
    std::strncpy(cfg.multicast_group, "239.255.42.1", sizeof(cfg.multicast_group) - 1);
    std::strncpy(cfg.shm_name, "/nexus_edge_ring", sizeof(cfg.shm_name) - 1);

    if (nexus_init(&cfg) != NEXUS_OK) {
        std::fprintf(stderr, "[nexus_edge_node] Initialization failed\n");
        return 1;
    }

    NexusRobotPose pose{};
    pose.robot_id = robot_id;
    std::snprintf(pose.robot_name, sizeof(pose.robot_name), "MIR-%02u", robot_id);
    pose.pos[0] = 6.0f;
    pose.pos[1] = 13.0f;
    pose.vel[0] = 1.4f;
    pose.half_extents[0] = 0.40f;
    pose.half_extents[1] = 0.29f;
    pose.half_extents[2] = 0.25f;
    pose.current_zone_id = 0;
    pose.next_zone_id = 2;
    pose.priority = 3;
    pose.battery_pct = 74;
    pose.loaded = 1;
    pose.vendor_type = NEXUS_VENDOR_MIR_250;

    for (int t = 0; t < ticks; ++t) {
        pose.pos[0] += pose.vel[0] * 0.02f;
        pose.packet_timestamp_ns = 0;
        nexus_submit_pose(&pose);
        nexus_tick(0.02);

        NexusReservationResult res{};
        nexus_query_reservation(robot_id, pose.next_zone_id, &res);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    NexusRuntimeMetrics m{};
    nexus_get_metrics(&m);
    std::printf(
        "[nexus_edge_node] robot=%u ticks=%llu last=%.2fus p99=%.2fus max=%.2fus arena=%llu/%llu B\n",
        robot_id,
        static_cast<unsigned long long>(m.total_ticks),
        m.last_tick_us,
        m.p99_tick_us,
        m.max_tick_us,
        static_cast<unsigned long long>(m.arena_bytes_used),
        static_cast<unsigned long long>(m.arena_bytes_capacity)
    );

    nexus_shutdown();
    return 0;
}
