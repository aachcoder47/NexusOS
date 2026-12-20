/**
 * @file test_nexus_core.cpp
 * @brief Native C++20 unit & WCET tests for Nexus-Edge (64B packet, CRC32, SAT3D, TieBreak, SHM, WCET).
 */

#include "nexus_edge.h"
#include "net/shm_ring.hpp"
#include "net/jitter_sim.hpp"
#include "bridges/vda5050_adapter.hpp"
#include "bridges/ros2_adapter.hpp"
#include "bridges/modbus_plc_adapter.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static void test_packet_64_bytes_and_crc32() {
    static_assert(sizeof(NexusSpatialIntentPacket) == 64, "Packet must be 64 bytes");
    NexusRobotPose pose{};
    pose.robot_id = 7;
    std::strncpy(pose.robot_name, "MIR-07", sizeof(pose.robot_name) - 1);
    pose.pos[0] = 12.5f; pose.pos[1] = 20.5f; pose.pos[2] = 0.0f;
    pose.vel[0] = 1.4f;
    pose.yaw = 0.25f;
    pose.half_extents[0] = 0.40f; pose.half_extents[1] = 0.29f; pose.half_extents[2] = 0.25f;
    pose.current_zone_id = 1;
    pose.next_zone_id = 2;
    pose.priority = 4;
    pose.battery_pct = 55;
    pose.loaded = 1;

    NexusSpatialIntentPacket pkt{};
    assert(nexus_build_packet(&pose, 42u, NEXUS_FLAG_RESERVE_HELD, 0, &pkt) == NEXUS_OK);
    assert(nexus_verify_packet(&pkt) == NEXUS_OK);
    assert(pkt.seq_id == 42u);

    // Corrupt a byte -> CRC32 must detect mismatch
    pkt.pos[0] += 0.1f;
    assert(nexus_verify_packet(&pkt) == NEXUS_ERR_CRC_MISMATCH);
    std::printf("[PASS] 64-byte Spatial Intent Packet & CRC32\n");
}

static void test_3d_sat_obb() {
    const float pa[3] = {0.0f, 0.0f, 0.0f};
    const float ha[3] = {0.5f, 0.3f, 0.25f};
    const float pb[3] = {0.8f, 0.1f, 0.0f};
    const float hb[3] = {0.5f, 0.3f, 0.25f};
    float pen = 0.0f;
    assert(nexus_check_obb_collision(pa, 0.0f, ha, pb, 0.35f, hb, &pen) == 1);
    assert(pen > 0.05f);

    const float pc[3] = {2.5f, 0.0f, 0.0f};
    assert(nexus_check_obb_collision(pa, 0.0f, ha, pc, 0.78f, hb, &pen) == 0);
    assert(pen == 0.0f);
    std::printf("[PASS] 3D SAT 15-axis OBB Solver\n");
}

static void test_deterministic_tie_breaker() {
    // 1. Higher priority wins
    assert(nexus_resolve_tiebreak(5, 80, 0, "Z-99", 2, 10, 1, "A-01") > 0);
    // 2. Equal priority -> lower battery wins
    assert(nexus_resolve_tiebreak(3, 18, 0, "Z-99", 3, 75, 1, "A-01") > 0);
    // 3. Equal priority & battery -> loaded wins
    assert(nexus_resolve_tiebreak(3, 50, 1, "Z-99", 3, 50, 0, "A-01") > 0);
    // 4. Equal priority, battery, loaded -> lower lexicographical ID wins
    assert(nexus_resolve_tiebreak(3, 50, 1, "FET-02", 3, 50, 1, "MIR-01") > 0);
    std::printf("[PASS] 4-Tier Deterministic Tie-Breaker\n");
}

static void test_blackout_graceful_degradation_and_wcet() {
    assert(nexus_init(nullptr) == NEXUS_OK);
    // Spawn 50 concurrent entities to verify WCET < 1000 us (1 ms)
    for (uint32_t i = 1; i <= 50; ++i) {
        NexusRobotPose p{};
        p.robot_id = i;
        std::snprintf(p.robot_name, sizeof(p.robot_name), "BOT-%02u", i);
        p.pos[0] = static_cast<float>(i % 10) * 2.5f;
        p.pos[1] = static_cast<float>(i / 10) * 3.0f;
        p.vel[0] = 1.5f;
        p.half_extents[0] = 0.40f;
        p.half_extents[1] = 0.29f;
        p.half_extents[2] = 0.25f;
        p.next_zone_id = static_cast<uint16_t>(1 + (i % 3));
        p.priority = static_cast<uint8_t>(1 + (i % 4));
        p.battery_pct = static_cast<uint8_t>(20 + i);
        p.loaded = (i % 2);
        // Robot 1 simulated with 300ms stale packet -> triggers >150ms blackout envelope
        p.packet_timestamp_ns = (i == 1) ? 1ULL : 0ULL;
        assert(nexus_submit_pose(&p) == NEXUS_OK);
    }

    for (int t = 0; t < 100; ++t) {
        assert(nexus_tick(0.02) == NEXUS_OK);
    }

    NexusReservationResult res{};
    assert(nexus_query_reservation(1, 2, &res) == NEXUS_OK);
    assert(res.blackout_degraded == 1);
    assert(res.expanded_half_extents[0] > 0.65f);  // Expanded safety envelope!

    NexusRuntimeMetrics m{};
    assert(nexus_get_metrics(&m) == NEXUS_OK);
    assert(m.active_entities == 50);
    assert(m.p99_tick_us < 1000.0);
    std::printf("[PASS] 50-Entity WCET (P99=%.2fus < 1000us) & 150ms Blackout Envelope\n", m.p99_tick_us);
    nexus_shutdown();
}

static void test_shm_and_bridges() {
    nexus::net::ShmRingBuffer ring;
    assert(ring.open("/nexus_test_ring_01", true));
    NexusSpatialIntentPacket tx{};
    tx.magic_header = NEXUS_PACKET_MAGIC;
    tx.robot_id = 99;
    tx.seq_id = 123;
    assert(ring.push(tx));
    NexusSpatialIntentPacket rx{};
    assert(ring.pop(rx));
    assert(rx.robot_id == 99 && rx.seq_id == 123);
    ring.close();

    // VDA 5050 JSON parse
    const char* vda_json =
        "{\"robotId\":5,\"serialNumber\":\"MIR-05\",\"orderId\":\"ORD-88\",\"orderUpdateId\":2,"
        "\"nodes\":[],\"agvPosition\":{\"x\":10.5,\"y\":20.5,\"theta\":0.0},"
        "\"batteryState\":{\"batteryCharge\":42},\"currentZoneId\":1,\"nextZoneId\":2,\"priority\":4,\"loaded\":true}";
    nexus::bridges::VdaOrderIntent vi{};
    assert(nexus::bridges::Vda5050Adapter::parse_json(vda_json, std::strlen(vda_json), vi) == nexus::bridges::VdaMessageType::ORDER);
    assert(vi.robot_id == 5 && vi.next_node_zone == 2 && vi.battery_pct == 42 && vi.loaded == 1);

    // Modbus TCP frame check
    uint8_t mb[12]{};
    assert(nexus::bridges::ModbusPlcAdapter::build_write_single_coil(1, 1, 0x0010, true, mb) == 12u);
    assert(mb[7] == 0x05 && mb[10] == 0xFFu);

    std::printf("[PASS] Lock-free SHM Ring, VDA 5050 Adapter & Modbus PLC Framing\n");
}

int main() {
    test_packet_64_bytes_and_crc32();
    test_3d_sat_obb();
    test_deterministic_tie_breaker();
    test_blackout_graceful_degradation_and_wcet();
    test_shm_and_bridges();
    std::printf("ALL NEXUS-EDGE CORE TESTS PASSED.\n");
    return 0;
}
