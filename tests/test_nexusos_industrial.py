"""
Comprehensive test suite for NexusOS Industrial (Layer 1 C-ABI + Layer 2 nexus-ops + Benchmark).
"""

from __future__ import annotations

import ctypes
from pathlib import Path

from fastapi.testclient import TestClient

from benchmark.sim_engine import AisleDeadlockBenchmarkSim
from src.agent.api import NexusEdgeCBridge, NexusRobotPoseC, app
from src.agent.deadlock_predictor import AgentSnapshot, DeadlockPredictorEngine
from src.agent.shadow_mode import ShadowModeAnalyzer

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def test_shadow_mode_jsonl_and_csv():
    analyzer = ShadowModeAnalyzer()
    jsonl_recs = analyzer.load_file(PROJECT_ROOT / "benchmarks" / "sample_fleet_logs.jsonl")
    csv_recs = analyzer.load_file(PROJECT_ROOT / "benchmarks" / "sample_fleet_logs.csv")
    assert len(jsonl_recs) == len(csv_recs) == 9

    rep = analyzer.analyze(jsonl_recs)
    assert rep.unique_robots == 5
    assert len(rep.deadlock_signatures) >= 2
    assert len(rep.battery_starvation_events) >= 1
    assert rep.wifi_drop_correlation["pearson_r_jitter_vs_stall"] > 0.5
    assert "AISLE-1-W" in rep.aisle_congestion_heatmap


def test_deadlock_predictor_and_selective_escalation():
    engine = DeadlockPredictorEngine()
    fleet = [
        AgentSnapshot(
            robot_id="MIR-01",
            x=8.0,
            y=20.5,
            vx=1.4,
            vy=0.0,
            yaw=0.0,
            current_zone="WEST-SPINE",
            next_zone="AISLE-1",
            priority=3,
            battery_pct=75.0,
            loaded=True,
            speed=1.4,
        ),
        AgentSnapshot(
            robot_id="LOC-02",
            x=28.0,
            y=20.5,
            vx=-1.5,
            vy=0.0,
            yaw=3.1416,
            current_zone="EAST-SPINE",
            next_zone="AISLE-1",
            priority=3,
            battery_pct=18.0,
            loaded=True,
            speed=1.5,
            stale_reservation_age_s=0.0,
        ),
        AgentSnapshot(
            robot_id="OTT-03",
            x=18.0,
            y=5.5,
            vx=0.0,
            vy=0.0,
            yaw=0.0,
            current_zone="AISLE-3",
            next_zone="AISLE-3",
            priority=2,
            battery_pct=60.0,
            loaded=False,
            speed=0.0,
            stale_reservation_age_s=4.5,
            lidar_blocked_ahead=True,
            peer_nearby=False,
        ),
    ]
    out = engine.predict_and_recover(fleet, sim_time_s=22.0)
    assert len(out["predicted_deadlocks"]) >= 1
    # LOC-02 has lower battery (18% < 75%) so LOC-02 wins deterministic tie-break
    assert out["predicted_deadlocks"][0]["winner_robot_id"] == "LOC-02"
    assert len(out["auto_released_reservations"]) == 1
    assert len(out["escalated_incidents"]) == 1
    assert out["escalated_incidents"][0]["category"] == "AMBIGUOUS_PHYSICAL_OBSTRUCTION"


def test_c_abi_bridge_wcet_and_blackout():
    bridge = NexusEdgeCBridge()
    if not bridge.available:
        return  # Skip gracefully if DLL/SO not built in current environment
    assert bridge.init() == 0
    for i in range(1, 51):
        p = NexusRobotPoseC()
        p.robot_id = i
        p.robot_name = f"BOT-{i:02d}".encode("ascii")
        p.pos = (ctypes.c_float * 3)(float(i % 10) * 2.5, float(i // 10) * 3.0, 0.0)
        p.vel = (ctypes.c_float * 3)(1.4, 0.0, 0.0)
        p.half_extents = (ctypes.c_float * 3)(0.40, 0.29, 0.25)
        p.next_zone_id = 1 + (i % 3)
        p.priority = 1 + (i % 4)
        p.battery_pct = 20 + i
        p.loaded = i % 2
        p.packet_timestamp_ns = 1 if i == 1 else 0
        assert bridge.submit_pose(p) == 0

    for _ in range(50):
        assert bridge.tick(0.02) == 0

    res = bridge.query_reservation(1, 2)
    assert res is not None
    assert res.blackout_degraded == 1
    m = bridge.metrics()
    assert m["active_entities"] == 50
    assert m["p99_tick_us"] < 1000.0
    bridge.shutdown()


def test_aisle_deadlock_benchmark_90s_metrics():
    sim = AisleDeadlockBenchmarkSim(duration_s=90.0, sim_hz=15.0, seed=42)
    frames = sim.run_all()
    last = frames[-1]
    assert len(last.left.robots) == 20
    assert len(last.right.robots) == 20
    assert last.left.deadlock_count > 0
    assert last.left.collision_count > 0
    assert last.right.deadlock_count == 0
    assert last.right.collision_count == 0
    assert last.right.emergency_stops == 0
    assert last.right.stopped_count == 0
    assert last.right.throughput_pct >= 98.0
    assert last.right.deliveries > last.left.deliveries


def test_nexus_ops_fastapi_endpoints():
    client = TestClient(app)
    r = client.get("/health")
    assert r.status_code == 200
    assert r.json()["service"] == "nexus-ops"

    r2 = client.post(
        "/api/v1/shadow/analyze",
        json={"file_path": str(PROJECT_ROOT / "benchmarks" / "sample_fleet_logs.jsonl")},
    )
    assert r2.status_code == 200
    assert r2.json()["estimated_nexus_edge_savings"]["preventable_deadlocks"] >= 2
