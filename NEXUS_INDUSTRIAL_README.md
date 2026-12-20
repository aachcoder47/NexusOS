# NexusOS Industrial (`nexus-edge` + `nexus-ops`)

Deterministic C11/C++20 edge runtime and 24/7 autonomous fleet deadlock resolution agent for heterogeneous warehouse and factory robotics fleets (MiR, Locus, OTTO, Fetch, legacy PLCs, and automated doors) under degraded Wi-Fi (200–500 ms jitter and packet loss).

---

## Architecture Overview

| Layer | Component | Language / Stack | Purpose |
|---|---|---|---|
| **Layer 1** | `nexus-edge` | C11 / C++20 (`include/nexus_edge.h`) | Zero-heap-alloc Arena + Sparse-Set ECS, 15-axis 3D SAT OBB solver, 150 ms blackout dead-reckoning, 4-tier deterministic tie-breaker + local CBS, 64B UDP multicast & lock-free SHM ring |
| **Adapters** | `src/bridges/` | C++20 | ROS 2 (`/odom`, `/cmd_vel`, `/map`), VDA 5050 v2.0 (`order`, `state`, `instantActions`), Modbus TCP (`FC 0x01`/`0x05`) PLC doors & conveyors |
| **Layer 2** | `nexus-ops` | Python 3.11+ / FastAPI + ctypes | Read-only Shadow Mode log analyzer, 10–30 s Wait-For Graph deadlock predictor, selective physical-obstruction incident escalation (Ollama SLM / deterministic fallback) |
| **Visualizer** | `src/viz/` & `benchmarks/` | Dear ImGui + OpenGL 3.3 / PyQt5 + FFmpeg | Real-time side-by-side 20-robot narrow-aisle benchmark (`nexus_benchmark_viz` + 1080p 90-second MP4 recorder) |

---

## Build & Run Instructions

### Linux (x86_64 / ARM64) — Native CMake Build
```bash
# Headless runtime, shared library (<5 MB), edge node, benchmark, and unit tests
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

# Optional: Enable Dear ImGui + OpenGL 3.3 side-by-side desktop viewer
cmake -B build -DCMAKE_BUILD_TYPE=Release -DNEXUS_BUILD_VIZ=ON
cmake --build build -j
./build/nexus_benchmark_viz
```

### Windows (MSVC 2022 BuildTools)
```powershell
# Compile nexus_edge.dll, nexus_edge_node.exe, nexus_core_tests.exe, nexus_benchmark_sim.exe
# (Outputs placed in build_bin/)
./build_bin/nexus_core_tests.exe
./build_bin/nexus_benchmark_sim.exe --duration 90 --csv output/bench_metrics.csv
```

### Run `nexus-ops` Autonomous Agent & Shadow Mode
```bash
uvicorn src.agent.api:app --host 0.0.0.0 --port 8090
```
Analyze OEM logs via Shadow Mode:
```bash
curl -X POST http://localhost:8090/api/v1/shadow/analyze \
  -H "Content-Type: application/json" \
  -d '{"file_path": "benchmarks/sample_fleet_logs.jsonl"}'
```

### Record 90-Second Side-by-Side 1080p Benchmark Video
```bash
python benchmarks/run_video_benchmark.py --duration 90 --fps 30
# Output: output/aisle_deadlock_benchmark_90s.mp4
```

---

## OEM Fleet Log Format for Shadow Mode

Shadow Mode accepts **JSON Lines (`.jsonl`)** or **CSV (`.csv`)** with the following schema (see [`benchmarks/sample_fleet_logs.jsonl`](benchmarks/sample_fleet_logs.jsonl) and [`benchmarks/sample_fleet_logs.csv`](benchmarks/sample_fleet_logs.csv)):

| Field | Type | Description |
|---|---|---|
| `timestamp_s` | float | Monotonic or relative log timestamp (seconds) |
| `robot_id` | string | Unique robot identifier (e.g. `MIR-01`, `LOC-02`) |
| `vendor` | string | OEM model name (`MiR-250`, `LocusOrigin`, `OTTO-100`, `FetchFreight`) |
| `x`, `y`, `yaw` | float | World pose in meters & radians |
| `speed` | float | Linear speed (m/s) |
| `zone_id`, `next_zone_id` | string | Current and requested aisle/intersection zone IDs |
| `battery_pct` | float | Battery State-of-Charge (`0..100`) |
| `loaded` | bool | Whether carrying a payload/pallet |
| `priority` | int | Task priority (`1..10`, higher wins) |
| `wifi_jitter_ms` | float | Measured wireless link jitter (ms) |
| `packet_loss_pct` | float | Measured wireless packet loss (%) |
| `protocol` | string | `VDA5050`, `ROS2`, `MODBUS`, or `OPCUA` |
| `fault_code` | string | Optional OEM fault string (`NONE`, `VDA_TIMEOUT`, `ESTOP_LOCK`, `DEADLOCK`) |
