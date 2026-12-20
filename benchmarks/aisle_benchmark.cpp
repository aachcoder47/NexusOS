/**
 * @file aisle_benchmark.cpp
 * @brief Automated 20-Robot Narrow-Aisle Deadlock Benchmark Runner (Headless C++20).
 */

#include "benchmarks/aisle_sim_core.hpp"
#include <cstdio>
#include <cstring>

int main(int argc, char** argv) {
    double duration_s = 90.0;
    double hz = 30.0;
    const char* csv_path = nullptr;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration_s = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        }
    }

    nexus::bench::AisleBenchmarkDualSim sim(42u);
    const double dt = 1.0 / hz;
    const int steps = static_cast<int>(duration_s * hz);

    std::FILE* fp = nullptr;
    if (csv_path) {
        fp = std::fopen(csv_path, "w");
        if (fp) {
            std::fprintf(fp, "time_s,left_tasks,left_tpm,left_deadlocks,left_collisions,left_stall_s,left_interventions,"
                             "right_tasks,right_tpm,right_deadlocks,right_collisions,right_stall_s,right_interventions,right_p99_us,wifi_jitter_ms\n");
        }
    }

    for (int s = 0; s < steps; ++s) {
        sim.step(dt);
        if (fp && (s % 15 == 0)) {
            const auto& lm = sim.left_metrics();
            const auto& rm = sim.right_metrics();
            std::fprintf(
                fp,
                "%.2f,%u,%.2f,%u,%u,%.2f,%u,%u,%.2f,%u,%u,%.2f,%u,%.2f,%.1f\n",
                sim.sim_time(),
                lm.tasks_completed, lm.throughput_tpm, lm.deadlock_count, lm.collision_count, lm.total_stall_s, lm.human_interventions,
                rm.tasks_completed, rm.throughput_tpm, rm.deadlock_count, rm.collision_count, rm.total_stall_s, rm.human_interventions,
                rm.p99_tick_us, rm.wifi_jitter_ms
            );
        }
    }
    if (fp) std::fclose(fp);

    const auto& lm = sim.left_metrics();
    const auto& rm = sim.right_metrics();

    std::printf("=========================================================================\n");
    std::printf("  NEXUSOS INDUSTRIAL — 20-ROBOT AISLE DEADLOCK BENCHMARK (%.0fs @ 300ms Jitter)\n", duration_s);
    std::printf("=========================================================================\n");
    std::printf("Metric                      | Baseline (VDA 5050/ROS2) | Nexus-Edge (C-ABI)\n");
    std::printf("----------------------------+--------------------------+-------------------\n");
    std::printf("Tasks Completed             | %24u | %17u\n", lm.tasks_completed, rm.tasks_completed);
    std::printf("Throughput (tasks/min)      | %24.2f | %17.2f\n", lm.throughput_tpm, rm.throughput_tpm);
    std::printf("Active Moving / 20          | %24u | %17u\n", lm.active_moving, rm.active_moving);
    std::printf("Deadlocked Robots (final)   | %24u | %17u\n", lm.deadlock_count, rm.deadlock_count);
    std::printf("Physical Collisions         | %24u | %17u\n", lm.collision_count, rm.collision_count);
    std::printf("Total Stall Duration (s)    | %24.1f | %17.1f\n", lm.total_stall_s, rm.total_stall_s);
    std::printf("Human Interventions Req.    | %24u | %17u\n", lm.human_interventions, rm.human_interventions);
    std::printf("P99 Local Tick Latency (us) | %24.1f | %17.2f\n", lm.p99_tick_us, rm.p99_tick_us);
    std::printf("=========================================================================\n");

    return (rm.deadlock_count == 0 && rm.collision_count == 0 && rm.p99_tick_us < 1000.0) ? 0 : 1;
}
