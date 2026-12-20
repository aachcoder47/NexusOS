/**
 * @file imgui_benchmark_viz.cpp
 * @brief Native Dear ImGui + OpenGL 3.3 + GLFW Side-by-Side Benchmark Viewer.
 *
 * Displays 20 mixed-vendor robots running through narrow warehouse choke points
 * under injected 300ms Wi-Fi jitter and 15% packet loss:
 *   - Left Viewport: Standard Centralized VDA 5050 / ROS 2
 *   - Right Viewport: NexusOS Industrial (nexus-edge C-ABI)
 *
 * Outputs live KPIs: Throughput (tasks/min), Deadlock count & stall duration (s),
 * Human interventions required, and P99 local tick latency (us).
 */

#include "benchmarks/aisle_sim_core.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

ImU32 state_ring_color(nexus::bench::RobotVisualState st) noexcept {
    switch (st) {
        case nexus::bench::RobotVisualState::CRUISING:    return IM_COL32(16, 185, 129, 255);
        case nexus::bench::RobotVisualState::NEGOTIATING: return IM_COL32(56, 189, 248, 255);
        case nexus::bench::RobotVisualState::YIELDING:    return IM_COL32(34, 211, 238, 255);
        case nexus::bench::RobotVisualState::DELAYED:     return IM_COL32(245, 158, 11, 255);
        case nexus::bench::RobotVisualState::DEADLOCKED:  return IM_COL32(239, 68, 68, 255);
        case nexus::bench::RobotVisualState::COLLISION:   return IM_COL32(255, 45, 85, 255);
    }
    return IM_COL32(200, 200, 200, 255);
}

void draw_warehouse_pane(
    ImDrawList* dl,
    ImVec2 origin,
    ImVec2 size,
    const char* title,
    ImU32 accent,
    const std::vector<nexus::bench::SimAgent>& robots,
    const nexus::bench::FleetBenchMetrics& m,
    bool is_nexus
) {
    const float sx = size.x / nexus::bench::WAREHOUSE_W;
    const float sy = size.y / nexus::bench::WAREHOUSE_H;
    const float scale = (sx < sy) ? sx : sy;
    const float off_x = origin.x + (size.x - nexus::bench::WAREHOUSE_W * scale) * 0.5f;
    const float off_y = origin.y + (size.y - nexus::bench::WAREHOUSE_H * scale) * 0.5f;

    auto to_px = [&](float wx, float wy) -> ImVec2 {
        return ImVec2(off_x + wx * scale, off_y + (nexus::bench::WAREHOUSE_H - wy) * scale);
    };

    // Floor background
    dl->AddRectFilled(origin, ImVec2(origin.x + size.x, origin.y + size.y), IM_COL32(10, 14, 24, 255), 8.0f);
    dl->AddRect(origin, ImVec2(origin.x + size.x, origin.y + size.y), accent, 8.0f, 0, 1.5f);

    // Subtle coordinate grid
    for (int gx = 0; gx <= 36; gx += 3) {
        ImVec2 p0 = to_px(static_cast<float>(gx), 0.0f);
        ImVec2 p1 = to_px(static_cast<float>(gx), nexus::bench::WAREHOUSE_H);
        dl->AddLine(p0, p1, IM_COL32(30, 41, 59, 95), 1.0f);
    }
    for (int gy = 0; gy <= 26; gy += 3) {
        ImVec2 p0 = to_px(0.0f, static_cast<float>(gy));
        ImVec2 p1 = to_px(nexus::bench::WAREHOUSE_W, static_cast<float>(gy));
        dl->AddLine(p0, p1, IM_COL32(30, 41, 59, 95), 1.0f);
    }

    // Narrow aisle corridor highlights
    for (int a = 0; a < 3; ++a) {
        const float ay = nexus::bench::AISLE_YS[a];
        ImVec2 a0 = to_px(7.4f, ay + 0.8f);
        ImVec2 a1 = to_px(28.6f, ay - 0.8f);
        dl->AddRectFilled(
            a0, a1,
            is_nexus ? IM_COL32(14, 165, 233, 28) : IM_COL32(239, 68, 68, 22)
        );
    }

    // Rack obstacles
    for (const auto& rk : nexus::bench::warehouse_racks()) {
        ImVec2 p0 = to_px(rk.x0, rk.y1);
        ImVec2 p1 = to_px(rk.x1, rk.y0);
        dl->AddRectFilled(p0, p1, IM_COL32(30, 41, 59, 240), 4.0f);
        dl->AddRect(p0, p1, IM_COL32(71, 85, 105, 220), 4.0f, 0, 1.4f);
        dl->AddText(ImVec2(p0.x + 6.0f, p0.y + 4.0f), IM_COL32(148, 163, 184, 200), rk.name);
    }

    // Robot trails, blackout dead-reckoning OBB envelopes, and oriented robot footprints
    for (const auto& r : robots) {
        if (r.trail.size() > 1) {
            for (size_t k = 1; k < r.trail.size(); ++k) {
                dl->AddLine(
                    to_px(r.trail[k - 1].x, r.trail[k - 1].y),
                    to_px(r.trail[k].x, r.trail[k].y),
                    (r.vendor.color_rgba & 0x00FFFFFFu) | 0x44000000u,
                    2.0f
                );
            }
        }

        // Draw expanded dead-reckoned OBB envelope during Wi-Fi blackout (>150ms)
        if (is_nexus && r.blackout_degraded) {
            const float c = std::cos(r.yaw), s = std::sin(r.yaw);
            const float hl = r.expanded_hl, hw = r.expanded_hw;
            ImVec2 corners[4] = {
                to_px(r.x + c * hl - s * hw, r.y + s * hl + c * hw),
                to_px(r.x + c * hl + s * hw, r.y + s * hl - c * hw),
                to_px(r.x - c * hl + s * hw, r.y - s * hl - c * hw),
                to_px(r.x - c * hl - s * hw, r.y - s * hl + c * hw),
            };
            dl->AddQuad(corners[0], corners[1], corners[2], corners[3], IM_COL32(250, 204, 21, 200), 1.6f);
        }

        // Oriented chassis OBB
        const float c = std::cos(r.yaw), s = std::sin(r.yaw);
        const float hl = r.vendor.half_len, hw = r.vendor.half_wid;
        ImVec2 quad[4] = {
            to_px(r.x + c * hl - s * hw, r.y + s * hl + c * hw),
            to_px(r.x + c * hl + s * hw, r.y + s * hl - c * hw),
            to_px(r.x - c * hl + s * hw, r.y - s * hl - c * hw),
            to_px(r.x - c * hl - s * hw, r.y - s * hl + c * hw),
        };
        dl->AddQuadFilled(quad[0], quad[1], quad[2], quad[3], r.vendor.color_rgba);
        dl->AddQuad(quad[0], quad[1], quad[2], quad[3], state_ring_color(r.state), 2.2f);

        if (r.collision_flash > 0.0) {
            ImVec2 center = to_px(r.x, r.y);
            dl->AddCircle(center, 18.0f, IM_COL32(255, 45, 85, 230), 24, 2.5f);
        }
    }

    // Header badge overlay
    dl->AddText(ImVec2(origin.x + 12.0f, origin.y + 8.0f), accent, title);
    char kpi[160];
    std::snprintf(
        kpi, sizeof(kpi),
        "Tasks/min: %.1f | Deadlocked: %u | Collisions: %u | Stall: %.1fs | Human: %u | P99: %.1f us",
        m.throughput_tpm, m.deadlock_count, m.collision_count, m.total_stall_s, m.human_interventions, m.p99_tick_us
    );
    dl->AddText(ImVec2(origin.x + 12.0f, origin.y + 28.0f), IM_COL32(226, 232, 240, 240), kpi);
}

}  // namespace

int main() {
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1920, 1080, "NexusOS Industrial | Aisle Deadlock Benchmark (Dear ImGui + OpenGL 3.3)", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    nexus::bench::AisleBenchmarkDualSim sim(42u);
    bool paused = false;
    float speed_mult = 1.0f;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        if (!paused) {
            sim.step((1.0 / 30.0) * speed_mult);
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->Pos);
        ImGui::SetNextWindowSize(vp->Size);
        ImGui::Begin(
            "NexusOS Side-by-Side Benchmark",
            nullptr,
            ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus
        );

        const auto& lm = sim.left_metrics();
        const auto& rm = sim.right_metrics();

        ImGui::Text(
            "AISLE DEADLOCK BENCHMARK | T=%.1fs | 20 Mixed-Vendor AMRs | Wi-Fi Jitter: %.0fms | Packet Loss: %.1f%%",
            sim.sim_time(), rm.wifi_jitter_ms, rm.wifi_loss_pct
        );
        ImGui::SameLine();
        if (ImGui::Button(paused ? "Resume" : "Pause")) paused = !paused;
        ImGui::SameLine();
        if (ImGui::Button("Reset")) sim.reset();
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120.0f);
        ImGui::SliderFloat("Speed", &speed_mult, 0.5f, 4.0f, "%.1fx");

        ImGui::Separator();

        ImVec2 avail = ImGui::GetContentRegionAvail();
        const float pane_w = (avail.x - 16.0f) * 0.5f;
        const float pane_h = avail.y - 120.0f;
        ImVec2 cursor = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();

        draw_warehouse_pane(
            dl, cursor, ImVec2(pane_w, pane_h),
            "LEFT: STANDARD ROS 2 / VDA 5050 (Centralized over 300ms Flaky Wi-Fi)",
            IM_COL32(244, 63, 94, 255),
            sim.left_robots(), lm, false
        );
        draw_warehouse_pane(
            dl, ImVec2(cursor.x + pane_w + 16.0f, cursor.y), ImVec2(pane_w, pane_h),
            "RIGHT: NEXUS-EDGE (Deterministic C-ABI Local Negotiation, 50Hz Isolated)",
            IM_COL32(16, 185, 129, 255),
            sim.right_robots(), rm, true
        );

        ImGui::Dummy(ImVec2(avail.x, pane_h + 6.0f));
        ImGui::Columns(2, "MetricsFooter", true);
        ImGui::Text("BASELINE VDA 5050: %u tasks (%.1f/min) | Deadlocked: %u | Collisions: %u | Stall: %.1fs | Human Ops: %u",
                    lm.tasks_completed, lm.throughput_tpm, lm.deadlock_count, lm.collision_count, lm.total_stall_s, lm.human_interventions);
        ImGui::NextColumn();
        ImGui::Text("NEXUS-EDGE C-ABI: %u tasks (%.1f/min) | Deadlocked: %u | Collisions: %u | Stall: %.1fs | P99 Tick: %.2f us",
                    rm.tasks_completed, rm.throughput_tpm, rm.deadlock_count, rm.collision_count, rm.total_stall_s, rm.p99_tick_us);
        ImGui::Columns(1);

        ImGui::End();
        ImGui::Render();

        int display_w = 0, display_h = 0;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.04f, 0.05f, 0.09f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
