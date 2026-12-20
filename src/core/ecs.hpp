/**
 * @file ecs.hpp
 * @brief Cache-friendly Sparse-Set Entity Component System (zero heap allocation).
 */

#ifndef NEXUS_CORE_ECS_HPP
#define NEXUS_CORE_ECS_HPP

#include <cstdint>
#include <cstring>
#include "nexus_edge.h"

namespace nexus::core {

struct PoseComponent {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float yaw{0.0f};
    /* Dead-reckoned pose used when peer packet exceeds 150ms blackout threshold */
    float dr_x{0.0f};
    float dr_y{0.0f};
    float dr_z{0.0f};
};

struct VelocityComponent {
    float vx{0.0f};
    float vy{0.0f};
    float vz{0.0f};
    float yaw_rate{0.0f};
};

struct BoundsComponent {
    float half_extents[3]{0.40f, 0.28f, 0.25f};
    float expanded_extents[3]{0.40f, 0.28f, 0.25f};
};

struct AgentMetaComponent {
    uint32_t robot_id{0};
    char     robot_name[16]{};
    uint16_t current_zone_id{0};
    uint16_t next_zone_id{0};
    uint16_t reserved_zone_id{0};
    uint8_t  priority{1};
    uint8_t  battery_pct{100};
    uint8_t  loaded{0};
    uint8_t  vendor_type{0};
    uint8_t  blackout_active{0};
    uint8_t  sat_conflict{0};
    uint8_t  cbs_rerouted{0};
    uint8_t  decision{NEXUS_RESERVE_GRANTED};
    uint32_t winning_robot_id{0};
    float    recommended_speed_scale{1.0f};
    float    min_separation_m{99.0f};
    uint64_t last_packet_ns{0};
    uint32_t last_seq_id{0};
};

/**
 * @brief Fixed-capacity Sparse-Set ECS mapping sparse robot_id -> dense index.
 * Supports up to NEXUS_MAX_ENTITIES active entities and robot IDs up to 4096
 * in sparse lookup table (with linear-probe overflow slot fallback for large IDs).
 */
class SparseSetECS {
public:
    static constexpr uint32_t SPARSE_TABLE_SIZE = 4096u;
    static constexpr uint32_t INVALID_INDEX = 0xFFFFFFFFu;

    SparseSetECS() noexcept { clear(); }

    void clear() noexcept {
        count_ = 0;
        for (uint32_t i = 0; i < SPARSE_TABLE_SIZE; ++i) {
            sparse_[i] = INVALID_INDEX;
        }
        std::memset(dense_ids_, 0, sizeof(dense_ids_));
        std::memset(poses_, 0, sizeof(poses_));
        std::memset(velocities_, 0, sizeof(velocities_));
        std::memset(bounds_, 0, sizeof(bounds_));
        std::memset(metas_, 0, sizeof(metas_));
    }

    uint32_t count() const noexcept { return count_; }

    /**
     * @brief Find dense index for robot_id, or INVALID_INDEX if absent.
     */
    uint32_t find_dense(uint32_t robot_id) const noexcept {
        if (robot_id < SPARSE_TABLE_SIZE) {
            const uint32_t idx = sparse_[robot_id];
            if (idx < count_ && dense_ids_[idx] == robot_id) return idx;
            return INVALID_INDEX;
        }
        for (uint32_t i = 0; i < count_; ++i) {
            if (dense_ids_[i] == robot_id) return i;
        }
        return INVALID_INDEX;
    }

    /**
     * @brief Insert or fetch existing dense slot for robot_id.
     * @return Dense index in [0, count), or INVALID_INDEX if full.
     */
    uint32_t upsert(uint32_t robot_id) noexcept {
        const uint32_t existing = find_dense(robot_id);
        if (existing != INVALID_INDEX) return existing;
        if (count_ >= NEXUS_MAX_ENTITIES) return INVALID_INDEX;

        const uint32_t dense_idx = count_++;
        dense_ids_[dense_idx] = robot_id;
        if (robot_id < SPARSE_TABLE_SIZE) {
            sparse_[robot_id] = dense_idx;
        }
        poses_[dense_idx] = PoseComponent{};
        velocities_[dense_idx] = VelocityComponent{};
        bounds_[dense_idx] = BoundsComponent{};
        metas_[dense_idx] = AgentMetaComponent{};
        metas_[dense_idx].robot_id = robot_id;
        return dense_idx;
    }

    bool remove(uint32_t robot_id) noexcept {
        const uint32_t idx = find_dense(robot_id);
        if (idx == INVALID_INDEX) return false;
        const uint32_t last = count_ - 1;
        if (idx != last) {
            const uint32_t moved_id = dense_ids_[last];
            dense_ids_[idx] = moved_id;
            poses_[idx] = poses_[last];
            velocities_[idx] = velocities_[last];
            bounds_[idx] = bounds_[last];
            metas_[idx] = metas_[last];
            if (moved_id < SPARSE_TABLE_SIZE) {
                sparse_[moved_id] = idx;
            }
        }
        if (robot_id < SPARSE_TABLE_SIZE) {
            sparse_[robot_id] = INVALID_INDEX;
        }
        --count_;
        return true;
    }

    uint32_t entity_id(uint32_t dense_idx) const noexcept { return dense_ids_[dense_idx]; }
    PoseComponent& pose(uint32_t dense_idx) noexcept { return poses_[dense_idx]; }
    const PoseComponent& pose(uint32_t dense_idx) const noexcept { return poses_[dense_idx]; }
    VelocityComponent& velocity(uint32_t dense_idx) noexcept { return velocities_[dense_idx]; }
    const VelocityComponent& velocity(uint32_t dense_idx) const noexcept { return velocities_[dense_idx]; }
    BoundsComponent& bounds(uint32_t dense_idx) noexcept { return bounds_[dense_idx]; }
    const BoundsComponent& bounds(uint32_t dense_idx) const noexcept { return bounds_[dense_idx]; }
    AgentMetaComponent& meta(uint32_t dense_idx) noexcept { return metas_[dense_idx]; }
    const AgentMetaComponent& meta(uint32_t dense_idx) const noexcept { return metas_[dense_idx]; }

private:
    uint32_t count_{0};
    uint32_t sparse_[SPARSE_TABLE_SIZE];
    uint32_t dense_ids_[NEXUS_MAX_ENTITIES];
    PoseComponent poses_[NEXUS_MAX_ENTITIES];
    VelocityComponent velocities_[NEXUS_MAX_ENTITIES];
    BoundsComponent bounds_[NEXUS_MAX_ENTITIES];
    AgentMetaComponent metas_[NEXUS_MAX_ENTITIES];
};

}  // namespace nexus::core

#endif  // NEXUS_CORE_ECS_HPP
