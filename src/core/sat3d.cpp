/**
 * @file sat3d.cpp
 * @brief Full 15-axis 3D SAT OBB collision & separation solver + blackout dead-reckoning.
 */

#include "core/sat3d.hpp"
#include <algorithm>
#include <cmath>

namespace nexus::core {

namespace {

inline float dot3(const Vec3f& a, const Vec3f& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3f sub3(const Vec3f& a, const Vec3f& b) noexcept {
    return Vec3f{a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3f cross3(const Vec3f& a, const Vec3f& b) noexcept {
    return Vec3f{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline float len3(const Vec3f& v) noexcept {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

inline float project_obb_radius(const OBB3D& box, const Vec3f& axis) noexcept {
    return box.half[0] * std::fabs(dot3(box.axes[0], axis)) +
           box.half[1] * std::fabs(dot3(box.axes[1], axis)) +
           box.half[2] * std::fabs(dot3(box.axes[2], axis));
}

}  // namespace

OBB3D make_yaw_obb(const float pos[3], float yaw, const float half_extents[3]) noexcept {
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);
    OBB3D box;
    box.center = Vec3f{pos[0], pos[1], pos[2]};
    box.axes[0] = Vec3f{c, s, 0.0f};
    box.axes[1] = Vec3f{-s, c, 0.0f};
    box.axes[2] = Vec3f{0.0f, 0.0f, 1.0f};
    box.half[0] = std::max(0.01f, half_extents[0]);
    box.half[1] = std::max(0.01f, half_extents[1]);
    box.half[2] = std::max(0.01f, half_extents[2]);
    return box;
}

SATResult test_obb_sat_3d(const OBB3D& a, const OBB3D& b) noexcept {
    SATResult res;
    const Vec3f delta = sub3(b.center, a.center);

    float min_overlap = 1e9f;
    float max_gap = -1e9f;
    Vec3f best_axis{1.0f, 0.0f, 0.0f};
    bool separated = false;

    auto test_axis = [&](const Vec3f& raw_axis, bool is_cross) noexcept {
        const float n2 = dot3(raw_axis, raw_axis);
        if (n2 < 1e-10f) {
            return;  // Degenerate parallel edge cross product
        }
        const float inv_len = 1.0f / std::sqrt(n2);
        Vec3f axis{raw_axis.x * inv_len, raw_axis.y * inv_len, raw_axis.z * inv_len};

        const float ra = project_obb_radius(a, axis);
        const float rb = project_obb_radius(b, axis);
        const float dist = std::fabs(dot3(delta, axis));
        const float overlap = (ra + rb) - dist;

        if (overlap <= 0.0f) {
            separated = true;
            const float gap = -overlap;
            if (gap > max_gap) {
                max_gap = gap;
            }
        } else if (!is_cross || n2 > 1e-5f) {
            if (overlap < min_overlap) {
                min_overlap = overlap;
                const float sign = (dot3(delta, axis) >= 0.0f) ? 1.0f : -1.0f;
                best_axis = Vec3f{axis.x * sign, axis.y * sign, axis.z * sign};
            }
        }
    };

    // 1. 3 face normals of A
    for (int i = 0; i < 3; ++i) test_axis(a.axes[i], false);
    // 2. 3 face normals of B
    for (int j = 0; j < 3; ++j) test_axis(b.axes[j], false);
    // 3. 9 edge-edge cross products A_i x B_j
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            test_axis(cross3(a.axes[i], b.axes[j]), true);
        }
    }

    if (separated) {
        res.colliding = false;
        res.penetration_depth = 0.0f;
        res.separation_distance = std::max(0.0f, max_gap);
        res.contact_normal = best_axis;
    } else {
        res.colliding = true;
        res.penetration_depth = min_overlap;
        res.separation_distance = 0.0f;
        res.contact_normal = best_axis;
    }
    return res;
}

void compute_blackout_envelope(
    const float pos[3],
    const float vel[3],
    const float base_half[3],
    double missed_seconds,
    float dead_reckon_gain,
    float safety_margin_m,
    float out_dr_pos[3],
    float out_expanded_half[3]
) noexcept {
    // Clamp dead-reckoning horizon to 1.5s to avoid unbounded inflation
    const float dt_miss = static_cast<float>(std::clamp(missed_seconds, 0.0, 1.5));

    // Dead-reckoned centroid projection
    out_dr_pos[0] = pos[0] + vel[0] * dt_miss * 0.65f;
    out_dr_pos[1] = pos[1] + vel[1] * dt_miss * 0.65f;
    out_dr_pos[2] = pos[2] + vel[2] * dt_miss * 0.65f;

    const float speed_xy = std::hypot(vel[0], vel[1]);
    const float expand_xy = safety_margin_m + (dt_miss > 0.0f ? (0.12f + speed_xy * dt_miss * dead_reckon_gain * 0.45f) : 0.0f);

    out_expanded_half[0] = base_half[0] + expand_xy;
    out_expanded_half[1] = base_half[1] + expand_xy * 0.70f;
    out_expanded_half[2] = base_half[2] + safety_margin_m * 0.25f;
}

}  // namespace nexus::core
