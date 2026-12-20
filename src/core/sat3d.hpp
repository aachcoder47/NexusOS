/**
 * @file sat3d.hpp
 * @brief 3D Separating Axis Theorem (SAT) OBB solver & blackout envelope expansion.
 */

#ifndef NEXUS_CORE_SAT3D_HPP
#define NEXUS_CORE_SAT3D_HPP

#include <cstdint>

namespace nexus::core {

struct Vec3f {
    float x{0.0f}, y{0.0f}, z{0.0f};
};

struct OBB3D {
    Vec3f center;
    Vec3f axes[3];      // Orthonormal local axes (u0, u1, u2)
    float half[3];      // Half-extents along each local axis
};

struct SATResult {
    bool  colliding{false};
    float penetration_depth{0.0f};
    float separation_distance{0.0f};
    Vec3f contact_normal{0.0f, 0.0f, 1.0f};
};

/**
 * @brief Construct an OBB rotated by yaw around Z from center & half-extents.
 */
OBB3D make_yaw_obb(const float pos[3], float yaw, const float half_extents[3]) noexcept;

/**
 * @brief Exact 15-axis 3D Separating Axis Theorem test between two Oriented Bounding Boxes.
 */
SATResult test_obb_sat_3d(const OBB3D& a, const OBB3D& b) noexcept;

/**
 * @brief Compute dead-reckoned position & expanded safety half-extents under Wi-Fi blackout (>150 ms).
 */
void compute_blackout_envelope(
    const float pos[3],
    const float vel[3],
    const float base_half[3],
    double missed_seconds,
    float dead_reckon_gain,
    float safety_margin_m,
    float out_dr_pos[3],
    float out_expanded_half[3]
) noexcept;

}  // namespace nexus::core

#endif  // NEXUS_CORE_SAT3D_HPP
