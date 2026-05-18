#pragma once
#include <Eigen/Dense>
#include <vector>

namespace msimu {
namespace utils {

// ─────────────────────────────────────────────────────────────────────────────
// Frame rotations  (Z-Y-X / yaw-pitch-roll convention, matching Python port)
// ─────────────────────────────────────────────────────────────────────────────

/**
 * @brief Convert a body-frame relative position to an absolute NED position.
 *
 * Full Z-Y-X Euler rotation (yaw → pitch → roll) + translation.
 *
 * @param parentAbsNed  Parent vehicle position in NED [m].
 * @param roll          Rotation about x-axis [rad], positive right-wing-down.
 * @param pitch         Rotation about y-axis [rad], positive nose-up.
 * @param yaw           Rotation about z-axis [rad], positive clockwise from North.
 * @param relBody       Sensor offset in body frame [m].
 * @return              Absolute NED position [m].
 */
Eigen::Vector3d bodyToNed(const Eigen::Vector3d & parentAbsNed,
                           double roll, double pitch, double yaw,
                           const Eigen::Vector3d & relBody);

/**
 * @brief Rotate a free vector from NED frame to body frame.
 *
 * R = R_roll * R_pitch * R_yaw  (no translation).
 */
Eigen::Vector3d nedToBody(const Eigen::Vector3d & vectorNed,
                           double roll, double pitch, double yaw);

// ─────────────────────────────────────────────────────────────────────────────
// Geodetic ↔ Local NED  (via GeographicLib Transverse Mercator)
// ─────────────────────────────────────────────────────────────────────────────

/**
 * @brief Convert a single (lon, lat, depth) point to local NED [m].
 *
 * @param lld  Input  [lon_deg, lat_deg, depth_m].
 * @param ref  Origin [lon_deg, lat_deg, depth_m].
 * @return     NED  [north_m, east_m, down_m].
 */
Eigen::Vector3d lldToNed(const Eigen::Vector3d & lld,
                          const Eigen::Vector3d & ref);

/**
 * @brief Batch version of lldToNed.  Input rows are [lon, lat, depth].
 */
Eigen::MatrixX3d lldToNedBatch(const Eigen::MatrixX3d & lld,
                                const Eigen::Vector3d & ref);

/**
 * @brief Convert a local NED [m] point back to (lon, lat, depth).
 */
Eigen::Vector3d nedToLld(const Eigen::Vector3d & ned,
                          const Eigen::Vector3d & ref);

}  // namespace utils
}  // namespace msimu
